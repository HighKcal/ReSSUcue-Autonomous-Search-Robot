"""합성 센서 입력을 실제 PC 탐색기에 보내 경로 선택과 기록을 확인한다.

어떤 회전을 하라고 지시하지 않는다. 두 바퀴가 목표를 이상적으로 마쳤다고 가정해
상태를 회신할 뿐이다. 소켓, 시리얼, 카메라, 실차에 연결하는 코드가 없다.
"""

from __future__ import annotations

import argparse
from contextlib import closing
from dataclasses import astuple, replace

from ressucue.mission_control.status_text import PHASES

from ressucue.mission_control.config import load_config
from ressucue.mission_control.core.protocol import RangeSample, Status, body_of, encode
from ressucue.mission_control.core.runner import Runner
from ressucue.mission_control.core.storage import Store

# (앞벽 유무, 기준 벽보다 거리가 연속 증가하는 채널). 채널 1은 왼쪽, 2는 오른쪽.
OBSERVATIONS = {
    "ㄱ-좌": (True, {1}),
    "ㄱ-우": (True, {2}),
    "ㅜ": (True, {1, 2}),
    "ㅏ": (False, {2}),
    "ㅓ": (False, {1}),
    "+": (False, {1, 2}),
    "막다름": (True, set()),
}
LABEL = {"W": "전방 탐색", "D": "거리 이동", "A": "후진 정렬", "T": "회전", "P": "계획 정지"}


def packet(message):
    """펌웨어의 쉼표 단위 숫자와 CRC를 사용한다. 참·거짓도 전선에서는 1과 0이다."""
    letter = "R" if isinstance(message, Status) else "G"
    values = [str(int(v)) if isinstance(v, bool) else str(v) for v in astuple(message)]
    if len(values) != (31 if letter == "R" else 11):
        raise ValueError("Uno 보고 필드 수가 바뀌었습니다.")
    return encode(",".join([letter, *values]))


class Bench:
    """판단에 쓰인 실제 명령, 새 순번과 부팅 번호를 함께 추적한다."""

    def __init__(self, store, cfg):
        self.runner = Runner(store, cfg)
        self.edge = cfg["navigation"]["mm_per_edge"]
        self.limit = cfg["motion"]["front_stop_mm"]
        self.trace = []
        self.sequences = [0, 0, 0]
        self.status = Status(
            boot=42,
            id=0,
            mode="I",
            phase=0,
            reason=7,
            target=0,
            progress=0,
            remaining=0,
            angle=0,
            residual=0,
            left=0,
            right=0,
            ms=1000,
            pwm_left=0,
            pwm_right=0,
            encoder_flags=0,
            balance_stage=0,
            balance_outcome=0,
            mid_balance=False,
            mid_count=0,
            straight_trim=0,
            straight_difference=0,
        )
        self.pending = None
        self.planned = False
        self.runner.client.connected_to_transport()
        self.runner.client.drain_output()  # 연결 확인용 Q만 소비한다.
        self.runner.receive(encode("B,42,UC3M,11") + packet(self.status))
        self.collect()
        if self.trace:
            raise RuntimeError("명시적인 시작 전에 이동 요청이 발생했습니다.")
        self.runner.start()
        self.collect()

    @property
    def nav(self):
        return self.runner.navigator.snapshot()

    def collect(self):
        for line in self.runner.client.drain_output():
            msg = body_of(line).split(",")
            if msg[0] == "P":
                if self.status.id != int(msg[2]):
                    raise RuntimeError("다른 명령에 계획 정지를 요청했습니다.")
                if not self.planned:
                    self.trace.append(("P", 0))
                self.planned = True
            elif msg[0] == "C":
                _, boot, number, mode, target = msg
                if int(boot) != self.status.boot or int(number) <= self.status.id or self.pending:
                    raise RuntimeError("명령 중복 또는 부팅 번호 불일치")
                self.pending = int(number), mode, int(target)
                self.trace.append((mode, int(target)))
            else:
                raise RuntimeError(f"예상하지 않은 제어 명령 {msg[0]}")

    def feed(self, message):
        if isinstance(message, Status):
            self.status = message
        wire = packet(message)
        # TCP에서 한 번에 줄 전체가 오지 않아도 같은 결과여야 한다.
        self.runner.receive(wire[:5])
        self.runner.receive(wire[5:])
        self.collect()

    def activate(self):
        if not self.pending:
            raise RuntimeError(f"주행 요청이 없습니다. {self.nav['phase']} {self.nav.get('reason')}")
        number, mode, target = self.pending
        self.pending = None
        old = self.status
        self.planned = False
        self.feed(
            replace(
                old,
                id=number,
                mode=mode,
                target=target,
                phase=1,
                reason=0,
                start_left=old.left,
                start_right=old.right,
                progress=0,
                remaining=target,
                angle=0,
                residual=target if mode == "T" else 0,
                net_left=0,
                net_right=0,
                before_left=0,
                before_right=0,
                ms=old.ms + 100,
                pwm_left=174 if (mode == "T" and target < 0 or mode != "T" and target >= 0) else -174,
                pwm_right=192 if target >= 0 else -192,
                balance_stage=0,
                balance_outcome=0,
            )
        )

    def move(self, edges, *, done_reason=0):
        s = self.status
        linear = s.mode != "T"
        count = edges if linear else 0
        progress = int(count * self.edge) * (-1 if s.target < 0 else 1) if linear else s.target
        turning = not linear
        stop = bool(done_reason)
        self.feed(
            replace(
                s,
                ms=s.ms + (240 if stop else 100),
                phase=4 if stop else 1,
                reason=done_reason,
                progress=progress,
                remaining=s.target - progress,
                angle=progress if turning else 0,
                residual=0,
                left=s.start_left + edges,
                right=s.start_right + edges,
                before_left=count if stop else 0,
                before_right=count if stop else 0,
                net_left=count,
                net_right=count,
                pwm_left=0 if stop else s.pwm_left,
                pwm_right=0 if stop else s.pwm_right,
                balance_stage=3 if stop and linear else 0,
                balance_outcome=2 if stop and linear else 0,
            )
        )

    def observe(self, channel, mm):
        s = self.status
        self.sequences[channel] += 1
        forward = s.phase == 1 and s.mode in {"W", "D"}
        self.feed(
            RangeSample(
                s.boot,
                channel,
                self.sequences[channel],
                s.ms + 1 + channel,
                mm,
                s.left,
                s.right,
                s.id if forward else 0,
                int(forward),
                s.net_left if forward else 0,
                s.net_right if forward else 0,
            )
        )

    def wall(self, channels):
        """열린 옆길이 전방 벽까지 이어진다. 정착 이후 새 표본 두 묶음을 회신한다."""
        self.activate()
        for edges, level in ((34, 200), (35, 600), (36, 610)):
            self.move(edges)
            for side in (1, 2):
                self.observe(side, level if side in channels else 200)
        self.move(70, done_reason=1)
        if self.nav["phase"] != "FRONT_OBSERVE" or self.pending:
            raise RuntimeError(f"정착 관측 전에 다음 동작이 예약됐습니다. {self.nav.get('reason')}")
        for _ in range(2):
            self.feed(replace(self.status, ms=self.status.ms + 120))
            self.observe(0, self.limit)
            for side in (1, 2):
                self.observe(side, 610 if side in channels else 200)

    def through(self, channels):
        """열렸던 옆길이 닫히고 앞쪽으로는 계속 나아갈 수 있다."""
        self.activate()
        for edges, level in ((0, 200), (5, 210), (10, 600), (20, 610), (45, 620), (50, 200), (55, 210)):
            self.move(edges)
            for side in (1, 2):
                self.observe(side, level if side in channels else 200)
        if not self.planned:
            raise RuntimeError(f"분기 측정 뒤 계획 정지 없음. {self.nav.get('reason')}")
        self.move(60, done_reason=6)

    def finish_goal(self):
        """PC가 보낸 거리나 각도만 완료 처리한다. PC에 목표를 강제로 넣지 않는다."""
        self.activate()
        s = self.status
        if s.mode not in {"A", "D", "T"}:
            raise RuntimeError(f"거리 또는 회전 명령이 필요합니다. 수신 {s.mode}")
        turn = s.mode == "T"
        edges = round(abs(s.target) / (9000 / 14 if turn else self.edge))
        self.move(edges, done_reason={"T": 3, "D": 2, "A": 8}[s.mode])

    def until_corridor(self):
        for _ in range(12):
            if self.nav["phase"] in {"CRUISE", "EXHAUSTED", "UNRESOLVED"}:
                return
            self.finish_goal()
        raise RuntimeError("모의 입력 하나에서 관측 없이 명령이 계속 생성됩니다.")


def run_scenario(name, *, settings=None):
    wall, sides = OBSERVATIONS[name]
    with closing(Store(":memory:")) as store:
        bench = Bench(store, settings or load_config())
        (bench.wall if wall else bench.through)(sides)
        bench.until_corridor()
        first = bench.nav
        initial_trace = bench.trace[:]
        if name == "ㅜ" and first["phase"] == "CRUISE":
            # 처음 고른 통로 끝이 막혔다는 관측만 준다. 저장한 위치까지의 거리와
            # 반대쪽 출구로 진입할 때의 방향은 PC가 자체 명령 기록으로 결정한다.
            bench.wall(set())
            bench.until_corridor()
        return first, initial_trace, bench.nav, bench.trace


def describe(commands):
    parts = []
    for mode, value in commands:
        if mode == "T":
            parts.append(f"{'좌' if value > 0 else '우'}회전 {abs(value) / 100:g}°")
        elif mode in {"D", "A"}:
            parts.append(f"{'전진' if value > 0 else '후진'} {abs(value)} mm")
        else:
            parts.append(LABEL[mode])
    return " → ".join(parts)


def main(argv=None):
    parser = argparse.ArgumentParser(description="합성 센서와 실제 PC 탐색기를 연결하는 무장비 검사")
    parser.add_argument("--case", choices=list(OBSERVATIONS))
    parser.add_argument(
        "--avr", action="store_true", help="제출 HEX와 Pi 중계까지 연결 (Node.js와 avr8js 필요)"
    )
    parser.add_argument(
        "--full", action="store_true", help="가상 벽에서 Echo를 계산해 복귀와 소진까지 모의 (기본 ㅜ)"
    )
    parser.add_argument("--avr8js", help="avr8js 모듈이 설치된 별도 경로")
    parser.add_argument(
        "--right-depth-mm",
        type=int,
        help="--full 시험에서만 가상 오른쪽 끝벽까지의 거리를 바꾼다. 통로 중심선 기준 기본 1200mm",
    )
    parser.add_argument("--debug", action="store_true", help="AVR 거리 표본도 표시")
    args = parser.parse_args(argv)
    if args.right_depth_mm is not None:
        if not args.full or 2 not in OBSERVATIONS[args.case or "ㅜ"][1]:
            parser.error("오른쪽 통로가 있는 --full 시험에서만 끝벽 위치를 바꿀 수 있습니다.")
        if args.right_depth_mm <= 600:
            parser.error("오른쪽 통로의 가상 통과 판정선 600mm보다 먼 끝벽을 지정하세요.")
    print("합성 초음파·엔코더 입력 / 실제 PC 판단 / 장비 연결 없음")
    if args.avr or args.full:
        from .avr_link import run_avr

        wall, sides = OBSERVATIONS[args.case or "ㅜ"]
        if not wall and not args.full:
            parser.error("--avr에서는 ㄱ-좌, ㄱ-우, ㅜ, 막다름을 선택할 수 있습니다.")
        depth = args.right_depth_mm or 1200
        if args.full and 2 in sides:
            print(f"가상 오른쪽 끝벽    중심선에서 {depth} mm")
        run_avr(sides, args.avr8js, args.debug, args.full, wall, right_depth=depth)
        return 0
    failed = False
    for name in [args.case] if args.case else OBSERVATIONS:
        first, initial, final, trace = run_scenario(name)
        print(f"\n{name}     {describe(initial)}")
        if trace != initial:
            print(f"복귀    {describe(trace[len(initial) :])}")
        print(f"결과    {PHASES.get(final['phase'], final['phase'])}")
        if final["phase"] == "UNRESOLVED":
            failed = True
            print("사유   ", final.get("reason"))
    return int(failed)
