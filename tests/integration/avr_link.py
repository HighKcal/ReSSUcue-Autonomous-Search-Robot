"""제출 HEX와 실제 Pi 중계 한 세션, PC 탐색기를 장비 없이 연결한다.

제어 경로는 PC 명령 → Pi 전송 버퍼 → AVR UART, 응답은 역순이다.
보드만 Node.js의 AVR8js에서 모의 구동한다. Pi의 소켓과 USB는 메모리로 대체한다.
"""

from __future__ import annotations

import json
import os
import subprocess
from contextlib import closing
from pathlib import Path
from unittest.mock import patch

from pi.bridge import RelaySession

from ressucue.mission_control.config import load_config
from ressucue.mission_control.core.protocol import body_of
from ressucue.mission_control.core.runner import Runner
from ressucue.mission_control.core.storage import Store


class Cable:
    """일부 바이트만 전달해 줄 경계가 끊겨도 원래 순서가 유지되는지 확인한다."""

    def __init__(self):
        self.inbox = bytearray()
        self.outbox = bytearray()

    def setblocking(self, enabled):
        if enabled:
            raise ValueError("시험 중계는 비동기 전용입니다.")

    @property
    def in_waiting(self):
        return len(self.inbox)

    def read(self, n):
        size = min(n, 91)
        data = bytes(self.inbox[:size])
        del self.inbox[:size]
        return data

    def write(self, data):
        self.outbox.extend(data[:47])
        return min(47, len(data))

    recv = read
    send = write

    def close(self):
        self.inbox.clear()
        self.outbox.clear()


def exchange(bridge, pc_bytes, board_bytes):
    """Pi가 실제로 중계한 바이트를 각각의 수신자에게 돌려준다."""
    pc, usb = bridge.peer, bridge.serial
    pc.inbox.extend(pc_bytes)
    usb.inbox.extend(board_bytes)

    def ready(readable, writable, *_):
        return ([pc] if readable and pc.inbox else [], writable, [])

    with patch("pi.bridge.select.select", ready):
        for _ in range(200):
            bridge.step()
            if not (pc.inbox or usb.inbox or bridge.to_serial or bridge.to_peer):
                break
        else:
            raise RuntimeError("Pi 전송 적체")
    tx, rx = bytes(usb.outbox), bytes(pc.outbox)
    usb.outbox.clear()
    pc.outbox.clear()
    if tx != pc_bytes or rx != board_bytes:
        raise RuntimeError("Pi 중계 전후의 데이터가 다릅니다.")
    return tx, rx


def run_avr(sides, avr8js=None, debug=False, full=False, wall=True, *, right_depth=1200):
    """첫 회전 중 STOP을 시험한다. full이면 가상 직각 통로 안에서 출구를 끝까지 탐색한다."""
    settings = load_config()
    nav = settings["navigation"]
    env = os.environ.copy()
    if avr8js:
        env["RESSUCUE_AVR8JS"] = str(Path(avr8js).resolve())
    peer = Path(__file__).with_name("avr_peer.cjs")
    with (
        closing(Store(":memory:")) as store,
        subprocess.Popen(
            ["node", str(peer)],
            text=True,
            encoding="utf-8",
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            env=env,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        ) as cpu,
    ):
        try:
            bridge = RelaySession(Cable(), Cable())
            runner = Runner(store, settings)
            client = runner.client
            client.connected_to_transport()
            powered, stopped, started, visited = False, False, False, []
            sends = 0
            sent_commands = {}
            observed_wall = False
            stop_sent = False
            last_phase = ""
            entered = []
            # 반복 상한은 실패한 모의시험을 끝내는 용도다. 실제 주행 상태 기계와 독립이다.
            for step in range(2000 if full else 270):
                if step and step % 5 == 0:
                    client.poll()
                if not started and client.ready:
                    runner.start()
                    started = True
                output = client.drain_output()
                for line in output:
                    if line.startswith((b"C,", b"S,", b"P,")):
                        body = body_of(line)
                        key = tuple(body.split(",")[:3])  # 명령 종류, 부팅 번호, 명령 번호
                        sends += 1
                        if key in sent_commands:
                            if body != sent_commands[key]:
                                raise RuntimeError(
                                    f"같은 식별자로 다른 명령을 다시 전송했습니다. {body}"
                                )
                            continue
                        sent_commands[key] = body
                        visited.append(body)
                uart, _ = exchange(bridge, b"".join(output), b"")
                request = dict(
                    input=uart.decode("ascii"),
                    interval=40,
                    period=45,
                    start_range=880,
                    full=full,
                    wall=wall,
                    track_mm=settings["motion"]["track_mm"],
                    mm_per_edge=nav["mm_per_edge"],
                    offset=nav["front_geometry"]["front_sensor_offset_mm"],
                    side_offset=nav["sensor_offset_mm"],
                    width=600,
                    right_depth=right_depth,
                    sides=sorted(sides),
                )
                cpu.stdin.write(json.dumps(request) + "\n")
                cpu.stdin.flush()
                reply = cpu.stdout.readline()
                if not reply:
                    raise RuntimeError(
                        "AVR 모의 실행이 종료되었습니다. 위의 Node.js 오류와 가상 통로 조건을 확인하세요."
                    )
                result = json.loads(reply)
                # 실제 제어기로는 돌려주지 않는 가상 세계의 참값으로 도달 여부를 따로 판정한다.
                for branch, inside in (
                    (1, result["y"] > 600),
                    (2, result["y"] < -600),
                    (0, result["x"] > 1260),
                ):
                    if full and inside and branch not in entered:
                        entered.append(branch)
                if result["overrun"]:
                    raise RuntimeError("UART 수신 한계 초과")
                data = "".join(row + "\n" for row in result["lines"]).encode("ascii")
                _, incoming = exchange(bridge, b"", data)
                events = runner.receive(incoming)
                if debug:
                    for event in events:
                        if event.kind == "RANGE" and event.data.channel in (1, 2):
                            r = event.data
                            print(r.ms, r.channel, r.seq, r.mm, r.anchor_id, r.net_left)
                snap = runner.navigator.snapshot()
                phase = snap["phase"]
                if phase != last_phase:
                    location = f"   x={result['x']:.0f} y={result['y']:.0f} mm" if full else ""
                    print(f"{result['ms'] / 1000:5.2f} s    {phase}{location}", flush=True)
                    last_phase = phase
                s = client.status
                if not s:
                    continue
                powered |= s.mode == "W" and result["enabled"]
                if s.mode == "W" and s.reason == 1 and s.terminal:
                    observed_wall = not s.pwm_left and not s.pwm_right
                if phase == "UNRESOLVED":
                    raise RuntimeError(f"{snap.get('reason')} {snap.get('front_decision')}")
                if (
                    not full
                    and sides
                    and s.mode == "T"
                    and s.active
                    and result["enabled"]
                    and not stop_sent
                ):
                    right_first = 2 in sides
                    expected = -9000 if right_first else 9000
                    if s.target != expected or result["pwm"] != ([1, -1] if right_first else [-1, 1]):
                        raise RuntimeError(f"방향 불일치 {s} {result['pwm']}")
                    runner.cancel()
                    stop_sent = True
                if (stop_sent and s.terminal and s.reason == 5) or (
                    (not sides or full) and phase == "EXHAUSTED"
                ):
                    stopped = not result["enabled"] and not s.pwm_left and not s.pwm_right
                    break
            if not (powered and stopped and observed_wall):
                raise RuntimeError(f"모의 주행 미완료 {last_phase}, {visited}")
            if full:
                # 이 검사는 실행을 모두 마친 뒤 결과를 읽을 뿐이다. 차량에 보낼 명령은 Runner가 선택한다.
                turns = [int(row.split(",")[-1]) for row in visited if ",T," in row]
                exits = set(sides)
                if not wall:
                    exits.add(0)
                if set(entered) != exits or (2 in sides and entered[0] != 2):
                    raise RuntimeError(
                        f"가상 통로의 출구 확인 실패. 관측 {entered}, 예상 {exits}, 명령 {visited}"
                    )
                if (
                    wall
                    and len(sides) == 2
                    and (turns not in ([-9000, 18000], [-9000, -18000]) or snap["heading"] != 3)
                ):
                    raise RuntimeError(f"가상 ㅜ 반대편 직진 확인 실패. {visited}")
                labels = {0: "직진", 1: "왼쪽", 2: "오른쪽"}
                print("통과한 출구    " + (" → ".join(labels[n] for n in entered) or "없음"))
            print(" → ".join(visited))
            print(f"명령·제어 요청 {len(visited)}건, 같은 내용 재전송 {sends - len(visited)}건")
            print("제출 HEX, Pi 중계, PC 탐색 연결 확인. 최종 출력 0/0")
            return visited
        finally:
            cpu.stdin.close()
            try:
                cpu.wait(timeout=3)
            except subprocess.TimeoutExpired:
                cpu.kill()
            cpu.stdout.close()
