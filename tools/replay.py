"""최종 PC 판정기를 실행하고 별도의 실차 정지 기록을 집계한다."""
from __future__ import annotations

import argparse
import csv
import json
from collections import Counter

from ressucue.mission_control.core.geometry import plan_alignment
from ressucue.mission_control.core.protocol import RangeSample
from ressucue.mission_control.core.side_detector import SideDetector
from ressucue.project_paths import PROJECT_ROOT

STOPS = PROJECT_ROOT / "evidence/linear-stops.csv"
TRACE = PROJECT_ROOT / "evidence/stop-traces.csv"
SAMPLES = (180, 290, 300, 290, 190, 180)


def opening_example(distances=SAMPLES):
    """우측 센서가 100 mm 간격으로 관측했다고 가정한다. 위치는 설명용이다."""
    settings = json.loads((PROJECT_ROOT / "configs/motion.json").read_bytes())
    cfg = settings["navigation"]
    sensor = SideDetector(cfg, continuity_ms=settings["motion"]["range_age_ms"])
    events = []
    for seq, mm in enumerate(distances, start=1):
        # PC의 실제 판정기에는 관측별 전진 위치가 별도 인수로 들어간다.
        x = (seq - 1) * 100
        edges = round(x / cfg["mm_per_edge"])
        sample = RangeSample(1, 2, seq, 288 * seq, mm, edges, edges)
        event = sensor.feed(sample, x, current_ms=sample.ms)
        if event:
            events.append((seq, event))
    plan = plan_alignment(sensor.data["opening"] or {}, (len(distances) - 1) * 100, cfg)
    return events, plan


def read_stops(path=STOPS):
    """완료한 거리 명령마다 한 행만 센다. 마지막 정착 전후의 절대차를 구한다."""
    with path.open(encoding="utf-8", newline="") as file:
        for index, data in enumerate(csv.DictReader(file), start=1):
            row = {key: int(value) for key, value in data.items()}
            before = abs(row["before_left"] - row["before_right"])
            after = abs(row["net_left"] - row["net_right"])
            if row["sample"] != index or row["outcome"] not in (2, 3, 4):
                raise ValueError(f"표본 {index}의 순번 또는 종료 코드 오류")
            yield row, before, after


def summarize(path=STOPS):
    counts = Counter()
    for row, before, after in read_stops(path):
        counts["total"] += 1
        counts["initial_ok"] += before <= 1
        counts["final_ok"] += after <= 1
        counts[{2: "skipped", 3: "balanced", 4: "stalled"}[row["outcome"]]] += 1
        if row["outcome"] == 4:
            counts["worse" if after > before else "same" if after == before else "better"] += 1
    return counts


def post_stop_trace(path=TRACE):
    """한 실차 사례에서 후보정 출력이 끝난 뒤 보고된 원시 계수와 PWM을 대조한다."""
    with path.open(encoding="utf-8", newline="") as file:
        rows = [{k: int(v) for k, v in row.items()} for row in csv.DictReader(file)]
    start = next(i for i, row in enumerate(rows) if row["balance_stage"] == 2)
    tail = rows[start:]
    if any(r["pwm_left"] or r["pwm_right"] or r["sample"] != 100 for r in tail):
        raise ValueError("표본 100의 후보정 후 무출력 구간과 일치하지 않습니다.")
    return tail[0], tail[-1]


def main(argv=None):
    argparse.ArgumentParser(description=__doc__).parse_args(argv)
    events, plan = opening_example()
    print("① 합성 초음파 → UC3M/11 PC 판정기")
    print("거리(mm)", " → ".join(map(str, SAMPLES)))
    for seq, event in events:
        print(f"  {seq}번째 취득에서 {'열림' if event == 'opened' else '끝 경계'} 확인")
    if plan:
        print(f"  500 mm에서 정착했다고 가정한 후진 목표 {plan.reverse_mm} mm")
    print("\n② UC3M/9 실차 거리 명령 · 정착 시 좌우 순펄스 차이")
    c = summarize()
    print(f"  {c['total']}건 중 생략 {c['skipped']} / 보정 완료 {c['balanced']} / 개선 중단 {c['stalled']}")
    print(f"  1펄스 이내 {c['initial_ok']} → {c['final_ok']}건")
    print(f"  개선 중단 중 최초 대비 감소 {c['better']} / 유지 {c['same']} / 증가 {c['worse']}")
    print("  차체의 실제 각도와 미로 완주율은 이 자료로 측정할 수 없습니다.")
    a, b = post_stop_trace()
    print("\n③ 표본 100 · 후보정 뒤 PWM 0/0이 보고된 구간")
    print(f"  {b['elapsed_ms']-a['elapsed_ms']} ms 동안 우측 원시 누계 {a['raw_right']} → {b['raw_right']}")
    print("  대부분의 정지와 다른 관측입니다. 원시 누계만으로 실이동과 신호 이상을 구별할 수 없습니다.")
    return 0
