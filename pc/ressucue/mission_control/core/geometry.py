"""엔코더 기반 거리·정렬 추정. 실제 차체 위치나 각도를 측정한 값이 아니다."""

from dataclasses import asdict, dataclass
from math import pi


def counter_delta(new, old):
    """32비트 원시 계수가 최댓값 뒤 0으로 돌아가도 취득 증가량을 계산한다."""
    return (new - old) & 0xFFFFFFFF


def travel_mm(left, right, origin, mm_per_edge):
    """두 원시 계수의 평균 증가량을 거리로 바꾼다. 역보정이 섞인 최종 위치용은 아니다."""
    return (counter_delta(left, origin[0]) + counter_delta(right, origin[1])) * mm_per_edge / 2


def linear_balance_evidence(status, settings, track_mm=None):
    """후보정 전후 순계수를 기록한다. 역방향 보정 펄스를 전진에 더하지 않는다."""
    cfg = settings.get("navigation", settings)
    m = cfg["mm_per_edge"]
    if track_mm is None:
        track_mm = settings.get("motion", {}).get("track_mm", cfg.get("track_mm"))
    # 순계수의 증가 방향과 지도 좌표의 전후 방향을 연결한다.
    # 후진 중 한 바퀴를 앞으로 되돌리면 순후진량은 줄고 차량 위치는 앞쪽으로 옮겨진다.
    sign = -1 if status.mode in ("D", "A") and status.target < 0 else 1
    before = [status.before_left, status.before_right]
    after = [status.net_left, status.net_right]
    heading_delta = (
        (sign * ((after[1] - after[0]) - (before[1] - before[0])) * m / track_mm * 18000 / pi)
        if track_mm
        else None
    )
    return dict(
        boot=status.boot,
        id=status.id,
        mode=status.mode,
        reason=status.reason,
        stage=status.balance_stage,
        outcome=status.balance_outcome,
        before_net_edges=before,
        after_net_edges=after,
        residual_before_edges=before[0] - before[1],
        residual_after_edges=status.residual,
        attempts=status.balance_attempt,
        last_wheel=status.balance_wheel,
        last_target_edges=status.balance_target,
        start_raw_edges=[status.start_left, status.start_right],
        final_raw_edges=[status.left, status.right],
        net_progress_mm=status.progress,
        remaining_mm=status.remaining,
        axle_shift_mm=sign * (sum(after) - sum(before)) * m / 2,
        encoder_heading_change_cdeg=heading_delta,
        mid_balance=getattr(status, "mid_balance", None),
        mid_count=getattr(status, "mid_count", None),
        last_balance_outcome=status.balance_outcome,
        straight_trim=getattr(status, "straight_trim", None),
        straight_difference=getattr(status, "straight_difference", None),
        physical_yaw_verified=False,
        actual_direction_measured=False,
    )


@dataclass(frozen=True)
class Alignment:
    reverse_mm: int
    window: tuple
    target: tuple
    predicted: tuple
    fraction: float
    predicted_within_window: bool

    def to_dict(self):
        return asdict(self)


def reverse_bounds(edges, settings):
    """좌우 순계수에 설정된 거리 오차와 한 펄스 분해능을 반영해 도착 범위를 만든다."""
    m, e, q = (
        settings[k] for k in ("mm_per_edge", "distance_error_fraction", "encoder_quantization_mm")
    )
    return (max(0.0, min(edges) * m * (1 - e) - q), max(edges) * m * (1 + e) + q)


def plan_alignment(opening, stopped_mm, settings):
    """입구 전후와 출구 전후 관측으로 옆길의 회전 지점을 구한다.

    취득 당시 차축의 위치를 정착 위치 기준으로 바꾸고 센서 위치를 더한다.
    양쪽 경계를 모두 봤을 때 기본 목표는 측정한 통로의 중간이다.
    경계 근거가 없으면 고정 후진 거리를 대신 넣지 않는다.
    """
    if not opening.get("closed") or any(
        opening.get(k) is None for k in ("before", "first", "last", "after")
    ):
        return None
    if not (opening["before"] <= opening["first"] <= opening["last"] <= opening["after"] <= stopped_mm):
        return None  # 이 순서의 관측으로는 실제로 입구와 끝을 지나갔다고 추정할 수 없다.
    e, q = settings["distance_error_fraction"], settings["encoder_quantization_mm"]

    def interval(x):
        local = x - stopped_mm
        error = abs(local) * e + q
        return local - error, local + error

    b, first, last, after = (interval(opening[k]) for k in ("before", "first", "last", "after"))
    offset = settings["sensor_offset_mm"]
    fraction = settings["turn_target_fraction"]
    window = (first[1] + offset, last[0] + offset)
    target = (
        (1 - fraction) * b[0] + fraction * last[0] + offset,
        (1 - fraction) * first[1] + fraction * after[1] + offset,
    )
    midpoint = sum(target) / 2
    if midpoint >= 0:
        return None
    # 관성 이동은 완료 후 정착 계수로 확인한다. 목표에 추가 펄스를 미리 붙이지 않는다.
    m = settings["mm_per_edge"]
    distance = round(-midpoint)
    low, high = reverse_bounds((distance / m, distance / m), settings)
    predicted = (-high, -low)
    contained = window[0] <= predicted[0] <= predicted[1] <= window[1]
    # 위치 추정 범위의 품질은 근거로 보고한다. 계산한 목표를 실행하지 못하게
    # 했던 과거의 추가 허용 조건을 다시 넣지는 않는다.
    return Alignment(distance, window, target, predicted, fraction, contained)


def confirm_alignment(plan, edges, settings):
    low, high = reverse_bounds(edges, settings)
    actual = (-high, -low)
    return (
        plan["window"][0] <= actual[0] <= actual[1] <= plan["window"][1]
        and abs(sum(actual) / 2 - sum(plan["target"]) / 2) <= settings["alignment_tolerance_mm"]
    )
