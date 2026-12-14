"""앞벽이 먼저 잡힌 ㄱ/ㅜ의 회전 위치 계산.

센서가 본 옆길 입구와 앞벽 사이를 같은 직각 통로로 해석한다.
좌표는 엔코더 추정이며 실제 차체 자세나 회전 공간의 측정값은 아니다.
결측·한 번의 급등·측면의 큰 값만으로는 출구를 만들지 않는다.
"""

from copy import deepcopy
from math import isfinite

from .geometry import reverse_bounds
from .protocol import RangeSample

MODEL = "orthogonal_planar_front_wall_v1"


def _near(a, b, limit):
    elapsed = (a - b) & 0xFFFFFFFF
    return min(elapsed, (-elapsed) & 0xFFFFFFFF) <= limit


def _number(value):
    return type(value) in (int, float) and isfinite(value)


def alignment_result(plan, status, settings):
    """후보정까지 끝난 순계수로 도달 위치를 확인한다. 추가 추격 구동은 하지 않는다."""
    tolerance = settings.get("alignment_tolerance_mm")
    net = [status.net_left, status.net_right]
    direction = -1 if status.target < 0 else 1
    actual = direction * sum(net) * settings["mm_per_edge"] / 2
    low, high = reverse_bounds(net, settings)
    interval = [-high, -low] if direction < 0 else [low, high]
    window = [plan["near"][1], plan["far"][0]]
    goal = sum(plan["target"]) / 2
    raw_origin = {(row["left"], row["right"]) for row in plan["front_rows"]}
    origin_matches = raw_origin == {(status.start_left, status.start_right)}
    contained = window[0] <= interval[0] <= interval[1] <= window[1]
    within_tolerance = _number(tolerance) and tolerance >= 0 and abs(actual - goal) <= tolerance
    # progress는 정수 mm여서 순계수 환산 결과와 1mm 미만의 절삭 차이가 있다.
    progress_consistent = abs(actual - status.progress) < 1
    evidence = dict(
        net_edges=net,
        net_position_mm=actual,
        reported_progress_mm=status.progress,
        estimated_position_range=interval,
        observed_open_window=window,
        target_midpoint_mm=goal,
        target_error_mm=actual - goal,
        alignment_tolerance_mm=tolerance,
        origin_matches=origin_matches,
        contained=contained,
        within_tolerance=within_tolerance,
        progress_consistent=progress_consistent,
        physical_position_verified=False,
    )
    if not origin_matches:
        return False, "front alignment origin changed after settled observation", evidence
    if min(net) < 0 or not progress_consistent:
        return False, "front alignment has inconsistent settled net movement", evidence
    if not contained:
        return False, "settled front alignment is outside the observed open window", evidence
    if not within_tolerance:
        return (
            False,
            "settled front alignment exceeds target tolerance; no repeated correction",
            evidence,
        )
    return True, "settled net movement is within the observed window and target tolerance", evidence


class FrontObserver:
    """정착·후보정 이후의 새 관측만 모은다.

    결측은 해당 센서의 연속 관측만 끊는다. 새 출구를 만들거나 완료한
    주행을 다시 시작하지 않는다. 관측값은 SQLite의 탐색 기록과 함께 저장한다.
    """

    def __init__(self, settings, state=None):
        self.settings = settings.get("navigation", settings)
        motion = settings.get("motion", {})
        self.age_ms = motion.get("range_age_ms", 1000)
        self.front_stop_mm = motion.get("front_stop_mm", 150)
        self.count = max(2, int(self.settings.get("opening_samples", 2)))
        self.data = deepcopy(state) if state else {"channels": {}}

    def feed(self, sample, *, settled_ms, current_ms, stopped_mm):
        """앞벽 정착 후의 연속된 표본만 채널별로 모은다. 순번이 건너뛰면 다시 모은다."""
        if sample.channel not in (0, 1, 2):
            return False
        if sample.anchor_id is not None and (sample.anchor_id or sample.forward_epoch):
            return False  # 새 전진 명령의 G는 정지한 앞벽 관측으로 바꿔 쓰지 않는다.
        after = (sample.ms - settled_ms) & 0xFFFFFFFF
        if not 0 < after < 0x80000000 or not _near(sample.ms, current_ms, self.age_ms):
            return False  # 정착 이전에 취득해 둔 초음파 응답으로는 새 회전을 허가하지 않는다.
        key = str(sample.channel)
        channel = self.data["channels"].setdefault(key, {"last": None, "rows": []})
        row = dict(
            seq=sample.seq,
            ms=sample.ms,
            mm=sample.mm,
            x=stopped_mm,
            left=sample.left,
            right=sample.right,
        )
        previous = channel["last"]
        if previous is not None:
            elapsed = (sample.ms - previous["ms"]) & 0xFFFFFFFF
            delta = (sample.seq - previous["seq"]) & 0xFFFF
            if not elapsed and not delta:
                if row != previous:
                    channel["rows"] = []
                return False
            recovery = _near(sample.ms, current_ms, self.age_ms) and not _near(
                previous["ms"], current_ms, self.age_ms
            )
            if not elapsed or (elapsed >= 0x80000000 and not recovery):
                return False
            if delta != 1 or elapsed > self.age_ms:
                channel["rows"] = []
        channel["last"] = row
        self.data["latest_ms"] = sample.ms
        if sample.mm <= 0:
            channel["rows"] = []
        else:
            channel["rows"] = (channel["rows"] + [row])[-self.count :]
        return True

    def rows(self, channel):
        return deepcopy(self.data["channels"].get(str(channel), {}).get("rows", []))

    @classmethod
    def replay_at_stop(cls, context, observation, receipt):
        """복귀 직전 저장한 취득 순번·시각·위치를 최초 판단과 같은 규칙으로 대조한다.

        재연결한 PC의 현재 시각을 끌어오지 않는다. 마지막 직선 명령의 정착 시각과
        센서를 실제로 읽은 당시의 Uno 시각만 쓴다. ms와 seq의 순환은 feed가 처리한다.
        """
        age, count = context["range_age_ms"], context["required_samples"]
        if type(age) is not int or not 0 < age < 2**31 or type(count) is not int or count < 2:
            raise ValueError("invalid saved observation settings")
        replay = cls({"motion": {"range_age_ms": age}, "navigation": {"opening_samples": count}})
        raw = [receipt["left"], receipt["right"]]
        latest = observation["latest_ms"]
        if (
            context["settled_ms"] != receipt["ms"]
            or context["identity"] != [receipt["boot"], receipt["id"]]
            or receipt["mode"] not in ("W", "D")
            or receipt["reason"] != 1
            or raw != observation["settled_raw_edges"]
        ):
            raise ValueError("saved stop has no matching wall receipt")
        for channel in (0, 1, 2):
            saved = observation["channels"][str(channel)]
            rows = saved["rows"]
            if not isinstance(rows, list) or len(rows) != count or saved["last"] != rows[-1]:
                raise ValueError("incomplete settled range history")
            for r in rows:
                if (
                    [r["left"], r["right"]] != raw
                    or r["x"] != context["stopped_mm"]
                    or type(r["mm"]) is not int
                    or r["mm"] <= 0
                    or type(r["ms"]) is not int
                    or not 0 <= r["ms"] <= 0xFFFFFFFF
                    or type(r["seq"]) is not int
                    or not 0 <= r["seq"] <= 0xFFFF
                ):
                    raise ValueError("invalid settled range sample")
                sample = RangeSample(receipt["boot"], channel, r["seq"], r["ms"], r["mm"], *raw)
                if not replay.feed(
                    sample, settled_ms=receipt["ms"], current_ms=latest, stopped_mm=r["x"]
                ):
                    raise ValueError("duplicate or stale settled range")
            if replay.rows(channel) != rows:
                raise ValueError("missing consecutive settled ranges")
        replay.data["latest_ms"] = latest
        if not replay.ready() or latest not in {replay.rows(ch)[-1]["ms"] for ch in (0, 1, 2)}:
            raise ValueError("settled samples do not share a measurement interval")
        return replay

    def ready(self):
        rows = [self.rows(ch) for ch in (0, 1, 2)]
        if not all(len(group) >= self.count for group in rows):
            return False
        # 전방 값만 새로 들어왔다고 오래된 측면 관측까지 유효해지지는 않는다.
        reference = self.data.get("latest_ms")
        if reference is None:
            reference = rows[0][-1]["ms"]
        return all(_near(row["ms"], reference, self.age_ms) for group in rows for row in group)

    def evaluate(self, detectors, stopped_mm):
        """앞벽과 옆길 입구가 한 직각 통로를 설명하는지 확인하고 회전 전 이동량을 구한다."""
        if not self.ready():
            return dict(
                status="WAIT",
                reason="waiting for fresh settled front and side observations",
                open_channels=[],
            )
        cfg = self.settings
        # 막다른 길 판정과 복귀 결정도 정착 완료 결과에 묶어 둔다. 방향을 알 수 없는
        # 원시 펄스가 추가됐다고 로봇 위치를 임의로 옮기지 않는다.
        raw = {(row["left"], row["right"]) for ch in (0, 1, 2) for row in self.rows(ch)}
        expected = self.data.get("settled_raw_edges")
        if len(raw) != 1 or (expected is not None and tuple(expected) not in raw):
            return dict(
                status="HOLD",
                reason="postsettle encoder counts changed; stopped geometry is not bound",
                open_channels=[],
            )
        calibration = cfg.get("front_geometry", {})
        range_error = calibration.get("range_uncertainty_mm")
        # Uno는 이미 전방 정지 거리 이하의 벽을 보고했다. 한 바퀴 역보정 뒤에는
        # 순이동으로 계산한 차축의 후퇴량만큼 정착 후 벽 거리가 늘어날 수 있다.
        # 기존 엔코더 분해능과 설정된 초음파 오차도 함께 반영한다.
        # 새 값이 멀어지거나 결측됐으면 그 벽을 곧바로 막힌 분기로 확정하지 않는다.
        supported_near = (
            self.front_stop_mm
            + self.data.get("front_balance_retreat_mm", 0)
            + cfg["encoder_quantization_mm"]
            + (range_error if _number(range_error) and range_error >= 0 else 0)
        )
        if any(row["mm"] > supported_near for row in self.rows(0)):
            return dict(
                status="HOLD",
                reason="fresh front readings no longer support the completed near-wall stop",
                open_channels=[],
                supported_front_max_mm=supported_near,
            )
        openings = {}
        for ch in (2, 1):
            detector = detectors[str(ch)]
            data = detector.data if hasattr(detector, "data") else detector
            opening = data.get("opening")
            if data.get("candidate"):
                return dict(
                    status="WAIT", reason="side rise has not yet been confirmed", open_channels=[]
                )
            if not opening:
                continue  # 유효한 값이 계속돼도 벽에서 열린 쪽으로 커진 근거가 없으면 출구가 아니다.
            if opening.get("closed"):
                return dict(
                    status="HOLD",
                    reason="side opening has closed; use passed-boundary geometry",
                    code="PASSED_SIDE_BOUNDARY",
                    open_channels=[],
                )
            rows = self.rows(ch)
            baseline = opening.get("baseline")
            levels = opening.get("levels", [])
            if not _number(baseline) or not levels:
                return dict(
                    status="HOLD", reason="side opening has no measured baseline", open_channels=[]
                )
            high = all(row["mm"] >= baseline + cfg["opening_rise_mm"] for row in rows)
            if not high:
                return dict(
                    status="HOLD",
                    reason="previous side opening is not supported at the stopped position",
                    open_channels=[],
                )
            openings[ch] = deepcopy(opening)
        if not openings:
            return dict(
                status="DEAD_END",
                reason="front stop with no confirmed side exit",
                open_channels=[],
                supported_front_max_mm=supported_near,
            )

        fields = (
            "front_sensor_offset_mm",
            "front_sensor_offset_uncertainty_mm",
            "range_uncertainty_mm",
        )
        if calibration.get("model") != MODEL or any(not _number(calibration.get(k)) for k in fields):
            return dict(
                status="HOLD",
                reason="front-wall geometry requires measured front sensor offset and uncertainties",
                open_channels=list(openings),
            )
        offset, offset_error, range_error = (calibration[k] for k in fields)
        if offset_error < 0 or range_error < 0:
            return dict(
                status="HOLD",
                reason="front-wall geometry uncertainties must be nonnegative",
                open_channels=list(openings),
            )

        error = cfg["distance_error_fraction"]
        quantum = cfg["encoder_quantization_mm"]
        side_offset = cfg["sensor_offset_mm"]
        fraction = cfg["turn_target_fraction"]
        if not 0 < fraction < 1:
            return dict(
                status="HOLD",
                reason="turn target fraction is outside the measured opening",
                open_channels=list(openings),
            )
        near_intervals = {}
        for ch, opening in openings.items():
            before, first = opening.get("before"), opening.get("first")
            if (
                not all(_number(v) for v in (before, first, stopped_mm))
                or not before <= first <= stopped_mm
            ):
                return dict(
                    status="HOLD",
                    reason="side entry has no ordered before/first bracket",
                    open_channels=list(openings),
                )
            b, f = before - stopped_mm, first - stopped_mm
            near_intervals[ch] = [
                b - abs(b) * error - quantum + side_offset,
                f + abs(f) * error + quantum + side_offset,
            ]
        # 좌우 입구가 서로 다른 전후 위치를 가리키면 하나의 ㅜ 분기라고 볼 수 없다.
        # 관측 근거를 보존하고 같은 분기인지 확인할 수 있을 때까지 기다린다.
        if max(v[0] for v in near_intervals.values()) > min(v[1] for v in near_intervals.values()):
            return dict(
                status="HOLD",
                reason="left and right entry brackets do not identify one junction",
                open_channels=list(openings),
            )
        front_rows = self.rows(0)
        far_intervals = [
            [
                row["x"] - stopped_mm + offset + row["mm"] - offset_error - range_error,
                row["x"] - stopped_mm + offset + row["mm"] + offset_error + range_error,
            ]
            for row in front_rows
        ]
        # 반복 관측이 함께 지지하는 벽 위치 범위의 교집합을 쓴다. 서로 모순되는
        # 두 벽을 평균 내어 그 사이에 실제로 없는 벽을 만들지 않는다.
        far = [max(v[0] for v in far_intervals), min(v[1] for v in far_intervals)]
        if far[0] > far[1]:
            return dict(
                status="HOLD",
                reason="fresh front measurements do not support one wall position",
                open_channels=list(openings),
            )
        selected = 2 if 2 in openings else 1
        near = near_intervals[selected]
        if near[1] >= far[0]:
            return dict(
                status="HOLD",
                reason="side entry and front wall cannot bound a positive opening",
                open_channels=list(openings),
            )
        target = [(1 - fraction) * near[i] + fraction * far[i] for i in (0, 1)]
        midpoint = sum(target) / 2
        movement = 0 if abs(midpoint) <= quantum else round(midpoint)
        # 계산한 회전 지점에 가려고 Uno의 기존 전방 정지 기준을 완화하지 않는다.
        # 앞이 막힌 좁은 통로라면 장착 위치와 정지 기준의 검증이 필요할 수 있다.
        blocked = (
            movement > 0
            and min(row["mm"] for row in front_rows) - range_error - movement <= self.front_stop_mm
        )
        selection = dict(
            requested_fraction=fraction,
            selected_fraction=fraction,
            source="configured_fraction",
            original_target=list(target),
            original_movement_mm=movement,
        )
        if blocked and not calibration.get("prefer_center_if_blocked", False):
            return dict(
                status="HOLD",
                reason="computed pivot is ahead of the settled axle and unreachable with the unchanged front stop",
                open_channels=list(openings),
                target=target,
                movement_mm=movement,
            )
        if fraction == 0.5 or blocked:
            # 기본 회전 지점은 측정한 입구~앞벽의 중앙이다. 다른 비율을 시험할 때도
            # 목표가 전방 보호선을 넘으면 같은 근거를 사용해 중앙을 검토할 수 있다.
            center = [(near[i] + far[i]) / 2 for i in (0, 1)]
            center_mid = sum(center) / 2
            center_move = 0 if abs(center_mid) <= quantum else round(center_mid)
            contained = near[1] <= center[0] <= center[1] <= far[0]
            # 입구 브래킷이 넓다는 것과 실제 후진이 목표를 벗어난 것은 다르다.
            # 초기에는 중앙 추정 범위와 후진 도착 추정 범위가 확실한 열린
            # 구간에 드는지 확인한다. ±30mm 설정은 정렬 DONE 뒤에 사용한다.
            low, high = reverse_bounds([abs(center_move) / cfg["mm_per_edge"]] * 2, cfg)
            predicted = [-high, -low] if center_move else [0, 0]
            predicted_contained = near[1] <= predicted[0] <= predicted[1] <= far[0]
            if not contained or not predicted_contained or center_move > 0:
                return dict(
                    status="HOLD",
                    reason="observed opening has no reachable center and arrival range behind the front stop",
                    open_channels=list(openings),
                    target=target,
                    movement_mm=movement,
                    center_candidate=dict(
                        target=center,
                        movement_mm=center_move,
                        contained=contained,
                        estimated_radius_mm=(center[1] - center[0]) / 2,
                        predicted_position_range=predicted,
                        predicted_contained=predicted_contained,
                    ),
                )
            target, movement, fraction = center, center_move, 0.5
            selection.update(
                selected_fraction=0.5,
                source="measured_center_after_front_guard" if blocked else "measured_center",
                contained=contained,
                estimated_radius_mm=(center[1] - center[0]) / 2,
                predicted_position_range=predicted,
                predicted_contained=predicted_contained,
                observed_open_window=[near[1], far[0]],
                front_guard_unchanged_mm=self.front_stop_mm,
            )
        plan = dict(
            model=MODEL,
            movement_mm=movement,
            target=target,
            near=near,
            far=far,
            near_by_channel=near_intervals,
            fraction=fraction,
            stopped_mm=stopped_mm,
            pivot_selection=selection,
            selected_channel=selected,
            front_rows=front_rows,
            side_rows={str(ch): self.rows(ch) for ch in (1, 2)},
            openings=openings,
            calibration=deepcopy(calibration),
            encoder_position_only=True,
            physical_pose_verified=False,
            assumptions=[
                "planar front wall perpendicular to approach",
                "side opening borders the same front-ended cross corridor",
                "turns modelled about axle centre; no measured yaw or swept clearance",
            ],
        )
        return dict(
            status="PLAN",
            reason="front wall and sustained side opening bound the pivot",
            open_channels=list(openings),
            selected_channel=selected,
            plan=plan,
        )
