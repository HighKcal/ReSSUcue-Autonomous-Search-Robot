"""완료한 명령의 실제 순이동을 연결해 분기 위치와 복귀 근거를 보존한다.

R.progress(mm)는 Uno가 정착·후보정까지 반영한 값이다. 전후진의 부호를
유지하고, 회전 뒤에는 새 진행 축에 누적한다. 회전은 차축 중심 제자리
회전으로 모델링하며 실제 차체의 회전 중심 이동이나 미끄럼은 관측하지 못한다.
"""

from copy import deepcopy
from dataclasses import asdict
from math import isfinite

from .front_geometry import FrontObserver

MODEL = "command_axes_progress_mm_in_place_turn_v1"
AXES = ((0, 1), (1, 0), (0, -1), (-1, 0))

# 네 진행 방향의 지도상 단위 벡터다. 실제 나침반 방향이 아니라 임무 시작 방향을
# 기준으로 삼는다. 회전 전후 진행 축을 구분해야 옆 통로에서 부모 분기로 돌아갈 수 있다.


class RouteError(ValueError):
    pass


def return_turn_cdeg(state, observation):
    """막다른 길에서 같은 복귀 방향으로 돌아서는 두 방법 중 하나를 정한다.

    정착 후 연속 표본이 모두 오른쪽에 더 큰 여유를 보일 때만 우회전한다.
    표본 범위가 겹치면 기존 좌회전을 유지한다. 좌우 센서가 가리키는 한 줄의
    거리는 회전 공간 전체의 증명이 아니며 Uno의 근접 보호는 항상 남아 있다.
    """
    try:
        decision = state["front_decision"]
        receipt = state["route_history"][-1]["result"]
        replay = FrontObserver.replay_at_stop(state["front_context"], observation, receipt)
        if (
            decision["status"] != "DEAD_END"
            or decision["open_channels"]
            or any(row["mm"] > decision["supported_front_max_mm"] for row in replay.rows(0))
        ):
            raise RouteError("last stopped readings do not support a dead end")
        left, right = ([row["mm"] for row in replay.rows(ch)] for ch in (1, 2))
    except (KeyError, TypeError, IndexError, ValueError) as exc:
        raise RouteError("incomplete side observations for return turn") from exc
    return -18000 if min(right) > max(left) else 18000


def xy(value):
    if (
        not isinstance(value, (list, tuple))
        or len(value) != 2
        or any(type(v) not in (int, float) or not isfinite(v) for v in value)
    ):
        raise RouteError("saved route position is missing or invalid")
    return list(value)


def pose(state):
    if state.get("route_model") != MODEL:
        raise RouteError("saved route position model is missing; no return distance invented")
    return xy(state.get("route_xy_mm"))


def checked_history(state):
    """저장 좌표가 같은 부팅의 순서 있는 완료 영수증으로 재현되는지 확인한다."""
    history = state.get("route_history")
    if not isinstance(history, list):
        raise RouteError("completed route receipts are missing")
    previous = [0, 0]
    previous_id = 0
    expected_heading = 0
    for row in history:
        try:
            result = row["result"]
            identity = row["identity"]
            heading = row["heading"]
            if (
                identity != [state["boot"], result["id"]]
                or result["boot"] != state["boot"]
                or type(result["id"]) is not int
                or result["id"] <= previous_id
                or result["phase"] != 4
                or type(heading) is not int
                or heading != expected_heading
                or result["mode"] not in ("W", "D", "A", "T")
            ):
                raise RouteError("route receipt identity, heading or order is inconsistent")
            distance = result["progress"] if result["mode"] != "T" else 0
            axis = AXES[heading]
            end = [previous[i] + distance * axis[i] for i in (0, 1)]
            if (
                xy(row["start_xy_mm"]) != previous
                or row["distance_mm"] != distance
                or xy(row["end_xy_mm"]) != end
            ):
                raise RouteError("route receipt continuity or distance evidence is incomplete")
            if result["mode"] == "T":
                if result["target"] % 9000:
                    raise RouteError("route turn has no supported quarter-turn direction")
                expected_heading = (heading - result["target"] // 9000) % 4
            previous, previous_id = end, result["id"]
        except (KeyError, TypeError, IndexError) as exc:
            raise RouteError("route receipt data is incomplete") from exc
    if previous != pose(state):
        raise RouteError("saved route position differs from its completed receipt chain")
    checked_offsets(state, history)
    return history


def point_basis(target, history, offset_values):
    """갈림길 좌표가 당시의 완료 이력과 일치하는지 검사한다."""
    if not isinstance(target, dict) or target.get("model") != MODEL:
        raise RouteError("saved turn point has no supported distance basis")
    index = target.get("route_index")
    offset_index = target.get("offset_index")
    if (
        type(index) is not int
        or not 0 < index <= len(history)
        or history[index - 1]["identity"] != target.get("after")
        or xy(target.get("xy_mm")) != history[index - 1]["end_xy_mm"]
    ):
        raise RouteError("saved turn point does not match its completed route receipt")
    if (
        type(offset_index) is not int
        or not 0 <= offset_index < len(offset_values)
        or xy(target.get("offset_xy_mm")) != offset_values[offset_index]
    ):
        raise RouteError("saved turn point has no matching residual-offset evidence")


def return_leg_start(state, index=None):
    history = checked_history(state)
    index = len(history) if index is None else index
    if type(index) is not int or not 0 < index <= len(history):
        raise RouteError("return leg lacks a completed start receipt")
    return dict(route_index=index, after=deepcopy(history[index - 1]["identity"]))


def _arrival_evidence(history, target, heading, fraction, quantum, leg_start):
    """이번 복귀 구간의 거리와 펄스 분해능으로 오차 범위를 정한다. 다른 가지의 우회 길이는 빼 둔다."""
    if (
        type(fraction) not in (int, float)
        or not isfinite(fraction)
        or not 0 <= fraction < 1
        or type(quantum) not in (int, float)
        or not isfinite(quantum)
        or quantum <= 0
    ):
        raise RouteError("return distance error settings are invalid")
    if not isinstance(leg_start, dict):
        raise RouteError("return leg start record is missing")
    index = leg_start.get("route_index")
    if (
        type(index) is not int
        or not target["route_index"] <= index <= len(history)
        or history[index - 1]["identity"] != leg_start.get("after")
    ):
        raise RouteError("return leg start has no matching completed receipt")
    rows = history[index:]
    if any(row["result"]["mode"] == "T" or row["heading"] != heading for row in rows):
        raise RouteError("return leg contains an intervening turn or different travel direction")
    axis = AXES[heading]
    start = history[index - 1]["end_xy_mm"]
    initial = sum((target["xy_mm"][i] - start[i]) * axis[i] for i in (0, 1))
    travel = sum(abs(row["distance_mm"]) for row in rows)
    # 보정을 앞뒤로 반복했다고 도착 허용 범위가 점점 커지면 안 된다.
    # 실제 보정 이동은 모두 장부에 기록하되, 이 오차 모델에서 복귀 거리로
    # 반영하는 값은 첫 번째 주 복귀 이동의 완료 결과로 고정한다.
    reference = abs(rows[0]["distance_mm"]) if rows else 0
    return dict(
        model="return_leg_error_plus_quantum_v1",
        leg_start=deepcopy(leg_start),
        distance_error_fraction=fraction,
        encoder_quantum_mm=quantum,
        initial_distance_mm=initial,
        completed_leg_travel_mm=travel,
        arrival_reference_travel_mm=reference,
        tolerance_mm=quantum + fraction * (abs(initial) + reference),
        source_receipts=[row["identity"] for row in rows],
        physical_position_verified=False,
    )


def return_acceptance(state, plan, settings, leg_start):
    history = checked_history(state)
    return _arrival_evidence(
        history,
        plan["target"],
        plan["heading"],
        settings.get("return_distance_error_fraction", settings["distance_error_fraction"]),
        settings["encoder_quantization_mm"],
        leg_start,
    )


def checked_offsets(state, history):
    """도착으로 인정한 잔차마다 그 근거가 저장돼 있어야 현재 누적값을 쓸 수 있다."""
    events = state.get("route_offsets")
    if not isinstance(events, list):
        raise RouteError("accepted return residual records are missing")
    values = [[0, 0]]
    previous_index = 0
    for event in events:
        try:
            index = event["route_index"]
            heading = event["heading"]
            target = event["target"]
            if (
                type(index) is not int
                or not max(1, previous_index) <= index <= len(history)
                or type(heading) is not int
                or heading not in range(4)
                or event["after"] != history[index - 1]["identity"]
            ):
                raise RouteError("accepted return residual receipt order is inconsistent")
            point_basis(target, history[:index], values)
            actual = xy(event["actual_xy_mm"])
            if (
                actual != history[index - 1]["end_xy_mm"]
                or xy(event["previous_offset_xy_mm"]) != values[-1]
            ):
                raise RouteError("accepted return residual does not match actual completed movement")
            residual = [actual[i] - target["xy_mm"][i] for i in (0, 1)]
            inherited = [values[-1][i] - target["offset_xy_mm"][i] for i in (0, 1)]
            unexplained = [residual[i] - inherited[i] for i in (0, 1)]
            axis = AXES[heading]
            quantum = event["quantum_mm"]
            tolerance = quantum
            acceptance = event.get("acceptance")
            if acceptance is not None:
                expected = _arrival_evidence(
                    history[:index],
                    target,
                    heading,
                    acceptance["distance_error_fraction"],
                    quantum,
                    acceptance["leg_start"],
                )
                if acceptance != expected:
                    raise RouteError("return acceptance differs from its completed travel evidence")
                tolerance = acceptance["tolerance_mm"]
            if (
                type(quantum) not in (int, float)
                or not isfinite(quantum)
                or quantum <= 0
                or abs(sum(residual[i] * axis[i] for i in (0, 1))) > tolerance
                or unexplained[0] * axis[1] - unexplained[1] * axis[0] != 0
            ):
                raise RouteError("accepted residual contains an unexplained axis displacement")
            value = [target["offset_xy_mm"][i] + residual[i] for i in (0, 1)]
            if xy(event["value_xy_mm"]) != value:
                raise RouteError("accepted return residual offset value is inconsistent")
            values.append(value)
            previous_index = index
        except (KeyError, TypeError, IndexError) as exc:
            raise RouteError("accepted return residual evidence is incomplete") from exc
    if xy(state.get("route_offset_xy_mm")) != values[-1]:
        raise RouteError("current residual offset has no matching accepted return record")
    return values


def action_origin(state):
    """저장된 명령의 출발 좌표와 방향을 직전까지의 완료 결과에 연결한다."""
    action = state.get("action") or {}
    heading = action.get("heading")
    if type(heading) is not int or heading not in range(4):
        raise RouteError("completed action has no saved command heading")
    start = xy(action.get("start_xy_mm"))
    history = checked_history(state)
    expected = 0
    if history:
        last = history[-1]
        expected = last["heading"]
        if last["result"]["mode"] == "T":
            expected = (expected - last["result"]["target"] // 9000) % 4
    if heading != expected:
        raise RouteError("command heading disagrees with the completed route direction")
    if start != pose(state) or action.get("route_index") != len(history):
        raise RouteError("action origin and completed route ledger disagree")
    return heading, start, history


def record_completion(state, status):
    """해당 명령의 실제 순이동만 한 번 더한다. 호출자가 다음 단계와 함께 저장한다."""
    heading, start, history = action_origin(state)
    identity = [status.boot, status.id]
    if any(row["identity"] == identity for row in history):
        raise RouteError("route receipt already applied without a matching stage transition")
    distance = status.progress if status.mode in ("W", "D", "A") else 0
    axis = AXES[heading]
    end = [start[i] + distance * axis[i] for i in (0, 1)]
    history.append(
        dict(
            identity=identity,
            heading=heading,
            start_xy_mm=start,
            end_xy_mm=end,
            distance_mm=distance,
            result=asdict(status),
            turn_centre_displacement="unmeasured_model_zero" if status.mode == "T" else None,
        )
    )
    state["route_xy_mm"] = end


def point(state):
    history = checked_history(state)
    if not isinstance(history, list) or not history:
        raise RouteError("junction turn point lacks completed movement evidence")
    return dict(
        xy_mm=pose(state),
        model=MODEL,
        route_index=len(history),
        after=deepcopy(history[-1]["identity"]),
        heading=state["heading"],
        offset_index=len(state["route_offsets"]),
        offset_xy_mm=xy(state["route_offset_xy_mm"]),
    )


def return_plan(state, frame, *, heading=None):
    """저장한 회전 위치와 현재 위치의 차이에서 복귀 통로 방향으로 남은 거리를 구한다."""
    current = pose(state)
    departure = frame.get("departure")
    if not isinstance(departure, dict):
        raise RouteError("latest junction has no saved departure/turn point")
    port = departure.get("port")
    if type(port) is not int or port not in range(4) or frame.get("departed_port") != port:
        raise RouteError("saved departure direction is missing or inconsistent")
    direction = state["heading"] if heading is None else heading
    if direction != (port + 2) % 4:
        raise RouteError("return heading is not opposite the saved corridor departure")
    target = departure.get("turn_point")
    history = checked_history(state)
    values = [[0, 0]] + [event["value_xy_mm"] for event in state["route_offsets"]]
    point_basis(target, history, values)
    index = target["route_index"]
    goal = xy(target["xy_mm"])
    delta = [goal[i] - current[i] for i in (0, 1)]
    axis = AXES[direction]
    inherited = [state["route_offset_xy_mm"][i] - target["offset_xy_mm"][i] for i in (0, 1)]
    cross = delta[0] * axis[1] - delta[1] * axis[0]
    unexplained = cross + inherited[0] * axis[1] - inherited[1] * axis[0]
    if unexplained != 0:
        raise RouteError("saved point is on a different axis without recorded return residual evidence")
    return dict(
        frame_id=frame["id"],
        heading=direction,
        target=deepcopy(target),
        from_xy_mm=current,
        remaining_mm=sum(delta[i] * axis[i] for i in (0, 1)),
        cross_axis_mm=cross,
        known_offset_delta_xy_mm=inherited,
        unexplained_cross_axis_mm=unexplained,
        source_receipts=[
            dict(
                identity=row["identity"],
                heading=row["heading"],
                mode=row["result"]["mode"],
                distance_mm=row["distance_mm"],
            )
            for row in history[index:]
        ],
        model=MODEL,
        physical_position_verified=False,
    )


def accept_return_residual(state, plan, quantum, *, acceptance=None):
    """관측한 위치는 남겨 두고 인정한 잔차의 근거와 상위 분기로 넘길 차이를 기록한다."""
    history = checked_history(state)
    tolerance = quantum
    if acceptance is not None:
        expected = _arrival_evidence(
            history,
            plan["target"],
            plan["heading"],
            acceptance["distance_error_fraction"],
            quantum,
            acceptance["leg_start"],
        )
        if acceptance != expected:
            raise RouteError("return acceptance has no matching completed travel evidence")
        tolerance = acceptance["tolerance_mm"]
    if abs(plan["remaining_mm"]) > tolerance or plan["unexplained_cross_axis_mm"] != 0:
        raise RouteError("return point lacks supported residual evidence")
    target = plan["target"]
    actual = pose(state)
    value = [target["offset_xy_mm"][i] + actual[i] - target["xy_mm"][i] for i in (0, 1)]
    event = dict(
        route_index=len(history),
        after=history[-1]["identity"],
        heading=plan["heading"],
        target=deepcopy(target),
        actual_xy_mm=actual,
        previous_offset_xy_mm=xy(state["route_offset_xy_mm"]),
        value_xy_mm=value,
        quantum_mm=quantum,
    )
    if acceptance is not None:
        event["acceptance"] = deepcopy(acceptance)
    state["route_offsets"].append(event)
    state["route_offset_xy_mm"] = value


def validate_resume(state):
    """저장된 자동 명령을 다시 대조하기 전에 단계·목표·관측 근거를 검증한다."""
    if state.get("phase") not in (
        "CRUISE",
        "MEASURE",
        "WAIT_PLANNED_STOP",
        "WAIT_GEOMETRY_STOP",
        "REVERSE_ALIGN",
        "FRONT_OBSERVE",
        "FRONT_ALIGN",
        "TURN",
        "ENTRY",
        "RETURN_TURN",
        "RETURN_DISTANCE",
        "RETURN_ALIGN",
    ):
        raise RouteError("saved navigation no longer authorizes its pending movement")
    history = checked_history(state)
    if state["phase"] == "FRONT_OBSERVE":
        # 이 전방 직진은 이미 정착까지 끝났고 경로에도 반영됐다. 여기서는
        # 새 관측만 받을 수 있으며 완료한 전방 직진을 다시 보낼 수 없다.
        context = state.get("front_context") or {}
        if (
            state.get("pending_stage_key") is not None
            or not history
            or context.get("identity") != history[-1]["identity"]
            or state.get("processed_terminal") != history[-1]["identity"]
            or state.get("command_id") != history[-1]["identity"][1]
            or history[-1]["result"]["mode"] != "W"
            or history[-1]["result"]["reason"] != 1
        ):
            raise RouteError("settled front observation has no matching completed wall command")
        raise RouteError("front observation does not authorize any pending movement replay")
    heading, start, _ = action_origin(state)
    phase = state["phase"]
    stack = state.get("stack") or []
    if phase in ("CRUISE", "MEASURE", "WAIT_PLANNED_STOP", "WAIT_GEOMETRY_STOP"):
        if (state["action"]["mode"], state["action"]["value"]) != ("W", 0):
            raise RouteError("reserved cruise command disagrees with its navigation stage")
    elif phase == "REVERSE_ALIGN":
        distance = (state.get("alignment") or {}).get("reverse_mm")
        if (
            type(distance) is not int
            or distance <= 0
            or (state["action"]["mode"], state["action"]["value"]) != ("A", -distance)
        ):
            raise RouteError("reserved first-visit alignment lacks its measured target")
    elif phase == "FRONT_ALIGN":
        plan = state.get("front_plan") or {}
        distance = plan.get("movement_mm")
        selected = state.get("selected") or {}
        if (
            type(distance) is not int
            or distance == 0
            or not stack
            or selected.get("frame_id") != stack[-1]["id"]
            or selected.get("source") != "front_wall"
            or stack[-1]["ports"].get(str(selected.get("port"))) != "SELECTED"
            or stack[-1]["ports"].get(str(heading)) != "BLOCKED"
            or (state["action"]["mode"], state["action"]["value"])
            != ("A" if distance < 0 else "D", distance)
        ):
            raise RouteError(
                "reserved front-junction alignment lacks its measured target/confirmed exit"
            )
        evidence = stack[-1].get("front_evidence") or {}
        decision = evidence.get("decision") or {}
        if (
            decision.get("status") != "PLAN"
            or decision.get("plan") != plan
            or (heading + (3 if selected.get("side") == 1 else 1)) % 4 != selected.get("port")
            or selected.get("side") not in decision.get("open_channels", [])
        ):
            raise RouteError(
                "reserved front-junction alignment differs from its saved observation evidence"
            )
    elif phase == "RETURN_TURN":
        if not stack:
            raise RouteError("reserved return turn has no saved junction")
        return_plan(state, stack[-1], heading=(heading + 2) % 4)
        expected_turn = return_turn_cdeg(state, state.get("front_observer"))
        if state["front_decision"].get("return_turn_cdeg") != expected_turn or (
            state["action"]["mode"],
            state["action"]["value"],
        ) != ("T", expected_turn):
            raise RouteError("reserved return turn target is inconsistent")
    elif phase in ("RETURN_DISTANCE", "RETURN_ALIGN"):
        old = state.get("return_plan") or {}
        pop = state.get("transit_pop_frame_id")
        if pop is not None:
            if (
                len(stack) < 2
                or stack[-1]["id"] != pop
                or stack[-1].get("parent_frame_id") != stack[-2]["id"]
            ):
                raise RouteError("reserved parent return has no matching route frames")
            frame = stack[-2]
        elif stack:
            frame = stack[-1]
        else:
            raise RouteError("reserved return has no saved junction")
        plan = return_plan(state, frame, heading=heading)
        if any(old.get(key) != value for key, value in plan.items()):
            raise RouteError("reserved return target differs from its saved distance evidence")
        if old.get("leg_start") is not None:
            acceptance = old.get("acceptance") or {}
            expected = _arrival_evidence(
                history,
                plan["target"],
                heading,
                acceptance.get("distance_error_fraction"),
                acceptance.get("encoder_quantum_mm"),
                old["leg_start"],
            )
            if acceptance != expected:
                raise RouteError("reserved return acceptance differs from its current leg evidence")
        distance = plan["remaining_mm"]
        if (state["action"]["mode"], state["action"]["value"]) != (
            "A" if distance < 0 else "D",
            round(distance),
        ):
            raise RouteError("reserved return command differs from its measured distance")
    elif phase in ("TURN", "ENTRY"):
        selected = state.get("selected") or {}
        if not stack or selected.get("frame_id") != stack[-1]["id"]:
            raise RouteError("reserved branch action has no matching saved junction")
        anchor = stack[-1].get("parent_passage") if selected.get("pop") else stack[-1].get("departure")
        if not isinstance(anchor, dict) or anchor.get("port") != selected.get("port"):
            raise RouteError("reserved branch action lacks its saved selected exit")
        point_basis(
            anchor.get("turn_point"),
            history,
            [[0, 0]] + [e["value_xy_mm"] for e in state["route_offsets"]],
        )
        if phase == "TURN":
            relative = (selected["port"] - heading) % 4
            turn = {0: 0, 1: -9000, 2: 18000, 3: 9000}[relative]
            if not turn or (state["action"]["mode"], state["action"]["value"]) != ("T", turn):
                raise RouteError("reserved turn disagrees with the saved exit direction")
        else:
            distance = state.get("entry_distance_mm")
            if (
                type(distance) is not int
                or distance <= 0
                or selected.get("pop")
                or heading != selected["port"]
                or (state["action"]["mode"], state["action"]["value"]) != ("D", distance)
            ):
                raise RouteError("reserved entry disagrees with the saved mission target/direction")
