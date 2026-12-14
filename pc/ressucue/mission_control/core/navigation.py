"""우선순위 탐색과 저장 지점 복귀를 담당하는 PC 상태 기계.

Uno가 이동·정착·바퀴 보정을 끝낸 결과만 경로에 누적한다.
주행 중 측면의 연속 급등과 닫힘은 ㅏ/ㅓ/+의 회전 위치 근거다.
앞벽에 먼저 도착하면 FRONT_OBSERVE에서 새 관측으로 ㄱ/ㅜ를 판단한다.
복귀는 SQLite에 저장한 실제 순이동과 최근 분기(LIFO)를 사용한다.
임의 장소 재식별이나 고리 경로의 동일 지점 판정까지 보장하지 않는다.
"""

from copy import deepcopy
from dataclasses import dataclass
from types import SimpleNamespace

from .front_geometry import FrontObserver, alignment_result
from .geometry import (
    confirm_alignment,
    counter_delta,
    linear_balance_evidence,
    plan_alignment,
    travel_mm,
)
from .junction_evidence import compare_openings
from .route import (
    MODEL,
    RouteError,
    accept_return_residual,
    checked_history,
    point,
    pose,
    record_completion,
    return_acceptance,
    return_leg_start,
    return_plan,
    return_turn_cdeg,
)
from .side_detector import SideDetector


@dataclass(frozen=True)
class Intent:
    """경로 판단 결과다. 통신과 모터 조작 없이 다음 한 동작 또는 제어 요청만 나타낸다."""

    kind: str
    mode: str = ""
    value: int = 0
    context: dict | None = None


class Navigator:
    """관측→위치 계산→단일 명령→정착 결과 반영 순서를 영속 상태로 관리한다."""

    def __init__(self, store, settings):
        self.store = store
        self.full_settings = deepcopy(settings)
        self.settings = settings.get("navigation", settings)
        self.track_mm = settings.get("motion", {}).get("track_mm", self.settings.get("track_mm"))
        # 전체 설정을 받으면 모터 설정의 관측 유효 시간을 사용한다. 탐색 설정만
        # 전달하는 호출부는 range_age_ms를 직접 줄 수 있으며, 없으면 최초 기준인
        # 1000ms 관측 창을 쓴다. 이 값은 모터 동작의 만료 시간이 아니다.
        self.range_age_ms = settings.get("motion", {}).get(
            "range_age_ms", settings.get("range_age_ms", 1000)
        )
        self.state = store.load_navigation() or dict(
            schema=2,
            boot=None,
            command_id=None,
            pending_stage_key=None,
            serial=0,
            phase="READY",
            heading=0,
            stack=[],
            next_junction=1,
            returning=False,
            origin=[0, 0],
            detectors={},
            processed_terminal=None,
            reason=None,
            action=None,
            selected=None,
            route_model=MODEL,
            route_xy_mm=[0, 0],
            route_history=[],
            passed_junctions=[],
            route_offset_xy_mm=[0, 0],
            route_offsets=[],
            entry_distance_mm=round(self.settings["entry_distance_mm"]),
        )
        self.state.setdefault("linear_history", [])
        self.detectors = {
            str(ch): SideDetector(
                self.settings, self.state["detectors"].get(str(ch)), continuity_ms=self.range_age_ms
            )
            for ch in (1, 2)
        }
        self.front_observer = FrontObserver(self.full_settings, self.state.get("front_observer"))

    def _save(self):
        """측면 관측과 앞벽 관측을 같은 탐색 단계에 묶어 기록한다."""
        self.state["detectors"] = {ch: deepcopy(d.data) for ch, d in self.detectors.items()}
        self.state["front_observer"] = deepcopy(self.front_observer.data)
        self.store.save_navigation(self.state)

    def snapshot(self):
        return deepcopy(self.state)

    def _move(self, phase, mode, value, *, observation_offset_mm=None):
        """다음 목표를 먼저 저장한다. 실제 송신과 명령 번호 할당은 Runner 책임이다."""
        s = self.state
        s["serial"] += 1
        key = f"{s['boot']}:{s['serial']}:{phase}"
        try:
            origin = pose(s)
        except RouteError as exc:
            return self._unresolved(str(exc))
        s.update(
            phase=phase,
            command_id=None,
            pending_stage_key=key,
            action=dict(
                mode=mode,
                value=value,
                heading=s["heading"],
                start_xy_mm=origin,
                route_index=len(s["route_history"]),
            ),
            processed_terminal=None,
            reason=None,
        )
        # 명령마다 부호 있는 순이동 원점을 따로 둔다. 바퀴가 반대로 움직인 뒤에는
        # 원시 계수에서 순계수를 빼서 원점을 만들거나 재연결 때 원점을 바꾸지 않는다.
        s.update(
            range_net_binding=None,
            range_forward_epoch=None,
            range_forward_ms=None,
            range_cutoff_ms=None,
            range_position_watermark=None,
            range_terminal_latched=False,
            range_command_offset_mm=observation_offset_mm,
        )
        self._save()
        return [Intent("MOVE", mode, value, dict(stage_key=key, phase=phase))]

    def _control(self, kind):
        self._save()
        return [Intent(kind, context=dict(boot=self.state["boot"], id=self.state["command_id"]))]

    def _unresolved(self, reason):
        self.state.update(phase="UNRESOLVED", reason=reason, pending_stage_key=None)
        self._save()
        return []

    def _completion_notice(self, status, code, message, **evidence):
        """보정이 개선되지 않은 완료 결과도 잔차와 함께 남겨 PC가 이유를 표시하도록 한다."""
        notice = dict(
            boot=status.boot,
            id=status.id,
            mode=status.mode,
            code=code,
            message=message,
            reason=status.reason,
            progress=status.progress,
            residual=status.residual,
            remaining=status.remaining,
            **evidence,
        )
        self.state["last_completion_notice"] = notice
        self.state["completion_notices"] = (self.state.get("completion_notices", []) + [notice])[-32:]

    def begin(self, status):
        """명시적 시작 시 현재 바퀴 계수를 새 임무의 출발점으로 삼는다."""
        s = self.state
        signed_required = s.get("boot") == status.boot and s.get("range_signed_required", False)
        if s["phase"] in ("REBOOT_FROZEN", "CANCELLED", "EXHAUSTED", "UNRESOLVED"):
            if status.active or status.boot == 0:
                return []
            # 시작 요청은 새 임무에 대한 명시적 입력이며 재연결 상태 보고와 다르다.
            serial = s["serial"]
            history = s.get("linear_history", [])
            self.state = dict(
                schema=2,
                boot=None,
                command_id=None,
                pending_stage_key=None,
                serial=serial,
                phase="READY",
                heading=0,
                stack=[],
                next_junction=1,
                returning=False,
                origin=[0, 0],
                detectors={},
                processed_terminal=None,
                reason=None,
                action=None,
                selected=None,
                route_model=MODEL,
                route_xy_mm=[0, 0],
                route_history=[],
                passed_junctions=[],
                route_offset_xy_mm=[0, 0],
                route_offsets=[],
                entry_distance_mm=round(self.settings["entry_distance_mm"]),
            )
            self.state["linear_history"] = history
            self.detectors = {
                str(ch): SideDetector(self.settings, continuity_ms=self.range_age_ms) for ch in (1, 2)
            }
            self.front_observer = FrontObserver(self.full_settings)
            s = self.state
        if s["boot"] is not None and s["boot"] != status.boot:
            self.on_boot_change(status.boot)
            return []
        if status.boot == 0:
            return self._unresolved("boot unknown; no automatic motion")
        if s["phase"] != "READY":
            return self.on_status(status)
        s["boot"] = status.boot
        if status.active:
            return self._unresolved("active action has no navigation binding")
        s["origin"] = [status.left, status.right]
        s["origin_ms"] = status.ms
        s["range_anchor_ms"], s["origin_guard"] = status.ms, True
        s["linear_observation_frozen"] = False
        s["range_signed_required"] = signed_required or status.mid_balance is not None
        return self._move("CRUISE", "W", 0)

    def on_dispatched(self, command_id):
        """영속화한 탐색 단계에 실제 명령 번호를 붙여 같은 단계가 두 번 나가지 않게 한다."""
        s = self.state
        if not s["pending_stage_key"]:
            if s["command_id"] == command_id:
                return
            raise ValueError("no pending navigation stage")
        row = self.store.get_command(command_id)
        if (
            row is None
            or row["boot"] != s["boot"]
            or row["context"].get("stage_key") != s["pending_stage_key"]
            or (row["mode"], row["value"]) != (s["action"]["mode"], s["action"]["value"])
        ):
            raise ValueError("command journal does not match pending stage")
        s.update(command_id=command_id, pending_stage_key=None)
        self._save()

    def cancel(self):
        """취소한 단계를 보존하되 다음 명령 권한은 지운다. 정상 회복만으로 재개하지 않는다."""
        self.state.update(
            phase="CANCELLED", pending_stage_key=None, reason="explicit user cancellation"
        )
        self._save()

    def hold(self, reason):
        self._unresolved(reason)

    def on_boot_change(self, new_boot):
        """장치 재시작으로 진행량의 연속성을 잃으면 이전 이동을 자동 재실행하지 않는다."""
        self.state.update(
            phase="REBOOT_FROZEN",
            observed_boot=new_boot,
            pending_stage_key=None,
            reason="boot changed; progress lost, no replay",
        )
        self._save()

    def _reset_detectors(self, status):
        """방향이 바뀌면 이전 통로의 옆길 관측을 지우고 새 축의 원점을 잡는다."""
        self.state["origin"] = [status.left, status.right]
        self.state["origin_ms"] = status.ms
        self.state["range_anchor_ms"], self.state["origin_guard"] = status.ms, True
        self.state["linear_observation_frozen"] = False
        self.detectors = {
            str(ch): SideDetector(self.settings, continuity_ms=self.range_age_ms) for ch in (1, 2)
        }
        self.front_observer = FrontObserver(self.full_settings)
        for key in (
            "front_context",
            "front_plan",
            "front_decision",
            "alignment",
            "opening",
            "junction_evidence",
        ):
            self.state.pop(key, None)

    def _has_work(self):
        return any(p == "UNVISITED" for f in self.state["stack"] for p in f["ports"].values())

    def _select(self, frame):
        """현재 방향 기준으로 미탐색 출구를 고르고, 없으면 이 분기의 부모 쪽을 고른다."""
        s = self.state
        # 방향 번호는 0~3으로 순환한다. 현재 방향에 1을 더하면 오른쪽, 3을 더하면 왼쪽이다.
        # 복귀 때는 원래의 좌/우가 뒤집힐 수 있으므로 저장한 절대 출구 번호를 다시 대조한다.
        order = (1, 0, 3) if s["returning"] else (1, 3)
        for relative in order:
            port = (s["heading"] + relative) % 4
            if frame["ports"].get(str(port)) == "UNVISITED":
                return port, False
        return frame["parent_port"], True

    def _new_frame(self):
        """진행 중인 새 분기를 LIFO에 넣되, 아직 보지 못한 정면은 UNKNOWN이다."""
        s = self.state
        # 맨 끝에 넣은 분기를 먼저 꺼내는 구조다. 입구 축의 원시 계수 하나를
        # 다른 축의 복귀 거리로 쓰지 않도록 부모 관계와 회전 지점을 함께 남긴다.
        frame = dict(
            id=s["next_junction"],
            parent_port=(s["heading"] + 2) % 4,
            parent_frame_id=s["stack"][-1]["id"] if s["stack"] else None,
            approach_heading=s["heading"],
            turn_point=None,
            departure=None,
            departed_port=None,
            ports={str(s["heading"]): "UNKNOWN"},
        )
        s["next_junction"] += 1
        s["stack"].append(frame)
        return frame

    def _observation_position(self, status):
        """D 진입에서 W 측정으로 이어져도 후보정 후 순이동 원점을 유지한다."""
        s = self.state
        binding = s.get("range_net_binding") or {}
        offset = s.get("range_command_offset_mm")
        if offset is None and binding.get("identity") == [status.boot, status.id]:
            offset = binding["offset_mm"]
        if offset is None:
            offset = travel_mm(
                status.start_left, status.start_right, s["origin"], self.settings["mm_per_edge"]
            )
        return offset + status.progress

    def _sync_junction_openings(self):
        """같은 위치 근거가 있는 옆길만 현재 분기에 등록한다."""
        s = self.state
        evidence = compare_openings(self.detectors, self.settings)
        s["junction_evidence"] = evidence
        if evidence["status"] in ("SINGLE", "PAIRED"):
            frame = s["stack"][-1]
            for channel in evidence["channels"]:
                port = (s["heading"] + (3 if channel == "1" else 1)) % 4
                frame["ports"].setdefault(str(port), "UNVISITED")
        return evidence

    def _continue_entry_observation(self, status):
        """새 축의 진입 중 찾은 옆길을 D 완료에서 버리지 않는다."""
        openings = [d.data["opening"] for d in self.detectors.values() if d.data.get("opening")]
        if not openings:
            self._reset_detectors(status)
            return self._move("CRUISE", "W", 0)
        stopped = self._observation_position(status)
        self._new_frame()
        evidence = self._sync_junction_openings()
        if evidence["status"] == "CONFLICT":
            return self._unresolved(evidence["reason"] + "; completed entry held at output zero")
        closed = self._closed_selection()
        if closed:
            self._choose_closed(*closed)
            return self._start_closed_alignment(status)
        # D의 원시 계수에는 역보정 펄스도 들어 있다. 다음 W의 좌표 오프셋은
        # D의 실제 순이동으로 넘기며, 이미 본 입구를 새 입구로 만들지 않는다.
        return self._move("MEASURE", "W", 0, observation_offset_mm=stopped)

    def _closed_selection(self):
        """측면 입구와 끝을 모두 지났으면 기존 ㅏ/ㅓ/+ 정렬 근거를 사용한다."""
        s = self.state
        if s.get("junction_evidence", {}).get("status") in ("WAIT", "CONFLICT"):
            return None
        if not s["stack"] or s["stack"][-1].get("turn_point") is not None:
            return None
        frame = s["stack"][-1]
        port, pop = self._select(frame)
        relative = (port - s["heading"]) % 4
        source = 2 if relative == 1 else 1 if relative == 3 else None
        if source is None or pop:
            return None
        opening = self.detectors[str(source)].data["opening"]
        if not opening or not opening["closed"]:
            return None
        return dict(port=port, pop=False, frame_id=frame["id"], side=source), opening

    def _choose_closed(self, selected, opening, *, forward_status="UNVISITED"):
        s = self.state
        frame = s["stack"][-1]
        frame["ports"][str(s["heading"])] = forward_status
        frame["ports"][str(selected["port"])] = "SELECTED"
        s.update(selected=deepcopy(selected), opening=deepcopy(opening))

    def _start_closed_alignment(self, status):
        """계획 정지의 후보정 후 위치에서 측정한 회전 지점까지 후진한다."""
        s = self.state
        # 원시 계수에는 한 바퀴 역보정 펄스도 포함된다. 명령 수락 때의 원점과
        # Uno가 정착까지 반영한 부호 있는 순이동을 합해 정지 위치를 구한다.
        stopped = self._observation_position(status)
        s["planned_stop_position_mm"] = stopped
        plan = plan_alignment(s["opening"], stopped, self.settings)
        if plan is None:
            return self._unresolved("measured boundaries cannot locate an alignment target")
        pairing = s.get("junction_evidence", {})
        if pairing.get("status") == "PAIRED":
            window = pairing["shared_open_range"]
            predicted = [stopped + bound for bound in plan.predicted]
            if not window[0] <= predicted[0] <= predicted[1] <= window[1]:
                return self._unresolved("alignment arrival range is outside the shared side opening")
        s["alignment"] = plan.to_dict()
        s["reverse_origin"] = [status.left, status.right]
        return self._move("REVERSE_ALIGN", "A", -plan.reverse_mm)

    def _start_front_observation(self, status):
        """앞벽 정상 정지 뒤 세 센서를 새로 관측한다. 멈춘 W/D는 재실행하지 않는다."""
        s = self.state
        if s["stack"] and s["stack"][-1].get("turn_point") is not None:
            # 새 코너를 관측했다고 사라진 부모 복귀 경로가 복구되지는 않는다.
            # 새 관측과 분기를 추가하기 전에 기존 출발 지점의 경로 근거부터 확인한다.
            try:
                return_plan(s, s["stack"][-1], heading=(s["heading"] + 2) % 4)
            except RouteError as exc:
                return self._unresolved(str(exc))
        stopped = self._observation_position(status)
        s.update(
            phase="FRONT_OBSERVE",
            pending_stage_key=None,
            selected=None,
            front_context=dict(
                stopped_mm=stopped,
                settled_ms=status.ms,
                required_samples=self.front_observer.count,
                range_age_ms=self.front_observer.age_ms,
                identity=[status.boot, status.id],
                origin=deepcopy(s["origin"]),
                command_offset_mm=stopped - status.progress,
                provisional_frame_id=(
                    s["stack"][-1]["id"]
                    if s["stack"] and s["stack"][-1].get("turn_point") is None
                    else None
                ),
            ),
            reason="front wall reached; collecting fresh settled front/left/right observations",
        )
        s.pop("alignment", None)
        s.pop("opening", None)
        s.pop("front_plan", None)
        s.pop("front_decision", None)
        self.front_observer = FrontObserver(self.full_settings)
        self.front_observer.data["settled_raw_edges"] = [status.left, status.right]
        self.front_observer.data["front_balance_retreat_mm"] = max(
            0, -s["last_linear_balance"]["axle_shift_mm"]
        )
        self._save()
        return []

    def _observe_front(self, sample):
        """앞벽·옆길 근거가 모이면 ㄱ/ㅜ를 선택하고, 부족하면 무출력으로 기다린다."""
        s = self.state
        if sample.boot != s["boot"] or sample.channel not in (0, 1, 2):
            return []
        context = s.get("front_context") or {}
        try:
            history = checked_history(s)
            last = history[-1] if history else {}
            receipt = last.get("result") or {}
            action = s.get("action") or {}
            expected = self._observation_position(SimpleNamespace(**receipt))
            if (
                s.get("pending_stage_key") is not None
                or context.get("identity") != s.get("processed_terminal")
                or context.get("identity") != last.get("identity")
                or context.get("identity") != [s["boot"], s["command_id"]]
                or receipt.get("mode") not in ("W", "D")
                or receipt.get("reason") != 1
                or type(s.get("heading")) is not int
                or s["heading"] != last.get("heading")
                or type(action.get("heading")) is not int
                or action["heading"] != last.get("heading")
                or action.get("start_xy_mm") != last.get("start_xy_mm")
                or type(action.get("route_index")) is not int
                or action["route_index"] != len(history) - 1
                or (action.get("mode"), action.get("value")) != (receipt["mode"], receipt["target"])
                or context.get("settled_ms") != receipt.get("ms")
                or context.get("origin") != s["origin"]
                or context.get("stopped_mm") != expected
                or context.get("command_offset_mm") != expected - receipt["progress"]
                or self.front_observer.data.get("settled_raw_edges")
                != [receipt["left"], receipt["right"]]
            ):
                raise RouteError(
                    "front observation lost its completed movement/settled position binding"
                )
        except (RouteError, KeyError, TypeError, IndexError) as exc:
            return self._unresolved("front observation has incomplete movement evidence; " + str(exc))
        anchor = s.get("range_anchor_ms", context["settled_ms"])
        if not SideDetector._near(anchor, sample.ms, self.range_age_ms):
            return []
        accepted = self.front_observer.feed(
            sample,
            settled_ms=context["settled_ms"],
            current_ms=anchor,
            stopped_mm=context["stopped_mm"],
        )
        if not accepted:
            self._save()
            return []
        if sample.channel in (1, 2):
            # 정착 위치를 고정해 두므로 역보정 중 취득한 값을 새 전진 거리로 바꾸지 않는다.
            # 초음파가 빠지면 해당 센서의 연속 관측은 끊는다.
            self.detectors[str(sample.channel)].feed(sample, context["stopped_mm"], current_ms=anchor)
        if not self.front_observer.ready():
            self._save()
            return []
        decision = self.front_observer.evaluate(self.detectors, context["stopped_mm"])
        s["front_decision"] = deepcopy(decision)
        outcome = decision["status"]
        if outcome == "WAIT":
            s["reason"] = decision.get("reason")
            self._save()
            return []
        if outcome == "HOLD":
            if decision.get("code") == "PASSED_SIDE_BOUNDARY":
                # 정착 뒤 마지막 측면 표본이 닫힘을 완성할 수 있다. 이때는
                # 입구/끝의 기하를 쓰되, 이미 앞벽에 닿은 정면은 BLOCKED다.
                if context.get("provisional_frame_id") is None:
                    self._new_frame()
                elif not s["stack"] or s["stack"][-1]["id"] != context["provisional_frame_id"]:
                    return self._unresolved(
                        "front observation frame changed before closed-side alignment"
                    )
                pairing = self._sync_junction_openings()
                if pairing["status"] in ("WAIT", "CONFLICT"):
                    return self._unresolved(
                        pairing.get("reason", "side opening geometry remains ambiguous")
                    )
                closed = self._closed_selection()
                if closed:
                    self._choose_closed(*closed, forward_status="BLOCKED")
                    s["stack"][-1]["front_evidence"] = dict(
                        decision=deepcopy(decision),
                        observation=deepcopy(self.front_observer.data),
                        stopped_context=deepcopy(context),
                        source="side_closed_after_front_stop",
                    )
                    return self._start_closed_alignment(SimpleNamespace(**receipt))
            return self._unresolved(decision["reason"])
        if outcome == "DEAD_END":
            if context.get("provisional_frame_id") is not None:
                return self._unresolved(
                    "previous side opening lacks a traversable stopped geometry; no return distance invented"
                )
            return self._finish_dead_end()
        if outcome != "PLAN":
            return self._unresolved("front observation returned an unknown decision")
        plan = decision["plan"]
        channel = decision["selected_channel"]
        if channel not in decision["open_channels"] or channel not in (1, 2):
            return self._unresolved("front selection has no confirmed side opening")
        if context.get("provisional_frame_id") is not None:
            if not s["stack"] or s["stack"][-1]["id"] != context["provisional_frame_id"]:
                return self._unresolved("front observation frame changed during settlement")
            frame = s["stack"][-1]
        else:
            frame = self._new_frame()
        # 앞벽을 만났고 옆길 끝을 아직 못 봤다면 정면 출구가 있다고 추정하지 않는다.
        frame["ports"] = {str(s["heading"]): "BLOCKED"}
        for opened in decision["open_channels"]:
            frame["ports"][str((s["heading"] + (3 if opened == 1 else 1)) % 4)] = "UNVISITED"
        port = (s["heading"] + (3 if channel == 1 else 1)) % 4
        frame["ports"][str(port)] = "SELECTED"
        s.update(
            selected=dict(
                port=port, pop=False, frame_id=frame["id"], side=channel, source="front_wall"
            ),
            front_plan=deepcopy(plan),
            opening=deepcopy(self.detectors[str(channel)].data["opening"]),
            reason=None,
        )
        frame["front_evidence"] = dict(
            decision=deepcopy(decision),
            observation=deepcopy(self.front_observer.data),
            stopped_context=deepcopy(context),
            openings={ch: deepcopy(d.data["opening"]) for ch, d in self.detectors.items()},
        )
        movement = plan["movement_mm"]
        if type(movement) is not int:
            return self._unresolved("front alignment has no integer measured movement target")
        if movement:
            return self._move("FRONT_ALIGN", "A" if movement < 0 else "D", movement)
        return self._turn_to_selected()

    def _finish_dead_end(self):
        """새 출구가 없으면 최근 미탐색 분기로 돌아가며, 남은 길이 없으면 끝낸다."""
        s = self.state
        if s["stack"] and not s["returning"]:
            frame = s["stack"][-1]
            port = frame["departed_port"]
            if port is not None:
                frame["ports"][str(port)] = "EXPLORED"
        if not self._has_work():
            s.update(phase="EXHAUSTED", reason="STORED_WORK_EXHAUSTED; whole maze not certified")
            self._save()
            return []
        s["returning"] = True
        try:
            return_plan(s, s["stack"][-1], heading=(s["heading"] + 2) % 4)
            turn = return_turn_cdeg(s, self.front_observer.data)
        except (RouteError, IndexError) as exc:
            return self._unresolved(str(exc) or "return crossing has no route-stack frame")
        s["front_decision"]["return_turn_cdeg"] = turn
        return self._move("RETURN_TURN", "T", turn)

    @staticmethod
    def _after_ms(new, old):
        return old is None or 0 < ((new - old) & 0xFFFFFFFF) < 0x80000000

    def _break_range_continuity(self):
        for detector in self.detectors.values():
            detector._break_continuity()

    def _range_gap(self, sample, *, cutoff=False):
        """끊긴 표본으로 경계를 이어 붙이지 않는다. 이미 확인한 입구까지 지우지는 않는다."""
        s = self.state
        anchor = s.get("range_anchor_ms", s.get("origin_ms", sample.ms))
        if not SideDetector._near(anchor, sample.ms, self.range_age_ms):
            return
        if (
            s.get("origin_guard", True)
            and ((sample.ms - s.get("origin_ms", sample.ms)) & 0xFFFFFFFF) >= 0x80000000
        ):
            return
        # 오래된 수신 버퍼의 응답이 나중에 회복한 관측 흐름을 지우지 않게 한다.
        latest = s.get("range_forward_ms")
        if latest is None or self._after_ms(sample.ms, latest) or sample.ms == latest:
            self._break_range_continuity()
            if cutoff and self._after_ms(sample.ms, s.get("range_cutoff_ms")):
                s["range_cutoff_ms"] = sample.ms
            self._save()

    def _signed_range_position(self, sample):
        """중간 한 바퀴 역보정으로 늘어난 원시 계수를 전진 거리에서 제외한다."""
        s = self.state
        binding = s.get("range_net_binding") or {}
        if (
            sample.anchor_id != s["command_id"]
            or not sample.anchor_id
            or not sample.forward_epoch
            or binding.get("identity") != [sample.boot, sample.anchor_id]
        ):
            self._range_gap(sample, cutoff=sample.anchor_id == 0)
            return None
        if s.get("range_terminal_latched"):
            return None  # 전진 취득 표본만으로 정상 완료나 정지를 되돌려 재개할 수 없다.
        cutoff = s.get("range_cutoff_ms")
        if cutoff is not None and not self._after_ms(sample.ms, cutoff):
            return None
        latest = s.get("range_forward_ms")
        if latest is not None and sample.ms != latest and not self._after_ms(sample.ms, latest):
            return None
        epoch = s.get("range_forward_epoch")
        if epoch is not None and epoch != sample.forward_epoch:
            if not self._after_ms(sample.forward_epoch, epoch):
                return None
            self._break_range_continuity()
        s["range_forward_epoch"] = sample.forward_epoch
        s["range_forward_ms"] = sample.ms
        # 이 전진 구간이 시작된 뒤 두 바퀴가 계속 앞으로 출력됐다는 장치의 확인이다.
        # 실행 중 상태 보고를 놓쳤어도 이 취득 정보로 관측 재개를 확인할 수 있다.
        # 과거의 중간 보정 상태가 새 관측을 계속 막게 하지 않는다.
        s["linear_observation_frozen"] = False
        s["motion_phase"] = 1
        position = (
            binding["offset_mm"]
            + (sample.net_left + sample.net_right) * self.settings["mm_per_edge"] / 2
        )
        watermark = s.get("range_position_watermark")
        if watermark is not None and position < watermark:
            # 역보정 뒤 이미 관측한 위치를 다시 지나갈 수 있다. 이때 입구/끝 순서를
            # 뒤집거나 마지막 열린 위치를 줄이지 말고 기존 위치에 도달할 때까지 기다린다.
            self._break_range_continuity()
            self._save()
            return None
        s["range_position_watermark"] = position
        return position

    def on_range(self, sample):
        """센서를 읽던 순간의 명령·진행 방향·순계수를 확인한 뒤에만 열린 구간을 넓힌다."""
        s = self.state
        if s["phase"] == "FRONT_OBSERVE":
            return self._observe_front(sample)
        if sample.boot == s["boot"] and s["phase"] in ("CRUISE", "MEASURE", "ENTRY"):
            # 전진 위치를 인증하지 못한 전방 취득도 측면 관측에 공백이 있음을 뜻한다.
            # 정지 전의 오래된 초음파 응답을 그 공백 너머로 이어 붙이지 않는다.
            if sample.anchor_id is None and s.get("range_signed_required"):
                self._range_gap(sample)
                return []
            if sample.anchor_id is not None and (
                not sample.anchor_id or sample.anchor_id != s["command_id"] or not sample.forward_epoch
            ):
                self._range_gap(sample, cutoff=not sample.anchor_id or not sample.forward_epoch)
                return []
        if (
            sample.boot == s["boot"]
            and sample.channel in (1, 2)
            and s["phase"] in ("RETURN_DISTANCE", "RETURN_ALIGN")
        ):
            # 복귀 중 측면 값은 참고로만 기록한다. 다시 열린 값이나 옆벽 재등장이
            # 저장 지점 복귀를 허가·지연하거나 다른 분기로 바꾸는 조건은 아니다.
            rows = s.setdefault("return_observations", [])
            identity = [sample.channel, sample.seq, sample.ms]
            if not rows or rows[-1]["identity"] != identity:
                rows.append(dict(identity=identity, mm=sample.mm, left=sample.left, right=sample.right))
                s["return_observations"] = rows[-16:]
                self._save()
            return []
        if (
            sample.boot != s["boot"]
            or sample.channel not in (1, 2)
            or s["phase"] not in ("CRUISE", "MEASURE", "ENTRY")
        ):
            return []
        extended = sample.anchor_id is not None
        if not extended and s.get("linear_observation_frozen"):
            return []  # 한 바퀴 역보정 중의 방향 없는 원시 펄스는 전진 위치 근거가 아니다.
        anchor = s.get("range_anchor_ms", s.get("origin_ms", sample.ms))
        if not SideDetector._near(anchor, sample.ms, self.range_age_ms):
            return []  # 오래된 취득 값은 현재 위치를 판단하는 관측으로 쓰지 않는다.
        if (
            s.get("origin_guard", True)
            and ((sample.ms - s.get("origin_ms", sample.ms)) & 0xFFFFFFFF) >= 0x80000000
        ):
            return []  # 새 구간 시작 직전의 취득 값이 수신 버퍼에 남았는지 잠깐 구별한다.
        if extended:
            position = self._signed_range_position(sample)
            if position is None:
                return []
        else:
            position = travel_mm(sample.left, sample.right, s["origin"], self.settings["mm_per_edge"])
        detector = self.detectors[str(sample.channel)]
        event = detector.feed(sample, position, current_ms=anchor)
        if s["phase"] == "ENTRY":
            # 짧은 진입 도중 앞벽에 닿아도 같은 축에서 관측한 옆길을 사용한다.
            # 진입 거리 명령을 끝내기 전 새 분기 명령을 겹쳐 보내지는 않는다.
            self._save()
            return []
        if event == "opened":
            if s["phase"] == "CRUISE":
                if s["returning"]:
                    return self._unresolved("return traversal lacks a bound saved distance target")
                s["phase"] = "MEASURE"
                self._new_frame()
        if s["phase"] == "MEASURE":
            evidence = self._sync_junction_openings()
            if evidence["status"] == "CONFLICT":
                # W가 계속 움직이는 중이므로 계획 정착을 먼저 끝내고 보류한다.
                s.update(phase="WAIT_GEOMETRY_STOP", geometry_hold_reason=evidence["reason"])
                return self._control("PLANNED_STOP")
            closed = self._closed_selection()
            if closed and s.get("motion_phase") != 2:
                self._choose_closed(*closed)
                s["phase"] = "WAIT_PLANNED_STOP"
                return self._control("PLANNED_STOP")
        self._save()
        return []

    def on_status(self, status):
        """일시정지·정착 중에는 기다리고, DONE을 한 번만 경로에 반영한다."""
        s = self.state
        if s["boot"] is not None and status.boot != s["boot"]:
            self.on_boot_change(status.boot)
            return []
        if status.mid_balance is not None and not s.get("range_signed_required"):
            s["range_signed_required"] = True
            self._save()
        self.store.update_command(status)
        if s["phase"] in ("READY", "CANCELLED", "REBOOT_FROZEN", "EXHAUSTED", "UNRESOLVED"):
            self._save()
            return []
        if status.id != s["command_id"]:
            return []
        if self._after_ms(status.ms, s.get("range_anchor_ms")) or (
            s.get("range_forward_ms") is None
            and not SideDetector._near(
                status.ms, s.get("range_anchor_ms", status.ms), self.range_age_ms
            )
        ):
            # 같은 명령이 반 시계주기 이상 살아 있던 경우 새 R로 관측 창을
            # 다시 잡는다. 이미 인증된 G가 있으면 그보다 오래된 R은 적용하지 않는다.
            s["range_anchor_ms"] = status.ms
        if ((status.ms - s.get("origin_ms", status.ms)) & 0xFFFFFFFF) > self.range_age_ms:
            s["origin_guard"] = False
        if status.mid_balance is not None and status.mode in ("W", "D", "A", "J"):
            binding = s.get("range_net_binding") or {}
            action = s.get("action") or {}
            if binding.get("identity") != [status.boot, status.id] and (status.mode, status.target) == (
                action.get("mode"),
                action.get("value"),
            ):
                offset = s.get("range_command_offset_mm")
                if offset is None:
                    offset = travel_mm(
                        status.start_left, status.start_right, s["origin"], self.settings["mm_per_edge"]
                    )
                s["range_net_binding"] = dict(identity=[status.boot, status.id], offset_mm=offset)
            if status.reason in (1, 2, 5, 6, 8, 9) or status.terminal:
                s["range_terminal_latched"] = True
            # 인증된 새 전진 취득 뒤 오래된 정착 상태가 도착할 수 있다. 직렬 도착
            # 순서 대신 Uno 장치 시각으로 어느 관측이 더 최신인지 판단한다.
            latest = s.get("range_forward_ms")
            if latest is None or self._after_ms(status.ms, latest) or status.ms == latest:
                s["motion_phase"] = status.phase
                s["linear_observation_frozen"] = (
                    status.mid_balance
                    or status.phase != 1
                    or status.reason != 0
                    or status.balance_stage in (1, 2, 3)
                    or status.pwm_left <= 0
                    or status.pwm_right <= 0
                )
                if s["linear_observation_frozen"]:
                    self._break_range_continuity()
                    if self._after_ms(status.ms, s.get("range_cutoff_ms")):
                        s["range_cutoff_ms"] = status.ms
        else:
            s["motion_phase"] = status.phase
            s["linear_observation_frozen"] = status.mode in ("W", "D", "A") and (
                status.balance_stage in (1, 2, 3) or status.reason in (1, 2, 6, 8)
            )
        if not status.terminal:
            self._save()
            return []
        marker = [status.boot, status.id]
        if s["processed_terminal"] == marker:
            return []
        if status.mode != s["action"]["mode"] or status.target != s["action"]["value"]:
            return self._unresolved("terminal payload disagrees with durable stage")
        s["processed_terminal"] = marker
        if status.mode in ("W", "D", "A"):
            summary = linear_balance_evidence(status, self.settings, self.track_mm)
            s["last_linear_balance"] = summary
            s["linear_history"].append(summary)
            if s["phase"] == "REVERSE_ALIGN" and status.mode == "A" and "alignment" in s:
                edges = [status.net_left, status.net_right]
                s["alignment"]["wheel_balance"] = deepcopy(summary)
                s["alignment"]["raw_acquired_edges"] = [
                    counter_delta(status.left, s["reverse_origin"][0]),
                    counter_delta(status.right, s["reverse_origin"][1]),
                ]
                s["alignment"]["settled_edges"] = edges
                s["alignment"]["settled_within_interval"] = confirm_alignment(
                    s["alignment"], edges, self.settings
                )
        if status.reason == 5:
            self.cancel()
            return []
        if status.mode in ("W", "D", "A"):
            if status.balance_stage != 3:
                return self._unresolved("linear completion lacks settled Uno balance stage 3")
            if status.balance_outcome == 4:
                self._completion_notice(
                    status,
                    "LINEAR_BALANCE_REPORTED",
                    "직선 보정 반복 종료 · 최종 순이동과 오차를 반영해 계속 진행",
                    net_edges=[status.net_left, status.net_right],
                )
            if status.balance_outcome not in (2, 3, 4):
                return self._unresolved("linear completion lacks a settled Uno balance result")
        if status.mode == "T" and status.reason in (3, 4):
            # 경로의 출구는 직각 방향으로 구분한다. 정착 계산각이 85.26도여도 요청한
            # 90도 출구는 구별할 수 있지만, -24442도처럼 비정상적인 엔코더 계산값은
            # 그 출구를 가리키는 근거가 될 수 없다. 여러 바퀴를 돈 값을 한 바퀴 안으로
            # 접어 숨기거나 엔코더 계산각을 실제 차체의 정확한 각도라고 말하지 않는다.
            if abs(status.angle - status.target) * 2 >= 9000:
                return self._unresolved(
                    "turn result cannot identify the requested route direction; angle/residual retained"
                )
            if status.reason == 4:
                self._completion_notice(
                    status,
                    "TURN_CORRECTION_REPORTED",
                    "회전 보정 반복 종료 · 최종 계산각과 잔차를 기록하고 계속 진행",
                    angle_cdeg=status.angle,
                    physical_yaw_verified=False,
                )
        try:
            if s["phase"] in ("RETURN_DISTANCE", "RETURN_ALIGN"):
                old = s.get("return_plan") or {}
                if old.get("leg_start") is None:
                    # 이전 판의 대기 장부도 보존한다. 첫 완료 이동이나 현재 명령에 묶인
                    # 원점으로 이번 복귀 구간이 어디서 시작됐는지 확인한다.
                    steps = s.get("return_steps") or []
                    index = s["action"]["route_index"]
                    if not isinstance(steps, list):
                        raise RouteError("saved return step records are invalid")
                    if steps:
                        if not isinstance(steps[0], dict) or "identity" not in steps[0]:
                            raise RouteError("saved first return step identity is missing")
                        matches = [
                            i
                            for i, row in enumerate(s["route_history"])
                            if row["identity"] == steps[0]["identity"]
                        ]
                        if len(matches) != 1:
                            raise RouteError("saved return steps have no completed leg origin")
                        index = matches[0]
                    old["leg_start"] = return_leg_start(s, index)
            record_completion(s, status)
        except RouteError as exc:
            return self._unresolved(str(exc))
        phase = s["phase"]
        if phase == "WAIT_GEOMETRY_STOP":
            if status.reason not in (1, 6):
                return self._unresolved("geometry hold ended without settled front/planned stop")
            return self._unresolved(
                s.get("geometry_hold_reason", "junction geometry is unresolved")
                + "; planned stop and wheel balance completed"
            )
        if phase == "WAIT_PLANNED_STOP":
            if status.reason not in (1, 6):
                return self._unresolved("crossing stopped without planned-stop result")
            return self._start_closed_alignment(status)
        if phase == "REVERSE_ALIGN":
            if status.mode != "A":
                return self._unresolved("reverse alignment lacks the settled Uno balance result")
            if status.reason != 8:
                return self._unresolved("reverse alignment did not complete")
            # 이 임시 추정 범위는 결과로 보고할 뿐 모터를 막는 추가 조건은 아니다.
            # Uno가 정착 후 보고한 거리 결과를 실제 동작 결과로 사용한다.
            return self._turn_to_selected()
        if phase == "FRONT_ALIGN":
            expected = 8 if status.mode == "A" else 2
            if status.reason != expected:
                return self._unresolved(
                    "front-junction alignment target unmet; settled result retained"
                )
            plan = s.get("front_plan") or {}
            if plan.get("movement_mm") != status.target:
                return self._unresolved(
                    "front-junction alignment differs from its saved measured target"
                )
            s["front_plan"]["settled_result"] = dict(
                identity=[status.boot, status.id],
                target_mm=status.target,
                net_progress_mm=status.progress,
                before_net_edges=[status.before_left, status.before_right],
                settled_net_edges=[status.net_left, status.net_right],
                balance=deepcopy(s["last_linear_balance"]),
                actual_route_xy_mm=pose(s),
            )
            allowed, reason, evidence = alignment_result(plan, status, self.settings)
            s["front_plan"]["settled_result"]["position_validation"] = evidence
            if not allowed:
                # 실패한 위치도 장부에는 실제 순이동으로 남긴다. T나 반복 A를 보내지 않는다.
                return self._unresolved(reason)
            return self._turn_to_selected()
        if phase in ("RETURN_DISTANCE", "RETURN_ALIGN"):
            return self._finish_return_step(status, phase)
        if phase in ("TURN", "RETURN_TURN"):
            if status.reason not in (3, 4):
                return self._unresolved("turn did not complete")
            if phase == "RETURN_TURN":
                s["heading"] = (s["heading"] + 2) % 4
                self._reset_detectors(status)
                if not s["stack"]:
                    return self._unresolved("return turn has no saved junction")
                return self._start_return(s["stack"][-1])
            if not isinstance(s.get("selected"), dict) or "port" not in s["selected"]:
                return self._unresolved("completed turn has no saved selected exit")
            s["heading"] = s["selected"]["port"]
            return self._after_selected_turn()
        if phase == "ENTRY":
            if status.reason not in (1, 2):
                return self._unresolved("branch entry ended without distance/front-wall result")
            selected = s.get("selected")
            if not isinstance(selected, dict) or not s["stack"]:
                return self._unresolved("branch entry has no saved selected exit or junction")
            frame = s["stack"][-1]
            if frame["id"] != selected["frame_id"]:
                return self._unresolved("route-stack frame changed during branch passage")
            if selected["pop"]:
                return self._unresolved(
                    "parent return must use a saved route distance, not a fixed entry"
                )
            else:
                frame["ports"][str(selected["port"])] = "IN_PROGRESS"
                frame["departed_port"] = selected["port"]
                s["returning"] = False
            s["selected"] = None
            if status.reason == 1:
                # 위 완료 기록에는 실제 순이동이 저장돼 있다. 짧은 통로에서는 요청한
                # 진입 거리보다 먼저 앞벽에 닿을 수 있으므로, 벽 도착과 저장 복귀의
                # 판단을 일반 전방 직진과 같은 방식으로 이어간다.
                return self._start_front_observation(status)
            return self._continue_entry_observation(status)
        if phase in ("CRUISE", "MEASURE"):
            if status.reason != 1:
                return self._unresolved("cruise ended without front-wall result")
            closed = self._closed_selection() if phase == "MEASURE" else None
            if closed:
                self._choose_closed(*closed)
                return self._start_closed_alignment(status)
            return self._start_front_observation(status)
        return self._unresolved("unexpected terminal stage")

    def _turn_to_selected(self):
        """저장한 출구를 현재 방향의 상대 회전으로 바꾼다. 정면이면 회전을 생략한다."""
        s = self.state
        selected = s.get("selected")
        if (
            not isinstance(selected, dict)
            or not s["stack"]
            or s["stack"][-1]["id"] != selected.get("frame_id")
        ):
            return self._unresolved("route-stack frame changed before saved exit selection")
        frame = s["stack"][-1]
        try:
            pivot = point(s)
        except RouteError as exc:
            return self._unresolved(str(exc))
        if frame.get("turn_point") is None:
            frame["turn_point"] = deepcopy(pivot)
            frame["first_visit"] = dict(
                opening=deepcopy(s.get("opening")),
                alignment=deepcopy(s.get("alignment")),
                approach_heading=s["heading"],
                ports_at_turn=deepcopy(frame["ports"]),
                front_plan=deepcopy(s.get("front_plan")),
                front_decision=deepcopy(s.get("front_decision")),
            )
        if not selected["pop"]:
            frame["departure"] = dict(
                port=selected["port"],
                turn_point=pivot,
                unvisited_ports=[
                    int(port) for port, value in frame["ports"].items() if value == "UNVISITED"
                ],
            )
            frame["departed_port"] = selected["port"]
        else:
            frame["parent_passage"] = dict(port=selected["port"], turn_point=pivot)
        relative = (selected["port"] - s["heading"]) % 4
        turn = {0: 0, 1: -9000, 2: 18000, 3: 9000}[relative]
        if turn:
            return self._move("TURN", "T", turn)
        return self._after_selected_turn()

    def _after_selected_turn(self):
        """처음 고른 통로는 진입하고, 돌아가는 중인 코너는 저장된 상위 분기까지 이어 간다."""
        s = self.state
        if not s["selected"]["pop"]:
            # 회전 이전 통로의 옆길 관측을 새 방향의 ㄱ/ㅜ 근거로 쓰지 않는다.
            # 이때 카메라/지도/방문 이력은 유지하고 관측 원점만 새 축에 묶는다.
            receipt = s["route_history"][-1]["result"]
            self._reset_detectors(SimpleNamespace(**receipt))
            return self._move("ENTRY", "D", s["entry_distance_mm"])
        if len(s["stack"]) < 2 or s["stack"][-1].get("parent_frame_id") != s["stack"][-2]["id"]:
            return self._unresolved("parent junction has no matching saved route frame")
        # 이동 명령의 완료 결과로 부모 지점 도달을 확인할 때까지 자식 분기를 남긴다.
        # 예전의 고정 320mm 진입만으로 부모 분기를 지났다고 가정하지 않는다.
        s["transit_pop_frame_id"] = s["stack"][-1]["id"]
        s["selected"] = None
        return self._start_return(s["stack"][-2])

    def _start_return(self, frame):
        """관측한 옆벽 끝을 다시 기다리지 않고 저장한 회전 지점으로 복귀한다."""
        s = self.state
        try:
            plan = return_plan(s, frame)
            plan["leg_start"] = return_leg_start(s)
        except RouteError as exc:
            return self._unresolved(str(exc))
        s["return_plan"] = plan
        s["returning"] = True
        s["return_observations"] = []
        s["return_steps"] = []
        return self._return_move_or_arrive(plan, correction=False)

    def _return_move_or_arrive(self, plan, *, correction):
        """현재 방향으로 남은 거리를 계산하고 기록의 오차 범위 안이면 도착으로 처리한다."""
        s = self.state
        distance = plan["remaining_mm"]
        try:
            acceptance = return_acceptance(s, plan, self.settings, s["return_plan"]["leg_start"])
        except RouteError as exc:
            return self._unresolved(str(exc))
        s["return_plan"]["acceptance"] = acceptance
        if abs(distance) <= acceptance["tolerance_mm"]:
            return self._arrive_saved_junction(plan)
        s["return_plan"].update(step_error_mm=abs(distance), correction=correction)
        phase = "RETURN_ALIGN" if correction or distance < 0 else "RETURN_DISTANCE"
        return self._move(phase, "A" if distance < 0 else "D", round(distance))

    def _finish_return_step(self, status, phase):
        """목표와 정착 후 순이동을 대조한다. 거리가 줄지 않는 정렬은 반복하지 않는다."""
        s = self.state
        if status.reason not in ((2, 1) if status.mode == "D" else (8,)):
            return self._unresolved("remembered return ended without its distance/front-wall result")
        old = s.get("return_plan") or {}
        frame = next((f for f in s["stack"] if f["id"] == old.get("frame_id")), None)
        if frame is None:
            return self._unresolved("saved return target frame is missing")
        try:
            plan = return_plan(s, frame)
        except RouteError as exc:
            return self._unresolved(str(exc))
        if plan["target"] != old.get("target"):
            return self._unresolved("saved return target changed during movement")
        remaining = plan["remaining_mm"]
        s["return_steps"].append(
            dict(
                identity=[status.boot, status.id],
                reason=status.reason,
                net_progress_mm=status.progress,
                remaining_mm=remaining,
                cross_axis_mm=plan["cross_axis_mm"],
                phase=phase,
            )
        )
        s["return_plan"] = dict(
            plan,
            step_error_mm=old["step_error_mm"],
            correction=old["correction"],
            leg_start=old["leg_start"],
        )
        try:
            acceptance = return_acceptance(s, plan, self.settings, old["leg_start"])
        except RouteError as exc:
            return self._unresolved(str(exc))
        s["return_plan"]["acceptance"] = acceptance
        if abs(remaining) <= acceptance["tolerance_mm"]:
            return self._arrive_saved_junction(plan)
        if status.reason == 1 and remaining > acceptance["tolerance_mm"]:
            return self._unresolved(
                "front wall stopped return before the saved point, outside its recorded distance uncertainty; junction position not established"
            )
        if old["correction"] and abs(remaining) >= old["step_error_mm"]:
            return self._unresolved(
                "return alignment did not improve and remains outside its recorded distance uncertainty; position retained"
            )
        return self._return_move_or_arrive(plan, correction=True)

    def _arrive_saved_junction(self, plan):
        """실제 복귀 잔차를 보존하고 저장 출구를 현재 진행 방향으로 바꾸어 선택한다."""
        s = self.state
        try:
            acceptance = return_acceptance(s, plan, self.settings, s["return_plan"]["leg_start"])
            accept_return_residual(
                s, plan, self.settings["encoder_quantization_mm"], acceptance=acceptance
            )
        except RouteError as exc:
            return self._unresolved(str(exc))
        s["last_return_arrival"] = dict(
            frame_id=plan["frame_id"],
            identity=deepcopy(s["route_history"][-1]["identity"]),
            remaining_mm=plan["remaining_mm"],
            acceptance=acceptance,
            actual_route_xy_mm=pose(s),
            saved_turn_point=deepcopy(plan["target"]),
        )
        pop_id = s.get("transit_pop_frame_id")
        if pop_id is not None:
            if (
                len(s["stack"]) < 2
                or s["stack"][-1]["id"] != pop_id
                or s["stack"][-2]["id"] != plan["frame_id"]
            ):
                return self._unresolved("pending parent passage does not match the latest route frames")
            s["passed_junctions"].append(s["stack"].pop())
            s["transit_pop_frame_id"] = None
        if not s["stack"] or s["stack"][-1]["id"] != plan["frame_id"]:
            return self._unresolved("remembered return did not reach the latest saved junction")
        frame = s["stack"][-1]
        frame.setdefault("returns", []).append(
            dict(
                plan=deepcopy(plan),
                acceptance=acceptance,
                steps=deepcopy(s.get("return_steps", [])),
                actual_route_xy_mm=pose(s),
            )
        )
        if frame["departed_port"] is not None:
            frame["ports"][str(frame["departed_port"])] = "EXPLORED"
        if not self._has_work():
            s.update(phase="EXHAUSTED", reason="STORED_WORK_EXHAUSTED; whole maze not certified")
            self._save()
            return []
        port, pop = self._select(frame)
        if not pop:
            frame["ports"][str(port)] = "SELECTED"
        s["selected"] = dict(port=port, pop=pop, frame_id=frame["id"], source="saved_return")
        return self._turn_to_selected()
