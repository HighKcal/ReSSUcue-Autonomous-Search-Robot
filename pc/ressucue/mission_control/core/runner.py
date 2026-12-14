"""PC의 다음 목표를 Uno 명령 하나에 연결하고, 완료 전에는 다음을 보내지 않는다."""

from .client import Client, NotReady
from .navigation import Intent, Navigator
from .route import RouteError, checked_history, validate_resume


class Runner:
    """센서와 완료 보고를 탐색기에 전달하고 결정된 동작을 한 명령씩 통신에 연결한다."""

    def __init__(self, store, settings):
        self.store = store
        self.client = Client(store)
        self.navigator = Navigator(store, settings)
        self.start_requested = False
        saved = self.navigator.snapshot()
        pending = self.client._pending
        if pending and pending.get("context", {}).get("manual") is True:
            # 수동 명령에는 탐색 지도나 경로 연결이 없다. 기존 송수신 장부의
            # 대조 규칙은 유지하되 수동 이동으로 가상의 탐색 경로를 만들지 않는다.
            if saved["phase"] != "CANCELLED":
                self.navigator.cancel()
            return
        try:
            if saved.get("schema") != 2:
                raise RouteError("saved navigation lacks v4 route evidence")
            checked_history(saved)
            if pending:
                action = saved.get("action") or {}
                if (
                    pending["boot"] != saved.get("boot")
                    or (pending["mode"], pending["value"]) != (action.get("mode"), action.get("value"))
                    or not (
                        (saved.get("command_id") == pending["id"])
                        or (
                            saved.get("pending_stage_key")
                            and pending.get("context", {}).get("stage_key")
                            == saved["pending_stage_key"]
                        )
                    )
                ):
                    raise RouteError("pending command has no matching durable navigation binding")
            if saved.get("pending_stage_key") or pending:
                validate_resume(saved)
        except RouteError as exc:
            # 이전 판의 불완전한 경로에 원점 0을 만들어 넣어 새 기록으로 취급하거나
            # 재연결 때 과거의 대기 이동을 임의로 다시 보내지 않는다.
            self.client.freeze("ROUTE_RECORD_REQUIRED")
            self.navigator.hold(str(exc) + "; no automatic replay")

    def start(self):
        self.start_requested = True
        try:
            return self._try_start()
        except NotReady:
            # 거절된 시작 입력을 재연결 뒤 출발 권한으로 남겨 두지 않는다.
            self.start_requested = False
            raise

    def _try_start(self):
        if not self.start_requested:
            return
        if not self.client.synchronized or not self.client.motion_capable:
            raise NotReady("연결된 Uno UC3M/11의 현재 상태가 필요합니다")
        self.client.allow_new_mission()
        self.start_requested = False
        self._apply(self.navigator.begin(self.client.status))

    def cancel(self):
        self.start_requested = False
        # 탐색 상태를 바꾸거나 송신하기 전에 취소 의도부터 영구 기록한다.
        self.client.request_control("S", 0)
        self.navigator.cancel()

    def manual(self, mode, value):
        """기존 거리 단위 시험을 위한 단발 명령이다. GUI의 키 입력은 기한이 있는 manual_leased를 쓴다."""
        self.client.allow_new_mission()
        self.navigator.cancel()
        ident = self.client.reserve_move(mode, value, {"manual": True})
        self.client.dispatch_reserved()
        return ident

    def manual_leased(self, mode, value, ttl_ms):
        """활성 수동 입력 한 건만 요청한다. 키 감시를 계속하는 동안 worker가 기한을 갱신한다."""
        if not self.client.manual_capable:
            raise NotReady("Uno UC3M/11 manual lease support required")
        self.client.allow_new_mission()
        self.navigator.cancel()
        return self.client.reserve_manual(mode, value, ttl_ms)

    def receive(self, data):
        """완료·재부팅·관측 사건을 구분한다. 단순 연결이나 카메라 결과로 새 임무를 만들지 않는다."""
        self.client.receive(data)
        events = self.client.drain_events()
        for event in events:
            if event.kind == "BOOT_CHANGED":
                self.start_requested = False
                self.navigator.on_boot_change(event.data["current"])
            elif event.kind == "STATUS":
                self._recover_binding(event.data)
                if self.start_requested:
                    try:
                        self._try_start()
                    except NotReady:
                        pass  # 현재 동작을 계속 표시하며 PC 프로그램을 끝내지 않는다.
                elif not self.client.hold_reason:
                    self._apply(self.navigator.on_status(event.data))
            elif event.kind == "CAPABILITY" and self.client.motion_capable:
                # Q의 R/B 순서는 전송 경계에 따라 달라질 수 있다. R만 보고
                # 명령을 보내지 않으며, 같은 부팅의 /11 확인 뒤 장부를 대조한다.
                if self.client.status is not None:
                    self._recover_binding(self.client.status)
                    if self.start_requested:
                        try:
                            self._try_start()
                        except NotReady:
                            pass
                    pending = self.client._pending
                    if (
                        pending
                        and self.client.status.id < pending["id"]
                        and not self.client.status.active
                        and not self.client._sent_this_connection
                    ):
                        self.client.dispatch_reserved()
            elif event.kind == "RANGE" and not self.client.hold_reason:
                self._apply(self.navigator.on_range(event.data))
        return events

    def _recover_binding(self, status):
        """명령을 저장하는 도중 연결이 끊겼다면 같은 단계에 이미 붙은 번호부터 확인한다."""
        state = self.navigator.snapshot()
        if (
            state.get("phase") in ("WAIT_PLANNED_STOP", "WAIT_GEOMETRY_STOP")
            and status.active
            and state.get("boot") == status.boot
            and state.get("command_id") == status.id
            and not self.client.hold_reason
        ):
            # 탐색 결정을 저장한 뒤 제어 요청을 기록하기 전에 프로그램이 끊긴 경우다.
            # 같은 P를 반복해도 기존 동작의 계획 정지만 요청하며 새 이동은 만들지 않는다.
            self.client.request_control("P", status.id)
        key = state.get("pending_stage_key")
        if not key or state.get("boot") != status.boot or self.client.hold_reason:
            return
        row = self.store.last_command()
        if row and row["boot"] == status.boot and row["context"].get("stage_key") == key:
            self.navigator.on_dispatched(row["id"])
            return
        # 탐색 결정은 저장했지만 명령 번호를 예약하거나 보내기 전에 끊긴 경우다.
        # 새 무출력 상태 보고와 명령 장부의 부재를 함께 확인하면 이 공백을 구별할 수 있다.
        if self.client.ready:
            action = state["action"]
            self._apply(
                [
                    Intent(
                        "MOVE",
                        action["mode"],
                        action["value"],
                        {"stage_key": key, "phase": state["phase"]},
                    )
                ]
            )

    def _apply(self, intents):
        """이동은 번호 예약, 단계 연결, 전송 순으로 수행한다. 계획 정지는 현재 번호를 쓴다."""
        for intent in intents:
            if intent.kind == "MOVE":
                try:
                    ident = self.client.reserve_move(intent.mode, intent.value, intent.context)
                    self.navigator.on_dispatched(ident)
                    self.client.dispatch_reserved()
                except NotReady:
                    # 저장된 대기 단계는 다음 상태 보고가 오면 장부와 다시 대조한다.
                    return
                except ValueError as exc:
                    reason = f"target could not be represented/journaled: {exc}"
                    self.client.freeze(reason)
                    self.navigator.hold(reason)
                    return
            elif intent.kind == "PLANNED_STOP":
                self.client.request_control("P", intent.context["id"])
            elif intent.kind == "STOP":
                self.client.request_control("S", (intent.context or {}).get("id", 0))
            else:
                raise ValueError(f"unknown intent: {intent.kind}")

    def snapshot(self):
        return {
            "connected": self.client.connected,
            "synchronized": self.client.synchronized,
            "boot": self.client.boot,
            "hold_reason": self.client.hold_reason,
            "navigation": self.navigator.snapshot(),
        }
