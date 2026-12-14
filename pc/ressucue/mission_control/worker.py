"""제어 스레드 한 곳에서만 소켓, 명령 번호, SQLite 기록과 자율탐색 상태를 변경한다.

화면은 요청을 넣고 복사된 결과만 읽는다. 연결에 성공해도 새 출발 입력을 기다린다."""

from __future__ import annotations

import threading
import time
from collections import deque
from copy import deepcopy
from dataclasses import asdict, is_dataclass
from pathlib import Path

from ..project_paths import PROJECT_ROOT
from .core.client import NotReady
from .core.protocol import LineDecoder, RangeSample, Status, validate_manual
from .core.runner import Runner
from .core.storage import Store
from .status_text import firmware_state, navigation_detail
from .transport import ManagedTunnel, NonblockingConnection

IDLE_PHASES = frozenset({"READY", "CANCELLED", "REBOOT_FROZEN", "EXHAUSTED", "UNRESOLVED"})


class ControlWorker:
    """주행 명령을 보내는 유일한 스레드다. Tk 화면이나 영상 분석의 완료를 기다리지 않는다."""

    def __init__(self, settings: dict, db_path: Path, host="127.0.0.1", port=18831):
        self.settings = deepcopy(settings)
        self.db_path = Path(db_path)
        self.host, self.port = host, int(port)
        cfg = self.settings.get("transport", {})
        self._poll_seconds = max(0.02, float(cfg.get("poll_seconds", 0.2)))
        self._reconnect_seconds = max(0.02, float(cfg.get("reconnect_seconds", 1.0)))
        self._status_age = max(self._poll_seconds, float(cfg.get("status_timeout_seconds", 2.0)))
        self._close_seconds = max(0.0, min(2.0, float(cfg.get("close_flush_seconds", 0.5))))
        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._requests = deque()
        self._stop_requested = False
        self._close_requested = False
        self._motion_pending = False
        self._operator_cancelled = False
        self._startup_guard = False
        self._started = False
        manual = self.settings.get("manual", {})
        self._lease_ms = manual.get("lease_ms", 400)
        validate_manual(1, 1, "J", 1, self._lease_ms)
        self._heartbeat_seconds = float(manual.get("heartbeat_seconds", 0.1))
        self._input_fresh_seconds = float(manual.get("input_fresh_seconds", 0.2))
        if not 0 < self._heartbeat_seconds < self._input_fresh_seconds < self._lease_ms / 1000:
            raise ValueError("manual heartbeat < input freshness < Uno lease required")
        self._control_mode = self._requested_mode = "auto"
        self._mode_transition = False
        self._manual_generation = 0
        self._manual_token = None
        self._manual_input_at = 0.0
        self._manual_ident = None
        self._manual_sequence = 0
        self._manual_renew_at = 0.0
        self._thread = threading.Thread(target=self._run, name="ReSSUcue-control", daemon=True)
        self._events = deque(maxlen=100)
        self._sequence = 0
        self._state = dict(
            connected=False,
            ready=False,
            detail="연결 대기",
            status=None,
            navigation=None,
            map=None,
            events=[],
            error=None,
            stopped=False,
            stale=True,
            tunnel=None,
            stop_confirmed=False,
            control_mode="auto",
            requested_mode="auto",
            mode_transition=False,
            manual_active=False,
            manual_token=None,
            manual_capable=False,
            manual_input_expired=False,
        )

    def start(self):
        with self._lock:
            if self._started:
                return
            if self._close_requested:
                raise RuntimeError("closed controller cannot restart")
            self._started = True
            self._thread.start()

    def submit(self, action, **kwargs) -> bool:
        """주행 중 추가 입력을 예약하지 않는다. 정지 요청은 일반 요청보다 먼저 처리한다."""
        if action == "manual_heartbeat":
            return self.renew_manual_input(kwargs.get("token"))
        if action not in {"start", "stop", "mode", "jog", "manual_turn", "pause", "resume"}:
            return False
        if action in {"jog", "manual_turn"}:
            try:
                validate_manual(
                    1,
                    1,
                    "J" if action == "jog" else "T",
                    kwargs.get("direction") if action == "jog" else kwargs.get("value"),
                    self._lease_ms,
                )
            except (TypeError, ValueError):
                return False
        with self._lock:
            if self._close_requested or self._state["stopped"]:
                return False
            if action == "mode":
                mode = kwargs.get("mode")
                if not self._started or mode not in {"auto", "manual"}:
                    return False
                if mode == self._requested_mode:
                    return True
                self._requested_mode = mode
                self._mode_transition = True
                # 모드 선택은 지금의 제어권을 취소한다. Uno가 이후에 양쪽 출력 0과
                # 비동작 상태를 보고한 다음에만 새 모드에 제어권을 넘긴다.
                self._request_stop_locked()
            elif action == "stop":
                self._requested_mode = self._control_mode
                self._mode_transition = False
                self._request_stop_locked()
            else:
                if not self._started or self._stop_requested or self._mode_transition:
                    return False
                if action in {"start", "jog", "manual_turn"}:
                    expected = "auto" if action == "start" else "manual"
                    if self._control_mode != expected:
                        return False
                    if action != "start" and not self._state.get("manual_capable"):
                        return False
                    if (
                        not self._state["ready"]
                        or self._motion_pending
                        or self._requests
                        or self._manual_token
                    ):
                        return False
                    if action != "start":
                        self._manual_generation += 1
                        self._manual_token = self._manual_generation
                        self._manual_input_at = time.monotonic()
                        self._state.update(
                            manual_token=self._manual_token,
                            manual_active=True,
                            manual_input_expired=False,
                        )
                    self._motion_pending = True
                    self._state["ready"] = False
                else:
                    status = self._state["status"]
                    if (
                        self._control_mode != "auto"
                        or self._operator_cancelled
                        or self._state.get("startup_hold")
                        or not self._state["connected"]
                        or self._state["stale"]
                        or not status
                        or status["phase"] not in (1, 2, 3)
                        or len(self._requests) >= 8
                    ):
                        return False
                self._requests.append((action, deepcopy(kwargs)))
            self._state.update(
                control_mode=self._control_mode,
                requested_mode=self._requested_mode,
                mode_transition=self._mode_transition,
            )
            self._wake.set()
            return True

    def _request_stop_locked(self):
        """키 갱신 토큰과 보내지 않은 이동을 동시에 폐기해 늦은 콜백이 차를 다시 출발시키지 않게 한다."""
        self._operator_cancelled = True
        self._stop_requested = True
        self._requests.clear()
        self._motion_pending = False
        self._manual_token = None
        self._state["ready"] = False
        self._state["stop_confirmed"] = False
        self._state.update(manual_token=None, manual_active=False)

    def renew_manual_input(self, token) -> bool:
        """처음 승인받은 키 입력만 갱신한다. 만료된 토큰으로 새 동작을 만들 수 없다."""
        with self._lock:
            if (
                type(token) is not int
                or token != self._manual_token
                or self._control_mode != "manual"
                or self._mode_transition
                or self._stop_requested
                or self._close_requested
            ):
                return False
            now = time.monotonic()
            if now - self._manual_input_at >= self._input_fresh_seconds:
                # 작업자가 만료를 처리하기 전에 화면에서 늦은 갱신 요청이 와도
                # 유효 시간이 지난 입력을 되살리지 않는다.
                self._request_stop_locked()
                self._wake.set()
                return False
            self._manual_input_at = now
            self._wake.set()
            return True

    def snapshot(self):
        """화면에 반환할 복사본을 만든다. 큰 지도 복사 중 STOP이 잠금에 막히지 않게 한다."""
        with self._lock:
            state = dict(self._state)
        # 큰 지도를 복사하는 동안에도 정지와 키 입력을 받을 수 있도록 잠금을 분리한다.
        return deepcopy(state)

    def manual_input_state(self):
        """키 감시 쪽에서 필요한 작은 값만 읽어 매번 전체 지도를 복사하지 않는다."""
        with self._lock:
            keys = (
                "ready",
                "connected",
                "stale",
                "control_mode",
                "requested_mode",
                "mode_transition",
                "manual_active",
                "manual_token",
                "manual_capable",
                "stopped",
            )
            return {key: self._state.get(key) for key in keys}

    def close(self):
        """명시적 취소와 종료를 요청한다. 주행 중 통신 단절과 구분한다."""
        with self._lock:
            self._close_requested = True
            self._requested_mode = self._control_mode
            self._mode_transition = False
            self._request_stop_locked()
            if not self._started:
                self._state["stopped"] = True
            self._wake.set()

    def join(self, timeout=None):
        if self._started:
            self._thread.join(timeout)

    def _event(self, kind, data=None):
        self._sequence += 1
        if is_dataclass(data):
            data = asdict(data)
        self._events.append(dict(seq=self._sequence, time=time.time(), kind=kind, data=deepcopy(data)))

    def _eligible(self, runner, now, last_status_at, stop_waiting):
        """같은 부팅의 펌웨어, 최신 정지 보고와 이전 명령의 정리가 모두 확인돼야 한다."""
        client, status = runner.client, runner.client.status
        # 9판도 같은 형식으로 상태를 보내지만 초음파 정지 기능이 꺼져 있다.
        # 부팅 번호가 같은 제출판으로 확인되기 전에는 자동·수동 모두 잠근다.
        return bool(
            client.motion_capable
            and status
            and status.boot
            and status.balance_outcome is not None
            and not status.active
            and now - last_status_at <= self._status_age
            and not stop_waiting
            and not client._pending
            and not runner.start_requested
            and runner.navigator.snapshot()["phase"] in IDLE_PHASES
            and (not client._controls or set(client._controls) == {"S"})
        )

    def _publish(
        self, runner, telemetry, tunnel, last_status_at, stop_waiting, error, *, stopped=False
    ):
        """화면에서 읽을 상태와 지도만 복사한다. 화면은 탐색기 내부 상태를 직접 변경하지 않는다."""
        now = time.monotonic()
        status = runner.client.status
        nav = runner.navigator.snapshot()
        map_state = telemetry.snapshot()
        stale = not runner.client.connected or now - last_status_at > self._status_age
        detail = navigation_detail(nav, runner.client, stale)
        with self._lock:
            self._motion_pending = any(
                action in {"start", "jog", "manual_turn"} for action, _ in self._requests
            )
            self._state = dict(
                connected=runner.client.connected,
                firmware=firmware_state(runner.client),
                motion_capable=runner.client.motion_capable,
                ready=(
                    not stopped
                    and not self._close_requested
                    and not self._stop_requested
                    and not self._motion_pending
                    and not self._manual_token
                    and not self._mode_transition
                    and self._eligible(runner, now, last_status_at, stop_waiting)
                    and (self._control_mode == "auto" or runner.client.manual_capable)
                ),
                detail=detail,
                status=asdict(status) if status else None,
                navigation=nav,
                map=map_state,
                events=list(self._events),
                error=error,
                stopped=stopped,
                stale=stale,
                tunnel=tunnel.snapshot(),
                stop_confirmed=(
                    not stop_waiting and not self._stop_requested and not self._close_requested
                ),
                startup_hold=self._startup_guard,
                operator_cancelled=self._operator_cancelled,
                control_mode=self._control_mode,
                requested_mode=self._requested_mode,
                mode_transition=self._mode_transition,
                manual_token=self._manual_token,
                manual_active=self._manual_token is not None,
                manual_capable=runner.client.manual_capable,
                manual_input_expired=(
                    self._manual_token is not None
                    and now - self._manual_input_at >= self._input_fresh_seconds
                ),
            )

    def _run(self):
        """제어 루프. 정지와 입력 만료를 우선 처리한 다음 조회, 송수신, 위치 추정 순으로 진행한다."""
        store = runner = telemetry = connection = tunnel = None
        error = None
        closing_at = None
        retry_at = poll_at = last_status_at = 0.0
        stop_waiting = False
        stop_frame_queued = stop_frame_sent = False
        stop_boot = stop_ms = None
        tap = LineDecoder()
        try:
            from .mapping import TelemetryMap

            self.db_path.parent.mkdir(parents=True, exist_ok=True)
            store = Store(self.db_path)
            runner = Runner(store, self.settings)
            with self._lock:
                if runner.client.hold_reason == "CANCELLED" or "S" in runner.client._controls:
                    self._operator_cancelled = True
            saved = runner.navigator.snapshot()
            self._startup_guard = bool(
                runner.client._pending
                or saved.get("pending_stage_key")
                or saved["phase"] not in IDLE_PHASES
            )
            if self._startup_guard:
                # 비정상 종료 뒤 남은 기록은 이전 상태를 확인할 때만 쓴다.
                # 창을 다시 열었다는 이유로 저장된 동작을 보내거나 이어서 실행하지 않는다.
                # 같은 작업자가 통신을 다시 연결할 때는 기존 명령 번호와 대기 상태를 보존한다.
                runner.client._controls = {
                    key: value for key, value in runner.client._controls.items() if key == "S"
                }
                runner.client.freeze("GUI_RESTART_REVIEW_REQUIRED")
                runner.navigator.hold(
                    "이전 실행 기록 관측 중; 완료 확인 또는 STOP 후 명시 새 시작 필요"
                )
                self._event(
                    "STARTUP_MOTION_HELD", "Saved movement is observed, never replayed on GUI startup"
                )
            telemetry = TelemetryMap(self.settings)
            tunnel = ManagedTunnel(
                self.settings.get("tunnel", {}), PROJECT_ROOT, host=self.host, port=self.port
            )
            with self._lock:
                if not self._close_requested:
                    tunnel.start()
            connection = NonblockingConnection(
                self.host,
                self.port,
                connect_timeout=self.settings.get("transport", {}).get("connect_timeout_seconds", 2.0),
            )
            self._event("WORKER_STARTED", "No movement without explicit start/manual")
            while True:
                now = time.monotonic()
                with self._lock:
                    if (
                        self._manual_token is not None
                        and now - self._manual_input_at >= self._input_fresh_seconds
                    ):
                        self._request_stop_locked()
                        self._event("MANUAL_INPUT_EXPIRED", "GUI input freshness expired; no replay")
                    stopping = self._stop_requested
                    leaving = self._close_requested
                    if stopping:
                        self._stop_requested = False
                        self._requests.clear()
                        self._motion_pending = False
                        requests = []
                    else:
                        requests = list(self._requests)
                        self._requests.clear()
                if stopping:
                    with self._lock:
                        self._operator_cancelled = True
                    connection.replace_for_stop()
                    runner.cancel()  # 정지 요청을 전송 대기열에 넣기 전에 취소 의사를 먼저 저장한다.
                    self._startup_guard = False
                    stop_waiting = True
                    stop_frame_queued = stop_frame_sent = False
                    stop_status = runner.client.status
                    stop_boot = stop_status.boot if stop_status else None
                    stop_ms = stop_status.ms if stop_status else None
                    self._manual_ident = None
                    self._event("STOP_REQUESTED")
                if leaving and closing_at is None:
                    closing_at = now + self._close_seconds
                for action, kwargs in requests:
                    try:
                        if action in {"start", "jog", "manual_turn"}:
                            if not self._eligible(runner, now, last_status_at, stop_waiting):
                                raise NotReady(
                                    "current fresh inactive state required; request was not queued"
                                )
                            if action == "start":
                                runner.start()
                            else:
                                with self._lock:
                                    if self._manual_token is None or self._stop_requested:
                                        raise NotReady("manual intent revoked before dispatch")
                                self._manual_ident = runner.manual_leased(
                                    "J" if action == "jog" else "T",
                                    kwargs["direction"] if action == "jog" else kwargs["value"],
                                    self._lease_ms,
                                )
                                self._manual_sequence = 0
                                self._manual_renew_at = now + self._heartbeat_seconds
                            self._startup_guard = False
                            with self._lock:
                                if not self._stop_requested and not self._close_requested:
                                    self._operator_cancelled = False
                        elif action in {"pause", "resume"}:
                            with self._lock:
                                cancelled = (
                                    self._operator_cancelled
                                    or self._stop_requested
                                    or self._close_requested
                                )
                            status = runner.client.status
                            if (
                                cancelled
                                or runner.client.hold_reason
                                or self._startup_guard
                                or not runner.client.synchronized
                                or not status
                                or not status.active
                            ):
                                raise NotReady(
                                    "cancelled/held action cannot pause or resume; explicit new motion required"
                                )
                            runner.client.request_control("U" if action == "pause" else "V")
                        self._event("ACTION_ACCEPTED", {"action": action, **kwargs})
                    except (ValueError, NotReady) as exc:
                        runner.start_requested = False
                        if action in {"jog", "manual_turn"}:
                            with self._lock:
                                self._manual_token = None
                                self._manual_ident = None
                        self._event("ACTION_REJECTED", str(exc))
                with self._lock:
                    # 종료 처리와 동시에 실행되지 않도록 한다. 종료 호출이 끝난 뒤에는
                    # 새 SSH 연결이나 자동 재시도가 시작되지 않는다.
                    if not self._close_requested and closing_at is None:
                        tunnel.maintain(now)
                tunnel_state = tunnel.snapshot()
                if tunnel_state["error"]:
                    error = tunnel_state["error"]
                # 관리하던 터널이 포트 충돌로 실패했다면 그 포트를 차지한
                # 다른 프로그램에 제어 명령을 보내지 않는다.
                tunnel_allowed = not tunnel_state["enabled"] or (
                    not tunnel_state["error"]
                    and not tunnel_state["closed"]
                    and (tunnel_state["owned"] or tunnel_state["reused"])
                )
                try:
                    if not tunnel_allowed and connection.peer is not None:
                        connection.close()
                        runner.client.disconnected()
                        with self._lock:
                            self._manual_token = None
                            self._manual_ident = None
                        stop_frame_queued = stop_frame_sent = False
                        tap.reset()
                        last_status_at = 0.0
                        retry_at = now + self._reconnect_seconds
                        self._event("DISCONNECTED", "Owned SSH unavailable; waiting for retry")
                    if (
                        connection.peer is None
                        and now >= retry_at
                        and closing_at is None
                        and tunnel_allowed
                    ):
                        connection.begin(now)
                    if connection.peer is not None and not connection.connected:
                        if connection.finish_connect(now):
                            runner.client.connected_to_transport()
                            tap.reset()
                            last_status_at = 0.0
                            poll_at = now + self._poll_seconds
                            error = None
                            self._event("CONNECTED")
                    elif connection.connected and not runner.client.connected:
                        runner.client.connected_to_transport()
                        tap.reset()
                        last_status_at = 0.0
                        poll_at = now + self._poll_seconds
                        error = None
                        self._event("CONNECTED")
                    if connection.connected:
                        if now >= poll_at and closing_at is None:
                            runner.client.poll()
                            poll_at = now + self._poll_seconds
                        with self._lock:
                            if (
                                self._manual_token is not None
                                and self._manual_ident is not None
                                and now < self._manual_input_at + self._input_fresh_seconds
                                and now >= self._manual_renew_at
                                and not self._stop_requested
                            ):
                                self._manual_sequence += 1
                                runner.client.renew_manual(self._manual_ident, self._manual_sequence)
                                self._manual_renew_at = now + self._heartbeat_seconds
                        frames = runner.client.drain_output()
                        if any(frame.startswith(b"S,") for frame in frames):
                            stop_frame_queued = True
                        connection.queue(frames)
                        # 정지 요청과 명령 전송의 순서를 잠금으로 보장한다. 정지 요청이 수락된 뒤에는
                        # 대기열에 남았던 이전 이동 명령을 전송할 수 없다.
                        with self._lock:
                            if not self._stop_requested:
                                connection.send_ready()
                                if stop_frame_queued and not connection.pending_bytes:
                                    stop_frame_sent = True
                        data = connection.receive_ready()
                        if data:
                            events = runner.receive(data)
                            for event in events:
                                if event.kind == "STATUS":
                                    last_status_at = now
                                    pending = runner.client._pending
                                    observed = event.data
                                    if (
                                        self._startup_guard
                                        and pending
                                        and observed.terminal
                                        and (observed.boot, observed.id, observed.mode, observed.target)
                                        == (
                                            pending["boot"],
                                            pending["id"],
                                            pending["mode"],
                                            pending["value"],
                                        )
                                    ):
                                        # 명령 번호가 일치하는 종료 보고를 받아야 이전 동작이 끝났음을 알 수 있다.
                                        # 이후 사용자가 다시 시작하면 이전보다 큰 번호를 새 명령에 부여한다.
                                        runner.client._pending = None
                                        self._event("PREVIOUS_COMMAND_FINISHED", observed)
                                    if (
                                        stop_waiting
                                        and stop_frame_sent
                                        and observed.boot == runner.client.boot
                                        and (stop_boot is None or observed.boot == stop_boot)
                                        and (
                                            stop_ms is None
                                            or 0 < ((observed.ms - stop_ms) & 0xFFFFFFFF) < 0x80000000
                                        )
                                        and observed.phase in (0, 4)
                                        and event.data.pwm_left == event.data.pwm_right == 0
                                    ):
                                        stop_waiting = False
                                        self._event("STOP_OBSERVED", event.data)
                                        with self._lock:
                                            if self._mode_transition:
                                                self._control_mode = self._requested_mode
                                                self._mode_transition = False
                                                self._event("MODE_CHANGED", self._control_mode)
                                    if (
                                        self._manual_ident is not None
                                        and observed.id == self._manual_ident
                                        and observed.terminal
                                    ):
                                        with self._lock:
                                            self._manual_token = None
                                            self._manual_ident = None
                                        self._event("MANUAL_FINISHED", observed)
                                elif event.kind == "BOOT_CHANGED":
                                    with self._lock:
                                        self._manual_token = None
                                        self._manual_ident = None
                                        self._mode_transition = False
                                        self._requested_mode = self._control_mode
                                        if stop_waiting:
                                            self._request_stop_locked()
                                elif (
                                    event.kind == "REJECTED"
                                    and self._manual_ident is not None
                                    and event.data.id == self._manual_ident
                                ):
                                    with self._lock:
                                        self._request_stop_locked()
                                if event.kind not in {"STATUS", "RANGE"}:
                                    self._event(event.kind, event.data)
                            # 취소한 동안에도 지도는 갱신한다. 탐색 쪽에는 거리 관측을 전달하지 않으므로
                            # 별도의 크기가 제한된 수신 버퍼에서 관측만 해석한다.
                            # 이 경로는 새 이동을 요청할 수 없다.
                            for message in tap.feed(data):
                                if message.boot != runner.client.boot:
                                    continue
                                if isinstance(message, Status):
                                    telemetry.feed_status(message)
                                elif isinstance(message, RangeSample):
                                    telemetry.feed_range(message)
                    if closing_at is not None and now >= closing_at:
                        break
                except OSError as exc:
                    connection.close()
                    runner.client.disconnected()
                    with self._lock:
                        self._manual_token = None
                        self._manual_ident = None
                    stop_frame_queued = stop_frame_sent = False
                    tap.reset()
                    last_status_at = 0.0
                    retry_at = now + self._reconnect_seconds
                    error = "제어 연결 끊김; 상태 재대조 대기"
                    self._event("DISCONNECTED", type(exc).__name__)
                self._publish(runner, telemetry, tunnel, last_status_at, stop_waiting, error)
                if closing_at is not None and now >= closing_at:
                    break
                self._wake.wait(0.01)
                self._wake.clear()
        except Exception as exc:
            error = f"제어 작업 오류: {type(exc).__name__}: {exc}"
            self._event("WORKER_ERROR", error)
        finally:
            # 예기치 못한 오류가 나도 취소를 저장하고 대기 중인 이동 명령을 모두 버린다.
            # 여기까지 오면 작업자 자체가 종료된다. 일시적인 연결 끊김은 위에서 처리한다.
            if runner is not None:
                try:
                    runner.cancel()
                    if connection is not None:
                        connection.replace_for_stop()
                        connection.queue(runner.client.drain_output())
                        deadline = time.monotonic() + self._close_seconds
                        while (
                            connection.connected
                            and connection.pending_bytes
                            and time.monotonic() < deadline
                        ):
                            connection.send_ready()
                            self._wake.wait(0.005)
                            self._wake.clear()
                except Exception:
                    pass
            if connection is not None:
                connection.close()
            if runner is not None:
                runner.client.disconnected()
            if tunnel is not None:
                tunnel.close()
            if runner is not None and telemetry is not None and tunnel is not None:
                self._publish(
                    runner, telemetry, tunnel, last_status_at, stop_waiting, error, stopped=True
                )
            else:
                with self._lock:
                    self._state.update(
                        connected=False,
                        ready=False,
                        stopped=True,
                        error=error,
                        events=list(self._events),
                    )
            if store is not None:
                store.close()
