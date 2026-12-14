"""W/S 연속 이동과 A/D/R 단발 회전을 관리한다.

자동 반복 입력과 포커스 이탈을 구분하고 입력이 끊어지면 기존 수동 제어권을 반납한다."""

from __future__ import annotations

import ctypes
import sys
import threading
import time
from collections import deque

KEYS = frozenset("wasdr")
FINE_TURN_CENTIDEGREES = 1000  # R 한 번은 선택한 방향으로 10도다.


class WindowsKeyProbe:
    """Tk 객체에 접근하지 않고 Windows의 실제 키 상태와 활성 창을 확인한다."""

    def __init__(self, client_handle):
        if sys.platform != "win32":
            raise RuntimeError("수동 입력 감시는 현재 Windows에서 지원됩니다")
        from ctypes import wintypes

        self.api = ctypes.WinDLL("user32", use_last_error=True)
        self.api.GetAncestor.argtypes = (wintypes.HWND, wintypes.UINT)
        self.api.GetAncestor.restype = wintypes.HWND
        self.api.GetForegroundWindow.restype = wintypes.HWND
        self.api.GetAsyncKeyState.argtypes = (ctypes.c_int,)
        self.api.GetAsyncKeyState.restype = ctypes.c_short
        self.handle = self.api.GetAncestor(client_handle, 2) or client_handle

    def __call__(self):
        focused = self.api.GetForegroundWindow() == self.handle
        down = {key for key in KEYS if self.api.GetAsyncKeyState(ord(key.upper())) & 0x8000}
        if self.api.GetAsyncKeyState(0x1B) & 0x8000:
            down.add("escape")
        return focused, down


class ManualInput:
    """새 키 누름과 반복 입력을 구분하고 키 해제·포커스 이탈·모드 변경을 정지 요청으로 전달한다."""

    def __init__(
        self, worker, *, probe=None, clock=time.monotonic, ui_fresh_seconds=0.2, poll_seconds=0.02
    ):
        self.worker = worker  # 현재 제어 작업자를 얻는 함수다. 여기서 화면 함수를 호출하지 않는다.
        self.probe, self.clock = probe, clock
        self.ui_fresh_seconds = float(ui_fresh_seconds)
        self.poll_seconds = float(poll_seconds)
        self._lock = threading.RLock()
        self._pressed = set()
        self._blocked = set()
        self._active = None  # 누른 키, 입력 식별자, 이 입력을 받은 작업자를 함께 보관한다.
        self._ui_at = clock()
        self._mode = "auto"
        self._direction = 1
        self._notices = deque(maxlen=12)
        self._closed = threading.Event()
        self._thread = None

    @staticmethod
    def _state(worker):
        return worker.manual_input_state() if worker else {}

    @property
    def pressed(self):
        with self._lock:
            return frozenset(self._pressed)

    def touch(self):
        with self._lock:
            self._ui_at = self.clock()

    def set_direction(self, sign):
        if sign not in (-1, 1):
            raise ValueError("direction must be +/-1")
        with self._lock:
            self._direction = sign

    def set_mode(self, mode):
        if mode not in ("auto", "manual"):
            raise ValueError("unknown control mode")
        with self._lock:
            if mode != self._mode:
                self.cancel("모드 변경")
                try:
                    _focused, down = self.probe() if self.probe else (False, set())
                    self._blocked.update(set(down) & KEYS)
                except Exception:
                    self._blocked.update(KEYS)
                self._mode = mode

    def press(self, key):
        """W/S는 유지할 동작 한 건, A/D/R은 새로 누를 때만 각도 명령 한 건을 만든다."""
        key = key.lower()
        if key not in KEYS:
            return False
        with self._lock:
            if self._closed.is_set() or self._mode != "manual":
                return False
            try:
                focused, down = self.probe() if self.probe else (False, set())
            except Exception:
                focused, down = False, set()
            if not focused or key not in down or "escape" in down:
                self._blocked.update(set(down) & KEYS)
                self.cancel("유효한 새 키 입력 없음")
                return False
            if {"w", "s"}.issubset(down):
                self._blocked.update({"w", "s"})
                self.cancel("상충하는 전후진 입력")
                return False
            if key in self._pressed or key in self._blocked:
                return False  # 길게 누른 키의 반복이나 취소 후 계속 눌려 있는 키는 새 입력으로 보지 않는다.
            self._pressed.add(key)
            worker = self.worker()
            state = self._state(worker)
            if self._active and (
                self._active[2] is not worker or self._active[1] != state.get("manual_token")
            ):
                self._active = None  # 다음 확인 주기가 오기 전에 회전이 이미 끝났을 수 있다.
            if self._active:
                if key in "ws" and self._active[0] in "ws":
                    self.cancel("상충하는 전후진 입력")
                return False  # 진행 중인 회전 뒤에 다른 회전을 예약하지 않는다.
            if (
                self.probe is None
                or not state.get("ready")
                or not state.get("connected")
                or state.get("stale")
                or not state.get("manual_capable")
                or state.get("control_mode") != "manual"
                or state.get("mode_transition")
            ):
                return False
            if key in "ws":
                accepted = worker.submit("jog", direction=1 if key == "w" else -1)
            else:
                value = (
                    9000
                    if key == "a"
                    else -9000
                    if key == "d"
                    else self._direction * FINE_TURN_CENTIDEGREES
                )
                accepted = worker.submit("manual_turn", value=value)
            if accepted:
                token = self._state(worker).get("manual_token")
                if token is None:
                    worker.submit("stop")
                    return False
                self._active = key, token, worker
                self._ui_at = self.clock()
                return True
            return False

    def release(self, key):
        """W/S를 놓으면 즉시 정지를 요청한다. 짧은 누름으로 시작한 회전은 그대로 마친다."""
        key = key.lower()
        with self._lock:
            self._pressed.discard(key)
            self._blocked.discard(key)
            if self._active and self._active[0] == key and key in "ws":
                self.cancel("키 해제", released=key)

    def cancel(self, reason="STOP", *, released=None):
        with self._lock:
            active, self._active = self._active, None
            self._blocked.update(self._pressed)
            if released:
                self._blocked.discard(released)
            self._pressed.clear()
            if active:
                active[2].submit("stop")
                self._notices.append(reason)

    def take_notices(self):
        with self._lock:
            result = list(self._notices)
            self._notices.clear()
            return result

    def poll_once(self):
        # 키 해제 정지가 늦어지지 않도록 영상, 지도, 화면, 추론 쪽 잠금을 잡지 않는다.
        """입력 토큰, 키 해제, 창의 포커스와 GUI 생존 신호를 대조한 뒤 수동 제어권을 갱신한다."""
        try:
            focused, down = self.probe() if self.probe else (False, set())
        except Exception:
            focused, down = False, set()
        with self._lock:
            # 키를 실제로 놓은 뒤에만 다음 누름을 새 입력으로 받는다.
            self._blocked.intersection_update(down)
            self._pressed.intersection_update(down)
            if not focused:
                self._blocked.update(set(down) & KEYS)
                self.cancel("창 포커스 이탈")
                return
            active = self._active
            if not active:
                return
            key, token, worker = active
            state = self._state(worker)
            if (
                not focused
                or "escape" in down
                or self.clock() - self._ui_at >= self.ui_fresh_seconds
                or key in "ws"
                and key not in down
            ):
                self.cancel("키 해제·포커스 또는 화면 응답 없음")
                return
            if (
                not state.get("connected")
                or state.get("stale")
                or state.get("control_mode") != "manual"
                or state.get("mode_transition")
            ):
                self.cancel("수동 연결/제어권 해제")
                return
            if state.get("manual_token") != token:
                self._active = None  # 완료되거나 기한이 지난 입력을 다시 살리지 않는다.
                return
            if not worker.renew_manual_input(token):
                self._active = None

    def start(self):
        if self._thread is not None or self.probe is None:
            return

        def run():
            while not self._closed.wait(self.poll_seconds):
                self.poll_once()

        self._thread = threading.Thread(target=run, name="manual-key-lifetime", daemon=True)
        self._thread.start()

    def close(self):
        self.cancel("창 닫기")
        self._closed.set()
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(0.2)
