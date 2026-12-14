"""명령 장부 대조와 재연결 처리. 실제 이동 수명은 Uno가 관리한다.

제출판은 전방 보호가 있는 UC3M/11만 이동을 허용한다. 같은 명령 형식을
사용하는 구판 /9를 연결해도 STOP과 조회는 열어 두고 이동은 차단한다.
"""

from collections import deque
from dataclasses import dataclass
from typing import Any

from .protocol import (
    Capability,
    LineDecoder,
    RangeSample,
    Status,
    command,
    control,
    manual_command,
    manual_keepalive,
    query,
    validate_manual,
    validate_move,
)

REQUIRED_CAPABILITY_VERSION = 11


class NotReady(RuntimeError):
    pass


@dataclass(frozen=True)
class Event:
    kind: str
    data: Any = None


class Client:
    """연결된 Uno의 부팅 번호, 명령 번호와 완료 상태를 대조하는 단일 송수신 창구다."""

    def __init__(self, store):
        self.store = store
        self.decoder = LineDecoder()
        self.connected = False
        self.synchronized = False
        self.status: Status | None = None
        self.boot: int | None = None
        self.capability: Capability | None = None
        self.hold_reason: str | None = None
        self.outbox = deque()
        self.events = deque()
        self._last = store.last_command()
        self._pending = self._last if self._last and not self._terminal_record(self._last) else None
        self._sent_this_connection = False
        saved = store.load_transport() or {}
        self._controls = {key: tuple(value) for key, value in saved.get("controls", {}).items()}
        self._cancelled = saved.get("cancelled")
        self._stop_on_first_state = saved.get("stop_on_first_state", False)
        self.hold_reason = saved.get("hold_reason")
        if self._pending and self._cancelled == [self._pending["boot"], self._pending["id"]]:
            self._pending = None

    def _save(self):
        self.store.save_transport(
            {
                "controls": self._controls,
                "cancelled": self._cancelled,
                "hold_reason": self.hold_reason,
                "stop_on_first_state": self._stop_on_first_state,
            }
        )

    @staticmethod
    def _terminal_record(record):
        return (record.get("last_status") or {}).get("phase") == 4

    def connected_to_transport(self):
        """이전 연결의 불완전한 줄을 끊고 새 상태를 묻는다. 연결만으로 출발하지 않는다."""
        self.connected = True
        self.synchronized = False
        self._sent_this_connection = False
        self.decoder.reset()
        self.capability = None
        self.outbox.clear()
        # 조회 전에 직렬 수신기에 남은 불완전한 명령을 개행으로 끝낸다.
        self.outbox.append(b"\n" + query())
        self.events.append(Event("CONNECTED_WAITING_STATE"))

    def disconnected(self):
        # 수동 명령은 재연결만으로 다시 실행할 수 없다. 새 연결이 장부를
        # 조회하거나 대조하기 전에 취소 의도부터 기록해 둔다.
        """수동 갱신 권한을 폐기하고 자동 동작은 다음 연결에서 대조할 수 있게 남긴다."""
        row = self._pending or self.store.last_command()
        if row and row.get("context", {}).get("manual_lease") and not self._terminal_record(row):
            self.request_control("S", 0)
        self.connected = False
        self.synchronized = False
        self.decoder.reset()
        self.capability = None
        self.outbox.clear()
        self.events.append(Event("RECONNECTING"))

    def drain_output(self) -> list[bytes]:
        output = list(self.outbox)
        self.outbox.clear()
        if not self.motion_capable:
            # 버전이 바뀐 뒤 이미 대기하던 이동도 보내지 않는다. STOP/조회는 유지한다.
            output = [raw for raw in output if not raw.startswith((b"C,", b"M,", b"K,"))]
        return output

    def drain_events(self) -> list[Event]:
        events = list(self.events)
        self.events.clear()
        return events

    def poll(self):
        if self.connected:
            # 조회는 이동의 허가·취소·기한 연장·재시작을 뜻하지 않는다.
            self.outbox.append(query())
            if self.synchronized:
                self._resend_controls()

    @property
    def motion_capable(self):
        return bool(
            self.connected
            and self.synchronized
            and self.capability
            and self.capability.name == "UC3M"
            and self.capability.boot == self.boot
            and self.capability.version == REQUIRED_CAPABILITY_VERSION
        )

    @property
    def manual_capable(self):
        return self.motion_capable

    @property
    def ready(self):
        """부팅·판본이 확인되고 대조할 명령이나 진행 중인 작업이 없을 때만 참이다."""
        return bool(
            self.motion_capable
            and self.boot
            and self.status
            and self.status.balance_outcome is not None
            and not self.status.active
            and not self._pending
            and not self.hold_reason
            and not self._controls
        )

    def freeze(self, reason):
        self.hold_reason = reason
        self.outbox.clear()
        self._save()

    def allow_new_mission(self):
        """명시적으로 새 시작을 선택해야 새 부팅을 쓴다. 과거 동작을 복원하지 않는다."""
        if not self.connected or not self.synchronized or not self.boot or self.status.active:
            raise NotReady("current inactive Uno state required")
        if not self.motion_capable:
            raise NotReady("전방 보호가 있는 Uno UC3M/11 응답이 필요합니다")
        if self.status.balance_outcome is None:
            raise NotReady("Uno LINEAR_BALANCE_V1 status required")
        if self._pending and self._pending["boot"] == self.boot:
            raise NotReady("an accepted/reserved command is still being reconciled")
        self._pending = None
        self.hold_reason = None
        # 명시적으로 새 임무를 시작하면 취소됐지만 수락되지 않은 명령은 버린다.
        # 이후 이동은 더 큰 명령 번호를 쓴다. 재연결 때는 이 처리를 하지 않는다.
        self._controls.clear()
        self._stop_on_first_state = False
        self._save()

    def reserve_move(self, mode, value, context=None) -> int:
        """새 자동 명령의 번호를 먼저 기록한다. 실제 전송은 탐색 단계와 연결한 뒤에 한다."""
        if not self.ready:
            raise NotReady(self.hold_reason or "waiting for current action/state")
        validate_move(self.boot, 1, mode, value)
        ident = self.store.reserve_command(self.boot, mode, value, context, minimum_id=self.status.id)
        self._pending = self.store.get_command(ident)
        self._last = self._pending
        return ident

    def dispatch_reserved(self):
        """저장한 자동 명령을 같은 번호로 보낸다. 수동 조작에는 재전송 권한이 없다."""
        if not self.motion_capable or not self._pending or self.hold_reason:
            return
        if self.status is None or self.status.balance_outcome is None:
            return
        pending = self._pending
        if pending["boot"] != self.boot:
            return
        if pending.get("context", {}).get("manual_lease"):
            # 수동 명령 M은 최초 예약 때 한 번만 보낸다. 여기나 재연결 때 다시 보내지 않는다.
            return
        self.outbox.append(command(pending["boot"], pending["id"], pending["mode"], pending["value"]))
        self._sent_this_connection = True

    def reserve_manual(self, mode, value, ttl_ms):
        """한 번의 수동 입력과 Uno가 갱신을 기다릴 기한을 묶어 보낸다."""
        if not self.ready or not self.manual_capable:
            raise NotReady("current UC3M/11 capability and inactive state required")
        validate_manual(self.boot, 1, mode, value, ttl_ms)
        ident = self.store.reserve_command(
            self.boot,
            mode,
            value,
            {"manual": True, "manual_lease": True, "ttl_ms": ttl_ms},
            minimum_id=self.status.id,
        )
        self._pending = self.store.get_command(ident)
        self._last = self._pending
        self.outbox.append(manual_command(self.boot, ident, mode, value, ttl_ms))
        return ident

    def renew_manual(self, ident, sequence):
        """같은 수동 명령 번호의 유효 기간만 갱신한다. 거리를 누적하지 않는다."""
        row = self._pending
        if (
            not self.manual_capable
            or self.hold_reason
            or not row
            or not row.get("context", {}).get("manual_lease")
            or row["id"] != ident
        ):
            return False
        self.outbox.append(manual_keepalive(self.boot, ident, sequence))
        return True

    def request_control(self, letter: str, ident: int | None = None):
        """정지·취소를 이동보다 우선한다. 전송이 끊겨도 취소를 잊지 않도록 먼저 기록한다."""
        if letter == "S" and (not self.boot or self.status is None):
            self.outbox.clear()
            self._controls.clear()
            row = self._pending or self._last
            if row:
                self._cancelled = [row["boot"], row["id"]]
                self._controls["S"] = (row["boot"], row["id"])
            self._pending = None
            self.hold_reason = "CANCELLED"
            self._stop_on_first_state = not bool(row)
            self._save()
            return
        if self.boot is None or self.boot == 0 or self.status is None:
            raise NotReady("boot is not known yet")
        ident = self.status.id if ident is None else ident
        # 계획 정지를 받은 Uno는 정착 중에도 상태를 보낸다. 그 응답마다 P를
        # 되쏘지 않는다. 유실 시에는 정기 조회와 재연결 경로가 같은 번호로 재시도한다.
        if letter == "P" and self._controls.get("P") == (self.boot, ident):
            return
        if letter == "S":
            # 취소는 대기 중인 이동·예약된 이동·계획된 재개보다 우선한다.
            self.outbox.clear()
            self._controls.clear()
            if self._pending:
                self._cancelled = [self._pending["boot"], self._pending["id"]]
            self.hold_reason = "CANCELLED"
            self._pending = None
        elif letter in ("U", "V"):
            self._controls.pop("V" if letter == "U" else "U", None)
        payload = control(letter, self.boot, ident)
        self._controls[letter] = (self.boot, ident)
        self._save()  # 전송할 수 있게 하기 전에 사용자 의도를 먼저 영구 기록한다.
        if self.connected and self.synchronized:
            self.outbox.append(payload)

    def receive(self, data: bytes):
        for message in self.decoder.feed(data):
            if isinstance(message, Status):
                self._on_status(message)
            elif isinstance(message, Capability):
                self.capability = message
                self.events.append(Event("CAPABILITY", message))
            elif isinstance(message, RangeSample):
                if self.synchronized and message.boot == self.boot and not self.hold_reason:
                    self.events.append(Event("RANGE", message))
            else:
                self.events.append(Event("REJECTED", message))
                if (
                    message.code in ("STALE", "ID_CONFLICT")
                    and self._pending
                    and message.id == self._pending["id"]
                ):
                    self.hold_reason = message.code
                    self._save()
                # 장치 사용 중 응답·잘못된 프레임·늦은 첫 상태 때문에 PC 프로그램을 끝내지 않는다.

    def _on_status(self, status: Status):
        """지연 보고, 부팅 변경, 명령 충돌을 구분한 뒤 동일 명령 완료를 한 번만 반영한다."""
        expected_boot = self.boot if self.boot is not None else (self._last or {}).get("boot")
        if self.boot not in (None, 0) and status.boot not in (0, self.boot) and status.boot < self.boot:
            return  # 재부팅 전에 수신 버퍼에 남았던 이전 상태는 무시한다.
        if expected_boot is not None and status.boot != expected_boot:
            if self.capability and self.capability.boot != status.boot:
                self.capability = None
            self.hold_reason = "REBOOT" if status.boot else "BOOT_UNKNOWN"
            self._pending = None
            self._controls.clear()
            self.outbox.clear()
            self._save()
            self.events.append(
                Event("BOOT_CHANGED", {"previous": expected_boot, "current": status.boot})
            )
        elif status.boot == 0:
            self.hold_reason = "BOOT_UNKNOWN"
            self._save()
        if self.status and self.status.boot == status.boot:
            if status.id < self.status.id:
                return
            if status.id == self.status.id and self.status.terminal and not status.terminal:
                return
        self.boot = status.boot
        self.status = status
        if status.balance_outcome is None:
            if self.hold_reason is None:
                self.hold_reason = "UNSUPPORTED_LINEAR_BALANCE"
                self.outbox.clear()
        elif self.hold_reason == "UNSUPPORTED_LINEAR_BALANCE":
            self.hold_reason = None
        first = not self.synchronized
        self.synchronized = True
        if self._stop_on_first_state and status.boot:
            self._stop_on_first_state = False
            self.request_control("S", 0)
        self.store.update_command(status)
        pending = self._pending
        if pending and not self.hold_reason:
            if status.id == pending["id"]:
                if status.mode != pending["mode"] or status.target != pending["value"]:
                    self.hold_reason = "ID_CONFLICT"
                elif status.terminal:
                    self._pending = None
            elif status.id > pending["id"]:
                self.hold_reason = "UNRECONCILED_NEWER_COMMAND"
            elif not status.active and not self._controls:
                # 현재 부팅에서 이 번호를 아직 처리하지 않았다는 상태 보고다. 뒤늦은 직렬
                # 응답이 이어져도 동일 번호 재송신은 장치의 중복 방지 계약으로 보호된다.
                if not self.outbox:
                    self.dispatch_reserved()
        self._ack_controls(status)
        if first:
            self._resend_controls()
        self.events.append(Event("STATUS", status))
        self._save()

    def _ack_controls(self, status):
        """적용할 부팅이나 명령이 바뀌거나 동작이 끝난 제어 요청만 정리한다."""
        for letter, (boot, ident) in list(self._controls.items()):
            if status.boot != boot:
                self._controls.pop(letter)
            elif ident not in (0, status.id):
                if status.id > ident:
                    self._controls.pop(letter)
            elif ident != 0 and status.terminal:
                # 일시정지와 재개 요청은 반대 요청·동작 완료·부팅 변경 전까지 원하는
                # 상태로 보존한다. 늦게 도착한 실행 중/일시정지 응답은 아직 보내지 않은
                # 제어 요청의 확인으로 삼지 않는다.
                # 상태를 모를 때 요청한 전체 정지는 명시적인 새 시작 전까지 유지한다.
                self._controls.pop(letter)

    def _resend_controls(self):
        if self.hold_reason in ("REBOOT", "BOOT_UNKNOWN"):
            return
        for letter, (boot, ident) in self._controls.items():
            if boot == self.boot:
                self.outbox.append(control(letter, boot, ident))
