"""UC3M/11 직렬 계약. R32의 순이동과 G12의 전진 취득 앵커를 읽는다.

과거 R17/R25/R28/G8은 로그 해석용으로 읽을 수 있지만 이동 허가는
Client가 같은 부팅의 B,boot,UC3M,11 응답을 확인한 뒤 별도로 판단한다.
"""

import re
from dataclasses import dataclass

MAX_LINE = 512
UINT32 = 0xFFFFFFFF


class ProtocolError(ValueError):
    pass


@dataclass(frozen=True)
class Status:
    """한 명령의 보고다. 원시 누적 계수와 보정 방향을 적용한 순계수를 따로 보관한다."""

    # 부팅 번호와 명령 번호가 함께 같아야 같은 동작의 보고다.
    # 재부팅 뒤 우연히 명령 번호가 같아도 이전 진행량을 이어 붙이지 않는다.
    boot: int
    id: int
    mode: str
    phase: int
    reason: int
    # 직선 목표·진행량·남은 양은 밀리미터, 회전 목표·계산각·잔차는 0.01도다.
    # 직선은 양수가 전진, 음수가 후진이며 회전은 양수가 좌회전이다.
    target: int
    progress: int
    remaining: int
    angle: int
    residual: int
    # 원시 계수는 방향 없는 누적 취득 수라 역보정 때도 증가한다.
    # 정착 후 위치는 아래 순계수와 부호 있는 진행량으로 판단한다.
    left: int
    right: int
    ms: int
    pwm_left: int
    pwm_right: int
    encoder_flags: int
    balance_stage: int | None = None
    # 보정 전후의 순계수는 해당 명령의 진행 방향을 기준으로 기록한다.
    # 후진 명령의 순계수가 양수여도 차량 좌표로 바꿀 때는 후진 부호를 붙인다.
    before_left: int = 0
    before_right: int = 0
    net_left: int = 0
    net_right: int = 0
    balance_attempt: int = 0
    balance_wheel: int = 0
    balance_target: int = 0
    balance_outcome: int | None = None
    start_left: int = 0
    start_right: int = 0
    mid_balance: bool | None = None
    mid_count: int | None = None
    straight_trim: int | None = None
    straight_difference: int | None = None

    @property
    def terminal(self):
        return self.phase == 4

    @property
    def active(self):
        return self.phase in (1, 2, 3)


@dataclass(frozen=True)
class RangeSample:
    """초음파를 쏜 순간의 Uno 시각, 거리와 바퀴 위치다. 채널 0·1·2는 전방·좌·우다."""

    boot: int
    channel: int
    seq: int
    ms: int
    mm: int
    left: int
    right: int
    # 어떤 명령의 연속 전진 중 취득했는지 알려 주는 연결 정보다.
    # 이 번호가 0이면 거리 관측은 남겨도 전진 위치를 새로 추정하는 근거로 쓰지 않는다.
    anchor_id: int | None = None
    forward_epoch: int | None = None
    net_left: int | None = None
    net_right: int | None = None


@dataclass(frozen=True)
class Rejection:
    boot: int
    id: int
    code: str


@dataclass(frozen=True)
class Capability:
    boot: int
    name: str
    version: int


def crc16(body: bytes) -> int:
    crc = 0xFFFF
    for byte in body:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    return crc


def encode(body: str) -> bytes:
    try:
        data = body.encode("ascii")
    except UnicodeEncodeError as exc:
        raise ProtocolError("ASCII required") from exc
    if not data or any(x < 32 or x > 126 or x == 42 for x in data):
        raise ProtocolError("invalid body")
    if len(data) + 6 > MAX_LINE:
        raise ProtocolError("oversized frame")
    return data + f"*{crc16(data):04X}\n".encode("ascii")


def body_of(line: bytes) -> str:
    """끝의 CRC가 본문과 맞는 줄만 명령 또는 보고로 해석한다."""
    if len(line) > MAX_LINE:
        raise ProtocolError("oversized frame")
    line = line.removesuffix(b"\n").removesuffix(b"\r")
    if len(line) < 6 or line[-5:-4] != b"*":
        raise ProtocolError("missing checksum")
    body, suffix = line[:-5], line[-4:]
    if not re.fullmatch(rb"[0-9A-F]{4}", suffix):
        raise ProtocolError("invalid checksum field")
    if any(x < 32 or x > 126 or x == 42 for x in body):
        raise ProtocolError("invalid body")
    if crc16(body) != int(suffix, 16):
        raise ProtocolError("CRC mismatch")
    return body.decode("ascii")


def _number(text: str, low=-(1 << 63), high=(1 << 63) - 1) -> int:
    if not re.fullmatch(r"-?[0-9]+", text) or len(text) > 20:
        raise ProtocolError("invalid integer")
    value = int(text)
    if not low <= value <= high:
        raise ProtocolError("integer out of range")
    return value


def decode(line: bytes) -> Status | RangeSample | Rejection | Capability:
    """필드 개수와 숫자 범위를 확인해 상태·거리·판본·거절 응답으로 나눈다."""
    parts = body_of(line).split(",")
    if parts[0] == "B" and len(parts) == 4 and parts[2] == "UC3M":
        return Capability(_number(parts[1], 1, UINT32), parts[2], _number(parts[3], 1, UINT32))
    if parts[0] == "R" and len(parts) in (17, 25, 28, 32):
        _, boot, ident, mode, phase, reason, *tail = parts
        if mode not in ("I", "W", "D", "T", "A", "J"):
            raise ProtocolError("unknown mode")
        if len(parts) not in (28, 32) and (mode == "A") != (len(parts) == 25):
            raise ProtocolError("alignment status requires its complete net-count extension")
        if mode == "J" and len(parts) not in (28, 32):
            raise ProtocolError("manual jog requires complete net-count extension")
        numbers = [_number(x) for x in tail[:5]]
        counters = [_number(x, 0, UINT32) for x in tail[5:8]]
        pwm = [_number(x, -255, 255) for x in tail[8:10]]
        flags = _number(tail[10], 0, 255)
        extra = []
        if len(parts) >= 25:
            extra = [
                _number(tail[11], 0, 3),
                *[_number(x, -(1 << 31), (1 << 31) - 1) for x in tail[12:16]],
                _number(tail[16], 0, UINT32),
                _number(tail[17], 0, 2),
                _number(tail[18], 0, UINT32),
            ]
        if len(parts) >= 28:
            extra += [
                _number(tail[19], 0, 5),
                _number(tail[20], 0, UINT32),
                _number(tail[21], 0, UINT32),
            ]
        if len(parts) == 32:
            extra += [
                bool(_number(tail[22], 0, 1)),
                _number(tail[23], 0, UINT32),
                _number(tail[24], -(1 << 15), (1 << 15) - 1),
                _number(tail[25], -(1 << 31), (1 << 31) - 1),
            ]
        return Status(
            _number(boot, 0, UINT32),
            _number(ident, 0, UINT32),
            mode,
            _number(phase, 0, 4),
            _number(reason, 0, 9),
            *numbers,
            *counters,
            *pwm,
            flags,
            *extra,
        )
    if parts[0] == "G" and len(parts) in (8, 12):
        extra = (
            []
            if len(parts) == 8
            else [
                _number(parts[8], 0, UINT32),
                _number(parts[9], 0, UINT32),
                _number(parts[10], -(1 << 31), (1 << 31) - 1),
                _number(parts[11], -(1 << 31), (1 << 31) - 1),
            ]
        )
        return RangeSample(
            _number(parts[1], 0, UINT32),
            _number(parts[2], 0, 2),
            _number(parts[3], 0, 65535),
            _number(parts[4], 0, UINT32),
            _number(parts[5], -1, 65535),
            _number(parts[6], 0, UINT32),
            _number(parts[7], 0, UINT32),
            *extra,
        )
    if parts[0] == "E" and len(parts) == 4:
        if parts[3] not in {
            "BAD_FRAME",
            "BAD_COMMAND",
            "WRONG_BOOT",
            "BOOT_UNKNOWN",
            "BUSY",
            "STALE",
            "ID_CONFLICT",
        }:
            raise ProtocolError("unknown rejection")
        return Rejection(_number(parts[1], 0, UINT32), _number(parts[2], 0, UINT32), parts[3])
    raise ProtocolError("unknown frame shape")


def validate_move(boot: int, ident: int, mode: str, value: int) -> None:
    """이동 거리는 mm, 각도는 0.01도 단위다. 같은 숫자라도 모드별 허용 부호가 다르다."""
    if not (1 <= boot <= UINT32 and 1 <= ident <= UINT32):
        raise ProtocolError("nonzero boot/id required")
    if type(value) is not int or (mode == "W" and value != 0):
        raise ProtocolError("invalid target")
    if mode not in ("W", "D", "T", "A"):
        raise ProtocolError("invalid mode")
    if mode == "A" and not -1_000_000 <= value <= -1:
        raise ProtocolError("alignment requires a negative distance")
    if mode in ("D", "T") and not 0 < abs(value) <= (1_000_000 if mode == "D" else 36_000):
        raise ProtocolError("target out of range")


def command(boot: int, ident: int, mode: str, value: int) -> bytes:
    validate_move(boot, ident, mode, value)
    return encode(f"C,{boot},{ident},{mode},{value}")


def validate_manual(boot, ident, mode, value, ttl_ms):
    """지정한 기한이 지나면 자동으로 멈추는 수동 이동과 회전만 허용한다."""
    if (
        type(boot) is not int
        or type(ident) is not int
        or not 1 <= boot <= UINT32
        or not 1 <= ident <= UINT32
    ):
        raise ProtocolError("nonzero boot/id required")
    if type(ttl_ms) is not int or not 200 <= ttl_ms <= 2000:
        raise ProtocolError("manual lease must be 200..2000 ms")
    if mode == "J":
        if type(value) is not int or value not in (-1, 1):
            raise ProtocolError("jog direction must be -1 or +1")
    elif mode == "T":
        validate_move(boot, ident, mode, value)
    else:
        raise ProtocolError("manual mode must be J or T")


def manual_command(boot, ident, mode, value, ttl_ms):
    validate_manual(boot, ident, mode, value, ttl_ms)
    return encode(f"M,{boot},{ident},{mode},{value},{ttl_ms}")


def manual_keepalive(boot, ident, sequence):
    """이미 수락한 수동 동작의 입력 유지만 알린다. 새 이동을 예약하는 명령이 아니다."""
    if (
        type(boot) is not int
        or type(ident) is not int
        or type(sequence) is not int
        or not 1 <= boot <= UINT32
        or not 1 <= ident <= UINT32
        or not 1 <= sequence <= UINT32
    ):
        raise ProtocolError("invalid manual renewal identity/sequence")
    return encode(f"K,{boot},{ident},{sequence}")


def control(letter: str, boot: int, ident: int) -> bytes:
    """정지·계획 정지·일시정지·재개 요청을 해당 명령에 묶는다. 전체 정지는 번호 0도 허용한다."""
    if letter not in ("S", "P", "U", "V") or not 1 <= boot <= UINT32 or not 0 <= ident <= UINT32:
        raise ProtocolError("invalid control")
    if letter != "S" and ident == 0:
        raise ProtocolError("exact id required")
    return encode(f"{letter},{boot},{ident}")


def query() -> bytes:
    return encode("Q")


class LineDecoder:
    """조각난 줄과 연속된 줄을 처리한다. 너무 긴 줄은 끝까지 버려 뒷부분의 오해를 막는다."""

    def __init__(self):
        self.buffer = bytearray()
        self.discarding = False
        self.errors = 0

    def reset(self):
        self.buffer.clear()
        self.discarding = False

    def feed(self, data: bytes):
        messages = []
        for byte in data:
            if byte == 10:
                if not self.discarding and self.buffer:
                    try:
                        messages.append(decode(bytes(self.buffer) + b"\n"))
                    except ProtocolError:
                        self.errors += 1
                self.reset()
            elif not self.discarding:
                self.buffer.append(byte)
                if len(self.buffer) >= MAX_LINE:
                    self.errors += 1
                    self.buffer.clear()
                    self.discarding = True
        return messages
