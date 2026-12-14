"""두 바퀴의 이동량과 초음파 관측을 합쳐 차의 경로와 벽 후보를 그린다.

회전각과 위치는 엔코더 추정값이다. 재부팅 직전과 직후의 좌표를 잇지 않는다."""

import math
import time
from collections import deque
from dataclasses import dataclass
from uuid import uuid4

_MASK = 0xFFFFFFFF
_CHANNELS = ("front", "left", "right")
_ESTIMATE = "엔코더 추정 지도 · 실제 위치/차체 각도 및 미끄러짐 미검증"
# Uno는 펄스를 누적한 뒤 인터럽트 처리량이 한도를 넘으면 하위 두 비트에 기록한다.
# 이 기록은 재부팅 전까지 남으므로 보고할 때마다 새 누락이 생겼다고 볼 수 없다.
# 알 수 없는 비트가 켜지면 위치를 확정하지 않는다.
_LATCHED_IRQ_FLAGS = 0x03


def _delta(new, old):
    return (new - old) & _MASK


def _positive(value, name):
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        or value <= 0
    ):
        raise ValueError(f"{name} must be a finite positive number")
    return float(value)


@dataclass
class _Observation:
    status: object
    received: float
    x: float
    y: float
    heading: float
    epoch: int
    valid: bool


class TelemetryMap:
    """누적 계수, 명령별 순펄스와 Uno 시각을 모아 주행 궤적을 추정한다.

    회전, 후보정, 재연결 중에는 원시 펄스의 방향을 알 수 없는 구간이 생긴다.
    이때 임의 방향으로 벽을 만들지 않는다. 이 지도는 화면에 보여 주는 용도다."""

    def __init__(self, settings: dict, *, clock=time.monotonic):
        cfg = settings.get("mapping", {})
        motion = settings.get("motion", {})
        nav = settings.get("navigation", {})
        edge = nav.get("mm_per_edge", motion.get("um_per_edge", 0) / 1000)
        self.mm_per_edge = _positive(edge, "mm_per_edge")
        self.track_mm = _positive(motion.get("track_mm", nav.get("track_mm", 0)), "track_mm")
        self.range_stale_s = _positive(cfg.get("range_stale_s", 1), "range_stale_s")
        self.max_gap_s = _positive(cfg.get("max_status_gap_s", 1), "max_status_gap_s")
        self.max_speed = _positive(cfg.get("max_wheel_speed_mm_s", 2000), "max_wheel_speed_mm_s")
        self.sensor_offset = float(cfg.get("sensor_offset_mm", nav.get("sensor_offset_mm", 0)))
        # 정면 거리의 시작점도 ㄱ·ㅜ 위치 계산과 같은 센서 면이다.
        # 실제 장착값을 비워 둔 경우 지도에서는 차축을 임시 원점으로 삼는다.
        front = nav.get("front_geometry", {}).get("front_sensor_offset_mm")
        self.front_offset = float(
            cfg.get(
                "front_sensor_offset_mm", front if front is not None else cfg.get("sensor_offset_mm", 0)
            )
        )
        self.sensor_lateral = float(cfg.get("sensor_lateral_offset_mm", 0))
        if not all(map(math.isfinite, (self.sensor_offset, self.front_offset, self.sensor_lateral))):
            raise ValueError("sensor offsets must be finite")

        def cap(name, default):
            value = cfg.get(name, default)
            if type(value) is not int or not 2 <= value <= 100000:
                raise ValueError(f"{name} must be an integer between 2 and 100000")
            return value

        self._path = deque(maxlen=cap("path_limit", 3000))
        self._walls = deque(maxlen=cap("wall_limit", 5000))
        self._history = deque(maxlen=32)
        self._pending = deque(maxlen=32)
        self._ranges = {}
        self._rays = {}
        self._clock = clock
        self._map_id = uuid4().hex
        self._last = None
        self._retired_boots = set()
        self._epoch = 0
        self._epoch_start_mono = None
        self._x = self._y = self._heading = self._distance = self._travelled = 0.0
        self._valid = False
        self._warning = "첫 상태 대기 · " + _ESTIMATE

    @staticmethod
    def _key(status):
        return status.boot, status.id, status.mode, status.target

    @staticmethod
    def _linear(status):
        return status.mode in ("W", "D", "A", "J")

    @staticmethod
    def _r28(status):
        return getattr(status, "balance_outcome", None) is not None

    @staticmethod
    def _encoder_interval_unknown(previous, status):
        flags = previous.encoder_flags | status.encoder_flags
        return bool(flags & ~_LATCHED_IRQ_FLAGS or previous.encoder_flags != status.encoder_flags)

    def _anchor(self, status, now, warning):
        self._epoch += 1
        self._epoch_start_mono = now
        self._x = self._y = self._heading = self._distance = self._travelled = 0.0
        self._valid = False
        self._path.clear()
        self._walls.clear()
        self._history.clear()
        self._pending.clear()
        self._ranges.clear()
        self._rays.clear()
        self._path.append([0.0, 0.0])
        self._warning = warning + " · 새 로컬 원점 · " + _ESTIMATE
        self._last = _Observation(status, now, 0.0, 0.0, 0.0, self._epoch, False)
        self._history.append(self._last)

    def _wheel_step(self, x, y, heading, left_edges, right_edges):
        """연속 두 보고 사이의 바퀴별 이동을 구한다. 부호를 알 수 없는 구간은 추정에서 제외한다."""
        left = left_edges * self.mm_per_edge
        right = right_edges * self.mm_per_edge
        angle = (right - left) / self.track_mm
        distance = (left + right) / 2
        scale = math.sin(angle / 2) / (angle / 2) if abs(angle) > 1e-12 else 1.0
        mid = math.radians(heading) + angle / 2
        return (
            x + distance * scale * math.cos(mid),
            y + distance * scale * math.sin(mid),
            heading + math.degrees(angle),
        )

    def _step(self, previous, status, new_command=False):
        """직전 상태에서 변한 좌우 바퀴 이동량을 부호와 함께 계산한다. 방향이 불명확하면 보류한다."""
        if self._linear(status):
            if not self._r28(status) or (not new_command and not self._r28(previous)):
                return None
            sign = -1 if status.mode in ("D", "A", "J") and status.target < 0 else 1
            old_left = 0 if new_command else previous.net_left
            old_right = 0 if new_command else previous.net_right
            return sign * (status.net_left - old_left), sign * (status.net_right - old_right)
        return (0, 0)

    def feed_status(self, status):
        """새 상태를 위치와 방향으로 적분한다. 부팅 번호가 바뀌면 이전 지도를 이어 그리지 않는다."""
        now = self._clock()
        if self._last is None:
            self._anchor(status, now, "첫 보고를 기준으로 연결 이전 이동 제외")
            return
        previous = self._last.status
        if status.boot != previous.boot:
            if status.boot in self._retired_boots:
                return  # 이미 버린 부팅 회차에서 늦게 도착한 자료다.
            self._retired_boots.add(previous.boot)
            # 지난 회차의 지연 보고만 걸러 내면 되므로 보관하는 회차 수도 제한한다.
            if len(self._retired_boots) > 64:
                self._retired_boots = {previous.boot}
            self._anchor(status, now, "Uno 재부팅: 이전 위치와 방향 연결 불가")
            return
        elapsed_ms = _delta(status.ms, previous.ms)
        if elapsed_ms >= 0x80000000:
            return  # 시계가 한 바퀴 돌기 전에 보낸 자료를 포함해 오래된 보고는 버린다.
        if elapsed_ms == 0:
            return  # 같은 시각의 상태를 두 번 받아도 이동 경로에는 한 번만 더한다.
        if now - self._last.received > self.max_gap_s or elapsed_ms > self.max_gap_s * 1000:
            self._anchor(status, now, "상태 관측 공백: 누락 구간의 이동 제외")
            return
        if self._encoder_interval_unknown(previous, status):
            self._anchor(status, now, "엔코더 진단 변화/미확인 비트: 해당 구간 이동 제외")
            return
        raw = (_delta(status.left, previous.left), _delta(status.right, previous.right))
        # 펄스 한 개의 분해능만 허용한다. 재연결을 이유로 큰 이동을 그대로 인정하지 않는다.
        allowed = self.max_speed * elapsed_ms / 1000 / self.mm_per_edge + 1
        if max(raw) > allowed:
            self._anchor(status, now, "엔코더 급증: 관측 구간 이동 제외")
            return
        new_command = self._key(status) != self._key(previous)
        if new_command and (
            previous.phase not in (0, 4)
            or not self._r28(status)
            or (status.start_left, status.start_right) != (previous.left, previous.right)
        ):
            self._anchor(status, now, "명령 전환 구간의 이동 근거 부족")
            return
        if not new_command and previous.phase in (0, 4) and any(raw):
            self._anchor(status, now, "완료/대기 중 외부 펄스: 이동 방향 미확인")
            return
        step = self._step(previous, status, new_command)
        if step is None:
            self._anchor(status, now, "R28 순이동 정보 없음")
            return
        if self._linear(status):
            # 역방향 보정으로 순이동이 줄어도 그 변화량은 두 시점 사이의 원시 펄스 수 이내여야 한다.
            if any(abs(n) > count for n, count in zip(step, raw)):
                self._anchor(status, now, "순이동과 원시 엔코더 불일치")
                return
            self._x, self._y, self._heading = self._wheel_step(self._x, self._y, self._heading, *step)
            signed_distance = sum(step) * self.mm_per_edge / 2
            self._distance += signed_distance
            self._travelled += abs(signed_distance)
        elif status.mode == "T":
            old_angle = 0 if new_command else previous.angle
            self._heading += (status.angle - old_angle) / 100
        elif any(raw):
            self._anchor(status, now, "대기 중 이동 방향 미확인")
            return
        self._valid = True
        point = [self._x, self._y]
        if not self._path or point != self._path[-1]:
            self._path.append(point)
        self._last = _Observation(status, now, self._x, self._y, self._heading, self._epoch, True)
        self._history.append(self._last)
        self._flush_ranges(now)

    def feed_range(self, sample):
        """거리 응답 시점과 초음파 발사 시점의 차이를 반영해 지도 투영을 준비한다."""
        if sample.channel not in (0, 1, 2):
            return
        now = self._clock()
        if self._last is None or sample.boot != self._last.status.boot:
            return
        channel = _CHANNELS[sample.channel]
        old = self._ranges.get(channel)
        if old is not None:
            advance = (sample.seq - old["sample"].seq) & 0xFFFF
            if not 0 < advance < 0x8000:
                return
        lag = _delta(self._last.status.ms, sample.ms)
        device_age = lag / 1000 if lag < 0x80000000 else 0.0
        record = {"sample": sample, "received": now, "device_age": device_age, "mapped": False}
        self._ranges[channel] = record
        self._rays.pop(channel, None)
        if sample.mm > 0 and device_age <= self.range_stale_s:
            self._pending.append(record)
            self._flush_ranges(now)

    def _range_pose(self, sample, low, high):
        """초음파를 쏜 순간의 차량 위치를 앞뒤 상태 사이에서 찾는다."""
        a, b = low.status, high.status
        span = _delta(b.ms, a.ms)
        at = _delta(sample.ms, a.ms)
        if not span or at > span or low.epoch != high.epoch:
            return None
        if not low.valid or not high.valid or self._key(a) != self._key(b):
            return None
        # 동작 단계가 바뀐 구간에서는 원시 펄스만으로 바퀴 방향을 결정할 수 없다.
        signature = lambda s: (s.phase, s.balance_stage, s.balance_attempt, s.balance_wheel)
        if signature(a) != signature(b) or self._encoder_interval_unknown(a, b):
            return None
        raw = (_delta(b.left, a.left), _delta(b.right, a.right))
        at_raw = (_delta(sample.left, a.left), _delta(sample.right, a.right))
        if any(part > whole for part, whole in zip(at_raw, raw)):
            return None
        if self._linear(b):
            step = self._step(a, b)
            # 바퀴가 돌아선 구간은 순이동보다 원시 계수가 크다. 이때의 초음파 관측은 지도에 찍지 않는다.
            if step is None or any(abs(n) != count for n, count in zip(step, raw)):
                return None
            signed = tuple(
                part * (1 if total > 0 else -1 if total < 0 else 0) for part, total in zip(at_raw, step)
            )
            return self._wheel_step(low.x, low.y, low.heading, *signed)
        if b.mode == "T":
            angle = (b.angle - a.angle) / 100
            expected = math.degrees(sum(raw) * self.mm_per_edge / self.track_mm)
            if abs(abs(angle) - expected) > 0.05:
                return None  # 이 구간에 방향 전환이나 한쪽 바퀴 보정이 있었을 수 있다.
            fraction = sum(at_raw) / sum(raw) if any(raw) else 0.0
            return low.x, low.y, low.heading + angle * fraction
        return (low.x, low.y, low.heading) if not any(raw) else None

    def _flush_ranges(self, now):
        """취득 시각에 대응하는 위치가 확인된 센서 표본을 지도에 반영한다."""
        pending = deque(maxlen=32)
        for record in self._pending:
            sample = record["sample"]
            if now - record["received"] + record["device_age"] > self.range_stale_s:
                continue
            for low, high in zip(self._history, list(self._history)[1:]):
                pose = self._range_pose(sample, low, high)
                if pose is None:
                    continue
                x, y, heading = pose
                radians = math.radians(heading)
                channel = _CHANNELS[sample.channel]
                side = (0, 1, -1)[sample.channel]
                offset = self.sensor_offset if side else self.front_offset
                origin = [
                    x + offset * math.cos(radians) - side * self.sensor_lateral * math.sin(radians),
                    y + offset * math.sin(radians) + side * self.sensor_lateral * math.cos(radians),
                ]
                beam = radians + side * math.pi / 2
                endpoint = [
                    origin[0] + sample.mm * math.cos(beam),
                    origin[1] + sample.mm * math.sin(beam),
                ]
                self._walls.append([*endpoint, channel])
                record["mapped"] = True
                if self._ranges.get(channel) is record:
                    self._rays[channel] = {
                        "from": origin,
                        "to": endpoint,
                        "channel": channel,
                        "mm": sample.mm,
                    }
                break
            else:
                pending.append(record)
        self._pending = pending

    def snapshot(self) -> dict:
        """화면이 쓰는 좌표, 경로, 벽 점, 최근 센서값과 시간 이력을 복사해 내보낸다."""
        now = self._clock()
        ranges = {}
        for channel in _CHANNELS:
            record = self._ranges.get(channel)
            if record is None:
                ranges[channel] = {
                    "mm": None,
                    "age_s": None,
                    "valid": False,
                    "mapped": False,
                    "seq": None,
                }
            else:
                sample = record["sample"]
                age = max(0.0, now - record["received"] + record["device_age"])
                ranges[channel] = {
                    "mm": sample.mm,
                    "age_s": age,
                    "valid": sample.mm > 0 and age <= self.range_stale_s,
                    "mapped": record["mapped"],
                    "seq": sample.seq,
                }
        fresh = self._last is not None and now - self._last.received <= self.max_gap_s
        warning = self._warning if fresh else "상태 수신 지연 · " + self._warning
        flags = self._last.status.encoder_flags if self._last else 0
        diagnostics = {
            "flags": flags,
            "latched_irq_history": bool(flags & _LATCHED_IRQ_FLAGS),
            "unknown_bits": flags & ~_LATCHED_IRQ_FLAGS,
        }
        if flags:
            warning = f"엔코더 진단 이력 {flags} · 정확도 미확인 추정 표시 · " + warning
        timeline = []
        for observation in self._history:
            status = observation.status
            timeline.append(
                {
                    "received_mono": observation.received,
                    "device_ms": status.ms,
                    "boot": status.boot,
                    "command_id": status.id,
                    "reason": status.reason,
                    "angle": status.angle,
                    "mode": status.mode,
                    "target": status.target,
                    "phase": status.phase,
                    "balance_stage": status.balance_stage,
                    "balance_attempt": status.balance_attempt,
                    "balance_wheel": status.balance_wheel,
                    "encoder_flags": status.encoder_flags,
                    "valid": observation.valid,
                    "epoch": observation.epoch,
                    "x_mm": observation.x,
                    "y_mm": observation.y,
                    "heading_deg": observation.heading,
                    "net_left": status.net_left,
                    "net_right": status.net_right,
                    "left": status.left,
                    "right": status.right,
                }
            )
        return {
            "pose": {
                "x_mm": self._x,
                "y_mm": self._y,
                "heading_deg": self._heading,
                "valid": self._valid and fresh,
                "epoch": self._epoch,
            },
            "map_key": (self._map_id, self._epoch, self._last.status.boot if self._last else 0),
            "epoch_start_mono": self._epoch_start_mono,
            "timeline": timeline,
            "path": [list(point) for point in self._path],
            "walls": [list(point) for point in self._walls],
            "rays": [
                {**ray, "from": list(ray["from"]), "to": list(ray["to"])}
                for channel, ray in self._rays.items()
                if ranges[channel]["valid"]
            ],
            "ranges": ranges,
            "warning": warning,
            "encoder_diagnostics": diagnostics,
            "distance_mm": self._distance,
            "travelled_mm": self._travelled,
        }
