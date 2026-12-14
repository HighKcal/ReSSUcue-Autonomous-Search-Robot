"""목표를 확인한 직진 구간과 다음 180도 회전 시작을 연결한다.

핀은 차량의 회전 시작 위치를 뜻한다. 이 모듈은 지도 표시만 갱신하며 주행을 요청하지 않는다."""

from __future__ import annotations

import math
import time
from collections import OrderedDict, deque
from copy import deepcopy

_TEXT = {
    "waiting": "목표 확인 대기 · 기존 주행 계속",
    "map_unavailable": "목표 핀 대기 · 지도 원점 없음",
    "camera_unavailable": "목표 핀 대기 · 카메라 연결 없음",
    "context_changed": "지도/카메라 변경 · 이전 목표 예약과 핀 해제",
    "source_observed": "직진 중 분석 원본 기억 · YOLO 확인 대기",
    "reserved": "YOLO 목표 확인 · 기존 180° 회전 시작 시 차량 위치 표시 예정",
    "pinned": "목표 확인 후 180° 회전 시작 위치 표시 · 엔코더 추정",
    "no_target": "YOLO 결과에 설정한 목표 클래스 없음",
    "late_result": "목표 예약 생략 · 원본 직진 명령이 이미 끝나거나 회전 시작됨",
    "unassociated_frame": "목표 예약 생략 · 직진 중 확인한 원본 프레임 연결 없음",
    "old_stream": "목표 예약 생략 · 현재 카메라와 다른 원본 결과",
    "cancelled": "목표 예약 취소 · 새 직진 명령의 새 원본 확인 대기",
    "approach_changed": "직진 명령 변경 · 이전 목표 예약 해제",
    "other_motion": "후진/다른 동작 시작 · 이전 목표 예약 해제",
    "other_turn": "180° 이외 회전 · 이전 목표 예약 해제",
    "turn_without_confirmation": "180° 회전 시작 · 사전 YOLO 확인이 없어 핀 없음",
    "waiting_turn_start": "사전 목표 확인 유지 · 기존 180° 회전 시작 관측 대기",
    "turn_start_unobserved": "목표 핀 생략 · 180° 회전 시작 관측 없음",
    "invalid_position": "목표 핀 보류 · 유효한 엔코더 위치 관측 없음",
    "invalid_input": "목표 핀 보류 · 표시 입력 형식 미확인",
    "invalid_result": "목표 예약 생략 · YOLO 결과 형식 미확인",
}


def _number(value):
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


def _limit(value, default):
    return value if type(value) is int and 1 <= value <= 100000 else default


def _key(value, kind):
    """지도, 영상 연결, 개별 프레임마다 필요한 식별 항목의 수와 자료형을 검사한다."""
    size = 4 if kind == "frame" else 3
    if not isinstance(value, (list, tuple)) or len(value) != size:
        return None
    value = tuple(value)
    if kind == "map":
        valid = (
            isinstance(value[0], str)
            and bool(value[0])
            and all(type(v) is int and v >= 0 for v in value[1:])
        )
    else:
        valid = (
            all(type(v) is int and v >= 0 for v in value[:2])
            and isinstance(value[2], str)
            and bool(value[2])
            and (kind != "frame" or type(value[3]) is int and value[3] >= 0)
        )
    return value if valid else None


class DiscoveryPins:
    """직진 중 확인한 목표와 같은 이동 구간에 뒤따르는 회전 시작을 연결한다.

    영상 처리 속도는 주행 조건으로 사용하지 않는다. 부팅이나 영상 세션이
    달라지면 이전 후보를 이어 붙이지 않는다. 한 프레임은 한 번만 쓴다."""

    def __init__(self, settings, *, clock=time.monotonic):
        cfg = settings.get("discovery", {}) if isinstance(settings, dict) else {}
        cfg = cfg if isinstance(cfg, dict) else {}
        classes = cfg.get("target_classes", ["rescue_target"])
        self._classes = (
            frozenset(v for v in classes if isinstance(v, str) and v)
            if isinstance(classes, (list, tuple))
            else frozenset()
        )
        self._source_limit = _limit(cfg.get("source_limit"), 256)
        self._pins = deque(maxlen=_limit(cfg.get("pin_limit"), 500))
        self._sources = OrderedDict()
        self._foreign = deque(maxlen=self._source_limit)
        self._camera_watermarks = OrderedDict()
        self._row_tokens = deque(maxlen=64)
        self._map_key = self._stream_key = None
        self._latest_received = None
        self._command = self._approach = None
        self._generation = 0
        self._handled_turn = self._reservation = None
        self._blocked = False
        self._cancelled_command = None
        self._frame_watermark = self._result_watermark = -1
        self._suppressed = 0
        self._reason = "waiting"
        self._clock = clock  # 기존 호출 방식과 호환하기 위한 인수다. 서로 다른 장치의 시계를 맞추지 않는다.

    def _clear(self):
        self._pins.clear()
        self._sources.clear()
        self._foreign.clear()
        self._row_tokens.clear()
        self._latest_received = None
        self._command = self._approach = None
        self._generation = 0
        self._handled_turn = self._reservation = None
        self._blocked = False
        self._cancelled_command = None
        self._frame_watermark = self._result_watermark = -1
        self._suppressed = 0

    def cancel(self):
        """대기 중인 목표 후보만 폐기하고 이미 표시한 발견 기록은 보존한다."""
        self._cancelled_command = self._command
        self._blocked = True
        self._generation += 1
        self._approach = self._reservation = None
        self._sources.clear()
        self._reason = "cancelled"

    def _context(self, model, visual):
        """지도 원점과 영상 세션을 대조해 다른 주행의 결과가 섞이지 않게 한다."""
        map_key = _key(model.get("map_key"), "map")
        stream_key = _key(visual.get("stream_key"), "stream")
        if map_key != self._map_key or stream_key != self._stream_key:
            same_camera = stream_key is not None and stream_key == self._stream_key
            if self._stream_key is not None:
                self._camera_watermarks[self._stream_key] = (
                    self._frame_watermark,
                    self._result_watermark,
                )
                while len(self._camera_watermarks) > self._source_limit:
                    self._camera_watermarks.popitem(last=False)
            frame_watermark, result_watermark = self._camera_watermarks.get(stream_key, (-1, -1))
            self._clear()
            self._map_key, self._stream_key = map_key, stream_key
            self._frame_watermark, self._result_watermark = frame_watermark, result_watermark
            if same_camera:
                # 지도 원점을 바꿔도 화면에 남은 사진과 그 분석 결과는 이전 원점에서 얻은 것이다.
                # 같은 영상 연결에서 다음 프레임이 들어올 때까지 새 핀을 찍지 않는다.
                keys = [visual.get("frame_key")]
                source, yolo = visual.get("inference_source"), visual.get("yolo")
                if isinstance(source, dict):
                    keys.append(source.get("frame_key"))
                result = yolo.get("result") if isinstance(yolo, dict) else None
                if isinstance(result, dict):
                    keys.append(result.get("frame_key"))
                ids = [
                    key[3]
                    for raw in keys
                    if (key := _key(raw, "frame")) is not None and key[:3] == stream_key
                ]
                self._frame_watermark = max([frame_watermark, *ids])
                self._result_watermark = max(result_watermark, self._frame_watermark)
            self._reason = "context_changed"
        if map_key is None:
            self._reason = "map_unavailable"
            return False
        if stream_key is None:
            self._reason = "camera_unavailable"
            return False
        return True

    @staticmethod
    def _forward(row):
        return row["mode"] == "W" or row["mode"] in ("D", "J") and row["target"] > 0

    def _turn_pin(self, row):
        """서로 대응하는 확인 기록과 180도 회전 시작 위치만 차량 위치 핀으로 만든다."""
        reservation = self._reservation
        self._pins.append(
            {
                "x_mm": float(row["x_mm"]),
                "y_mm": float(row["y_mm"]),
                "heading_deg": float(row["heading_deg"]),
                "frame_key": list(reservation["frame_keys"][0]),
                "confirming_frame_keys": [list(key) for key in reservation["frame_keys"]],
                "confirming_frame_count": reservation["frame_count"],
                "confirming_frame_keys_truncated": reservation["frame_count"]
                > len(reservation["frame_keys"]),
                "map_key": list(self._map_key),
                "boot": row["boot"],
                "command_id": row["command_id"],
                "approach_command_id": reservation["confirmation_command_id"],
                "trigger_turn": {
                    "boot": row["boot"],
                    "command_id": row["command_id"],
                    "target_centideg": row["target"],
                    "requested_angle_deg": row["target"] / 100,
                    "reported_angle_centideg": row.get("angle")
                    if type(row.get("angle")) is int
                    else None,
                },
                "estimated": True,
                "target_coordinates": False,
                "meaning": "vehicle_position_at_confirmed_target_turn",
                "label": "목표 확인 후 180° 회전 당시 차량 위치 (엔코더 추정)",
                "confirmed_before_turn": True,
                "classes": sorted(reservation["classes"]),
                "confidence": reservation["confidence"],
                "detection_count": reservation["detection_count"],
                "position_basis": "기존 180° 회전 명령의 첫 유효 실행 관측 · 엔코더 추정 · 촬영 위치 아님",
            }
        )
        self._reason = "pinned"

    def _row(self, row):
        """한 상태 보고에서 전진, 취소, 회전 시작을 구별해 목표 핀을 남길 수 있는지 판단한다."""
        fields = ("boot", "epoch", "command_id", "target", "phase", "encoder_flags")
        if (
            any(type(row.get(key)) is not int for key in fields)
            or row["boot"] != self._map_key[2]
            or row["epoch"] != self._map_key[1]
            or row.get("mode") not in ("I", "W", "D", "A", "J", "T")
        ):
            self._approach = self._reservation = None
            self._generation += 1
            self._reason = "invalid_position"
            return
        command = (row["boot"], row["command_id"], row["mode"], row["target"])
        previous = self._command
        self._command = command
        if row.get("reason") == 5:  # 외부 정지 명령을 포함해 Uno가 취소를 보고한 경우다.
            self.cancel()
            return
        valid = (
            row.get("valid") is True
            and row["encoder_flags"] == 0
            and all(_number(row.get(field)) for field in ("x_mm", "y_mm", "heading_deg"))
        )
        if self._forward(row):
            if row["phase"] == 0 or row["encoder_flags"]:
                self.cancel()
            elif valid and row["phase"] in (1, 2, 3, 4):
                if self._blocked and command != self._cancelled_command:
                    # 취소 뒤에는 새 전진 명령의 실행을 확인해야 다시 표시할 수 있다.
                    # 이전 명령의 완료 보고가 늦게 도착해도 취소 상태는 유지한다.
                    if row["phase"] == 1:
                        self._blocked = False
                if not self._blocked:
                    self._approach = self._generation
            elif not valid:
                self._approach = None
            return  # 일시 정지, 정착, 정상 완료 중에는 이번 접근에서 확인한 목표를 기억한다.
        if row["mode"] == "I" and row["phase"] == 0 and valid and not self._blocked:
            self._approach = self._generation
            return  # 대기 중 목표를 확인해도 이 모듈은 주행 명령을 보내지 않는다.
        self._approach = None
        if previous != command:
            self._generation += 1
        if row["mode"] != "T":
            if self._reservation is not None:
                self._reason = "other_motion"
            self._reservation = None
            return
        if abs(row["target"]) != 18000:
            if self._reservation is not None:
                self._reason = "other_turn"
            self._reservation = None
            self._handled_turn = command
            return
        if self._handled_turn == command:
            return
        if row["phase"] == 1 and valid:
            if self._reservation is not None and not self._blocked:
                self._turn_pin(row)
            else:
                self._reason = "turn_without_confirmation"
            self._reservation = None
            self._handled_turn = command
        elif row["phase"] in (3, 4):
            if self._reservation is not None:
                self._reason = "turn_start_unobserved"
            self._reservation = None
            self._handled_turn = command
        elif self._reservation is not None:
            self._reason = "waiting_turn_start" if valid else "invalid_position"

    def _telemetry(self, timeline):
        """시간순으로 새 상태만 읽고 직진과 회전의 경계를 구분한다."""
        if not isinstance(timeline, (list, tuple)) or len(timeline) > 32:
            self.cancel()
            self._reason = "invalid_input"
            return
        for raw in timeline:
            if (
                not isinstance(raw, dict)
                or not _number(raw.get("received_mono"))
                or type(raw.get("device_ms")) is not int
            ):
                self.cancel()
                self._reason = "invalid_input"
                continue
            # 관측을 한 번씩 처리하기 위한 시각이다. 장치 간 시각 대조에 쓰지 않는다.
            token = (raw["received_mono"], raw["device_ms"], raw.get("command_id"), raw.get("phase"))
            if (
                token in self._row_tokens
                or self._latest_received is not None
                and raw["received_mono"] < self._latest_received
            ):
                continue
            self._row_tokens.append(token)
            self._latest_received = raw["received_mono"]
            self._row(raw)

    def _remember_frame(self, value):
        """원본 프레임 번호와 당시 지도 이력을 제한된 길이로 보존한다."""
        key = _key(value, "frame")
        if key is None or key[:3] != self._stream_key or key in self._sources:
            return
        if key[3] <= self._frame_watermark:
            return  # 이력에서 밀려난 예전 영상은 현재 전진 구간과 연결하지 않는다.
        self._frame_watermark = key[3]
        approach = (
            (self._approach, self._command[1])
            if self._approach is not None and not self._blocked
            else None
        )
        self._sources[key] = approach
        while len(self._sources) > self._source_limit:
            self._sources.popitem(last=False)
        if approach is not None and self._reservation is None:
            self._reason = "source_observed"

    def _result(self, raw):
        """결과가 늦게 도착해도 다음 회전의 근거로 넘기지 않는다."""
        if not isinstance(raw, dict):
            return
        key = _key(raw.get("frame_key"), "frame")
        if key is None:
            self._reason = "invalid_result"
            return
        if key[:3] != self._stream_key:
            if key not in self._foreign:
                self._foreign.append(key)
                self._suppressed += 1
                self._reason = "old_stream"
            return
        if key[3] <= self._result_watermark:
            return
        self._result_watermark = key[3]
        detections = raw.get("detections")
        if not isinstance(detections, (tuple, list)) or len(detections) > 100:
            self._reason = "invalid_result"
            return
        targets = []
        for item in detections:
            if (
                not isinstance(item, dict)
                or not isinstance(item.get("class_name"), str)
                or not _number(item.get("confidence"))
                or not 0 <= item["confidence"] <= 1
            ):
                self._reason = "invalid_result"
                return
            if item["class_name"] in self._classes:
                targets.append((item["class_name"], float(item["confidence"])))
        if not targets:
            if self._reservation is None:
                self._reason = "no_target"
            return
        approach = self._sources.get(key)
        if approach is None or self._approach is None or approach[0] != self._approach or self._blocked:
            self._suppressed += 1
            self._reason = "unassociated_frame" if key not in self._sources else "late_result"
            return
        if self._reservation is None:
            self._reservation = {
                "approach": approach[0],
                "confirmation_command_id": approach[1],
                "frame_keys": [],
                "frame_count": 0,
                "classes": set(),
                "confidence": 0.0,
                "detection_count": 0,
            }
        reservation = self._reservation
        if len(reservation["frame_keys"]) < self._source_limit:
            reservation["frame_keys"].append(key)
        reservation["frame_count"] += 1
        reservation["classes"].update(name for name, _ in targets)
        reservation["confidence"] = max(reservation["confidence"], *(score for _, score in targets))
        reservation["detection_count"] += len(targets)
        self._reason = "reserved"

    def _snapshot(self):
        return {
            "pins": deepcopy(list(self._pins)),
            "discovery_status": _TEXT[self._reason],
            "reason": self._reason,
            "pending_count": int(self._reservation is not None),
            "suppressed_count": self._suppressed,
        }

    def update(self, map_model, visual) -> dict:
        """지도와 영상의 복사본만 받아 갱신한다. 버튼, 명령 전송, 모터와는 독립적이다."""
        try:
            if not isinstance(map_model, dict) or not isinstance(visual, dict):
                self._reason = "invalid_input"
                return self._snapshot()
            if not self._context(map_model, visual):
                return self._snapshot()
            # 같은 화면 갱신 주기에 회전과 분석 결과가 모두 들어오면 먼저 기록된 회전 사건을 따른다.
            self._telemetry(map_model.get("timeline", []))
            source = visual.get("inference_source")
            if isinstance(source, dict):
                self._remember_frame(source.get("frame_key"))
            self._remember_frame(visual.get("frame_key"))
            yolo = visual.get("yolo")
            if isinstance(yolo, dict):
                self._result(yolo.get("result"))
        except (AttributeError, IndexError, KeyError, TypeError, ValueError, OverflowError):
            self.cancel()
            self._reason = "invalid_input"
        return self._snapshot()
