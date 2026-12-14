"""영상과 검출 결과의 원본, 연결 세대, 세션을 대조해 표시할 프레임을 고른다."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np


@dataclass(frozen=True)
class ViewportSelection:
    """같은 원본의 영상과 검출 결과를 한 묶음으로 표시하기 위한 참조다."""

    image: Any
    key: tuple
    kind: str  # 분석 화면, 실시간 영상, 빈 화면 중 하나를 고른다.
    age_seconds: float | None = None
    result: dict | None = None


def _age(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        return float(value) if math.isfinite(value) and value >= 0 else None
    except OverflowError:
        return None


def _identity(value, length):
    if not isinstance(value, (tuple, list)) or len(value) != length:
        return None
    if (
        type(value[0]) is not int
        or value[0] < 0
        or type(value[1]) is not int
        or value[1] < 0
        or not isinstance(value[2], str)
        or not value[2]
    ):
        return None
    if length == 4 and (type(value[3]) is not int or value[3] < 0):
        return None
    return tuple(value)


def _image(value):
    return (
        isinstance(value, np.ndarray)
        and value.dtype == np.uint8
        and value.ndim == 3
        and value.shape[2] == 3
        and value.shape[0] > 0
        and value.shape[1] > 0
    )


def _metadata_matches(result, key):
    """분석 결과에 기록된 연결 회차, 촬영 세션, 프레임 번호가 원본과 일치해야 한다."""
    metadata = result.get("metadata")
    if metadata is None:
        return True
    if not isinstance(metadata, dict):
        return False
    for field, expected in (
        ("connection_generation", key[0]),
        ("connection_epoch", key[1]),
        ("session_id", key[2]),
        ("frame_id", key[3]),
    ):
        if field in metadata and (
            type(metadata[field]) is not type(expected) or metadata[field] != expected
        ):
            return False
    return True


def _completion_marker(yolo, result, image):
    markers = []
    for source_name, source in (("yolo", yolo), ("result", result)):
        for name in ("generation", "yolo_generation", "model_generation", "result_generation"):
            value = source.get(name)
            if type(value) in (int, str):
                markers.append((source_name, name, value))
    info = result.get("model_info")
    if not isinstance(info, dict):
        info = yolo.get("model_info")
    if isinstance(info, dict):
        for name in ("model_sha256", "model_path", "actual_device"):
            value = info.get(name)
            if isinstance(value, str):
                markers.append(("model", name, value))
    # 결과마다 번호가 붙지 않는 경우가 있다. 같은 원본을 다시 분석한 결과도
    # 표시용 이미지 배열이 새로 만들어졌는지 확인하면 구별할 수 있다.
    return tuple(markers), id(image)


def select_viewport(visual, max_result_age_seconds=0.75) -> ViewportSelection:
    """같은 세션의 분석 결과가 신선할 때만 해당 원본에 그린 상자를 표시한다.

    결과가 늦으면 최신 원본으로 돌아간다. 현재 영상까지 끊기면 대기 화면을 선택한다."""
    empty = ViewportSelection(None, ("empty",), "empty")
    if (
        not isinstance(visual, dict)
        or visual.get("connected") is not True
        or visual.get("state") != "streaming"
    ):
        return empty
    stream = _identity(visual.get("stream_key"), 3)
    current_key = _identity(visual.get("frame_key"), 4)
    frame = visual.get("frame")
    if stream is None or current_key is None or current_key[:3] != stream or frame is None:
        return empty
    try:
        raw, frame_key, live_age = frame.bgr, tuple(frame.key), _age(frame.age())
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return empty
    if frame_key != current_key[1:] or not _image(raw) or live_age is None:
        return empty

    live = ViewportSelection(raw, ("live", current_key), "live", live_age)
    yolo = visual.get("yolo")
    budget = _age(max_result_age_seconds)
    if (
        not isinstance(yolo, dict)
        or yolo.get("enabled") is not True
        or yolo.get("loaded") is not True
        or yolo.get("error")
        or budget is None
    ):
        return live
    result = yolo.get("result")
    if not isinstance(result, dict) or result.get("stale") is not False:
        return live
    source_key = _identity(result.get("frame_key"), 4)
    age = _age(result.get("age_seconds"))
    annotated = result.get("annotated")
    if (
        source_key is None
        or source_key[:3] != stream
        or source_key[3] > current_key[3]
        or age is None
        or age > budget
        or not _image(annotated)
        or not _metadata_matches(result, source_key)
    ):
        return live
    source_raw = result.get("raw")
    if source_raw is not None and (not _image(source_raw) or source_raw.shape != annotated.shape):
        return live
    key = ("analysis", source_key, _completion_marker(yolo, result, annotated))
    return ViewportSelection(annotated, key, "analysis", age, result)
