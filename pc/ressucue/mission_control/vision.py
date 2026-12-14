"""카메라 수신과 YOLO 추론을 분리해 최신 영상을 화면에 공급한다.

화면 스레드는 네트워크, 모델 로드, 추론 완료를 기다리지 않는다. 추론이 지연되면
해당 원본의 정보만 지도에 전달하고 최신 영상에 오래된 검출 상자를 합성하지 않는다."""

from __future__ import annotations

import socket
import threading
import time
from collections import deque
from copy import deepcopy

from ..live_yolo import LiveYoloManager
from ..stream_client import Frame, StreamClient


def _readonly(array):
    result = array.copy()
    result.setflags(write=False)
    return result


def _frame_snapshot(frame):
    return Frame(
        deepcopy(frame.header),
        _readonly(frame.bgr),
        frame.epoch,
        frame.received_mono,
        frame.age_at_receive,
        frame.received_utc,
    )


class VisionController:
    """카메라 수신, 표시, 추론의 수명을 분리한다.

    영상 연결 세대, 수신기 세대, Pi 세션, 프레임 번호를 함께 사용한다.
    수신 FPS는 복원한 영상 수다. 프레임 나이는 장치 사이의 전체 지연과 다르다.
    모델을 불러오지 못해도 주행과 카메라 연결을 유지한다."""

    def __init__(self, config: dict):
        config = deepcopy(config)
        self._config = config.get("vision", config)
        self._yolo_config = deepcopy(config.get("yolo", self._config.get("yolo", {})))
        self._stale = float(self._config.get("stale", 1.5))
        self._condition = threading.Condition()
        self._generation = 0
        self._desired = None
        self._client = None
        self._closed = False
        self._state, self._detail = "disconnected", "영상 연결 안 됨"
        self._stream_thread = threading.Thread(
            target=self._stream_lifecycle, name="mission-video-lifecycle", daemon=True
        )
        self._stream_thread.start()
        self._session = None
        self._frame = self._frame_key = None
        self._rate_samples = deque(maxlen=120)
        self._yolo_generation = 0
        self._enabled = False
        self._manager = None
        self._retiring = None
        self._loaded = False
        self._model_info = None
        self._yolo_error = None
        self._yolo_detail = "YOLO 꺼짐"
        self._pending = None
        self._last_submitted = None
        self._result = None

    def connect(self, host, port=8765):
        """원하는 영상 주소를 교체한다. 이름 조회와 이전 연결 정리는 화면 밖에서 수행한다."""
        if self._closed:
            return
        host = str(host).strip()
        try:
            valid_port = not isinstance(port, bool) and 1 <= int(port) <= 65535
        except (TypeError, ValueError, OverflowError):
            valid_port = False
        if not host or not valid_port:
            self.disconnect()
            self._state, self._detail = "error", "영상 주소와 포트를 확인하세요"
            return
        with self._condition:
            self._generation += 1
            self._desired = (self._generation, host, int(port))
            self._client = None
            self._state, self._detail = "resolving", f"{host}:{port} 영상 주소 확인 중"
            self._condition.notify_all()
        self._invalidate_stream()

    def disconnect(self):
        """이전 영상과 추론 결과를 즉시 무효화하고 연결을 정리한다."""
        with self._condition:
            self._generation += 1
            self._desired = self._client = None
            self._state, self._detail = "disconnected", "영상 연결 해제"
            self._condition.notify_all()
        self._invalidate_stream()

    def _invalidate_stream(self):
        self._session = None
        self._frame = self._frame_key = None
        self._rate_samples.clear()
        self._yolo_generation += 1
        self._result = None
        self._last_submitted = None
        # 작업자가 처리 중인 한 건까지만 두고 이전 요청의 식별자는 폐기한다.

    @staticmethod
    def _stop_stream(client):
        if client is not None:
            try:
                client.stop()
            finally:
                client.join(timeout=3)

    def _stream_lifecycle(self):
        """연결 세대가 달라지면 이전 클라이언트를 정리한 후 새 영상 수신기를 만든다."""
        active = None
        handled = -1
        try:
            while True:
                with self._condition:
                    self._condition.wait_for(lambda: self._closed or handled != self._generation)
                    target, handled = self._desired, self._generation
                    closed = self._closed
                self._stop_stream(active)
                active = None
                if closed:
                    return
                if target is None:
                    continue
                generation, host, port = target
                try:
                    answers = socket.getaddrinfo(host, port, socket.AF_INET, socket.SOCK_STREAM)
                    address = answers[0][4][0]
                    with self._condition:
                        if self._closed or self._generation != generation:
                            continue
                    active = StreamClient(
                        address,
                        port,
                        timeout=float(self._config.get("timeout", 2)),
                        retry=float(self._config.get("retry", 1)),
                        stale=self._stale,
                    )
                    with self._condition:
                        if self._closed or self._generation != generation:
                            continue
                        active.start()
                        self._client = active
                except Exception as exc:
                    with self._condition:
                        if not self._closed and self._generation == generation:
                            self._state, self._detail = "error", f"영상 연결 실패: {exc}"
        finally:
            self._stop_stream(active)

    def _retire_manager(self):
        """이전 추론 작업자의 종료를 따로 처리해 키 입력과 주행을 지연시키지 않는다."""
        manager, self._manager = self._manager, None
        self._loaded = False
        self._model_info = None
        self._pending = None
        if manager is not None:
            # 기존 작업자 정리가 끝나기 전에는 새 추론 작업자를 만들지 않는다.
            self._retiring = threading.Thread(
                target=manager.close, name="mission-yolo-cleanup", daemon=True
            )
            self._retiring.start()

    def set_yolo(self, enabled: bool, model_path=None, input_size=None, conf=None):
        """사용자가 켜거나 모델을 바꿀 때만 추론 세대를 변경한다."""
        if self._closed:
            return
        self._yolo_generation += 1
        self._retire_manager()
        self._result = self._last_submitted = None
        self._yolo_error = None
        self._enabled = bool(enabled)
        for key, value in (("model_path", model_path), ("input_size", input_size), ("conf", conf)):
            if value is not None:
                self._yolo_config[key] = value
        self._yolo_detail = "YOLO 시작 대기" if enabled else "YOLO 꺼짐"
        if enabled and not self._yolo_config.get("model_path"):
            self._fail_yolo("로컬 YOLO 모델 파일이나 모델 폴더를 선택하세요")

    def _fail_yolo(self, error):
        self._yolo_error = str(error)
        self._yolo_detail = "YOLO 오류 · 다시 시작 가능"
        self._result = None
        self._retire_manager()

    def _settings(self):
        values = self._yolo_config
        return dict(
            model_path=values["model_path"],
            input_size=values.get("input_size", 640),
            conf=values.get("conf", 0.25),
            iou=values.get("iou", 0.45),
            threads=values.get("threads", 2),
        )

    def _poll_yolo(self, fresh):
        """결과의 원본을 먼저 대조한다. 작업자가 바쁠 때는 프레임을 추가로 쌓지 않는다."""
        if not self._enabled or self._yolo_error or self._closed:
            return
        try:
            if self._manager is None:
                if self._retiring is not None and self._retiring.is_alive():
                    self._yolo_detail = "이전 YOLO 종료 대기"
                    return
                self._manager = LiveYoloManager(self._yolo_config.get("python_executable"))
            manager = self._manager
            completion = manager.poll()
            if completion is not None:
                pending, self._pending = self._pending, None
                # 제출한 작업의 식별자와 현재 연결 회차가 모두 맞아야 결과를 채택한다.
                if (
                    pending is not None
                    and completion.get("token") == pending["token"]
                    and (
                        completion.get("kind") == "load"
                        or pending["token"]["generation"] == self._yolo_generation
                    )
                ):
                    if not completion.get("ok"):
                        self._fail_yolo(completion.get("error", "YOLO 작업 실패"))
                        return
                    self._model_info = deepcopy(completion.get("model_info", {}))
                    if completion.get("kind") == "load":
                        self._loaded = True
                        self._yolo_detail = "YOLO 준비 · 새 영상 대기"
                    else:
                        source = pending["frame"]
                        self._result = dict(
                            raw=_readonly(completion["raw"]),
                            annotated=_readonly(completion["boxes"]),
                            detections=deepcopy(completion["detections"]),
                            metadata=deepcopy(completion["metadata"]),
                            model_info=deepcopy(completion.get("model_info", {})),
                            frame_key=pending["frame_key"],
                            inference_ms=completion.get("inference_seconds", 0) * 1000,
                            total_ms=completion.get("total_seconds", 0) * 1000,
                            source_frame=source,
                        )
                        self._yolo_detail = "YOLO 결과 · 원본 프레임 기준"
            if manager.busy:
                return
            if not self._loaded:
                token = {"generation": self._yolo_generation, "kind": "load"}
                settings = self._settings()
                model_path = settings.pop("model_path")
                if manager.load(model_path, token, **settings):
                    self._pending = {"token": token}
                    self._yolo_detail = "YOLO 모델 읽는 중"
            elif fresh and self._frame_key != self._last_submitted:
                token = {
                    "generation": self._yolo_generation,
                    "frame_key": list(self._frame_key),
                    "kind": "infer",
                }
                metadata = self._frame.selection_metadata()
                metadata["connection_generation"] = self._generation
                if manager.submit(self._frame.bgr, metadata, token, **self._settings()):
                    self._pending = {"token": token, "frame": self._frame, "frame_key": self._frame_key}
                    self._last_submitted = self._frame_key
                    self._yolo_detail = "YOLO 추론 중 · 최신 프레임만 선택"
        except Exception as exc:
            self._fail_yolo(f"{type(exc).__name__}: {exc}")

    def poll(self) -> dict:
        """카메라나 추론이 끝나기를 기다리지 않고 현재 표시 가능한 상태만 반환한다."""
        with self._condition:
            client, generation = self._client, self._generation
            state, detail = self._state, self._detail
        fresh = False
        received_fps = 0.0
        if client is not None:
            frame, state, detail, epoch = client.read()
            session = (generation, epoch, frame.header["session_id"] if frame else None)
            if session != self._session:
                self._invalidate_stream()
                self._session = session
            if state != "streaming":
                # 연결이 끊어지면 이전 영상과 탐지 결과를 화면에서 지운다.
                self._frame = self._frame_key = self._result = None
            elif frame is not None:
                key = (generation, *frame.key)
                if key != self._frame_key:
                    self._frame, self._frame_key = _frame_snapshot(frame), key
                fresh = bool(client.is_current(frame))
                if not fresh:
                    detail = "영상 지연 · 마지막 수신 프레임"
                now = time.monotonic()
                with client.lock:
                    count = client.received
                self._rate_samples.append((now, count))
                while len(self._rate_samples) > 2 and now - self._rate_samples[0][0] > 2:
                    self._rate_samples.popleft()
                if fresh and len(self._rate_samples) >= 2:
                    elapsed = now - self._rate_samples[0][0]
                    if elapsed > 0:
                        received_fps = (count - self._rate_samples[0][1]) / elapsed
        self._poll_yolo(fresh)
        result = None
        if self._result is not None:
            result = {
                key: value if key in ("raw", "annotated") else deepcopy(value)
                for key, value in self._result.items()
                if key != "source_frame"
            }
            result["age_seconds"] = self._result["source_frame"].age()
            result["stale"] = not fresh or result["age_seconds"] >= self._stale
        public_frame = None
        if self._frame is not None:
            public_frame = Frame(
                deepcopy(self._frame.header),
                self._frame.bgr,
                self._frame.epoch,
                self._frame.received_mono,
                self._frame.age_at_receive,
                self._frame.received_utc,
            )
        inference_source = None
        if (
            self._pending is not None
            and self._pending["token"].get("kind") == "infer"
            and self._pending["token"].get("generation") == self._yolo_generation
        ):
            inference_source = {"frame_key": self._pending["frame_key"]}
        return {
            "connected": fresh,
            "state": state,
            "detail": detail,
            "frame": public_frame,
            "frame_key": self._frame_key,
            "inference_source": inference_source,
            "stream_key": self._session if state == "streaming" and self._frame is not None else None,
            "received_fps": received_fps,
            "yolo": {
                "enabled": self._enabled,
                "loaded": self._loaded,
                "model_info": deepcopy(self._model_info),
                "busy": bool(self._manager is not None and self._manager.busy),
                "detail": self._yolo_detail,
                "error": self._yolo_error,
                "result": result,
            },
        }

    def close(self):
        """자원 해제를 요청한다. 실제 종료 확인은 wait_closed에서 따로 한다."""
        if self._closed:
            return
        self.disconnect()
        self._enabled = False
        self._closed = True
        self._yolo_detail = "YOLO 종료"
        self._retire_manager()
        with self._condition:
            self._condition.notify_all()

    def wait_closed(self, timeout=5.0):
        """창을 닫은 뒤 정리 스레드에서만 제한 시간 동안 기다린다."""
        deadline = time.monotonic() + max(0, timeout)
        for thread in (self._stream_thread, self._retiring):
            if thread is not None:
                thread.join(max(0, deadline - time.monotonic()))
        return not self._stream_thread.is_alive() and not (self._retiring and self._retiring.is_alive())
