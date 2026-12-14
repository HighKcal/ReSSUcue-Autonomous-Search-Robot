"""GUI가 멈추지 않도록 YOLO 요청을 별도 프로세스에 전달한다.

요청 중인 원본 한 장을 보관하고 결과가 도착하면 같은 원본과 묶어 반환한다.
느린 추론 때문에 오래된 프레임이 줄을 서거나 다른 프레임에 상자가 그려지는 일을 막는다."""

from __future__ import annotations

import json
import os
import queue
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

from .frames import MAX_PIXELS, _readonly_copy, _validate_raw
from .project_paths import PROJECT_ROOT

ROOT = PROJECT_ROOT
CONTROL_LIMIT = 262144
FRAME_LIMIT = MAX_PIXELS * 3


def _json_snapshot(value):
    encoded = json.dumps(value, ensure_ascii=False, allow_nan=False).encode("utf-8")
    if len(encoded) > 16384:
        raise ValueError("Selection metadata/token exceeds 16 KiB.")
    return json.loads(encoded)


def _read_exact(stream, count):
    chunks = bytearray()
    while len(chunks) < count:
        part = stream.read(count - len(chunks))
        if not part:
            raise EOFError("YOLO worker stopped or closed its protocol channel.")
        chunks.extend(part)
    return bytes(chunks)


def _read_packet(stream, *, allow_frame=False):
    """메시지 길이에 상한을 적용한 뒤 본문과 원본 픽셀을 분리해서 읽는다."""
    control_size, frame_size = struct.unpack("!II", _read_exact(stream, 8))
    if not 1 <= control_size <= CONTROL_LIMIT or frame_size > (FRAME_LIMIT if allow_frame else 0):
        raise ValueError("YOLO protocol packet exceeds bounds.")
    value = json.loads(_read_exact(stream, control_size).decode("utf-8"))
    if not isinstance(value, dict):
        raise ValueError("YOLO protocol control must be an object.")
    return value, _read_exact(stream, frame_size)


def _write_packet(stream, value, pixels=b""):
    control = json.dumps(value, ensure_ascii=False, allow_nan=False).encode("utf-8")
    if not 1 <= len(control) <= CONTROL_LIMIT or len(pixels) > FRAME_LIMIT:
        raise ValueError("YOLO protocol packet exceeds bounds.")
    stream.write(struct.pack("!II", len(control), len(pixels)))
    stream.write(control)
    if pixels:
        stream.write(pixels)
    stream.flush()


def validate_detections(detections, shape, names=None):
    """클래스와 상자 범위를 검사한다. 좌표는 원본 영상의 좌상단과 우하단 픽셀이다."""
    import math

    if not isinstance(detections, list) or len(detections) > 100:
        raise ValueError("Expected at most 100 detections.")
    height, width = shape[:2]
    clean = []
    for item in detections:
        xyxy = item["xyxy"]
        score, cls, name = item["confidence"], item["class_id"], item["class_name"]
        if (
            not isinstance(xyxy, (list, tuple))
            or len(xyxy) != 4
            or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                for v in xyxy
            )
            or not 0 <= xyxy[0] <= xyxy[2] <= width
            or not 0 <= xyxy[1] <= xyxy[3] <= height
            or isinstance(score, bool)
            or not isinstance(score, (int, float))
            or not math.isfinite(score)
            or not 0 <= score <= 1
            or type(cls) is not int
            or cls < 0
            or not isinstance(name, str)
            or not 1 <= len(name) <= 256
        ):
            raise ValueError("Invalid detection coordinates, score, class or name.")
        if names is not None and names.get(str(cls)) != name:
            raise ValueError("Detection class does not match loaded model classes.")
        clean.append(
            {
                "xyxy": [float(v) for v in xyxy],
                "confidence": float(score),
                "class_id": cls,
                "class_name": name,
            }
        )
    return clean


def annotate_detections(bgr, detections):
    """원본을 보존하고 같은 해상도의 복사본에만 검출 상자를 그린다."""
    import numpy as np
    from PIL import Image, ImageDraw, ImageFont

    _validate_raw(bgr)
    detections = validate_detections(detections, bgr.shape)
    image = Image.fromarray(bgr[:, :, ::-1])
    draw = ImageDraw.Draw(image)
    font = None
    # Pillow가 운영체제의 글꼴 폴더에서 찾도록 드라이브 문자를 고정하지 않는다.
    for candidate in ("malgun.ttf", "DejaVuSans.ttf"):
        try:
            font = ImageFont.truetype(candidate, max(12, min(24, bgr.shape[0] // 30)))
            break
        except OSError:
            pass
    font = font or ImageFont.load_default()
    for item in detections:
        box = item["xyxy"]
        draw.rectangle(box, outline=(0, 240, 120), width=2)
        text = f"{item['class_name']} [{item['class_id']}] {item['confidence']:.3f}"
        origin = (box[0], max(0, box[1] - 22))
        bounds = draw.textbbox(origin, text, font=font)
        draw.rectangle(bounds, fill=(0, 0, 0))
        draw.text(origin, text, fill=(0, 240, 120), font=font)
    return np.array(image)[:, :, ::-1].copy()


class LiveYoloManager:
    """완료됐지만 화면에서 가져가지 않은 결과까지 포함해 한 번에 한 건만 처리한다."""

    def __init__(self, python_executable=None):
        self.python_executable = str(python_executable or sys.executable)
        self._lock = threading.Lock()
        self._requests = queue.Queue(maxsize=1)
        self._pending = self._ready = self._process = self._thread = None
        self._closed = False
        self._job_timeout = 120.0
        self._process_stop_lock = threading.Lock()

    @property
    def busy(self):
        with self._lock:
            return self._pending is not None

    @property
    def process_pid(self):
        with self._lock:
            return (
                self._process.pid
                if self._process is not None and self._process.poll() is None
                else None
            )

    def load(self, model_path, token, *, input_size=640, conf=0.25, iou=0.45, threads=2):
        return self._submit("load", None, {}, token, model_path, input_size, conf, iou, threads)

    def submit(
        self, bgr, metadata, token, *, model_path, input_size=640, conf=0.25, iou=0.45, threads=2
    ):
        return self._submit("infer", bgr, metadata, token, model_path, input_size, conf, iou, threads)

    def _submit(self, kind, bgr, metadata, token, model_path, input_size, conf, iou, threads):
        """이전 분석을 거두기 전에는 새 작업을 받지 않아 느린 추론 뒤로 영상이 쌓이지 않게 한다."""
        import math

        with self._lock:
            if self._closed or self._pending is not None:
                return False
            if type(input_size) is not int or not 32 <= input_size <= 1280 or input_size % 32:
                raise ValueError("YOLO input_size must be a multiple of 32 from 32 to 1280.")
            if type(threads) is not int or not 1 <= threads <= (os.cpu_count() or 1):
                raise ValueError("Invalid CPU thread count.")
            if any(
                isinstance(v, bool)
                or not isinstance(v, (int, float))
                or not math.isfinite(v)
                or not 0 < v <= 1
                for v in (conf, iou)
            ):
                raise ValueError("Confidence and IoU must be finite in (0, 1].")
            if (
                not isinstance(model_path, (str, os.PathLike))
                or not str(model_path)
                or len(str(model_path)) > 4096
            ):
                raise ValueError("Select a local model file or bundle folder.")
            selection = _json_snapshot(metadata)
            if not isinstance(selection, dict):
                raise ValueError("Selection metadata must be an object.")
            token = _json_snapshot(token)
            raw = None
            if kind == "infer":
                _validate_raw(bgr)
                raw = _readonly_copy(bgr)
            job = {
                "kind": kind,
                "model_path": str(model_path),
                "input_size": input_size,
                "conf": float(conf),
                "iou": float(iou),
                "threads": threads,
                "metadata": selection,
                "token": token,
                "shape": list(raw.shape) if raw is not None else None,
            }
            self._pending = {"job": job, "raw": raw, "submitted": time.perf_counter()}
            if self._thread is None:
                self._thread = threading.Thread(target=self._io_loop, daemon=True, name="yolo-io")
                self._thread.start()
            self._requests.put_nowait(self._pending)
            return True

    def _terminate_tree(self, process):
        if os.name == "nt":
            # 윈도우 가상환경의 실행 파일은 실제 모델 프로세스를 따로 시작한다.
            # 첫 프로세스만 종료하면 모델과 통신 파이프가 계속 열려 있을 수 있다.
            subprocess.run(
                ["taskkill", "/PID", str(process.pid), "/T", "/F"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=1.2,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
                check=False,
            )
        else:
            import signal

            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

    def _stop_process(self, expected=None):
        with self._process_stop_lock:
            if expected is not None and self._process is not expected:
                return
            self._stop_process_locked()

    def _stop_process_locked(self):
        """프로세스가 멈춰 있어도 통신 파이프와 자식 프로세스를 함께 정리한다."""
        process = self._process
        if process is None:
            return
        if process.poll() is None:
            try:
                self._terminate_tree(process)
            except (OSError, subprocess.TimeoutExpired):
                process.terminate()
            try:
                process.wait(timeout=0.7)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=0.7)
        for stream in (process.stdin, process.stdout):
            if stream:
                stream.close()
        if self._process is process:
            self._process = None

    def _io_loop(self):
        """요청한 프레임을 작업자에 보내고 응답을 검증한다. 대기 시간은 GUI에 영향을 주지 않는다."""
        while True:
            pending = self._requests.get()
            if pending is None:
                return
            try:
                if self._closed:
                    return
                if self._process is None or self._process.poll() is not None:
                    self._stop_process()
                    env = os.environ.copy()
                    env.update(
                        PYTHONDONTWRITEBYTECODE="1",
                        PYTHONUTF8="1",
                        YOLO_AUTOINSTALL="false",
                        YOLO_OFFLINE="true",
                    )
                    process = subprocess.Popen(
                        [self.python_executable, "-B", str(Path(__file__).with_name("yolo_worker.py"))],
                        stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.DEVNULL,
                        cwd=str(ROOT),
                        env=env,
                        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
                        start_new_session=os.name != "nt",
                    )
                    self._process = process
                    if self._closed:
                        self._stop_process()
                        return
                timed_out = threading.Event()
                process = self._process

                def expire():
                    with self._lock:
                        if self._pending is not pending or self._ready is not None or self._closed:
                            return
                        timed_out.set()
                    try:
                        self._stop_process(expected=process)
                    except (OSError, ValueError, subprocess.TimeoutExpired):
                        pass

                deadline = threading.Timer(self._job_timeout, expire)
                deadline.daemon = True
                deadline.start()
                try:
                    _write_packet(
                        process.stdin,
                        pending["job"],
                        pending["raw"].tobytes() if pending["raw"] is not None else b"",
                    )
                    result, _ = _read_packet(process.stdout)
                finally:
                    deadline.cancel()
                if timed_out.is_set():
                    raise TimeoutError("YOLO job deadline exceeded.")
                if not isinstance(result.get("ok"), bool):
                    raise ValueError("Invalid worker completion.")
                if result["ok"] and pending["raw"] is not None:
                    result["detections"] = validate_detections(
                        result["detections"], pending["raw"].shape, result["model_info"]["classes"]
                    )
                    result["boxes"] = _readonly_copy(
                        annotate_detections(pending["raw"], result["detections"])
                    )
            except Exception as exc:
                result = {"ok": False, "error": f"{type(exc).__name__}: {exc}"[:1000]}
                try:
                    self._stop_process()
                except (OSError, subprocess.TimeoutExpired):
                    pass
            with self._lock:
                if not self._closed:
                    self._ready = result

    def poll(self):
        """완료된 결과에 처음 맡긴 영상과 식별 정보를 다시 붙여 한 번만 돌려준다."""
        with self._lock:
            if self._closed or self._ready is None or self._pending is None:
                return None
            result, pending = self._ready, self._pending
            if result.get("ok") and (self._process is None or self._process.poll() is not None):
                result = {
                    "ok": False,
                    "error": "YOLO worker stopped before its completion was collected.",
                }
            result.update(
                kind=pending["job"]["kind"],
                token=pending["job"]["token"],
                metadata=pending["job"]["metadata"],
                raw=pending["raw"],
                total_seconds=time.perf_counter() - pending["submitted"],
            )
            self._ready = self._pending = None
            return result

    def close(self):
        """종료 중 파이프 읽기가 끝날 때까지 Tk가 멈추지 않도록 정리 스레드에서 호출한다."""
        with self._lock:
            if self._closed:
                return
            self._closed = True
            self._ready = self._pending = None
        # 파이프 읽기나 쓰기에서 기다리는 스레드가 풀리도록 자식 프로세스부터 종료한다.
        try:
            self._stop_process()
        except (OSError, ValueError, subprocess.TimeoutExpired):
            pass
        try:
            self._requests.put_nowait(None)
        except queue.Full:
            pass
        if self._thread is not None:
            self._thread.join(timeout=1.6)
        # 종료 요청 시점에 아직 만드는 중이던 프로세스도 남기지 않는다.
        try:
            self._stop_process()
        except (OSError, ValueError, subprocess.TimeoutExpired):
            pass
