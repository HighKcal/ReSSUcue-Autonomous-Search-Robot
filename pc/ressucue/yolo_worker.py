"""노트북 CPU에서 모델을 로드하고 원본 픽셀 좌표로 검출 상자를 반환한다.

표준 출력은 길이를 표시한 이진 통신 전용이다. 라이브러리 메시지는 분리한다."""

from __future__ import annotations

# 별도 Python으로 파일을 직접 실행해도 같은 패키지의 코드를 읽게 한다.
if not __package__:
    import sys as _sys
    from pathlib import Path as _Path

    _sys.path.insert(0, str(_Path(__file__).resolve().parents[1]))
    __package__ = "ressucue"


import contextlib
import gc
import hashlib
import importlib.metadata
import json
import os
import sys
import tempfile
import time
from pathlib import Path

from .live_yolo import _read_packet, _write_packet, validate_detections


def resolve_model(value):
    """지정한 로컬 파일이 있어야 모델을 열 수 있다. 폴더를 주면 model.pt를 먼저 찾는다."""
    path = Path(value).expanduser().resolve(strict=True)
    if path.is_dir():
        # 지정한 모델만 불러온다. 다른 가중치를 찾거나 자동으로 내려받지 않는다.
        path = next(
            (path / name for name in ("model.pt", "model.onnx") if (path / name).is_file()), None
        )
        if path is None:
            raise ValueError("Bundle folder must contain model.pt or model.onnx.")
    if not path.is_file() or path.suffix.lower() not in (".pt", ".onnx"):
        raise ValueError("Select an existing .pt/.onnx file or model bundle folder.")
    return path


def file_hash(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def model_card(path, input_size):
    """모델 설명은 참고 자료다. 실제 로딩 경로, 입력 크기와 실행 장치는 따로 확인한다."""
    card_path = path.parent / "model-card.json"
    if not card_path.exists():
        return None
    with card_path.open("rb") as stream:
        data = stream.read(65537)
    if len(data) > 65536:
        raise ValueError("Optional model-card.json exceeds 64 KiB.")
    value = json.loads(data.decode("utf-8"))
    if not isinstance(value, dict):
        raise ValueError("Optional model-card.json must be a JSON object.")
    fields = (
        "description",
        "mode",
        "model_family",
        "target",
        "display_class",
        "model_selection",
        "validation_reuses_training_images",
        "independent_validation",
        "independent_test",
        "score_meaning",
    )
    summary = {}
    for key in fields:
        item = value.get(key)
        if isinstance(item, str):
            summary[key] = item[:2000]
        elif type(item) is bool or item is None:
            summary[key] = item
    declared_input = value.get("input", {})
    card_size = declared_input.get("imgsz") if isinstance(declared_input, dict) else None
    summary.update(
        path=str(card_path),
        sha256=hashlib.sha256(data).hexdigest(),
        declared_input_size=card_size if type(card_size) is int else None,
        request_matches_card_input=(input_size == card_size) if type(card_size) is int else None,
        interpretation="Card is provenance only; requested PT size is explicit. ONNX requires its actual static FP32 shape to equal requested size.",
    )
    return summary


class Worker:
    """선택한 모델을 유지하며 한 번에 한 장씩 처리한다. 주행 명령 경로와 분리된 프로세스다."""

    def __init__(self, config_dir):
        self.config_dir = config_dir
        self.detector = self.key = self.info = None
        self.configured = False

    def release(self):
        self.detector = self.key = self.info = None
        gc.collect()

    def run(self, job, pixels):
        """파일 해시와 입력 조건이 같으면 이미 적재한 모델을 재사용한다."""
        import numpy as np

        started = time.perf_counter()
        if job["kind"] not in ("load", "infer"):
            raise ValueError("Unsupported job kind.")
        if job["kind"] == "load":
            self.release()
        path = resolve_model(job["model_path"])
        size, threads = job["input_size"], job["threads"]
        if type(size) is not int or not 32 <= size <= 1280 or size % 32:
            raise ValueError("Invalid model input size.")
        if type(threads) is not int or not 1 <= threads <= (os.cpu_count() or 1):
            raise ValueError("Invalid CPU thread count.")
        if any(
            type(job[k]) not in (int, float) or not np.isfinite(job[k]) or not 0 < job[k] <= 1
            for k in ("conf", "iou")
        ):
            raise ValueError("Invalid confidence/IoU threshold.")
        digest = file_hash(path)
        key = (str(path), digest, size, threads)
        if key != self.key:
            self.release()
        reused = self.detector is not None
        load_started = time.perf_counter()
        if not reused:
            # 모델은 검증된 로컬 파일만 사용한다. 캐시와 로그 위치는 임시 폴더다.
            from .detector import runtime

            os.environ.update(
                YOLO_CONFIG_DIR=self.config_dir,
                YOLO_AUTOINSTALL="false",
                YOLO_OFFLINE="true",
                MPLCONFIGDIR=self.config_dir,
                MPLBACKEND="Agg",
            )
            if not self.configured:
                runtime.configure_threads(threads)
                self.configured = True
            else:
                import torch
                import ultralytics.utils
                import ultralytics.utils.torch_utils

                torch.set_num_threads(threads)
                ultralytics.utils.NUM_THREADS = threads
                ultralytics.utils.torch_utils.NUM_THREADS = threads
            from .detector.inference import Detector

            self.detector = Detector(str(path), device="cpu", imgsz=size, threads=threads)
            if file_hash(path) != digest:
                raise ValueError(
                    "Model file changed while loading; select a stable local file and retry."
                )
            names = self.detector.names
            if (
                not isinstance(names, dict)
                or not 1 <= len(names) <= 1000
                or set(names) != set(range(len(names)))
                or any(not isinstance(v, str) or not 1 <= len(v) <= 256 for v in names.values())
            ):
                raise ValueError("Invalid model class-name contract.")
            # 검출 대상이 없는 경우까지 고려해 불러오는 시점에 모델의 원시 출력 구조를 확인한다.
            # ONNX 모델은 고정 입력 크기와 32비트 실수 형식도 검사한다.
            raw = self.detector.raw(np.zeros((1, 3, size, size), dtype=np.float32))
            if (
                raw.ndim != 3
                or raw.shape[0] != 1
                or raw.shape[1] != 4 + len(names)
                or not np.isfinite(raw).all()
            ):
                raise ValueError(
                    "Unsupported head; expected finite YOLO11/YOLOv8 raw [1,4+nc,N] detect output."
                )
            if self.detector.device != "cpu" or (
                self.detector.providers is not None
                and self.detector.providers != ["CPUExecutionProvider"]
            ):
                raise ValueError("Worker requires actual CPU execution.")
            versions = {}
            for package in (
                "torch",
                "torchvision",
                "ultralytics",
                "numpy",
                "onnxruntime",
                "opencv-python",
                "Pillow",
            ):
                try:
                    versions[package] = importlib.metadata.version(package)
                except importlib.metadata.PackageNotFoundError:
                    versions[package] = None
            self.info = {
                "model_path": str(path),
                "model_sha256": digest,
                "model_format": path.suffix.lower()[1:],
                "model_source": str(job["model_path"]),
                "classes": {str(k): v for k, v in names.items()},
                "actual_device": "cpu",
                "device": "cpu",
                "providers": self.detector.providers,
                "python_executable": sys.executable,
                "package_versions": versions,
                "input_contract": {
                    "shape_nchw": [1, 3, size, size],
                    "dtype": "float32",
                    "color": "RGB",
                    "source": "native BGR uint8",
                    "preprocess": "square letterbox pad114 scaleup=True auto=False; RGB /255",
                },
                "output_contract": "original-image xyxy pixels; class-aware NMS; raw YOLO11/YOLOv8 4+nc detect",
            }
            self.info["model_card"] = model_card(path, size)
            self.key = key
        info = dict(self.info)
        info["config"] = {
            "input_size": size,
            "conf": job["conf"],
            "iou": job["iou"],
            "threads": threads,
            "max_det": 100,
        }
        result = {
            "ok": True,
            "model_info": info,
            "model_reused": reused,
            "detections": [],
            "inference_seconds": 0.0,
            "model_load_seconds": time.perf_counter() - load_started if not reused else 0.0,
        }
        if job["kind"] == "infer":
            from .frames import MAX_PIXELS

            shape = job["shape"]
            if (
                not isinstance(shape, list)
                or len(shape) != 3
                or any(type(n) is not int or n <= 0 for n in shape)
                or shape[2] != 3
                or shape[0] * shape[1] > MAX_PIXELS
                or len(pixels) != shape[0] * shape[1] * 3
            ):
                raise ValueError("Invalid input pixel payload.")
            bgr = np.frombuffer(pixels, dtype=np.uint8).reshape(shape)
            inference_started = time.perf_counter()
            prediction = self.detector.predict(
                bgr,
                conf=job["conf"],
                iou=job["iou"],
                max_det=100,
                session_id=job["metadata"].get("session_id"),
                frame_id=job["metadata"].get("frame_id"),
            )
            result["inference_seconds"] = time.perf_counter() - inference_started
            result["detections"] = validate_detections(prediction["detections"], shape, info["classes"])
        elif pixels:
            raise ValueError("Load job cannot contain pixels.")
        result["processing_seconds"] = time.perf_counter() - started
        return result


def main():
    """표준 입출력으로 PC 프로그램과 통신한다. 실패한 요청도 오류 결과를 반환한다."""
    protocol_in, protocol_out = sys.stdin.buffer, sys.stdout.buffer
    with tempfile.TemporaryDirectory(prefix="ressucue-yolo-") as config_dir:
        worker = Worker(config_dir)
        while True:
            try:
                job, pixels = _read_packet(protocol_in, allow_frame=True)
            except EOFError:
                return
            # 표준 출력은 응답 전용이다. 외부 라이브러리의 출력 문구가 응답에 섞이지 않도록 한다.
            with contextlib.redirect_stdout(sys.stderr):
                try:
                    result = worker.run(job, pixels)
                except Exception as exc:
                    worker.release()
                    result = {"ok": False, "error": f"CPU YOLO: {type(exc).__name__}: {exc}"[:1000]}
            _write_packet(protocol_out, result)


if __name__ == "__main__":
    main()
