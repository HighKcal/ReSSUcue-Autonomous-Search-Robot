"""GUI와 같은 CPU 작업자와 설정으로 로컬 모델을 검사한다. 장비에는 접속하지 않는다."""

from __future__ import annotations

import argparse
import json
import time
from hashlib import sha256
from pathlib import Path

import cv2
import numpy as np

from ressucue.live_yolo import LiveYoloManager
from ressucue.mission_control.config import load_config


def _wait(manager):
    until = time.monotonic() + 100
    while time.monotonic() < until:
        item = manager.poll()
        if item is not None:
            if not item.get("ok"):
                raise RuntimeError(item.get("error") or "YOLO 실행에 실패했습니다.")
            return item
        time.sleep(0.02)
    raise TimeoutError("모델 작업자의 응답이 없습니다.")


def _image(path):
    if path is None:
        # 검은 화면 한 장으로 입출력 형식만 확인한다. 정확도 평가에는 사용하지 않는다.
        return np.zeros((480, 640, 3), np.uint8)
    frame = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
    if frame is None:
        raise ValueError(f"사진을 열 수 없습니다. {path}")
    return frame


def checked_weights(cfg):
    """파일 지문이 일치하면 기본 가중치의 위치와 모델 카드를 반환한다."""
    weights = Path(cfg["model_path"])
    card = weights.with_name("model-card.json")
    if not weights.is_file() or not card.is_file():
        raise SystemExit("models/yolo-final 안에 가중치와 모델 카드가 필요합니다.")
    info = json.loads(card.read_text(encoding="utf-8"))
    if sha256(weights.read_bytes()).hexdigest() != info["sha256"]:
        raise ValueError("제출 모델의 해시가 다릅니다. 가중치와 모델 카드를 확인하세요.")
    return weights, info


def main(argv=None):
    parser = argparse.ArgumentParser(description="제출한 가중치의 해시, 장치, 클래스와 검출 경로 확인")
    parser.add_argument("--yolo-python", type=Path, help="별도 YOLO 가상환경의 Python 실행 파일")
    parser.add_argument(
        "photos", type=Path, nargs="*", help="선택한 사진만 읽습니다. 파일을 저장하지 않습니다."
    )
    args = parser.parse_args(argv)
    cfg = load_config()["yolo"]
    weights, info = checked_weights(cfg)
    options = {key: cfg[key] for key in ("input_size", "conf", "iou", "threads")}
    python = args.yolo_python.resolve(strict=True) if args.yolo_python else cfg.get("python_executable")
    manager = LiveYoloManager(python)
    try:
        if not manager.load(weights, "load", **options):
            raise RuntimeError("모델 불러오기 요청이 거절됐습니다.")
        ready = _wait(manager)["model_info"]
        if (
            ready["classes"] != info["classes"]
            or ready["actual_device"] != "cpu"
            or ready["model_sha256"] != info["sha256"]
            or Path(ready["model_path"]) != weights.resolve()
        ):
            raise RuntimeError("실제 모델, 클래스 또는 장치가 설정과 다릅니다.")
        print(f"가중치   {ready['model_path']}")
        print(f"장치     {ready['actual_device']}   클래스 {ready['classes']['0']}")
        print(
            f"설정     {options['input_size']} px   신뢰도 {options['conf']}   NMS IoU {options['iou']}"
        )
        for number, image in enumerate(args.photos or [None], start=1):
            frame = _image(image)
            key = {"frame_id": number, "session_id": "local-image-check"}
            if not manager.submit(frame, key, number, model_path=weights, **options):
                raise RuntimeError("사진 처리 요청이 거절됐습니다.")
            result = _wait(manager)
            if (
                result["metadata"] != key
                or result["token"] != number
                or result["boxes"].shape != frame.shape
                or not np.array_equal(result["raw"], frame)
            ):
                raise RuntimeError("원본과 결과가 일치하지 않습니다.")
            label = image.name if image else "검은 시험 화면 (입출력 확인용)"
            print(f"{label}    {len(result['detections'])}개 검출")
    finally:
        manager.close()
    return 0
