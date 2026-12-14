"""입력 비율을 보존해 정사각형으로 채운 뒤 검출 상자를 원본 좌표로 환산한다."""

from __future__ import annotations

import ast
from pathlib import Path

import numpy as np


def preprocess(bgr, imgsz):
    """비율을 유지한 채 패딩을 넣고 BGR을 RGB로 바꿔 0~1의 실수 텐서로 만든다."""
    from ultralytics.data.augment import LetterBox

    if bgr.dtype != np.uint8 or bgr.ndim != 3 or bgr.shape[2] != 3:
        raise ValueError("input must be HxWx3 BGR uint8")
    # PT와 ONNX 모델 모두 원본의 가로세로 비율을 유지하고 정사각형의 빈 영역은 밝기 114로 채운다.
    padded = LetterBox(new_shape=(imgsz, imgsz), auto=False, scale_fill=False, scaleup=True, stride=32)(
        image=bgr
    )
    return np.ascontiguousarray(padded[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255.0


def postprocess(raw, shape, imgsz, names, conf, iou, max_det):
    """겹친 상자를 추리고 모델 입력 좌표를 원본 영상 크기로 되돌린다."""
    import torch
    from ultralytics.utils import ops
    from ultralytics.utils.nms import non_max_suppression

    if raw.ndim != 3 or raw.shape[0] != 1 or raw.shape[1] != 4 + len(names):
        raise ValueError(
            f"Unsupported raw detect output {raw.shape}; expected [1,4+nc,N]. "
            "Adapter currently supports YOLO11/YOLOv8 detect heads. "
            "NMS-free, segmentation and pose need a separate adapter."
        )
    if not np.isfinite(raw).all():
        raise ValueError("non-finite model output")
    pred = non_max_suppression(
        torch.from_numpy(raw.copy()),
        conf_thres=conf,
        iou_thres=iou,
        nc=len(names),
        max_det=max_det,
        agnostic=False,
    )[0]
    if len(pred):
        pred[:, :4] = ops.scale_boxes((imgsz, imgsz), pred[:, :4], shape)
    return [
        {
            "xyxy": row[:4].tolist(),
            "confidence": float(row[4]),
            "class_id": int(row[5]),
            "class_name": names[int(row[5])],
        }
        for row in pred.cpu().numpy()
    ]


class Detector:
    """로컬 탐지 가중치를 한 번만 불러와 여러 프레임에 재사용한다."""

    def __init__(self, model, device="cpu", imgsz=640, threads=2):
        """사용할 모델 형식과 장치를 먼저 확인하고, 파일 형식에 맞는 추론기를 준비한다."""
        from .runtime import device_check

        self.imgsz = imgsz
        self.device = device_check(device)["actual"]
        self.model_path = Path(model)
        self.providers = None
        if self.model_path.suffix.lower() == ".onnx":
            if device != "cpu":
                raise ValueError(
                    "This ONNX adapter is validated for CPU only; use --device cpu. DirectML is a future integration."
                )
            import onnxruntime as ort

            options = ort.SessionOptions()
            options.intra_op_num_threads = threads
            options.inter_op_num_threads = 1
            self.session = ort.InferenceSession(
                str(model), sess_options=options, providers=["CPUExecutionProvider"]
            )
            inp = self.session.get_inputs()[0]
            if inp.shape != [1, 3, imgsz, imgsz] or inp.type != "tensor(float)":
                raise ValueError(
                    f"Expected static FP32 [1,3,{imgsz},{imgsz}], got {inp.shape}/{inp.type}"
                )
            self.input_name = inp.name
            self.providers = self.session.get_providers()
            metadata = self.session.get_modelmeta().custom_metadata_map
            names = ast.literal_eval(metadata["names"])
            self.names = (
                {int(k): v for k, v in names.items()}
                if isinstance(names, dict)
                else dict(enumerate(names))
            )
        else:
            from ultralytics import YOLO

            self.yolo = YOLO(str(model), task="detect")
            if self.yolo.task != "detect":
                raise ValueError("Only object detection checkpoints supported")
            self.net = self.yolo.model.to(device).float().eval()
            self.names = dict(self.yolo.names)

    def raw(self, tensor):
        if hasattr(self, "session"):
            return self.session.run(None, {self.input_name: tensor})[0]
        import torch

        with torch.inference_mode():
            value = self.net(torch.from_numpy(tensor).to(self.device))
        if isinstance(value, (list, tuple)):
            value = value[0]
        if not isinstance(value, torch.Tensor):
            raise ValueError("Unsupported model output; use a YOLO11/YOLOv8 detect checkpoint")
        return value.cpu().numpy()

    def predict(self, bgr, conf=0.25, iou=0.45, max_det=100, frame_id=None, session_id=None):
        """검출 상자를 원본 영상의 좌표로 되돌려 표시와 목표 확인에서 함께 쓸 수 있게 한다."""
        tensor = preprocess(bgr, self.imgsz)
        boxes = postprocess(self.raw(tensor), bgr.shape[:2], self.imgsz, self.names, conf, iou, max_det)
        return {
            "frame_id": frame_id,
            "session_id": session_id,
            "original_shape_hw": list(bgr.shape[:2]),
            "input_shape_nchw": list(tensor.shape),
            "device": self.device,
            "providers": self.providers,
            "detections": boxes,
        }
