"""전용 프로세스에서 자동 추적을 차단하고 추론에 쓸 CPU 스레드 수를 제한한다."""

from __future__ import annotations

import importlib.metadata
import os
import platform
import sys
import tempfile
import threading

os.environ["YOLO_AUTOINSTALL"] = "false"
os.environ["YOLO_OFFLINE"] = "true"
os.environ["MPLBACKEND"] = "Agg"

# 현재 고정한 라이브러리 버전에서 확인한 동작이다. 버전을 바꾸면 호출 방식도 다시 확인한다.
LOCAL_ONLY_POLICY = "ressucue-local-only-v1"
LOCAL_ONLY_ULTRALYTICS = "8.4.202"
_LOCAL_ONLY_CONFIG = None
_TRACKING_FLAGS = ("sync", "wandb", "mlflow", "clearml", "comet", "dvc", "raytune", "tensorboard")


def activate_local_only():
    """검증한 라이브러리 버전에서 외부 실험 추적 콜백을 차단한다.

    설정은 해당 작업자 프로세스에만 적용한다. 계정 키를 읽거나 덮어쓰지 않으며,
    외부 추적이 다시 켜질 수 있는 버전에서는 모델을 실행하지 않는다."""
    global _LOCAL_ONLY_CONFIG
    os.environ["YOLO_OFFLINE"] = "true"
    os.environ["YOLO_AUTOINSTALL"] = "false"
    version = importlib.metadata.version("ultralytics")
    if version != LOCAL_ONLY_ULTRALYTICS:
        raise RuntimeError(
            "Local-only tracking guard requires audited Ultralytics "
            f"{LOCAL_ONLY_ULTRALYTICS}; found {version}. No model operation started."
        )
    if "ultralytics.utils" not in sys.modules:
        # 처음 불러올 때는 임시 설정 폴더를 사용한다. 라이브러리가 기존 사용자 설정이나
        # 저장된 인증 키를 옮기거나 초기화하지 않도록 한다.
        _LOCAL_ONLY_CONFIG = tempfile.TemporaryDirectory(prefix="ressucue-local-only-")
        os.environ["YOLO_CONFIG_DIR"] = _LOCAL_ONLY_CONFIG.name
    from ultralytics.utils import SETTINGS, callbacks, events
    from ultralytics.utils.callbacks import base

    # 같은 프로세스가 이 모듈을 두 경로에서 불러와도 초기화 상태를 공유한다.
    guard = getattr(base, "_ressucue_local_only_guard", None)
    if guard is None:
        original = base.add_integration_callbacks
        lock = threading.RLock()

        def local_registration(instance):
            with lock:
                # 일부 외부 연동 모듈은 불러오는 것만으로 동작한다. 등록하는 동안에는 연동을 끈다.
                # 임시 변경이 디스크에 기록되지 않도록 설정 관리자의 저장 절차를 거치지 않고
                # 메모리에 있는 사전만 직접 바꾼다.
                saved = {key: SETTINGS[key] for key in _TRACKING_FLAGS}
                try:
                    for key in _TRACKING_FLAGS:
                        dict.__setitem__(SETTINGS, key, False)
                    original(instance)
                finally:
                    for key, value in saved.items():
                        dict.__setitem__(SETTINGS, key, value)
                # 8.4.202에서는 플랫폼 연동 함수가 항상 등록된다. 이미 모델에 저장된 외부 연동
                # 함수까지 제거하되 모델의 기본 처리와 프로그램이 직접 등록한 함수는
                # 그대로 유지한다.
                for event, functions in instance.callbacks.items():
                    instance.callbacks[event] = [
                        fn
                        for fn in functions
                        if not (
                            getattr(fn, "__module__", "") == "ultralytics.utils.events"
                            or (
                                getattr(fn, "__module__", "").startswith("ultralytics.utils.callbacks.")
                                and getattr(fn, "__module__", "") != "ultralytics.utils.callbacks.base"
                            )
                        )
                    ]
                events.events.enabled = False

        guard = local_registration
        guard._ressucue_policy = LOCAL_ONLY_POLICY
        base._ressucue_local_only_guard = guard
        base.add_integration_callbacks = guard
        callbacks.add_integration_callbacks = guard
    if (
        base.add_integration_callbacks is not guard
        or callbacks.add_integration_callbacks is not guard
        or getattr(guard, "_ressucue_policy", None) != LOCAL_ONLY_POLICY
    ):
        raise RuntimeError("Local-only callback registration guard was replaced; refusing model work.")
    events.events.enabled = False
    return {
        "policy": LOCAL_ONLY_POLICY,
        "ultralytics": version,
        "active": True,
        "scope": "process-local automatic tracker integrations",
        "settings_persisted": False,
        "credentials_modified": False,
    }


def configure_threads(count):
    """노트북에서 추론이 관제 작업을 독점하지 않도록 연산 스레드 수를 제한한다."""
    if count < 1:
        raise ValueError("threads must be >= 1")
    for name in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        os.environ[name] = str(count)
    activate_local_only()
    import cv2
    import torch

    torch.set_num_threads(count)
    torch.set_num_interop_threads(1)
    cv2.setNumThreads(1)
    # 장치를 고를 때 라이브러리가 CPU 작업 스레드 수를 자체 기본값으로 바꾸므로 다시 맞춘다.
    import ultralytics.utils
    import ultralytics.utils.torch_utils

    ultralytics.utils.NUM_THREADS = count
    ultralytics.utils.torch_utils.NUM_THREADS = count


def device_check(requested):
    """요청한 장치에서 추론할 수 있는지 확인한다. 다른 장치로 임의 전환하지 않는다."""
    activate_local_only()
    import torch

    if requested == "cpu":
        return {"requested": requested, "actual": "cpu", "name": platform.processor()}
    if not requested.startswith("cuda:") or not requested[5:].isdigit():
        raise ValueError("device must be cpu or cuda:N (for example cuda:0)")
    index = int(requested[5:])
    if not torch.cuda.is_available() or index >= torch.cuda.device_count():
        raise RuntimeError(
            f"CUDA requested ({requested}) but unavailable. torch={torch.__version__}, "
            f"wheel CUDA={torch.version.cuda}. Check NVIDIA driver / CUDA PyTorch / "
            "device index on desktop. For explicit CPU use --device cpu; no fallback occurred."
        )
    try:
        with torch.cuda.device(index):
            a = torch.ones((16, 16), device=requested)
            value = float((a @ a).sum().item())
            torch.cuda.synchronize(index)
        if value != 4096.0:
            raise RuntimeError("CUDA operation returned an unexpected value")
    except Exception as exc:
        raise RuntimeError(
            f"CUDA kernel check failed: {exc}. Use --device cpu explicitly if needed."
        ) from exc
    props = torch.cuda.get_device_properties(index)
    return {
        "requested": requested,
        "actual": requested,
        "name": props.name,
        "memory_bytes": props.total_memory,
        "capability": list(torch.cuda.get_device_capability(index)),
        "compiled_arches": torch.cuda.get_arch_list(),
        "kernel_check": "passed",
    }
