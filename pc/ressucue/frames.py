"""YOLO에 전달할 BGR 원본의 크기와 자료형을 제한하고 변경 불가 복사본을 만든다."""

MAX_PIXELS = 2_073_600


def _validate_raw(raw):
    import numpy as np

    if (
        not isinstance(raw, np.ndarray)
        or raw.dtype != np.uint8
        or raw.ndim != 3
        or raw.shape[2] != 3
        or min(raw.shape[:2]) < 1
    ):
        raise ValueError("Expected a nonempty H x W x 3 uint8 BGR frame.")
    if raw.shape[0] * raw.shape[1] > MAX_PIXELS:
        raise ValueError(f"Input exceeds the {MAX_PIXELS} pixel limit.")


def _readonly_copy(array):
    import numpy as np

    owned = np.array(array, order="C", copy=True)
    owned.setflags(write=False)
    return owned
