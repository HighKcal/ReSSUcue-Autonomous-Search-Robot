"""주행 기준과 관제 설정을 한 번 읽어 결합한다. 상대 경로는 저장소 루트를 기준으로 해석한다."""

from __future__ import annotations

import json
import math
from pathlib import Path

from ..project_paths import PROJECT_ROOT

DEFAULT_CONFIG = PROJECT_ROOT / "configs/mission_control.json"


def resolve_path(value):
    path = Path(value).expanduser()
    return path if path.is_absolute() else PROJECT_ROOT / path


def _check_motion(settings):
    """한 바퀴 펄스의 길이를 지도와 Uno가 서로 다르게 해석하지 않도록 한다."""
    motion, navigation = settings["motion"], settings["navigation"]
    calibrated_mm = motion["um_per_edge"] / 1000
    if calibrated_mm <= 0 or not math.isclose(navigation["mm_per_edge"], calibrated_mm):
        raise ValueError("PC의 mm_per_edge와 Uno의 um_per_edge 단위를 맞추세요.")
    if type(motion["front_stop_mm"]) is not int or motion["front_stop_mm"] <= 0:
        raise ValueError("전방 정지 거리는 mm 단위 양의 정수여야 합니다.")
    if motion.get("ignore_ultrasonic_motion"):
        raise ValueError("초음파를 무시하는 전시용 설정은 사용할 수 없습니다.")
    if not 0 < navigation["turn_target_fraction"] < 1:
        raise ValueError("회전 위치는 측정한 입구와 끝 사이여야 합니다.")


def load_config(path=None):
    """관제창 설정은 주행 설정을 덮어쓸 수 없다. 파일의 역할을 구분한다."""
    source = resolve_path(path) if path else DEFAULT_CONFIG
    settings = json.loads(source.read_text(encoding="utf-8-sig"))
    motion = resolve_path(settings.pop("motion_config"))
    result = json.loads(motion.read_text(encoding="utf-8-sig"))
    if result.keys() & settings.keys():
        raise ValueError("주행과 관제 설정에 같은 항목을 중복으로 정의했습니다.")
    _check_motion(result)
    result.update(settings)
    # 프로필에서 화면용 기본 주소만 읽는다. 여기서는 장비에 접속하지 않는다.
    if not result["vision"].get("host"):
        profile = resolve_path(result["tunnel"]["config_path"])
        if profile.is_file():
            target = json.loads(profile.read_text(encoding="utf-8-sig")).get("target", "")
            result["vision"]["host"] = target.rsplit("@", 1)[-1]
    for key in ("model_path", "python_executable"):
        if result["yolo"].get(key):
            # 코드와 모델이 서로 다른 폴더에 있어도 설정에 적힌 상대 위치를 기준으로 찾는다.
            result["yolo"][key] = str(resolve_path(result["yolo"][key]).resolve())
    return result


def manual_value(value, *, turn=False, direction=1):
    """화면의 입력 범위를 검사하고 각도를 0.01도 단위의 부호 있는 정수로 변환한다."""
    amount = float(value)
    maximum = 360 if turn else 10000
    if not math.isfinite(amount) or not 0 < amount <= maximum:
        raise ValueError(f"{'각도' if turn else '거리'}는 0 초과 {maximum} 이하로 입력하세요.")
    encoded = round(amount * (100 if turn else 1))
    if encoded == 0:
        raise ValueError("설정 단위보다 작은 목표입니다.")
    return int(encoded) * direction
