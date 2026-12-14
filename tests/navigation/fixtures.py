"""이 폴더만으로 재현하는 합성 관측. 실제 장착값·현장 로그가 아니다."""

import json
from copy import deepcopy
from dataclasses import astuple

from ressucue.project_paths import PROJECT_ROOT


def submission_settings():
    # 현재 작업 위치와 관계없이 제품 설정을 사용한다.
    path = PROJECT_ROOT / "configs" / "motion.json"
    return json.loads(path.read_text(encoding="utf-8"))


def legacy_settings(simulation=False):
    """원래 v5 판정의 회귀용 +30mm/200mm 합성 조건을 따로 둔다."""
    settings = deepcopy(submission_settings())
    settings["motion"]["front_stop_mm"] = 200
    # v5는 앞벽과 양쪽 경계를 본 경우 모두 단일 2/3 설정을 사용했다.
    settings["navigation"]["turn_target_fraction"] = 2 / 3
    settings["navigation"]["return_distance_error_fraction"] = 0
    geometry = settings["navigation"]["front_geometry"]
    geometry.update(
        front_sensor_offset_mm=30 if simulation else None,
        front_sensor_offset_uncertainty_mm=5 if simulation else None,
        range_uncertainty_mm=5 if simulation else None,
        prefer_center_if_blocked=False,
        calibration_source="SYNTHETIC TEST ONLY",
    )
    return settings


def telemetry_values(message):
    values = list(astuple(message))
    while values and values[-1] is None:
        values.pop()
    return [int(value) if isinstance(value, bool) else value for value in values]
