"""장비·추가 패키지 없이 설정 동기화와 전시 엔진 보존을 확인한다."""
from pathlib import Path
import hashlib
import importlib.util
import json
import re
import sys
import unittest

# 단독 실행할 때에도 제품 소스 폴더에 파이썬 캐시 파일을 만들지 않는다.
sys.dont_write_bytecode = True
TESTS = Path(__file__).resolve().parent
UNO = TESTS.parents[1] / "uno"
spec = importlib.util.spec_from_file_location("submission_uno_build", UNO / "build_firmware.py")
builder = importlib.util.module_from_spec(spec)
spec.loader.exec_module(builder)


class SubmissionSettings(unittest.TestCase):
    def test_generated_header_matches_json(self):
        builder.generate_settings(check=True)

    def test_no_ultrasonic_bypass_and_front_threshold(self):
        motion = json.loads(builder.SETTINGS.read_text(encoding="utf-8"))["motion"]
        self.assertNotIn("ignore_ultrasonic_motion", motion)
        self.assertEqual(motion["front_stop_mm"], 150)
        self.assertEqual(motion["turn_clearance_mm"], 80)
        sketch = (UNO / "ressucue/ressucue.ino").read_text(encoding="utf-8")
        self.assertNotIn("cfg::ignore_ultrasonic_motion", sketch)
        self.assertIn('"B,%lu,UC3M,11"', sketch)
        self.assertIn("engine.range(i, s.seq, s.triggerMs,", sketch)

    def test_exhibition_engine_unchanged(self):
        text = (UNO / "ressucue/engine.h").read_text(encoding="utf-8")
        text = re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.S)
        code = re.sub(r"\s+", "", text)
        # 보정 규칙 자체를 복제한 모형이 아니라 실제 전시 UC3M/9 실행 코드의 지문.
        self.assertEqual(hashlib.sha256(code.encode()).hexdigest(),
                         "207c07338270aac33435574e31fb81c713724589d9a299c17f6a27c6d4f6f836")

    def test_exhibition_motion_values_except_front_stop(self):
        motion = json.loads(builder.SETTINGS.read_text(encoding="utf-8"))["motion"]
        expected = {
            "base_pwm": 183, "reverse_pwm": 183, "straight_bias": -9,
            "align_pwm": 170, "align_tolerance_edges": 1, "align_max_edges": 3,
            "minimum_pwm": 170, "straight_sample_ms": 200, "straight_deadband_edges": 1,
            "straight_pwm_per_edge": 4, "straight_trim_limit": 12, "straight_slew_pwm": 8,
            "um_per_edge": 9425, "track_mm": 171, "turn_pwm": 190, "turn_min_pwm": 170,
            "turn_decel_mm": 40, "turn_coast_mm": 4, "ramp_pwm_per_second": 900,
            "control_period_ms": 20, "settle_ms": 220, "front_stop_mm": 150,
            "turn_clearance_mm": 80, "resume_margin_mm": 20, "recovery_samples": 2,
            "range_age_ms": 1000, "telemetry_ms": 100, "mapping": 12,
            "forward_straight_bias": -9, "forward_straight_sample_ms": 100,
            "forward_straight_deadband_edges": 1, "forward_straight_pwm_per_edge": 6,
            "forward_straight_trim_limit": 18, "forward_straight_slew_pwm": 12,
            "forward_align_pwm": 150,
        }
        self.assertEqual(motion, expected)


if __name__ == "__main__":
    unittest.main(verbosity=2)
