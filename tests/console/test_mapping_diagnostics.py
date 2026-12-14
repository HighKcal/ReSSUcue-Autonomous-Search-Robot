"""이전 인터럽트 처리량 경고 때문에 매 보고마다 지도가 지워지지 않는지 확인한다.

Uno는 계수 합계를 갱신한 뒤 하위 두 비트에 이력을 남긴다. 재부팅 전까지 같은
비트가 유지되므로 새로운 누락의 증거로 쓸 수 없다. 모든 시각과 측정값은 모의 자료다.
"""

import os
import tkinter as tk
import unittest

from ressucue.mission_control.widgets import MapCanvas

from ressucue.mission_control.core.protocol import RangeSample
from ressucue.mission_control.discovery import DiscoveryPins
from ressucue.mission_control.mapping import TelemetryMap

from .test_mission_mapping import Clock, status


class MapDiagnosticTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.mapper = TelemetryMap(
            {"navigation": {"mm_per_edge": 10}, "motion": {"track_mm": 100}}, clock=self.clock
        )

    def feed(self, ms, count, flags=3, **changes):
        row = status(
            ms=ms,
            left=count,
            right=count,
            net_left=count,
            net_right=count,
            encoder_flags=flags,
            **changes,
        )
        self.mapper.feed_status(row)
        return self.mapper.snapshot()

    def test_existing_flags_three_accumulate_path_and_wall_after_anchor(self):
        first = self.feed(100, 0)
        self.feed(200, 1)
        self.mapper.feed_range(RangeSample(466, 0, 1, 250, 500, 1, 1))
        result = self.feed(300, 2)
        self.assertEqual(result["pose"]["epoch"], first["pose"]["epoch"])
        self.assertEqual(result["pose"]["x_mm"], 20)
        self.assertEqual(len(result["path"]), 3)
        self.assertEqual(len(result["walls"]), 1)
        self.assertEqual(result["encoder_diagnostics"]["flags"], 3)
        self.assertIn("진단 이력", result["warning"])
        self.assertEqual(result["timeline"][-1]["encoder_flags"], 3)

    def test_new_flag_reanchors_once_then_unchanged_history_can_draw(self):
        self.feed(100, 0, 0)
        self.feed(200, 1, 0)
        new = self.feed(300, 2, 1)
        self.assertFalse(new["pose"]["valid"])
        stable = self.feed(400, 3, 1)
        self.assertEqual(stable["pose"]["epoch"], new["pose"]["epoch"])
        self.assertEqual(stable["pose"]["x_mm"], 10)
        second = self.feed(500, 4, 3)
        self.assertEqual(second["pose"]["epoch"], new["pose"]["epoch"] + 1)
        stable = self.feed(600, 5, 3)
        self.assertEqual(stable["pose"]["epoch"], second["pose"]["epoch"])
        self.assertEqual(stable["pose"]["x_mm"], 10)

    def test_unrecognized_bits_still_block_position(self):
        self.feed(100, 0, 4)
        result = self.feed(200, 1, 4)
        self.assertFalse(result["pose"]["valid"])
        self.assertEqual(result["pose"]["x_mm"], 0)

    def test_history_does_not_bypass_jump_gap_or_reboot_checks(self):
        self.feed(100, 0)
        self.feed(200, 1)
        jump = self.feed(300, 100)
        self.assertFalse(jump["pose"]["valid"])
        self.assertIn("급증", jump["warning"])
        gap = self.feed(1600, 101)
        self.assertFalse(gap["pose"]["valid"])
        self.assertIn("공백", gap["warning"])
        reboot = self.feed(1700, 102, boot=467)
        self.assertFalse(reboot["pose"]["valid"])
        self.assertIn("재부팅", reboot["warning"])

    def test_range_projection_does_not_bridge_changed_flags(self):
        self.feed(100, 0, 0)
        self.feed(200, 1, 0)
        self.mapper.feed_range(RangeSample(466, 0, 1, 250, 500, 1, 1))
        new = self.feed(300, 2, 1)
        self.assertEqual(new["walls"], [])
        self.assertEqual(new["rays"], [])

    def test_flagged_map_does_not_authorize_discovery_pin(self):
        self.feed(100, 0)
        view = self.feed(200, 1)
        pins = DiscoveryPins({})
        visual = {
            "stream_key": (1, 1, "synthetic"),
            "frame_key": (1, 1, "synthetic", 1),
            "inference_source": {"frame_key": (1, 1, "synthetic", 1)},
            "yolo": {
                "result": {
                    "frame_key": (1, 1, "synthetic", 1),
                    "detections": [{"class_name": "rescue_target", "confidence": 0.9}],
                }
            },
        }
        result = pins.update(view, visual)
        self.assertEqual(result["pending_count"], 0)
        self.assertEqual(result["pins"], [])

    @unittest.skipIf(os.environ.get("RESSUCUE_NO_TK") == "1", "화면 없는 실행")
    def test_warning_is_drawn_on_the_map_even_when_footer_is_hidden(self):
        root = tk.Tk()
        root.withdraw()
        try:
            canvas = MapCanvas(root)
            self.feed(100, 0)
            canvas.draw(self.feed(200, 1))
            self.assertTrue(canvas.find_withtag("map-quality-banner"))
            text = " ".join(canvas.itemcget(i, "text") for i in canvas.find_withtag("map-quality-text"))
            self.assertIn("진단 이력", text)
            self.assertIn("추정", text)
        finally:
            root.destroy()


if __name__ == "__main__":
    unittest.main()
