"""실제 Tk 창의 관제 화면과 조작 배치를 확인한다. 통신과 장비는 사용하지 않는다."""

import gc
import os
import tempfile
import time
import tkinter as tk
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from ressucue.mission_control.config import load_config
from ressucue.mission_control.gui import MissionApp

from .manual_fakes import FakeVision, FakeWorker
from .test_viewport_presentation import snapshot


@unittest.skipIf(os.environ.get("RESSUCUE_NO_TK") == "1", "화면 없는 실행")
class GraphiteGuiTests(unittest.TestCase):
    def settle(self):
        deadline = time.monotonic() + 0.15
        while time.monotonic() < deadline:
            self.root.update()
            time.sleep(0.01)

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = tk.Tk()
        self.root.withdraw()
        self.app = MissionApp(
            self.root,
            load_config(),
            db_path=Path(self.temp.name) / "test.sqlite3",
            worker_factory=FakeWorker,
            vision_factory=FakeVision,
            key_probe=lambda: (True, set()),
            start_input_monitor=False,
        )

    def tearDown(self):
        self.app.close()
        self.app.cleanup_thread.join(2)
        self.temp.cleanup()
        self.app = self.root = None
        gc.collect()  # 화면 객체는 만든 스레드에서 정리해야 한다.

    def test_automatic_yolo_is_once_and_never_connects_or_moves(self):
        self.root.update_idletasks()
        self.assertEqual([c[:2] for c in self.app.vision.calls], [("yolo", True)])
        self.assertIsNone(self.app.worker)
        for mode in ("manual", "auto", "manual"):
            self.app.select_mode(mode)
            self.app._tick()
        self.assertEqual([c[:2] for c in self.app.vision.calls], [("yolo", True)])
        self.assertIsNone(self.app.worker)

    def test_one_view_uses_analysis_then_falls_back_without_resetting_discovery(self):
        visual = snapshot()
        visual["yolo"]["result"]["detections"] = []
        discovery = self.app.discovery
        with (
            patch.object(self.app.vision, "poll", return_value=visual),
            patch.object(discovery, "update", return_value={}) as update,
        ):
            self.app._tick()
            self.assertEqual(self.app._viewport.kind, "analysis")
            self.assertIn("분석 원본", self.app.source_status.get())
            self.assertIs(update.call_args.args[1], visual)
            visual["yolo"]["result"]["age_seconds"] = 1.1
            self.app._tick()
            self.assertEqual(self.app._viewport.kind, "live")
            self.assertIn("최신 영상", self.app.source_status.get())
            self.assertNotIn("후보", self.app.detection_status.get())
            visual["connected"] = False
            self.app._tick()
            self.assertIsNone(self.app.video_panel.photo)
        self.assertIs(discovery, self.app.discovery)

    def test_lost_telemetry_does_not_claim_vehicle_stopped_or_moving(self):
        self.app.worker = FakeWorker()
        self.app.worker.state.update(
            stale=True, status={"phase": 1, "mode": "J", "target": 1, "pwm_left": 70, "pwm_right": 70}
        )
        self.app._refresh_dashboard(self.app.worker.snapshot(), {"yolo": {}})
        self.assertEqual(self.app.motion_summary.get(), "동작 상태 미확인")
        self.assertNotIn("연결됨", self.app.control_badge.get())

    def test_current_v4_forward_and_mid_balance_status_are_truthful(self):
        self.app.worker = FakeWorker()
        state = self.app.worker.state
        state["status"] = {"phase": 1, "mode": "W", "target": 0, "pwm_left": 178, "pwm_right": 202}
        self.app._refresh_dashboard(state, {"yolo": {}})
        self.assertEqual(self.app.motion_summary.get(), "전진 중")
        state["status"].update(mid_balance=True, phase=3)
        self.app._refresh_dashboard(state, {"yolo": {}})
        self.assertIn("중간 정착", self.app.motion_summary.get())

    def test_error_keeps_raw_video_and_requires_explicit_retry(self):
        self.root.update_idletasks()
        visual = snapshot()
        visual["yolo"]["error"] = "test model failure"
        visual["yolo"]["loaded"] = False
        with patch.object(self.app.vision, "poll", return_value=visual):
            calls = list(self.app.vision.calls)
            for _ in range(3):
                self.app._tick()
            self.assertEqual(self.app._viewport.kind, "live")
            self.assertEqual(self.app.vision.calls, calls)
            self.assertIn("오류", self.app.yolo_badge.get())
            self.assertEqual(self.app.loaded_model_path.get(), "미로드")
            self.app.reload_yolo()
        self.assertEqual([c[:2] for c in self.app.vision.calls[-2:]], [("yolo", False), ("yolo", True)])

    def test_new_model_reloads_inference_without_camera_or_control_restart(self):
        self.root.update_idletasks()
        self.app.worker = FakeWorker()
        vision, worker = self.app.vision, self.app.worker
        with patch(
            "ressucue.mission_control.gui.filedialog.askopenfilename", return_value="chosen/model.pt"
        ):
            self.app.choose_model()
        self.assertIs(self.app.worker, worker)
        self.assertIs(self.app.vision, vision)
        self.assertFalse(worker.calls)
        self.assertEqual([c[:2] for c in vision.calls[-2:]], [("yolo", False), ("yolo", True)])
        self.assertEqual(vision.calls[-1][2]["model_path"], "chosen/model.pt")

    def assert_contained(self, widget):
        self.assertTrue(widget.winfo_ismapped(), str(widget))
        x, y, w, h = (
            widget.winfo_rootx(),
            widget.winfo_rooty(),
            widget.winfo_width(),
            widget.winfo_height(),
        )
        self.assertGreater(w, 5)
        self.assertGreater(h, 5)
        parent = widget.master
        while parent is not None:
            px, py = parent.winfo_rootx(), parent.winfo_rooty()
            self.assertGreaterEqual(x, px - 2, str(widget))
            self.assertGreaterEqual(y, py - 2, str(widget))
            self.assertLessEqual(x + w, px + parent.winfo_width() + 2, str(widget))
            self.assertLessEqual(
                y + h,
                py + parent.winfo_height() + 2,
                f"{widget} bbox={x, y, w, h} parent={parent} bbox={px, py, parent.winfo_width(), parent.winfo_height()}",
            )
            parent = parent.master

    def test_laptop_resize_preserves_video_stop_and_all_manual_keys(self):
        self.root.deiconify()
        for width, height in ((1440, 900), (1366, 768), (1120, 650), (1000, 600)):
            self.root.geometry(f"{width}x{height}+0+0")
            self.app.select_mode("manual")
            self.settle()
            with self.subTest(size=(width, height)):
                for widget in (
                    self.app.video_panel,
                    self.app.stop_button,
                    self.app.key_overlay,
                    self.app.r_overlay,
                    self.app.fine_left_button,
                    self.app.fine_right_button,
                    self.app._manual_help,
                    self.app.map_canvas,
                ):
                    self.assert_contained(widget)
                self.assertGreaterEqual(self.app.video_panel.winfo_height(), 240)
                self.assertGreater(
                    self.app.video_panel.winfo_width(), self.app.map_canvas.winfo_width()
                )
                self.app.video_panel.show(np.zeros((480, 640, 3), np.uint8), ("test", width))
                rw, rh = self.app.video_panel.render_size
                self.assertLessEqual(rw, self.app.video_panel.winfo_width())
                self.assertLessEqual(rh, self.app.video_panel.winfo_height())
                self.assertAlmostEqual(rw / rh, 4 / 3, delta=0.01)
            self.app.select_mode("auto")
            self.settle()
            self.assert_contained(self.app.start_button)
            self.assert_contained(self.app.stop_button)

    def test_scaled_laptop_keeps_controls_inside_their_panels(self):
        for scale in (1.25, 1.5):
            self.app.close()
            self.app.cleanup_thread.join(2)
            self.root = tk.Tk()
            settings = load_config()
            settings["ui"]["scale"] = scale
            self.app = MissionApp(
                self.root,
                settings,
                demo=True,
                vision_factory=FakeVision,
                key_probe=lambda: (True, set()),
                start_input_monitor=False,
            )
            self.root.geometry("1366x768+0+0")
            self.app.select_mode("manual")
            self.settle()
            with self.subTest(scale=scale):
                for widget in (
                    self.app.video_panel,
                    self.app.stop_button,
                    self.app.key_overlay,
                    self.app.r_overlay,
                    self.app.fine_left_button,
                    self.app.fine_right_button,
                    self.app._manual_help,
                    self.app.map_canvas,
                ):
                    self.assert_contained(widget)
                self.assertGreaterEqual(self.app.map_canvas.winfo_height(), 80)
                self.assertGreaterEqual(
                    self.app._manual_help.winfo_height(), self.app._manual_help.winfo_reqheight()
                )


if __name__ == "__main__":
    unittest.main()
