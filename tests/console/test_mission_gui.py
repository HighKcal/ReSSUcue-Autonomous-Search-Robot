"""모의 입력과 가짜 제어 작업을 연결해 Tk 버튼과 키 해제 동작을 확인한다."""

import copy
import gc
import json
import os
import tempfile
import tkinter as tk
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from ressucue.mission_control.key_overlay import DOWN_FILL, IDLE_FILL

from ressucue.mission_control.config import load_config, manual_value
from ressucue.mission_control.gui import MissionApp
from .preview import demo_map

from .manual_fakes import FakeVision, FakeWorker


@unittest.skipIf(os.environ.get("RESSUCUE_NO_TK") == "1", "화면 없는 실행")
class GuiTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = tk.Tk()
        self.root.withdraw()
        self.down = set()
        settings = load_config()
        settings["yolo"]["auto_start"] = False  # 수동 조작만 따로 시험하므로 추론을 시작하지 않는다.
        self.app = MissionApp(
            self.root,
            settings,
            db_path=Path(self.temp.name) / "mission.sqlite3",
            worker_factory=FakeWorker,
            vision_factory=FakeVision,
            key_probe=lambda: (True, self.down),
            start_input_monitor=False,
        )
        self.app.host.set("pi.example")

    def tearDown(self):
        self.app.close()
        self.app.cleanup_thread.join(1)
        self.temp.cleanup()
        self.app = self.root = None
        gc.collect()  # 이후 작업자 스레드에서 화면 객체가 정리되지 않도록 여기서 참조를 회수한다.

    def manual(self):
        self.app.connect()
        self.app.select_mode("manual")
        self.app.worker.settle_mode()
        self.app._tick()

    def press(self, key):
        self.down.add(key)
        with patch.object(self.root, "focus_get", return_value=self.app.key_overlay):
            return self.app._key_down(SimpleNamespace(keysym=key))

    def release(self, key):
        self.down.discard(key)
        self.app._key_up(SimpleNamespace(keysym=key))
        self.root.update_idletasks()

    def test_opening_window_does_not_connect_or_move(self):
        self.assertIsNone(self.app.worker)
        self.assertEqual(self.app.vision.calls, [])
        self.assertEqual(str(self.app.start_button["state"]), "disabled")

    def test_loaded_model_identity_uses_worker_result_not_selection(self):
        self.app.model.set("selected-but-not-loaded.pt")
        info = {
            "model_path": "actual/model.pt",
            "actual_device": "cpu",
            "classes": {"0": "rescue_target"},
            "config": {"input_size": 640, "conf": 0.25, "iou": 0.45},
        }
        visual = {"yolo": {"enabled": True, "loaded": True, "model_info": info}}
        with patch.object(self.app.vision, "poll", return_value=visual):
            self.app._tick()
        self.assertEqual(self.app.loaded_model_path.get(), "actual/model.pt")
        self.assertIn("CPU", self.app.yolo_runtime_status.get())
        self.assertIn("640", self.app.yolo_runtime_status.get())
        self.assertIn("rescue_target", self.app.yolo_runtime_status.get())
        self.app._tick()  # 모델을 내리면 이전 모델의 경로와 실행 장치도 화면에서 지운다.
        self.assertEqual(self.app.loaded_model_path.get(), "미로드")
        self.assertNotIn("CPU", self.app.yolo_runtime_status.get())

    def test_connect_only_then_explicit_auto_start(self):
        self.app.connect()
        self.app._tick()
        self.assertEqual(self.app.worker.calls, [("connect", {})])
        self.app.start_button.invoke()
        self.assertEqual(self.app.worker.calls[-1], ("start", {}))

    def test_auto_has_no_manual_buttons_and_manual_has_keycaps(self):
        self.assertEqual(self.app.manual_panel.winfo_manager(), "")
        self.assertEqual(self.app.auto_panel.winfo_manager(), "pack")
        self.app.select_mode("manual")
        self.assertEqual(self.app.auto_panel.winfo_manager(), "")
        self.assertEqual(self.app.manual_panel.winfo_manager(), "pack")
        self.assertEqual(set(self.app.key_overlay._items), set("wasd"))
        self.assertEqual(set(self.app.r_overlay._items), {"r"})
        self.assertEqual(str(self.app.stop_button["state"]), "normal")

    def test_w_hold_one_command_release_stop_and_colors_restore(self):
        self.manual()
        self.press("w")
        for _ in range(20):
            self.press("w")
        self.assertEqual(
            [c for c in self.app.worker.calls if c[0] == "jog"], [("jog", {"direction": 1})]
        )
        box = self.app.key_overlay._items["w"][0]
        self.assertEqual(self.app.key_overlay.itemcget(box, "fill"), DOWN_FILL)
        self.release("w")
        self.assertEqual(self.app.worker.calls[-1], ("stop", {}))
        self.assertEqual(self.app.key_overlay.itemcget(box, "fill"), IDLE_FILL)

    def test_a_d_and_r_emit_fixed_signs_once_per_new_press(self):
        self.manual()
        for key, target in [("a", 9000), ("d", -9000), ("r", 1000)]:
            self.press(key)
            for _ in range(15):
                self.press(key)
            self.release(key)
            self.assertEqual(self.app.worker.calls[-1], ("manual_turn", {"value": target}))
            self.app.worker.complete()
            self.app.manual_input.poll_once()
        before = len(self.app.worker.calls)
        self.app.fine_right_button.invoke()
        self.assertEqual(len(self.app.worker.calls), before)
        self.press("r")
        self.assertEqual(self.app.worker.calls[-1], ("manual_turn", {"value": -1000}))

    def test_text_entry_wasd_is_not_intercepted(self):
        self.manual()
        before = list(self.app.worker.calls)
        self.down = {"w"}
        with patch.object(self.root, "focus_get", return_value=self.app.host_entry):
            self.assertIsNone(self.app._key_down(SimpleNamespace(keysym="w")))
        self.assertEqual(self.app.worker.calls, before)
        self.assertEqual(self.app.manual_input.pressed, frozenset())

    def test_text_focus_cancels_existing_manual(self):
        self.manual()
        self.press("w")
        self.app._focus_in(SimpleNamespace(widget=self.app.host_entry))
        self.assertEqual(self.app.worker.calls[-1], ("stop", {}))

    def test_mode_pending_blocks_keys_until_new_press_after_handoff(self):
        self.app.connect()
        self.app.select_mode("manual")
        self.press("w")
        self.app.worker.settle_mode()
        self.app._tick()
        self.press("w")
        self.assertFalse(any(c[0] == "jog" for c in self.app.worker.calls))
        self.release("w")
        self.press("w")
        self.assertEqual(self.app.worker.calls[-1], ("jog", {"direction": 1}))

    def test_stop_during_mode_handoff_restores_actual_selection(self):
        self.app.connect()
        self.app.select_mode("manual")
        self.assertEqual(self.app.selected_mode, "manual")
        self.app.stop_button.invoke()
        self.app._tick()
        self.assertEqual(self.app.selected_mode, "auto")
        self.assertEqual(self.app.manual_panel.winfo_manager(), "")
        self.app.select_mode("manual")
        self.assertTrue(self.app.worker.state["mode_transition"])
        self.assertFalse(any(c[0] in ("start", "jog", "manual_turn") for c in self.app.worker.calls))

    def test_switch_retains_worker_map_camera_yolo_and_pin_processing(self):
        self.app.connect()
        self.app.toggle_yolo()
        worker, vision, discovery = self.app.worker, self.app.vision, self.app.discovery
        calls = list(vision.calls)
        polls = vision.poll_count
        worker.state["map"]["pose"]["x_mm"] = 450
        self.app.select_mode("manual")
        worker.settle_mode()
        self.app._tick()
        self.assertIs(self.app.worker, worker)
        self.assertIs(self.app.vision, vision)
        self.assertIs(self.app.discovery, discovery)
        self.assertTrue(vision.enabled)
        self.assertEqual(vision.calls, calls)
        self.assertGreater(vision.poll_count, polls)
        self.assertEqual(self.app.latest_map["pose"]["x_mm"], 450)
        self.app.select_mode("auto")
        worker.settle_mode()
        self.app._tick()
        self.assertFalse(any(c[0] == "start" for c in worker.calls))
        self.assertEqual(vision.calls, calls)

    def test_busy_disables_start_but_stop_works_in_both_modes(self):
        self.app.connect()
        self.app.worker.state["ready"] = False
        self.app._tick()
        self.app.start_button.invoke()
        self.assertEqual(self.app.worker.calls, [("connect", {})])
        self.app.stop_button.invoke()
        self.assertEqual(self.app.worker.calls[-1], ("stop", {}))

    def test_disconnect_is_cancel_and_reconnect_needs_new_input(self):
        self.manual()
        self.press("w")
        worker = self.app.worker
        self.app.connect()
        self.assertEqual(worker.calls[-1], ("close", {}))
        self.assertIn(("stop", {}), worker.calls)
        self.app._tick()
        self.assertIsNone(self.app.worker)
        self.assertEqual(self.app.manual_input.pressed, frozenset())

    def test_yolo_toggle_and_map_no_data(self):
        self.app.toggle_yolo()
        self.assertTrue(self.app.vision.enabled)
        self.app.toggle_yolo()
        self.assertFalse(self.app.vision.enabled)
        self.app.map_canvas.draw({})
        self.app.map_canvas.draw(demo_map())
        self.assertTrue(self.app.map_canvas.find_withtag("discovery-pin"))

    def test_discovery_pin_is_display_only_and_saved_in_manual_mode(self):
        self.manual()
        expected = {
            "x_mm": 600,
            "y_mm": 0,
            "estimated": True,
            "meaning": "vehicle_position_at_confirmed_target_turn",
        }

        class CompletedPin:
            cancelled = False

            def cancel(inner):
                inner.cancelled = True

            def update(inner, model, visual):
                return {
                    "pins": [copy.deepcopy(expected)],
                    "discovery_status": "목표 확인 회전 위치(추정)",
                }

        pin = CompletedPin()
        self.app.discovery = pin
        before = list(self.app.worker.calls)
        self.app._last_map_draw = 0
        self.app._tick()
        self.assertEqual(self.app.worker.calls, before)
        self.assertEqual(self.app.latest_map["pins"], [expected])
        self.assertTrue(self.app.map_canvas.find_withtag("discovery-pin"))
        self.app.session_dir = Path(self.temp.name) / "saved"
        self.app.save_map()
        saved = json.loads(next(self.app.session_dir.glob("*.json")).read_text(encoding="utf-8"))
        self.assertEqual(saved["map"]["pins"], [expected])
        self.app.stop_button.invoke()
        self.assertTrue(pin.cancelled)

    def test_internal_fine_value_remains_angle_target(self):
        self.assertEqual(manual_value("10", turn=True), 1000)
        self.assertEqual(manual_value("10", turn=True, direction=-1), -1000)
        self.assertNotIn("10", self.app.fine_left_button["text"] + self.app.fine_right_button["text"])


if __name__ == "__main__":
    unittest.main()
