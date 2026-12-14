import threading
import time
import unittest

from ressucue.mission_control.manual_input import ManualInput

from .manual_fakes import FakeWorker


class InputTests(unittest.TestCase):
    def setUp(self):
        self.worker = FakeWorker()
        self.worker.state["control_mode"] = "manual"
        self.now, self.focused, self.down = 0.0, True, set()
        self.input = ManualInput(
            lambda: self.worker, probe=lambda: (self.focused, self.down), clock=lambda: self.now
        )
        self.input.set_mode("manual")

    def tearDown(self):
        self.input.close()

    def press(self, key):
        self.down.add(key)
        return self.input.press(key)

    def release(self, key):
        self.down.discard(key)
        self.input.release(key)

    def test_w_and_s_hold_one_command_then_release_stop(self):
        for key, sign in (("w", 1), ("s", -1)):
            self.assertTrue(self.press(key))
            for _ in range(25):
                self.input.press(key)
                self.input.poll_once()
            self.assertEqual(self.worker.calls[-1], ("jog", {"direction": sign}))
            before = len(self.worker.calls)
            self.release(key)
            self.assertEqual(self.worker.calls[before:], [("stop", {})])

    def test_rotation_repeat_and_keyup_do_not_repeat_or_cancel_turn(self):
        self.assertTrue(self.press("a"))
        self.release("a")
        self.input.poll_once()
        self.assertEqual(self.worker.calls, [("manual_turn", {"value": 9000})])
        self.assertTrue(self.worker.renewals)
        self.press("d")  # 회전 중 새 입력은 무시하고 대기열에도 넣지 않는다.
        self.worker.complete()
        self.input.poll_once()
        self.assertFalse(self.input.press("d"))
        self.release("d")
        self.assertTrue(self.press("d"))
        self.assertEqual(self.worker.calls[-1], ("manual_turn", {"value": -9000}))

    def test_fine_direction_selection_is_no_motion(self):
        self.input.set_direction(-1)
        self.assertEqual(self.worker.calls, [])
        self.assertTrue(self.press("r"))
        for _ in range(40):
            self.input.press("r")
        self.assertEqual(self.worker.calls, [("manual_turn", {"value": -1000})])

    def test_conflicting_w_s_stops_and_needs_all_released(self):
        self.press("w")
        self.assertFalse(self.press("s"))
        self.assertEqual(self.worker.calls[-1], ("stop", {}))
        self.assertFalse(self.input.press("s"))
        self.release("w")
        self.release("s")
        self.assertTrue(self.press("s"))

    def test_focus_loss_and_return_held_key_does_not_restart(self):
        self.press("w")
        self.focused = False
        self.input.poll_once()
        self.focused = True
        self.assertFalse(self.input.press("w"))
        self.release("w")
        self.assertTrue(self.press("w"))

    def test_gui_age_expiry_stops_without_worker_renewal(self):
        self.press("r")
        self.now = 0.201
        self.input.poll_once()
        self.assertEqual(self.worker.calls[-1], ("stop", {}))
        self.assertEqual(self.worker.renewals, [])

    def test_disconnected_manual_does_not_restart_when_link_returns(self):
        self.press("s")
        self.worker.state["connected"] = False
        self.input.poll_once()
        self.worker.state["connected"] = True
        self.assertFalse(self.input.press("s"))
        self.assertEqual(self.worker.calls, [("jog", {"direction": -1}), ("stop", {})])

    def test_expired_or_completed_token_does_not_renew_new_command(self):
        self.press("a")
        self.worker.complete()
        self.input.poll_once()
        self.assertEqual(self.worker.renewals, [])
        self.assertFalse(self.input.press("a"))

    def test_native_escape_cancels_even_without_tk_callback(self):
        self.press("r")
        self.down.add("escape")
        self.input.poll_once()
        self.assertEqual(self.worker.calls[-1], ("stop", {}))

    def test_old_firmware_and_no_probe_cannot_start_manual(self):
        self.worker.state["manual_capable"] = False
        self.assertFalse(self.press("w"))
        self.release("w")
        self.worker.state["manual_capable"] = True
        self.input.probe = None
        self.assertFalse(self.press("w"))
        self.assertEqual(self.worker.calls, [])

    def test_native_release_stops_independently_of_blocked_display_thread(self):
        self.input.clock = time.monotonic
        self.input.touch()
        self.press("w")
        self.input.start()

        def release_native():
            time.sleep(0.035)
            self.down = set()

        thread = threading.Thread(target=release_native)
        thread.start()
        # 화면 갱신과 추론 결과 처리를 멈춰 둔 상태에서도 키 해제를 감지해야 한다.
        stopped = threading.Event()

        def observe():
            deadline = time.monotonic() + 0.15
            while time.monotonic() < deadline:
                if ("stop", {}) in self.worker.calls:
                    stopped.set()
                    return
                time.sleep(0.003)

        watcher = threading.Thread(target=observe)
        watcher.start()
        time.sleep(0.18)
        self.assertTrue(stopped.is_set())
        thread.join()
        watcher.join()


if __name__ == "__main__":
    unittest.main()
