"""모의 수신기와 추론 작업자로 영상과 분석 결과가 올바르게 연결되는지 확인한다."""

import threading
import time
import unittest
from copy import deepcopy
from unittest.mock import patch

import numpy as np

from ressucue.mission_control.vision import VisionController
from ressucue.stream_client import Frame


class FakeStream:
    instances = []

    def __init__(self, host, port, **settings):
        self.host, self.port, self.settings = host, port, settings
        self.lock = threading.Lock()
        self.latest = None
        self.state, self.detail, self.epoch = "connecting", "connecting", 1
        self.received = 0
        self.started = self.stopped = self.joined = False
        self.instances.append(self)

    def start(self):
        self.started = True

    def publish(self, frame_id, *, session="camera", epoch=1, value=0, age=0):
        pixels = np.full((24, 32, 3), value, np.uint8)
        pixels.setflags(write=False)
        self.latest = Frame(
            {"session_id": session, "frame_id": frame_id, "width": 32, "height": 24},
            pixels,
            epoch,
            time.monotonic(),
            age,
            "2026-12-07T00:00:00+00:00",
        )
        self.epoch, self.state = epoch, "streaming"
        self.received += 1

    def read(self):
        return self.latest, self.state, self.detail, self.epoch

    def is_current(self, frame):
        return (
            self.state == "streaming"
            and frame.epoch == self.epoch
            and frame.age() < self.settings["stale"]
        )

    def stop(self):
        self.stopped = True

    def join(self, timeout):
        self.joined = True


class FakeYolo:
    instances = []
    close_gate = None

    def __init__(self, python_executable=None):
        self.python_executable = python_executable
        self.pending = self.ready = None
        self.calls = []
        self.closed = False
        self.instances.append(self)

    @property
    def busy(self):
        return self.pending is not None

    def load(self, model_path, token, **settings):
        return self._submit("load", None, {}, token, model_path)

    def submit(self, raw, metadata, token, **settings):
        return self._submit("infer", raw, metadata, token, settings["model_path"])

    def _submit(self, kind, raw, metadata, token, model_path):
        if self.busy:
            raise AssertionError("Controller queued a second job")
        raw = None if raw is None else raw.copy()
        self.pending = dict(kind=kind, raw=raw, metadata=deepcopy(metadata), token=deepcopy(token))
        self.calls.append((kind, model_path, token))
        return True

    def complete(self, *, error=None):
        self.ready = dict(
            self.pending,
            ok=not error,
            error=error,
            detections=[
                {"xyxy": [1, 1, 4, 4], "confidence": 0.8, "class_id": 0, "class_name": "candidate"}
            ],
            inference_seconds=0.012,
            total_seconds=0.03,
            model_info={"classes": {"0": "candidate"}},
        )
        if self.pending["raw"] is not None:
            self.ready["boxes"] = self.pending["raw"] + 1

    def poll(self):
        result = self.ready
        if result is not None:
            self.ready = self.pending = None
        return result

    def close(self):
        if self.close_gate is not None:
            self.close_gate.wait(1)
        self.closed = True


def wait_for(predicate):
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.002)
    raise AssertionError("Asynchronous lifecycle did not finish")


class MissionVisionTests(unittest.TestCase):
    def setUp(self):
        FakeStream.instances = []
        FakeYolo.instances = []
        FakeYolo.close_gate = None
        self.patches = [
            patch("ressucue.mission_control.vision.StreamClient", FakeStream),
            patch("ressucue.mission_control.vision.LiveYoloManager", FakeYolo),
            patch(
                "ressucue.mission_control.vision.socket.getaddrinfo",
                return_value=[(2, 1, 6, "", ("192.0.2.5", 8765))],
            ),
        ]
        for item in self.patches:
            item.start()
        self.controller = VisionController({"yolo": {"model_path": "chosen-local.pt"}})
        self.addCleanup(self.cleanup)

    def cleanup(self):
        if FakeYolo.close_gate:
            FakeYolo.close_gate.set()
        self.controller.close()
        self.assertTrue(self.controller.wait_closed(2))
        for item in reversed(self.patches):
            item.stop()

    def connect(self):
        self.controller.connect("camera.local")
        wait_for(lambda: FakeStream.instances and FakeStream.instances[-1].started)
        return FakeStream.instances[-1]

    def infer_first(self, stream):
        stream.publish(1, value=10)
        self.controller.set_yolo(True)
        loading = self.controller.poll()
        self.assertIsNone(loading["inference_source"])
        manager = FakeYolo.instances[-1]
        self.assertEqual(manager.pending["kind"], "load")
        manager.complete()
        self.controller.poll()
        self.assertEqual(manager.pending["kind"], "infer")
        return manager

    def test_nothing_starts_without_explicit_request(self):
        result = self.controller.poll()
        self.assertFalse(result["connected"])
        self.assertFalse(result["yolo"]["enabled"])
        self.assertIsNone(result["stream_key"])
        self.assertIsNone(result["inference_source"])
        self.assertEqual(FakeStream.instances, [])
        self.assertEqual(FakeYolo.instances, [])

    def test_loaded_identity_available_without_camera_and_cleared_on_restart(self):
        self.controller.set_yolo(True)
        self.assertIsNone(self.controller.poll()["yolo"]["model_info"])
        manager = FakeYolo.instances[-1]
        manager.complete()
        manager.ready["model_info"].update(model_path="resolved/model.pt", actual_device="cpu")
        loaded = self.controller.poll()["yolo"]
        self.assertTrue(loaded["loaded"])
        self.assertEqual(loaded["model_info"]["actual_device"], "cpu")
        loaded["model_info"]["model_path"] = "external mutation"
        self.assertEqual(
            self.controller.poll()["yolo"]["model_info"]["model_path"], "resolved/model.pt"
        )
        self.controller.set_yolo(True, model_path="different.pt")
        restarting = self.controller.poll()["yolo"]
        self.assertFalse(restarting["loaded"])
        self.assertIsNone(restarting["model_info"])
        self.controller.set_yolo(False)
        self.assertIsNone(self.controller.poll()["yolo"]["model_info"])

    def test_numeric_address_and_bounded_latest_frame_pairing(self):
        stream = self.connect()
        self.assertEqual(stream.host, "192.0.2.5")
        manager = self.infer_first(stream)
        for frame_id in range(2, 101):
            stream.publish(frame_id, value=20)
            state = self.controller.poll()
        self.assertEqual(len(manager.calls), 2)  # 모델 불러오기와 첫 번째 영상만 요청했다.
        manager.complete()
        state = self.controller.poll()
        result = state["yolo"]["result"]
        self.assertEqual(state["frame_key"][-1], 100)
        self.assertEqual(result["frame_key"][-1], 1)
        self.assertEqual(result["metadata"]["frame_id"], 1)
        self.assertTrue(np.all(result["raw"] == 10))
        self.assertTrue(np.all(result["annotated"] == 11))
        self.assertEqual(result["inference_ms"], 12)
        self.assertEqual(manager.pending["metadata"]["frame_id"], 100)
        self.assertEqual(len(manager.calls), 3)  # 2번부터 99번까지 영상을 모두 줄 세우지 않는다.

    def test_pending_and_delayed_result_identify_original_frame_as_live_frame_advances(self):
        stream = self.connect()
        manager = self.infer_first(stream)
        before = self.controller.poll()
        original_key = before["inference_source"]["frame_key"]
        self.assertEqual(original_key, before["frame_key"])
        self.assertEqual(len(original_key), 4)
        self.assertEqual(original_key[:-1], before["stream_key"])
        before["inference_source"]["frame_key"] = ("external mutation",)
        # 분석이 끝나기 전에도 차량은 다음 이동과 회전을 시작할 수 있다.
        stream.publish(2)
        during = self.controller.poll()
        self.assertEqual(during["inference_source"]["frame_key"], original_key)
        self.assertNotEqual(during["frame_key"], original_key)
        manager.complete()
        after = self.controller.poll()
        self.assertEqual(after["yolo"]["result"]["frame_key"], original_key)
        self.assertEqual(after["inference_source"]["frame_key"][-1], 2)

    def test_stream_identity_survives_staleness_but_not_disconnect(self):
        stream = self.connect()
        stream.publish(3)
        initial = self.controller.poll()
        self.assertEqual(initial["stream_key"], initial["frame_key"][:-1])
        with patch(
            "ressucue.mission_control.vision.time.monotonic", return_value=time.monotonic() + 10
        ):
            stale = self.controller.poll()
        self.assertFalse(stale["connected"])
        self.assertEqual(stale["stream_key"], initial["stream_key"])
        self.controller.disconnect()
        disconnected = self.controller.poll()
        self.assertIsNone(disconnected["stream_key"])
        self.assertIsNone(disconnected["inference_source"])

    def test_snapshots_readonly_and_metadata_private(self):
        stream = self.connect()
        manager = self.infer_first(stream)
        manager.complete()
        state = self.controller.poll()
        with self.assertRaises(ValueError):
            state["frame"].bgr[0, 0] = 100
        with self.assertRaises(ValueError):
            state["yolo"]["result"]["raw"][0, 0] = 100
        with self.assertRaises(ValueError):
            state["yolo"]["result"]["annotated"][0, 0] = 100
        state["frame"].header["frame_id"] = 99
        state["yolo"]["result"]["metadata"]["frame_id"] = 99
        state["yolo"]["result"]["detections"].clear()
        again = self.controller.poll()
        self.assertEqual(again["frame"].header["frame_id"], 1)
        self.assertEqual(again["yolo"]["result"]["metadata"]["frame_id"], 1)
        self.assertEqual(len(again["yolo"]["result"]["detections"]), 1)

    def test_stale_input_not_submitted_and_frozen_result_is_marked(self):
        stream = self.connect()
        manager = self.infer_first(stream)
        manager.complete()
        self.controller.poll()
        future = time.monotonic() + 10
        with patch("ressucue.mission_control.vision.time.monotonic", return_value=future):
            state = self.controller.poll()
        self.assertFalse(state["connected"])
        self.assertTrue(state["yolo"]["result"]["stale"])
        self.assertGreater(state["yolo"]["result"]["age_seconds"], 9)
        self.assertEqual(state["received_fps"], 0)
        self.assertEqual(len(manager.calls), 2)
        stream.publish(2, age=3)
        self.controller.poll()
        self.assertEqual(len(manager.calls), 2)

    def test_epoch_change_discards_pending_old_result(self):
        stream = self.connect()
        manager = self.infer_first(stream)
        old_token = deepcopy(manager.pending["token"])
        stream.publish(1, session="new-camera", epoch=2, value=50)
        replaced = self.controller.poll()
        self.assertIsNone(replaced["yolo"]["result"])
        self.assertIsNone(replaced["inference_source"])
        self.assertEqual(replaced["stream_key"][-2:], (2, "new-camera"))
        manager.complete()
        state = self.controller.poll()
        self.assertIsNone(state["yolo"]["result"])
        self.assertNotEqual(manager.pending["token"], old_token)
        manager.complete()
        result = self.controller.poll()["yolo"]["result"]
        self.assertEqual(result["metadata"]["session_id"], "new-camera")
        self.assertEqual(result["frame_key"][:-1], replaced["stream_key"])
        self.assertTrue(np.all(result["raw"] == 50))

    def test_disconnect_clears_frame_and_pending_completion_immediately(self):
        stream = self.connect()
        manager = self.infer_first(stream)
        self.controller.disconnect()
        manager.complete()
        state = self.controller.poll()
        self.assertIsNone(state["frame"])
        self.assertIsNone(state["yolo"]["result"])
        self.assertFalse(state["connected"])
        wait_for(lambda: stream.stopped and stream.joined)

    def test_auto_retry_clears_completed_result_and_same_frame_not_resubmitted(self):
        stream = self.connect()
        manager = self.infer_first(stream)
        manager.complete()
        self.assertIsNotNone(self.controller.poll()["yolo"]["result"])
        for _ in range(10):
            self.controller.poll()
        self.assertEqual(len(manager.calls), 2)
        stream.state, stream.latest = "retrying", None
        state = self.controller.poll()
        self.assertIsNone(state["frame"])
        self.assertIsNone(state["yolo"]["result"])
        self.assertEqual(state["state"], "retrying")
        self.assertIsNone(state["stream_key"])

    def test_same_frame_does_not_create_another_inference(self):
        stream = self.connect()
        manager = self.infer_first(stream)
        pending = self.controller.poll()["inference_source"]
        for _ in range(5):
            self.assertEqual(self.controller.poll()["inference_source"], pending)
        manager.complete()
        completed = self.controller.poll()["yolo"]["result"]
        for _ in range(5):
            state = self.controller.poll()
            self.assertIsNone(state["inference_source"])
            self.assertEqual(state["yolo"]["result"]["frame_key"], completed["frame_key"])
        self.assertEqual(len(manager.calls), 2)

    def test_model_switch_waits_for_old_cleanup_and_old_completion_cannot_return(self):
        stream = self.connect()
        manager = self.infer_first(stream)
        FakeYolo.close_gate = threading.Event()
        before = time.monotonic()
        self.controller.set_yolo(True, model_path="replacement.pt")
        self.assertLess(time.monotonic() - before, 0.1)
        manager.complete()
        self.assertIsNone(self.controller.poll()["yolo"]["result"])
        self.controller.set_yolo(True, model_path="final.pt")
        self.controller.poll()
        self.assertEqual(len(FakeYolo.instances), 1)
        FakeYolo.close_gate.set()
        wait_for(lambda: manager.closed)
        self.controller.poll()
        new = FakeYolo.instances[-1]
        self.assertEqual(new.calls[0][1], "final.pt")

    def test_yolo_failure_keeps_video_alive_and_explicit_restart_recovers(self):
        stream = self.connect()
        manager = self.infer_first(stream)
        manager.complete(error="worker died")
        state = self.controller.poll()
        self.assertTrue(state["connected"])
        self.assertEqual(state["yolo"]["error"], "worker died")
        self.controller.poll()
        self.assertEqual(len(FakeYolo.instances), 1)
        wait_for(lambda: manager.closed)
        self.controller.set_yolo(True)
        self.controller.poll()
        self.assertEqual(len(FakeYolo.instances), 2)
        self.assertIsNone(self.controller.poll()["yolo"]["error"])

    def test_missing_model_is_visible_error_without_worker_or_download(self):
        self.controller._yolo_config.clear()
        self.controller.set_yolo(True)
        state = self.controller.poll()
        self.assertTrue(state["yolo"]["error"])
        self.assertEqual(FakeYolo.instances, [])
        self.controller.set_yolo(False)
        self.assertIsNone(self.controller.poll()["yolo"]["error"])

    def test_stream_change_cannot_hide_model_load_failure_or_retry_it_automatically(self):
        stream = self.connect()
        self.controller.set_yolo(True)
        self.controller.poll()
        manager = FakeYolo.instances[-1]
        stream.publish(1, session="new-session", epoch=2)
        self.controller.poll()
        manager.complete(error="missing local model")
        state = self.controller.poll()
        self.assertEqual(state["yolo"]["error"], "missing local model")
        self.assertTrue(state["connected"])
        self.controller.poll()
        self.assertEqual(len(manager.calls), 1)

    def test_invalid_address_port_is_visible_error_without_ui_exception(self):
        for port in ("abc", None, -1, 0, 65536, True):
            self.controller.connect("camera.local", port)
            state = self.controller.poll()
            self.assertEqual(state["state"], "error")
            self.assertFalse(state["connected"])
        self.assertEqual(FakeStream.instances, [])

    def test_dns_block_never_blocks_disconnect_or_close_and_late_answer_discarded(self):
        entered, release = threading.Event(), threading.Event()

        def resolve(*args):
            entered.set()
            release.wait(2)
            return [(2, 1, 6, "", ("192.0.2.6", 8765))]

        with patch("ressucue.mission_control.vision.socket.getaddrinfo", side_effect=resolve):
            self.controller.connect("waiting.local")
            self.assertTrue(entered.wait(1))
            before = time.monotonic()
            self.controller.disconnect()
            self.controller.close()
            self.assertLess(time.monotonic() - before, 0.1)
            self.assertFalse(self.controller.wait_closed(0.01))
            release.set()
            self.assertTrue(self.controller.wait_closed(1))
            self.assertEqual(FakeStream.instances, [])

    def test_received_fps_uses_decoded_receive_count_including_skips(self):
        stream = self.connect()
        stream.publish(1)
        started = time.monotonic()
        with patch("ressucue.mission_control.vision.time.monotonic", return_value=started):
            self.controller.poll()
        for number in range(2, 12):
            stream.publish(number)
        with patch("ressucue.mission_control.vision.time.monotonic", return_value=started + 0.25):
            state = self.controller.poll()
        self.assertEqual(state["received_fps"], 40)
        self.assertEqual(state["frame_key"][-1], 11)


if __name__ == "__main__":
    unittest.main()
