"""합성 영상만 사용해 실시간 화면과 분석 화면 중 무엇을 보여 주는지 확인한다."""

import time
import unittest
from copy import deepcopy
from dataclasses import FrozenInstanceError
from types import SimpleNamespace

import numpy as np
from ressucue.mission_control.presentation import select_viewport

from ressucue.stream_client import Frame

STREAM = (4, 2, "camera-session")


def pixels(value):
    array = np.full((12, 16, 3), value, np.uint8)
    array.setflags(write=False)
    return array


def snapshot(*, latest=20, analyzed=17, age=0.2):
    raw, annotated = pixels(17), pixels(19)
    result = {
        "frame_key": (*STREAM, analyzed),
        "raw": raw,
        "annotated": annotated,
        "age_seconds": age,
        "stale": False,
        "detections": [{"class_name": "target"}],
        "metadata": {
            "connection_generation": STREAM[0],
            "connection_epoch": STREAM[1],
            "session_id": STREAM[2],
            "frame_id": analyzed,
        },
        "model_info": {"model_path": "resolved/model.pt", "actual_device": "cpu"},
    }
    frame = Frame(
        {"session_id": STREAM[2], "frame_id": latest},
        pixels(30),
        STREAM[1],
        time.monotonic(),
        0.01,
        "2026-12-08T00:00:00+00:00",
    )
    return {
        "connected": True,
        "state": "streaming",
        "stream_key": STREAM,
        "frame_key": (*STREAM, latest),
        "frame": frame,
        "yolo": {"enabled": True, "loaded": True, "error": None, "busy": True, "result": result},
    }


class ViewportPresentationTests(unittest.TestCase):
    def test_healthy_delayed_analysis_uses_its_original_annotated_pixels(self):
        visual = snapshot()
        chosen = select_viewport(visual)
        self.assertEqual(chosen.kind, "analysis")
        self.assertIs(chosen.image, visual["yolo"]["result"]["annotated"])
        self.assertIs(chosen.result, visual["yolo"]["result"])
        self.assertEqual(chosen.age_seconds, 0.2)
        self.assertNotEqual(chosen.key[1], visual["frame_key"])
        with self.assertRaises(FrozenInstanceError):
            chosen.kind = "live"

    def test_age_budget_is_inclusive_and_expired_result_falls_back_to_latest_raw(self):
        visual = snapshot(age=0.75)
        self.assertEqual(select_viewport(visual).kind, "analysis")
        visual["yolo"]["result"]["age_seconds"] = 0.75001
        chosen = select_viewport(visual)
        self.assertEqual(chosen.kind, "live")
        self.assertIs(chosen.image, visual["frame"].bgr)
        self.assertIsNone(chosen.result)
        self.assertGreaterEqual(chosen.age_seconds, 0.01)

    def test_bad_result_ages_and_budgets_keep_healthy_live_fallback(self):
        for age in (None, -1, float("nan"), float("inf"), "0.1", True, 10**1000):
            with self.subTest(age=age):
                self.assertEqual(select_viewport(snapshot(age=age)).kind, "live")
        for budget in (None, -1, float("nan"), float("inf"), "1", True, 10**1000):
            with self.subTest(budget=budget):
                self.assertEqual(select_viewport(snapshot(), budget).kind, "live")

    def test_loading_disabled_failed_stale_or_missing_result_uses_latest_live(self):
        cases = ({"enabled": False}, {"loaded": False}, {"error": "worker died"}, {"result": None})
        for change in cases:
            visual = snapshot()
            visual["yolo"].update(change)
            with self.subTest(change=change):
                self.assertEqual(select_viewport(visual).kind, "live")
        for field, value in (
            ("stale", True),
            ("stale", None),
            ("annotated", None),
            ("annotated", np.zeros((12, 16), np.uint8)),
            ("raw", np.zeros((3, 3, 3), np.uint8)),
        ):
            visual = snapshot()
            visual["yolo"]["result"][field] = value
            with self.subTest(field=field):
                self.assertEqual(select_viewport(visual).kind, "live")

    def test_foreign_stream_and_incoherent_result_metadata_never_select_analysis(self):
        for key in (
            (5, 2, STREAM[2], 17),
            (4, 3, STREAM[2], 17),
            (4, 2, "other", 17),
            (4, 2, STREAM[2]),
            (4, 2, STREAM[2], True),
            (*STREAM, 99),
        ):
            visual = snapshot()
            visual["yolo"]["result"]["frame_key"] = key
            with self.subTest(key=key):
                self.assertEqual(select_viewport(visual).kind, "live")
        for field, value in (
            ("connection_generation", 9),
            ("connection_epoch", 9),
            ("session_id", "other"),
            ("frame_id", 18),
        ):
            visual = snapshot()
            visual["yolo"]["result"]["metadata"][field] = value
            with self.subTest(field=field):
                self.assertEqual(select_viewport(visual).kind, "live")

    def test_disconnected_stale_stream_or_missing_current_source_is_placeholder(self):
        cases = (
            {"connected": False},
            {"state": "retrying"},
            {"frame": None},
            {"stream_key": None},
            {"frame_key": None},
            {"frame_key": (4, 2, "other", 20)},
            {"stream_key": [4, True, STREAM[2]]},
        )
        for change in cases:
            visual = snapshot()
            visual.update(change)
            with self.subTest(change=change):
                chosen = select_viewport(visual)
                self.assertEqual(chosen.kind, "empty")
                self.assertIsNone(chosen.image)
                self.assertIsNone(chosen.age_seconds)
        visual = snapshot()
        visual["frame"].header["frame_id"] = 999
        self.assertEqual(select_viewport(visual).kind, "empty")
        visual = snapshot()
        visual["frame"] = SimpleNamespace(bgr=pixels(0), key=None, age=lambda: 0.1)
        self.assertEqual(select_viewport(visual).kind, "empty")
        for age in (None, -1, float("nan"), float("inf")):
            visual["frame"] = SimpleNamespace(
                bgr=pixels(0), key=(*STREAM[1:], 20), age=lambda age=age: age
            )
            self.assertEqual(select_viewport(visual).kind, "empty")
        for visual in (None, {}, [], "bad"):
            self.assertEqual(select_viewport(visual).kind, "empty")

    def test_cache_key_distinguishes_representation_generation_and_model(self):
        visual = snapshot(latest=17)
        analysis = select_viewport(visual)
        self.assertEqual(select_viewport(visual).key, analysis.key)
        visual["yolo"]["loaded"] = False
        self.assertNotEqual(select_viewport(visual).key, analysis.key)
        visual["yolo"]["loaded"] = True
        visual["yolo"]["result"]["result_generation"] = 2
        generation = select_viewport(visual)
        self.assertNotEqual(generation.key, analysis.key)
        visual["yolo"]["result"]["model_info"]["model_path"] = "resolved/reloaded.pt"
        self.assertNotEqual(select_viewport(visual).key, generation.key)
        before = select_viewport(visual)
        visual["yolo"]["result"]["annotated"] = pixels(19)
        self.assertNotEqual(select_viewport(visual).key, before.key)

    def test_selection_does_not_copy_or_mutate_discovery_snapshot(self):
        visual = snapshot()
        before = deepcopy(visual)
        image = visual["yolo"]["result"]["annotated"]
        result = visual["yolo"]["result"]
        chosen = select_viewport(visual)
        self.assertIs(chosen.image, image)
        self.assertIs(chosen.result, result)
        self.assertIs(visual["yolo"]["result"], result)
        for key in ("frame_key", "stream_key", "connected", "state"):
            self.assertEqual(visual[key], before[key])
        for key in ("metadata", "detections", "age_seconds", "frame_key", "model_info"):
            self.assertEqual(result[key], before["yolo"]["result"][key])
        np.testing.assert_array_equal(image, before["yolo"]["result"]["annotated"])
        self.assertFalse(image.flags.writeable)


if __name__ == "__main__":
    unittest.main()
