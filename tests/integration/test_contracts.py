"""PC, Pi, Uno의 제출용 설정과 신호를 서로 대조한다."""

from __future__ import annotations

import hashlib
import io
import json
import re
from pathlib import Path
import unittest
from unittest.mock import patch

import cv2
import numpy as np
from pi import stream_protocol as sender
from ressucue.mission_control.status_text import FIRMWARE, stopped_label

from ressucue import stream_protocol as receiver
from ressucue.mission_control.config import _check_motion, load_config
from ressucue.mission_control.mapping import TelemetryMap
from ressucue.project_paths import PROJECT_ROOT as ROOT
from ressucue.stream_client import Frame, decode_frame

from .simulate import OBSERVATIONS, run_scenario


# 컴파일한 결과와 원본 코드를 분리해 보관하고 지문으로 연결한다.
TEST_ROOT = Path(__file__).resolve().parents[2]


class TestSubmission(unittest.TestCase):
    def test_device_contract(self):
        cfg = load_config()
        motion = cfg["motion"]
        self.assertEqual(motion["front_stop_mm"], 150)
        self.assertEqual(cfg["navigation"]["front_geometry"]["front_sensor_offset_mm"], 80)
        self.assertEqual(cfg["navigation"]["turn_target_fraction"], 0.5)
        self.assertEqual(TelemetryMap(cfg).front_offset, 80)
        self.assertNotIn("ignore_ultrasonic_motion", motion)
        self.assertEqual(
            [motion["base_pwm"] + sign * motion["forward_straight_bias"] for sign in (1, -1)],
            [174, 192],
        )
        self.assertEqual(cfg["transport"]["baud"], 115200)
        self.assertEqual(cfg["transport"]["port"], cfg["tunnel"]["remote_port"])
        self.assertEqual(cfg["vision"]["port"], 8765)
        self.assertFalse("preset" in cfg or "route_list" in cfg)
        header = (ROOT / "uno/ressucue/settings_generated.h").read_text(encoding="utf-8")
        constants = {k: int(v) for k, v in re.findall(r"constexpr int32_t (\w+) = (-?\d+)L;", header)}
        self.assertEqual(constants, motion)
        report = json.loads((TEST_ROOT / "tests/fixtures/uno/memory_report.json").read_text(encoding="utf-8"))
        self.assertEqual(report["firmware"], FIRMWARE)
        image = (TEST_ROOT / "tests/fixtures/uno" / report["hex"]).read_bytes()
        self.assertEqual(hashlib.sha256(image).hexdigest(), report["hex_sha256"])
        self.assertEqual(
            hashlib.sha256((ROOT / "configs/motion.json").read_bytes()).hexdigest(),
            report["settings_sha256"],
        )
        self.assertEqual(hashlib.sha256(header.encode()).hexdigest(), report["generated_header_sha256"])

    def test_mismatches_cannot_be_silently_used(self):
        for section, key, value in (
            ("motion", "front_stop_mm", 0),
            ("motion", "ignore_ultrasonic_motion", 1),
            ("navigation", "turn_target_fraction", 1),
            ("navigation", "mm_per_edge", 9425),
        ):
            cfg = load_config()
            cfg[section][key] = value
            with self.assertRaises(ValueError):
                _check_motion(cfg)

    def test_model_identity(self):
        cfg = load_config()
        y = cfg["yolo"]
        self.assertEqual((y["input_size"], y["conf"], y["iou"]), (640, 0.25, 0.45))
        self.assertEqual(cfg["discovery"]["target_classes"], ["rescue_target"])
        model = ROOT / "models/yolo-final/model.pt"
        self.assertEqual(str(model), y["model_path"])
        card = json.loads(model.with_name("model-card.json").read_text(encoding="utf8"))
        self.assertEqual(card["classes"], {"0": "rescue_target"})
        self.assertFalse(card["independent_test"])
        self.assertEqual(hashlib.sha256(model.read_bytes()).hexdigest(), card["sha256"])

    def test_no_camera_or_model_needed_for_navigation(self):
        self.assertEqual(stopped_label({"motion_capable": False}, False)[0], "주행 잠금")
        self.assertEqual(
            stopped_label({"navigation": {"phase": "FRONT_OBSERVE"}}, False)[0], "앞벽 도착"
        )
        self.assertIn("소진", stopped_label({"navigation": {"phase": "EXHAUSTED"}}, False)[1])

    def test_autonomous_observations(self):
        for form in OBSERVATIONS:
            with self.subTest(junction=form):
                first, entry, end, trace = run_scenario(form)
                self.assertEqual(trace[0], ("W", 0))
                if form == "막다름":
                    self.assertEqual(trace, [("W", 0)])
                    self.assertEqual(end["phase"], "EXHAUSTED")
                    continue
                self.assertEqual(end["phase"], "CRUISE")
                self.assertEqual(
                    [v for m, v in entry if m == "T"], [9000 if form in ("ㄱ-좌", "ㅓ") else -9000]
                )
                self.assertEqual(("P", 0) in entry, form in ("ㅏ", "ㅓ", "+"))
                ports = first["stack"][-1]["ports"]
                self.assertEqual(
                    ports["0"], "BLOCKED" if form in ("ㄱ-좌", "ㄱ-우", "ㅜ") else "UNVISITED"
                )
                if form in ("ㅜ", "+"):
                    self.assertEqual(ports["3"], "UNVISITED")
                if form == "ㅜ":
                    # 180도 이후 이전 왼쪽 출구는 복귀 기준 직진이다. 새 90도 회전은 필요 없다.
                    self.assertEqual([v for m, v in trace[len(entry) :] if m == "T"], [18000])
                    self.assertEqual(end["heading"], 3)
                    self.assertEqual(end["stack"][-1]["departed_port"], 3)

    def test_calibration_only_changes_a_measured_pivot(self):
        first = run_scenario("ㄱ-우")[0]
        cfg = load_config()
        cfg["navigation"]["front_geometry"]["front_sensor_offset_mm"] += 20
        other = run_scenario("ㄱ-우", settings=cfg)[0]
        a, b = (s["stack"][0]["first_visit"]["front_plan"] for s in (first, other))
        self.assertAlmostEqual(b["movement_mm"] - a["movement_mm"], 10, delta=1)
        self.assertEqual(a["pivot_selection"]["front_guard_unchanged_mm"], 150)


class PartialSocket(io.BytesIO):
    def recv(self, n):
        return self.read(min(7, n))

    def settimeout(self, delay):
        if not delay > 0:
            raise TimeoutError


class TestCameraContract(unittest.TestCase):
    def test_pi_packet_to_pc_two_consecutive_fragmented_frames(self):
        success, encoded = cv2.imencode(".jpg", np.zeros((48, 64, 3), dtype=np.uint8))
        self.assertTrue(success)
        jpeg = encoded.tobytes()
        fields = dict(
            session_id="1" * 32,
            width=64,
            height=48,
            jpeg_bytes=len(jpeg),
            encoded_monotonic_ns=12345,
            encoded_utc_ns=12345678,
            sender_age_ns=1,
        )
        frames = [sender.pack_frame(dict(fields, frame_id=i), jpeg) for i in (10, 11)]
        sock = PartialSocket(b"".join(frames))
        self.assertEqual(sender.REQUEST, receiver.REQUEST)
        for expected in (10, 11):
            header, jpeg = receiver.recv_frame(sock)
            self.assertEqual(header["frame_id"], expected)
            raw = decode_frame(header, jpeg)
            self.assertEqual(raw.shape, (48, 64, 3))
            self.assertFalse(raw.flags.writeable)
        with self.assertRaises(EOFError):
            receiver.recv_frame(PartialSocket(frames[0][:-1]))

    def test_large_local_clock_does_not_reduce_age(self):
        start = 2**26 + 0.5
        frame = Frame({}, None, 1, start, 0.01, "")
        with patch("ressucue.stream_client.time.monotonic", return_value=start):
            self.assertEqual(frame.age(), 0.01)
