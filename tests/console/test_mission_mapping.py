"""바퀴의 부호 있는 순이동과 초음파 측정 시작 시점의 위치로 지도를 그리는지 검사한다."""

import json
import math
import unittest



from ressucue.mission_control.core.protocol import RangeSample, Status
from ressucue.mission_control.mapping import TelemetryMap


def status(**changes):
    fields = dict(
        boot=466,
        id=1,
        mode="D",
        phase=1,
        reason=0,
        target=1000,
        progress=0,
        remaining=1000,
        angle=0,
        residual=0,
        left=0,
        right=0,
        ms=100,
        pwm_left=190,
        pwm_right=190,
        encoder_flags=0,
        balance_stage=0,
        balance_outcome=0,
    )
    fields.update(changes)
    return Status(**fields)


class Clock:
    value = 10.0

    def __call__(self):
        return self.value


class MappingTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.mapper = TelemetryMap(
            {"navigation": {"mm_per_edge": 10}, "motion": {"track_mm": 100}}, clock=self.clock
        )

    def feed(self, **changes):
        self.mapper.feed_status(status(**changes))
        return self.mapper.snapshot()

    def test_first_status_does_not_replay_old_motion(self):
        result = self.feed(net_left=50, net_right=50, left=50, right=50)
        self.assertEqual(result["pose"]["x_mm"], 0)
        self.assertFalse(result["pose"]["valid"])
        result = self.feed(ms=200, net_left=51, net_right=51, left=51, right=51)
        self.assertEqual(result["pose"]["x_mm"], 10)
        self.assertTrue(result["pose"]["valid"])

    def test_forward_reverse_and_command_boundary(self):
        self.feed(mode="I", id=0, phase=0)
        self.feed(ms=200, mode="I", id=0, phase=0)
        self.feed(ms=300, net_left=10, net_right=10, left=10, right=10, phase=4)
        snap = self.feed(
            ms=400,
            id=2,
            target=-100,
            net_left=5,
            net_right=5,
            left=15,
            right=15,
            start_left=10,
            start_right=10,
        )
        self.assertAlmostEqual(snap["pose"]["x_mm"], 50)
        self.assertAlmostEqual(snap["distance_mm"], 50)

    def test_forward_post_balance_reduces_net_displacement(self):
        self.feed(net_left=10, net_right=10, left=10, right=10)
        self.feed(ms=200, net_left=14, net_right=10, left=14, right=10, phase=3, balance_stage=0)
        before = self.mapper.snapshot()
        snap = self.feed(
            ms=300,
            net_left=12,
            net_right=10,
            left=16,
            right=10,
            balance_stage=1,
            balance_wheel=1,
            pwm_left=-170,
            pwm_right=0,
        )
        self.assertLess(snap["pose"]["x_mm"], before["pose"]["x_mm"])
        self.assertLess(snap["distance_mm"], before["distance_mm"])
        self.assertLess(abs(snap["pose"]["heading_deg"]), abs(before["pose"]["heading_deg"]))

    def test_reverse_balance_is_forward_single_wheel(self):
        self.feed(target=-400, mode="A", net_left=32, net_right=35, left=32, right=35)
        self.feed(ms=200, target=-400, mode="A", net_left=32, net_right=35, left=32, right=35, phase=3)
        before = self.mapper.snapshot()
        snap = self.feed(
            ms=300,
            target=-400,
            mode="A",
            net_left=32,
            net_right=33,
            left=32,
            right=37,
            balance_stage=1,
            balance_wheel=2,
            pwm_left=0,
            pwm_right=170,
        )
        self.assertGreater(snap["pose"]["x_mm"], before["pose"]["x_mm"])
        self.assertAlmostEqual(snap["pose"]["heading_deg"], math.degrees(0.2))

    def test_turn_uses_actual_signed_angle_and_coast(self):
        self.feed(mode="T", target=9000, angle=0)
        self.feed(ms=200, mode="T", target=9000, angle=8200, left=7, right=7)
        self.feed(ms=300, mode="T", target=9000, angle=9350, left=8, right=8, phase=3)
        snap = self.feed(ms=400, mode="T", target=9000, angle=8850, left=9, right=9, phase=4)
        self.assertEqual(snap["pose"]["heading_deg"], 88.5)
        self.assertEqual(snap["pose"]["x_mm"], 0)

    def test_turn_trigger_uses_actual_encoder_angle_without_quarter_turn_snap(self):
        self.feed(mode="T", target=-9000, angle=0, pwm_left=190, pwm_right=-190)
        self.feed(
            ms=200, mode="T", target=-9000, angle=-1145, left=1, right=1, pwm_left=190, pwm_right=-190
        )
        self.mapper.feed_range(RangeSample(466, 0, 1, 250, 500, 2, 2))
        snap = self.feed(
            ms=300, mode="T", target=-9000, angle=-3437, left=3, right=3, pwm_left=190, pwm_right=-190
        )
        self.assertEqual(len(snap["walls"]), 1)
        expected_angle = math.radians((-11.45 - 34.37) / 2)
        self.assertAlmostEqual(snap["walls"][0][0], 500 * math.cos(expected_angle))
        self.assertAlmostEqual(snap["walls"][0][1], 500 * math.sin(expected_angle))
        self.assertAlmostEqual(snap["pose"]["heading_deg"], -34.37)

    def test_trigger_counters_not_receive_pose_and_no_300mm_cutoff(self):
        self.feed()
        self.feed(ms=200, net_left=1, net_right=1, left=1, right=1)
        self.mapper.feed_range(RangeSample(466, 0, 1, 250, 800, 2, 2))
        self.assertEqual(self.mapper.snapshot()["walls"], [])
        snap = self.feed(ms=300, net_left=3, net_right=3, left=3, right=3)
        self.assertEqual(len(snap["walls"]), 1)
        self.assertEqual(snap["rays"][0]["from"], [20.0, 0.0])
        self.assertEqual(snap["rays"][0]["to"], [820.0, 0.0])

    def test_invalid_range_and_stale_age_never_produce_current_ray(self):
        self.feed()
        self.feed(ms=200)
        self.mapper.feed_range(RangeSample(466, 1, 1, 250, -1, 0, 0))
        self.feed(ms=300)
        self.assertEqual(self.mapper.snapshot()["walls"], [])
        self.mapper.feed_range(RangeSample(466, 1, 2, 250, 500, 0, 0))
        self.assertEqual(len(self.mapper.snapshot()["rays"]), 1)
        self.clock.value += 1.1
        snap = self.mapper.snapshot()
        self.assertFalse(snap["ranges"]["left"]["valid"])
        self.assertEqual(snap["rays"], [])
        self.assertFalse(snap["pose"]["valid"])

    def test_phase_or_direction_transition_does_not_project_range(self):
        self.feed(net_left=5, net_right=5, left=5, right=5)
        self.feed(ms=200, net_left=6, net_right=5, left=6, right=5)
        self.mapper.feed_range(RangeSample(466, 2, 1, 250, 600, 7, 5))
        self.feed(
            ms=300,
            net_left=5,
            net_right=5,
            left=7,
            right=5,
            balance_stage=1,
            pwm_left=-170,
            pwm_right=0,
        )
        self.assertEqual(self.mapper.snapshot()["walls"], [])

    def test_stationary_coast_and_left_right_beams(self):
        self.feed(phase=3, left=5, right=5, net_left=5, net_right=5)
        self.feed(ms=200, phase=3, left=6, right=6, net_left=6, net_right=6)
        for channel in (1, 2):
            self.mapper.feed_range(RangeSample(466, channel, 1, 250, 500, 7, 7))
        snap = self.feed(ms=300, phase=3, left=8, right=8, net_left=8, net_right=8)
        self.assertEqual(len(snap["walls"]), 2)
        self.assertAlmostEqual(snap["walls"][0][0], 20)
        self.assertAlmostEqual(snap["walls"][0][1], 500)
        self.assertAlmostEqual(snap["walls"][1][1], -500)

    def test_impossible_trigger_counters_and_old_device_measurement_excluded(self):
        self.feed(ms=1000)
        self.feed(ms=1100)
        self.mapper.feed_range(RangeSample(466, 0, 1, 1150, 500, 99, 99))
        self.feed(ms=1200)
        self.assertEqual(self.mapper.snapshot()["walls"], [])
        self.mapper.feed_range(RangeSample(466, 1, 1, 1, 500, 0, 0))
        self.assertFalse(self.mapper.snapshot()["ranges"]["left"]["valid"])
        self.assertEqual(self.mapper.snapshot()["rays"], [])

    def test_unobserved_command_completion_and_legacy_net_do_not_invent_path(self):
        self.feed()
        snap = self.feed(
            ms=200, id=2, left=20, right=20, net_left=10, net_right=10, start_left=10, start_right=10
        )
        self.assertFalse(snap["pose"]["valid"])
        self.assertEqual(snap["path"], [[0.0, 0.0]])
        snap = self.feed(ms=300, id=2, left=21, right=21, balance_outcome=None)
        self.assertFalse(snap["pose"]["valid"])

    def test_duplicate_and_out_of_order_statuses_do_not_double_movement(self):
        self.feed()
        snap = self.feed(ms=200, left=2, right=2, net_left=2, net_right=2)
        self.feed(ms=200, left=2, right=2, net_left=2, net_right=2)
        result = self.feed(ms=150, left=1, right=1, net_left=1, net_right=1)
        self.assertEqual(result["pose"], snap["pose"])
        self.assertEqual(result["distance_mm"], 20)

    def test_geometry_and_cap_validation(self):
        for cfg in (
            {},
            {"navigation": {"mm_per_edge": -1}, "motion": {"track_mm": 100}},
            {"navigation": {"mm_per_edge": 10}, "motion": {"track_mm": float("nan")}},
            {
                "navigation": {"mm_per_edge": 10},
                "motion": {"track_mm": 100},
                "mapping": {"wall_limit": 0},
            },
        ):
            with self.subTest(settings=cfg), self.assertRaises(ValueError):
                TelemetryMap(cfg)

    def test_hidden_reversal_in_same_stage_does_not_project_range(self):
        self.feed(net_left=5, net_right=5, left=5, right=5)
        self.feed(ms=200, net_left=6, net_right=5, left=6, right=5)
        self.mapper.feed_range(RangeSample(466, 0, 1, 250, 600, 7, 5))
        self.feed(ms=300, net_left=6, net_right=5, left=8, right=5)
        self.assertEqual(self.mapper.snapshot()["walls"], [])

    def test_reboot_reanchors_and_ignores_old_generation(self):
        self.feed()
        self.feed(ms=200, net_left=4, net_right=4, left=4, right=4)
        snap = self.feed(boot=467, ms=1000, mode="I", id=0, phase=0)
        self.assertEqual(snap["pose"]["epoch"], 2)
        self.assertEqual(snap["path"], [[0.0, 0.0]])
        self.assertIn("재부팅", snap["warning"])
        self.assertFalse(snap["pose"]["valid"])
        snap = self.feed(ms=300, net_left=9, net_right=9, left=9, right=9)
        self.assertEqual(snap["pose"]["epoch"], 2)

    def test_disconnected_catch_up_not_invented_trajectory(self):
        self.feed()
        self.feed(ms=200, net_left=4, net_right=4, left=4, right=4)
        self.clock.value += 3
        snap = self.feed(ms=3200, net_left=104, net_right=104, left=104, right=104)
        self.assertEqual(snap["pose"]["x_mm"], 0)
        self.assertEqual(snap["distance_mm"], 0)
        self.assertFalse(snap["pose"]["valid"])
        snap = self.feed(ms=3300, net_left=105, net_right=105, left=105, right=105)
        self.assertEqual(snap["pose"]["x_mm"], 10)

    def test_millis_and_raw_counter_wrap_are_not_reboot(self):
        self.feed(ms=0xFFFFFFD0, left=0xFFFFFFFE, right=0xFFFFFFFE)
        snap = self.feed(ms=52, left=1, right=1, net_left=3, net_right=3)
        self.assertEqual(snap["pose"]["x_mm"], 30)
        self.assertEqual(snap["pose"]["epoch"], 1)

    def test_range_sequence_wrap_duplicates_and_retired_sequence(self):
        self.feed()
        self.feed(ms=200)
        self.feed(ms=300)
        for seq in (65535, 0, 0, 65534):
            self.mapper.feed_range(RangeSample(466, 0, seq, 250, 500, 0, 0))
        snap = self.mapper.snapshot()
        self.assertEqual(snap["ranges"]["front"]["seq"], 0)
        self.assertEqual(len(snap["walls"]), 2)

    def test_idle_unattributed_pulses_or_encoder_flags_lose_pose(self):
        self.feed(mode="I", id=0, phase=0)
        snap = self.feed(ms=200, mode="I", id=0, phase=0, left=1)
        self.assertFalse(snap["pose"]["valid"])
        self.assertEqual(snap["pose"]["x_mm"], 0)
        snap = self.feed(ms=300, encoder_flags=1, left=1)
        self.assertFalse(snap["pose"]["valid"])

    def test_caps_and_snapshot_copies(self):
        self.mapper = TelemetryMap(
            {
                "navigation": {"mm_per_edge": 10},
                "motion": {"track_mm": 100},
                "mapping": {"path_limit": 3, "wall_limit": 3},
            },
            clock=self.clock,
        )
        self.feed()
        for i in range(1, 12):
            self.feed(ms=100 + 100 * i, net_left=i, net_right=i, left=i, right=i)
            self.mapper.feed_range(RangeSample(466, 0, i, 100 + 100 * i, 500, i, i))
        snap = self.mapper.snapshot()
        self.assertEqual(len(snap["path"]), 3)
        self.assertEqual(len(snap["walls"]), 3)
        snap["path"][0][0] = 99999
        snap["rays"][0]["from"][0] = 99999
        self.assertNotEqual(self.mapper.snapshot()["path"][0][0], 99999)
        self.assertNotEqual(self.mapper.snapshot()["rays"][0]["from"][0], 99999)

    def test_timeline_is_bounded_detached_and_accepted_statuses_only(self):
        self.feed()
        for i in range(1, 50):
            self.clock.value += 0.1
            self.feed(ms=100 + 100 * i, net_left=i, net_right=i, left=i, right=i)
        snap = self.mapper.snapshot()
        self.assertEqual(len(snap["timeline"]), 32)
        self.assertEqual(snap["timeline"][0]["device_ms"], 1900)
        self.assertEqual(snap["timeline"][-1]["device_ms"], 5000)
        self.assertEqual(len(self.mapper._history), 32)
        self.feed(ms=5000, net_left=49, net_right=49, left=49, right=49)
        self.feed(ms=4900, net_left=48, net_right=48, left=48, right=48)
        self.assertEqual(self.mapper.snapshot()["timeline"], snap["timeline"])
        # 화면에 준 값은 독립된 자료다. 수정해도 원래 위치와 이동 이력은 바뀌지 않아야 한다.
        json.dumps(snap)
        snap["timeline"][-1]["x_mm"] = 99999
        snap["timeline"].clear()
        current = self.mapper.snapshot()
        self.assertEqual(len(current["timeline"]), 32)
        self.assertEqual(current["timeline"][-1]["x_mm"], 490)
        self.assertEqual(current["pose"]["x_mm"], 490)

    def test_map_key_identifies_instance_epoch_boot_and_origin_receipt(self):
        empty = self.mapper.snapshot()
        self.assertEqual(empty["map_key"][1:], (0, 0))
        self.assertIsNone(empty["epoch_start_mono"])
        self.assertEqual(empty["timeline"], [])
        first = self.feed()
        self.assertEqual(first["map_key"][1:], (1, 466))
        self.assertEqual(first["epoch_start_mono"], 10.0)
        self.clock.value += 0.1
        continued = self.feed(ms=200, net_left=1, net_right=1, left=1, right=1)
        self.assertEqual(continued["map_key"], first["map_key"])
        self.assertEqual(continued["epoch_start_mono"], 10.0)
        self.clock.value += 2
        gap = self.feed(ms=2200, net_left=20, net_right=20, left=20, right=20)
        self.assertEqual(gap["map_key"], (first["map_key"][0], 2, 466))
        self.assertEqual(gap["epoch_start_mono"], self.clock.value)
        self.assertEqual(len(gap["timeline"]), 1)
        self.assertFalse(gap["timeline"][0]["valid"])
        rebooted = self.feed(boot=467, ms=100)
        self.assertEqual(rebooted["map_key"], (first["map_key"][0], 3, 467))
        replacement = TelemetryMap(
            {"navigation": {"mm_per_edge": 10}, "motion": {"track_mm": 100}}, clock=self.clock
        )
        replacement.feed_status(status())
        self.assertNotEqual(replacement.snapshot()["map_key"], first["map_key"])
        self.assertEqual(replacement.snapshot()["map_key"][1:], (1, 466))

    def test_timeline_preserves_status_facts_and_separate_clock_meanings(self):
        for mode in ("I", "W", "D", "A", "T"):
            for phase in range(5):
                for stage in (None, 0, 1, 2, 3):
                    with self.subTest(mode=mode, phase=phase, stage=stage):
                        mapper = TelemetryMap(
                            {"navigation": {"mm_per_edge": 10}, "motion": {"track_mm": 100}},
                            clock=self.clock,
                        )
                        mapper.feed_status(
                            status(
                                mode=mode,
                                phase=phase,
                                balance_stage=stage,
                                balance_attempt=2,
                                balance_wheel=1,
                                encoder_flags=4,
                                target=-200,
                                ms=0xFFFFFFFE,
                                left=8,
                                right=9,
                                net_left=6,
                                net_right=7,
                            )
                        )
                        self.assertEqual(
                            mapper.snapshot()["timeline"],
                            [
                                {
                                    "received_mono": 10.0,
                                    "device_ms": 0xFFFFFFFE,
                                    "boot": 466,
                                    "command_id": 1,
                                    "mode": mode,
                                    "target": -200,
                                    "reason": 0,
                                    "angle": 0,
                                    "phase": phase,
                                    "balance_stage": stage,
                                    "balance_attempt": 2,
                                    "balance_wheel": 1,
                                    "encoder_flags": 4,
                                    "valid": False,
                                    "epoch": 1,
                                    "x_mm": 0.0,
                                    "y_mm": 0.0,
                                    "heading_deg": 0.0,
                                    "net_left": 6,
                                    "net_right": 7,
                                    "left": 8,
                                    "right": 9,
                                }
                            ],
                        )

    def test_timeline_observation_validity_does_not_change_when_snapshot_stales(self):
        self.feed()
        self.clock.value += 0.1
        current = self.feed(ms=200, net_left=2, net_right=2, left=2, right=2)
        self.assertTrue(current["timeline"][-1]["valid"])
        self.clock.value += 2
        stale = self.mapper.snapshot()
        self.assertFalse(stale["pose"]["valid"])
        self.assertEqual(stale["timeline"], current["timeline"])


if __name__ == "__main__":
    unittest.main()
