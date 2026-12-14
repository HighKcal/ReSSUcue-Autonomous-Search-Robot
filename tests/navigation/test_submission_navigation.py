"""제출 설정과 R32/G12로 재현하는 자율 탐색. 전부 합성 입력이다."""

import unittest
from copy import deepcopy
from dataclasses import replace

from ressucue.mission_control.core.protocol import RangeSample
from ressucue.mission_control.core.route import RouteError, validate_resume
from tests.navigation.fixtures import submission_settings
from tests.navigation.test_front_junctions import FrontJourney
from tests.navigation.test_navigation import status


class SignedJourney(FrontJourney):
    """초음파 취득 좌표와 완료 순이동을 실제 프로토콜 의미에 맞춰 만든다."""

    def __init__(self, settings=None):
        super().__init__(settings or submission_settings())

    def sample(self, channel, mm, *, edges=None, ms=None, seq=None):
        if ms is None:
            self.clock += 25
            ms = self.clock
        if seq is None:
            self.sequences[channel] += 1
            seq = self.sequences[channel]
        snap = self.nav.snapshot()
        left, right = (
            (self.last.left, self.last.right)
            if edges is None
            else (snap["origin"][0] + edges, snap["origin"][1] + edges)
        )
        moving = snap["phase"] in ("CRUISE", "MEASURE", "ENTRY")
        if moving:
            nl, nr = left - self.action_start[0], right - self.action_start[1]
            active = replace(
                status(
                    snap["command_id"],
                    snap["action"]["mode"],
                    1,
                    target=snap["action"]["value"],
                    left=left,
                    right=right,
                ),
                ms=ms,
                pwm_left=174,
                pwm_right=192,
                start_left=self.action_start[0],
                start_right=self.action_start[1],
                net_left=nl,
                net_right=nr,
                mid_balance=False,
                mid_count=0,
                straight_trim=0,
                straight_difference=nl - nr,
            )
            self.nav.on_status(active)
        else:
            nl = nr = 0
        sample = RangeSample(
            7,
            channel,
            seq,
            ms,
            mm,
            left,
            right,
            snap["command_id"] if moving else 0,
            1 if moving else 0,
            nl,
            nr,
        )
        self.intents = self.nav.on_range(sample)
        self.dispatch()
        return sample

    def done(self, reason, *, left=None, right=None, progress=None):
        snap = self.nav.snapshot()
        mode, target = snap["action"]["mode"], snap["action"]["value"]
        left = self.last.left if left is None else left
        right = left if right is None else right
        nl, nr = left - self.action_start[0], right - self.action_start[1]
        if mode in ("W", "D", "A"):
            value = int((nl + nr) * self.settings["navigation"]["mm_per_edge"] / 2)
            if target < 0:
                value = -value
            if mode == "A" and reason == 2:
                reason = 8
        else:
            value = target
        self.clock += 250
        self.last = replace(
            status(
                snap["command_id"],
                mode,
                4,
                reason,
                target,
                value if progress is None else progress,
                left,
                right,
                before_left=nl,
                before_right=nr,
                net_left=nl,
                net_right=nr,
                start_left=self.action_start[0],
                start_right=self.action_start[1],
            ),
            ms=self.clock,
            mid_balance=False,
            mid_count=0,
            straight_trim=0,
            straight_difference=nl - nr,
        )
        self.intents = self.nav.on_status(self.last)
        self.dispatch()
        return self.intents

    def approach(self, openings=(2,), *, disturbance=None):
        # 측면 입구는 정지 차축보다 약 35cm 뒤, 앞벽은 차축보다 23cm 앞.
        # 총 폭 약 58cm인 직각 통로. 장치에서 확인한 장착값의 증거가 아니다.
        for edge, index in ((34, 0), (35, 1), (36, 2)):
            for channel in (1, 2):
                value = (200, 600, 610)[index] if channel in openings else 200
                if disturbance is not None:
                    value = disturbance[channel][index]
                self.sample(channel, value, edges=edge)
        origin = self.nav.snapshot()["origin"]
        self.done(1, left=origin[0] + 70, right=origin[1] + 70)
        return self.last

    def observe_front(self, openings=(2,), *, front=(150, 150)):
        return super().observe_front(openings, front=front)

    def crossing(self, channels=(2,)):
        result = []
        for edges, mm in ((0, 200), (5, 210), (10, 600), (20, 610), (45, 620), (50, 200), (55, 210)):
            for channel in channels:
                self.sample(channel, mm, edges=edges)
                result += self.intents
        self.intents = result
        return result


class SubmissionNavigationTests(unittest.TestCase):
    def journey(self, settings=None):
        item = SignedJourney(settings)
        self.addCleanup(item.store.close)
        return item

    def test_default_left_right_corner_and_t_use_measured_center(self):
        for channels in ((1,), (2,), (1, 2)):
            with self.subTest(channels=channels):
                j = self.journey()
                j.finish_front_entry(self, channels)
                frame = j.nav.snapshot()["stack"][0]
                plan = frame["first_visit"]["front_plan"]
                self.assertEqual(plan["fraction"], 0.5)
                self.assertLess(plan["movement_mm"], 0)
                self.assertEqual(plan["pivot_selection"]["front_guard_unchanged_mm"], 150)
                self.assertTrue(plan["pivot_selection"]["contained"])
                self.assertTrue(plan["pivot_selection"]["predicted_contained"])
                self.assertTrue(plan["settled_result"]["position_validation"]["within_tolerance"])
                self.assertEqual(frame["ports"]["0"], "BLOCKED")
                self.assertFalse(plan["physical_pose_verified"])
                if channels == (1, 2):
                    self.assertEqual(frame["ports"]["3"], "UNVISITED")

    def test_t_right_return_then_opposite_exit_is_straight_without_side_reappearance(self):
        j = self.journey()
        j.finish_front_entry(self, (1, 2))
        j.dead_end()
        self.assertEqual(j.nav.snapshot()["phase"], "RETURN_TURN")
        j.complete_target()
        count = len(j.moves)
        j.finish_return()
        self.assertEqual(j.nav.snapshot()["phase"], "ENTRY")
        self.assertEqual(j.nav.snapshot()["selected"]["port"], 3)
        self.assertEqual(j.nav.snapshot()["heading"], 3)
        self.assertFalse(any(mode == "T" for _, mode, _, _ in j.moves[count:]))

    def test_parent_route_passes_corner_backwards_lifo(self):
        j = self.journey()
        j.crossing()
        j.enter()
        j.finish_front_entry(self, (1,))
        self.assertEqual([f["id"] for f in j.nav.snapshot()["stack"]], [1, 2])
        j.dead_end()
        j.complete_target()
        j.finish_return()
        self.assertEqual(j.nav.snapshot()["selected"]["frame_id"], 2)
        self.assertTrue(j.nav.snapshot()["selected"]["pop"])
        j.complete_target()
        j.finish_return()
        self.assertEqual([f["id"] for f in j.nav.snapshot()["stack"]], [1])
        self.assertEqual(j.nav.snapshot()["selected"]["port"], 0)

    def test_center_is_not_used_if_unmeasured_forward_or_too_uncertain(self):
        for change in ("unmeasured", "disabled", "uncertain", "forward_center"):
            with self.subTest(change=change):
                cfg = submission_settings()
                geometry = cfg["navigation"]["front_geometry"]
                if change == "unmeasured":
                    geometry["front_sensor_offset_mm"] = None
                elif change == "disabled":
                    cfg["navigation"]["turn_target_fraction"] = 2 / 3
                    geometry["prefer_center_if_blocked"] = False
                elif change == "uncertain":
                    geometry["range_uncertainty_mm"] = 200
                j = self.journey(cfg)
                if change == "forward_center":
                    for edge, value in ((1, 200), (2, 600), (3, 610)):
                        for channel in (1, 2):
                            j.sample(channel, value if channel == 2 else 200, edges=edge)
                    j.done(1, left=8, right=8)
                else:
                    j.approach((2,))
                j.observe_front((2,))
                self.assertEqual(j.nav.snapshot()["phase"], "UNRESOLVED")
                self.assertEqual([mode for _, mode, _, _ in j.moves], ["W"])
                self.assertEqual((j.last.pwm_left, j.last.pwm_right), (0, 0))

    def test_missing_front_waits_without_replaying_completed_move(self):
        j = self.journey()
        j.approach((2,))
        done = j.last
        for _ in range(3):
            j.observe_front((2,), front=(-1, -1))
            self.assertEqual(j.nav.on_status(done), [])
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_OBSERVE")
        self.assertEqual(len(j.moves), 1)
        self.assertEqual(len(j.nav.snapshot()["route_history"]), 1)

    def test_entry_front_wall_does_not_reuse_side_opening_before_turn(self):
        j = self.journey()
        j.crossing()
        j.done(6, left=60, right=60)
        j.complete_target()
        j.complete_target()
        self.assertEqual(j.nav.snapshot()["phase"], "ENTRY")
        self.assertIsNone(j.nav.snapshot()["detectors"]["2"]["opening"])
        j.done(1, left=j.last.left + 10, right=j.last.right + 10)
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_OBSERVE")
        j.observe_front(())
        self.assertEqual(j.nav.snapshot()["phase"], "RETURN_TURN")
        self.assertEqual(len(j.nav.snapshot()["stack"]), 1)

    def test_return_uncertainty_uses_actual_leg_and_retains_unsnapped_position(self):
        j = self.journey()
        j.crossing()
        j.enter()
        j.dead_end()
        j.complete_target()
        snap = j.nav.snapshot()
        requested = snap["action"]["value"]
        # 목표보다 3cm 먼저 앞벽 정지. 현재 복귀 구간의 명시된 오차 안에서만 인정.
        progress = requested - 30
        edges = round(progress / j.settings["navigation"]["mm_per_edge"])
        j.done(1, left=j.last.left + edges, right=j.last.right + edges, progress=progress)
        after = j.nav.snapshot()
        self.assertEqual(after["phase"], "TURN")
        self.assertEqual(after["last_return_arrival"]["remaining_mm"], 30)
        self.assertNotEqual(
            after["last_return_arrival"]["actual_route_xy_mm"],
            after["last_return_arrival"]["saved_turn_point"]["xy_mm"],
        )

    def test_four_to_ten_edge_acquisition_brackets_use_contained_arrival_range(self):
        for gap in (4, 5, 8, 10):
            for channels in ((1,), (2,), (1, 2)):
                with self.subTest(gap=gap, channels=channels):
                    j = self.journey()
                    before = 34 - gap // 2
                    for edge, index in ((before, 0), (before + gap, 1), (before + 2 * gap, 2)):
                        for channel in (1, 2):
                            j.clock += 119  # sample()의 25ms와 합해 같은 채널 288ms
                            value = (200, 600, 610)[index] if channel in channels else 200
                            j.sample(channel, value, edges=edge)
                    j.done(1, left=70, right=70)
                    j.observe_front(channels)
                    plan = j.nav.snapshot()["front_plan"]
                    self.assertEqual(j.nav.snapshot()["phase"], "FRONT_ALIGN")
                    self.assertGreater(plan["pivot_selection"]["estimated_radius_mm"], 30)
                    self.assertTrue(plan["pivot_selection"]["predicted_contained"])
                    j.complete_target()
                    self.assertEqual(j.nav.snapshot()["phase"], "TURN")
                    self.assertTrue(
                        j.nav.snapshot()["front_plan"]["settled_result"]["position_validation"][
                            "within_tolerance"
                        ]
                    )

    def test_actual_alignment_off_target_or_outside_opening_holds_without_repetition(self):
        for edges, word in ((0, "tolerance"), (14, "tolerance"), (100, "open window")):
            with self.subTest(edges=edges):
                j = self.journey()
                j.approach((2,))
                j.observe_front((2,))
                count = len(j.moves)
                j.done(8, left=j.last.left + edges, right=j.last.right + edges)
                self.assertEqual(j.nav.snapshot()["phase"], "UNRESOLVED")
                self.assertIn(word, j.nav.snapshot()["reason"])
                self.assertEqual(j.nav.on_status(j.last), [])
                self.assertEqual(len(j.moves), count)
                self.assertFalse(any(mode == "T" for _, mode, _, _ in j.moves))
                validation = j.nav.snapshot()["front_plan"]["settled_result"]["position_validation"]
                self.assertAlmostEqual(validation["net_position_mm"], -edges * 9.425)

    def test_alignment_validation_uses_settled_net_after_wheel_undo(self):
        j = self.journey()
        j.approach((2,))
        j.observe_front((2,))
        snap = j.nav.snapshot()
        count = round(abs(snap["action"]["value"]) / 9.425)
        receipt = replace(
            status(
                snap["command_id"],
                "A",
                4,
                8,
                snap["action"]["value"],
                -int(count * 9.425),
                left=j.last.left + count + 6,
                right=j.last.right + count,
                start_left=j.last.left,
                start_right=j.last.right,
                before_left=count + 3,
                before_right=count,
                net_left=count,
                net_right=count,
                balance_outcome=3,
                balance_attempt=1,
                balance_wheel=1,
                balance_target=3,
            ),
            ms=j.clock + 250,
            mid_balance=False,
            mid_count=0,
            straight_trim=0,
            straight_difference=0,
        )
        intents = j.nav.on_status(receipt)
        self.assertEqual(intents[0].mode, "T")
        validation = j.nav.snapshot()["front_plan"]["settled_result"]["position_validation"]
        self.assertAlmostEqual(validation["net_position_mm"], -count * 9.425)
        self.assertTrue(validation["within_tolerance"])
        self.assertEqual(j.nav.snapshot()["route_history"][-1]["distance_mm"], receipt.progress)

    def test_alignment_origin_or_progress_disagreement_prevents_turn(self):
        for change in ("origin", "progress"):
            with self.subTest(change=change):
                j = self.journey()
                j.approach((2,))
                j.observe_front((2,))
                snap = j.nav.snapshot()
                count = round(abs(snap["action"]["value"]) / 9.425)
                receipt = replace(
                    status(
                        snap["command_id"],
                        "A",
                        4,
                        8,
                        snap["action"]["value"],
                        -int(count * 9.425),
                        left=j.last.left + count,
                        right=j.last.right + count,
                        start_left=j.last.left,
                        start_right=j.last.right,
                        before_left=count,
                        before_right=count,
                        net_left=count,
                        net_right=count,
                    ),
                    ms=j.clock + 250,
                )
                receipt = replace(
                    receipt,
                    **(
                        {"start_left": receipt.start_left + 1}
                        if change == "origin"
                        else {"progress": 0}
                    ),
                )
                self.assertEqual(j.nav.on_status(receipt), [])
                self.assertEqual(j.nav.snapshot()["phase"], "UNRESOLVED")

    def test_active_other_command_ranges_cannot_be_stationary_front_evidence(self):
        j = self.journey()
        j.approach((2,))
        for seq in (20, 21):
            for channel in (0, 1, 2):
                sample = RangeSample(
                    7,
                    channel,
                    seq,
                    j.clock + 20 * seq,
                    150 if channel == 0 else 610,
                    j.last.left,
                    j.last.right,
                    99,
                    1,
                    0,
                    0,
                )
                self.assertEqual(j.nav.on_range(sample), [])
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_OBSERVE")
        self.assertEqual(len(j.moves), 1)

    def entry_stage(self):
        j = self.journey()
        j.crossing()
        j.done(6, left=60, right=60)
        j.complete_target()
        j.complete_target()
        self.assertEqual(j.nav.snapshot()["phase"], "ENTRY")
        return j

    def test_new_closed_side_in_entry_aligns_immediately_after_d_done(self):
        j = self.entry_stage()
        for edge, value in ((0, 200), (5, 210), (10, 600), (15, 610), (20, 200), (25, 210)):
            j.sample(2, value, edges=edge)
        self.assertTrue(j.nav.snapshot()["detectors"]["2"]["opening"]["closed"])
        count = len(j.moves)
        j.complete_target()
        snap = j.nav.snapshot()
        self.assertEqual(snap["phase"], "REVERSE_ALIGN")
        self.assertEqual([frame["id"] for frame in snap["stack"]], [1, 2])
        self.assertEqual(j.moves[count][1], "A")
        self.assertEqual(snap["route_history"][-1]["result"]["mode"], "D")
        self.assertGreater(snap["route_history"][-1]["distance_mm"], 0)
        self.assertEqual(snap["stack"][-1]["parent_frame_id"], 1)
        j.complete_target()
        j.complete_target()
        j.complete_target()
        self.assertEqual(j.nav.snapshot()["phase"], "CRUISE")
        # 여기서는 자식의 직진을 이미 방문한 가지로 구성해 부모 복귀를 확인한다.
        j.nav.state["stack"][-1]["ports"]["1"] = "EXPLORED"
        j.dead_end()
        j.complete_target()
        j.finish_return()
        self.assertEqual(j.nav.snapshot()["selected"]["frame_id"], 2)
        self.assertTrue(j.nav.snapshot()["selected"]["pop"])
        j.complete_target()
        j.finish_return()
        self.assertEqual([frame["id"] for frame in j.nav.snapshot()["stack"]], [1])
        self.assertEqual(j.nav.snapshot()["selected"]["port"], 0)

    def test_open_entry_carries_signed_progress_into_next_w_and_alignment(self):
        j = self.entry_stage()
        for edge, value in ((0, 200), (5, 210), (10, 600), (15, 610)):
            j.sample(2, value, edges=edge)
        snap = j.nav.snapshot()
        start = j.action_start
        receipt = replace(
            status(
                snap["command_id"],
                "D",
                4,
                2,
                320,
                320,
                left=start[0] + 40,
                right=start[1] + 34,
                start_left=start[0],
                start_right=start[1],
                before_left=37,
                before_right=34,
                net_left=34,
                net_right=34,
                balance_outcome=3,
                balance_attempt=1,
                balance_wheel=1,
                balance_target=3,
            ),
            ms=j.clock + 250,
            mid_balance=False,
            mid_count=0,
            straight_trim=0,
            straight_difference=0,
        )
        j.last = receipt
        j.clock = receipt.ms
        j.intents = j.nav.on_status(receipt)
        j.dispatch()
        snap = j.nav.snapshot()
        self.assertEqual(snap["phase"], "MEASURE")
        self.assertEqual(snap["range_command_offset_mm"], 320)
        self.assertEqual(snap["detectors"]["2"]["opening"]["first"], 94.25)
        # 연결 복구/프로세스 복원에서도 원점을 원시 계수로 다시 만들지 않는다.
        j.nav = type(j.nav)(j.store, j.settings)
        new_id = snap["command_id"]
        origin = (receipt.left, receipt.right)
        for seq, net, value in ((5, 5, 620), (6, 15, 200), (7, 20, 210)):
            j.clock += 100
            live = replace(
                status(
                    new_id,
                    "W",
                    1,
                    0,
                    0,
                    int(net * 9.425),
                    left=origin[0] + net,
                    right=origin[1] + net,
                    start_left=origin[0],
                    start_right=origin[1],
                    net_left=net,
                    net_right=net,
                ),
                ms=j.clock,
                pwm_left=174,
                pwm_right=192,
                mid_balance=False,
                mid_count=0,
                straight_trim=0,
                straight_difference=0,
            )
            j.nav.on_status(live)
            j.intents = j.nav.on_range(
                RangeSample(7, 2, seq, j.clock, value, live.left, live.right, new_id, 1, net, net)
            )
            if net == 5:
                self.assertAlmostEqual(j.nav.snapshot()["detectors"]["2"]["opening"]["last"], 367.125)
        self.assertEqual(j.nav.snapshot()["phase"], "WAIT_PLANNED_STOP")
        # W의 정착 순이동 197mm. D의 반대 보정 원시 6펄스를 더하면 안 된다.
        j.done(6, left=origin[0] + 21, right=origin[1] + 21, progress=197)
        self.assertEqual(j.nav.snapshot()["phase"], "REVERSE_ALIGN")
        self.assertEqual(j.nav.snapshot()["planned_stop_position_mm"], 517)

    def test_staggered_side_entries_plan_stop_without_registering_false_cross_exit(self):
        j = self.journey()
        emitted = []
        for edge, right, left in (
            (0, 200, 200),
            (5, 210, 200),
            (10, 600, 200),
            (20, 610, 200),
            (30, 620, 600),
            (40, 620, 610),
        ):
            j.sample(1, left, edges=edge)
            emitted += j.intents
            j.sample(2, right, edges=edge)
            emitted += j.intents
        snap = j.nav.snapshot()
        self.assertEqual(snap["phase"], "WAIT_GEOMETRY_STOP")
        self.assertTrue(any(intent.kind == "PLANNED_STOP" for intent in emitted))
        self.assertNotIn("3", snap["stack"][0]["ports"])
        self.assertEqual(snap["junction_evidence"]["status"], "CONFLICT")
        j.done(6, left=45, right=45)
        self.assertEqual(j.nav.snapshot()["phase"], "UNRESOLVED")
        self.assertIn("planned stop and wheel balance completed", j.nav.snapshot()["reason"])
        self.assertEqual(j.nav.on_status(j.last), [])
        self.assertEqual([mode for _, mode, _, _ in j.moves], ["W"])

    def test_real_cross_with_alternating_side_acquisitions_still_pairs(self):
        j = self.journey()
        for channel, edge, value in (
            (2, 0, 200),
            (1, 3, 200),
            (2, 5, 210),
            (1, 8, 210),
            (2, 10, 600),
            (1, 13, 600),
            (2, 20, 610),
            (1, 23, 610),
            (2, 45, 620),
            (1, 48, 620),
            (2, 50, 200),
            (1, 53, 200),
            (2, 55, 210),
        ):
            j.sample(channel, value, edges=edge)
        snap = j.nav.snapshot()
        self.assertEqual(snap["phase"], "WAIT_PLANNED_STOP")
        self.assertEqual(snap["junction_evidence"]["status"], "PAIRED")
        self.assertEqual(snap["stack"][0]["ports"]["3"], "UNVISITED")
        j.done(6, left=60, right=60)
        self.assertEqual(j.nav.snapshot()["phase"], "REVERSE_ALIGN")

    def test_side_closing_completed_after_front_stop_aligns_with_front_blocked(self):
        j = self.journey()
        for edge, value in ((0, 200), (5, 210), (10, 600), (20, 610), (45, 620), (50, 200)):
            j.sample(2, value, edges=edge)
        j.done(1, left=55, right=55)
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_OBSERVE")
        j.observe_front(())
        self.assertEqual(j.nav.snapshot()["phase"], "REVERSE_ALIGN")
        self.assertEqual(j.nav.snapshot()["stack"][-1]["ports"]["0"], "BLOCKED")
        self.assertEqual(j.moves[-1][1], "A")
        self.assertEqual(
            j.nav.snapshot()["stack"][-1]["front_evidence"]["source"], "side_closed_after_front_stop"
        )

    def test_nondefault_pivot_cannot_override_front_stop(self):
        cfg = submission_settings()
        cfg["navigation"]["turn_target_fraction"] = 2 / 3
        j = self.journey(cfg)
        j.approach((2,))
        j.observe_front((2,))
        position = j.nav.snapshot()["front_plan"]["pivot_selection"]
        self.assertEqual(position["source"], "measured_center_after_front_guard")
        self.assertEqual(position["selected_fraction"], 0.5)
        self.assertTrue(position["predicted_contained"])
        self.assertLess(j.moves[-1][2], 0)

    def test_return_orientation_uses_settled_sides_and_saved_command(self):
        """좌우 여유가 다르면 유리한 방향으로 돌아도 반대편 출구는 같은 직진이다."""
        for left, right, expected in [
            ((200, 202), (218, 222), -18000),
            ((218, 222), (200, 202), 18000),
            ((207, 211), (210, 212), 18000),
        ]:
            with self.subTest(left=left, right=right):
                j = self.journey()
                j.finish_front_entry(self, (1, 2))
                j.approach(())
                for a, b in zip(left, right):
                    for channel, mm in enumerate((150, a, b)):
                        j.sample(channel, mm)
                snap = j.store.load_navigation()
                self.assertEqual(snap["phase"], "RETURN_TURN")
                self.assertEqual(snap["action"]["value"], expected)
                self.assertEqual(snap["front_decision"]["return_turn_cdeg"], expected)
                validate_resume(snap)
                snap["action"]["value"] = -expected
                with self.assertRaises(RouteError):
                    validate_resume(snap)
                snap["action"]["value"] = expected
                snap["front_observer"]["channels"]["2"]["rows"].clear()
                with self.assertRaises(RouteError):
                    validate_resume(snap)
                j.complete_target()
                self.assertEqual(j.nav.snapshot()["heading"], 3)
                j.finish_return()
                self.assertEqual(j.nav.snapshot()["phase"], "ENTRY")
                self.assertEqual(j.nav.snapshot()["action"]["mode"], "D")

    def test_return_recovery_requires_consecutive_samples_bound_to_stop(self):
        j = self.journey()
        j.finish_front_entry(self, (1, 2))
        j.dead_end()
        original = j.store.load_navigation()
        validate_resume(original)
        # 마지막 표본 캐시까지 함께 바꿔도 시각·계수·연속성만으로 거부해야 한다.
        for change in ("before_stop", "duplicate", "gap", "raw_counts", "front", "time", "origin"):
            with self.subTest(change=change):
                saved = deepcopy(original)
                context = saved["front_context"]
                data = saved["front_observer"]
                for channel, item in data["channels"].items():
                    previous, last = item["rows"]
                    if change == "before_stop":
                        previous["ms"] = (context["settled_ms"] - 1) & 0xFFFFFFFF
                    if change == "duplicate":
                        last.update(seq=previous["seq"], ms=previous["ms"])
                    if change == "gap":
                        last["seq"] = (previous["seq"] + 2) & 0xFFFF
                    if change == "raw_counts":
                        last.update(left=0, right=9999)
                    if change == "front" and channel == "0":
                        last["mm"] = 900
                    if change == "time":
                        last["ms"] += 1500
                    if change == "origin":
                        last["x"] += 200
                    item["last"] = deepcopy(last)
                with self.assertRaises(RouteError):
                    validate_resume(saved)

    def test_return_recovery_tolerates_uno_millis_and_sequence_wrap(self):
        j = self.journey()
        j.finish_front_entry(self, (1, 2))
        j.dead_end()
        snap = j.store.load_navigation()
        context = snap["front_context"]
        receipt = snap["route_history"][-1]["result"]
        context["settled_ms"] = receipt["ms"] = 0xFFFFFFC0
        data = snap["front_observer"]
        for channel, item in data["channels"].items():
            for i, row in enumerate(item["rows"]):
                row["ms"] = (receipt["ms"] + 20 + 75 * i + int(channel) * 10) & 0xFFFFFFFF
                row["seq"] = (0xFFFF + i) & 0xFFFF
            item["last"] = deepcopy(item["rows"][-1])
        data["latest_ms"] = data["channels"]["2"]["last"]["ms"]
        validate_resume(snap)
