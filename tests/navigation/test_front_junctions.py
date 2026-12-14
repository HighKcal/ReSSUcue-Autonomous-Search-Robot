from tests.navigation.fixtures import legacy_settings

"""직각 벽과 분기를 합성한 시험이며 센서나 실제 차체 기하를 측정한 근거는 아니다.

모든 명령은 실제 탐색기와 SQLite 장부를 사용한다. 완료 보고와 초음파
취득 시각으로 장치 시계를 진행시키며, 저장된 값을 다시 조회한 응답은
정착 후의 새 관측으로 세지 않는다. 장치나 네트워크 소켓을 열지 않는다.
"""
import unittest
from copy import deepcopy
from dataclasses import replace
from pathlib import Path

HERE = Path(__file__).resolve()

from ressucue.mission_control.core.front_geometry import FrontObserver

from ressucue.mission_control.core.geometry import counter_delta
from ressucue.mission_control.core.navigation import Navigator
from ressucue.mission_control.core.protocol import RangeSample
from ressucue.mission_control.core.route import validate_resume
from ressucue.mission_control.core.storage import Store
from tests.navigation.test_navigation import Journey, status


def configuration(simulation=True):
    return legacy_settings(simulation)


class FrontJourney(Journey):
    """명령과 완료 결과를 작은 단위로 전달한다. 탐색기의 내부 전환 함수를 직접 부르지 않는다."""

    def __init__(self, settings=None):
        self.settings = deepcopy(settings if settings is not None else configuration())
        self.store = Store(":memory:")
        self.nav = Navigator(self.store, self.settings)
        self.clock = 1000
        self.sequences = {0: 0, 1: 0, 2: 0}
        self.moves = []
        self.last = replace(status(), ms=self.clock)
        self.intents = self.nav.begin(self.last)
        self.dispatch()

    def dispatch(self):
        if self.intents and self.intents[0].kind == "MOVE":
            item = self.intents[0]
            identity = self.store.reserve_command(7, item.mode, item.value, item.context)
            self.nav.on_dispatched(identity)
            self.action_start = (self.last.left, self.last.right)
            self.moves.append((identity, item.mode, item.value, item.context["phase"]))
        return self.intents

    def done(self, reason, *, left=None, right=None, progress=None):
        snap = self.nav.snapshot()
        action = snap["action"]
        final_left = self.last.left if left is None else left
        final_right = (
            self.last.right if right is None and left is None else left if right is None else right
        )
        extension = {}
        measured = action["value"]
        if action["mode"] in ("W", "D", "A"):
            edges = [
                counter_delta(final_left, self.action_start[0]),
                counter_delta(final_right, self.action_start[1]),
            ]
            extension = dict(
                before_left=edges[0],
                before_right=edges[1],
                net_left=edges[0],
                net_right=edges[1],
                start_left=self.action_start[0],
                start_right=self.action_start[1],
            )
            measured = int(sum(edges) * self.settings["navigation"]["mm_per_edge"] / 2)
            if action["value"] < 0:
                measured = -measured
            if action["mode"] == "A" and reason == 2:
                reason = 8
        self.clock += 250
        self.last = replace(
            status(
                snap["command_id"],
                action["mode"],
                4,
                reason,
                action["value"],
                measured if progress is None else progress,
                final_left,
                final_right,
                **extension,
            ),
            ms=self.clock,
        )
        self.intents = self.nav.on_status(self.last)
        self.dispatch()
        return self.intents

    def sample(self, channel, mm, *, edges=None, ms=None, seq=None):
        if ms is None:
            self.clock += 25
            ms = self.clock
        if seq is None:
            self.sequences[channel] += 1
            seq = self.sequences[channel]
        if edges is None:
            left, right = self.last.left, self.last.right
        else:
            origin = self.nav.snapshot()["origin"]
            left, right = origin[0] + edges, origin[1] + edges
        # 주행 중의 실제 상태 보고로 이 초음파 표본이 현재 명령의 관측인지 묶어 둔다.
        if self.nav.snapshot()["phase"] in ("CRUISE", "MEASURE"):
            snap = self.nav.snapshot()
            self.nav.on_status(
                replace(
                    status(
                        snap["command_id"],
                        snap["action"]["mode"],
                        1,
                        target=snap["action"]["value"],
                        left=left,
                        right=right,
                    ),
                    ms=ms,
                )
            )
        g = RangeSample(7, channel, seq, ms, mm, left, right)
        self.intents = self.nav.on_range(g)
        self.dispatch()
        return g

    def approach(self, openings=(2,), *, disturbance=None):
        """합성 좌표 94mm의 벽, 188mm의 첫 열린 값이다. 옆길 끝의 벽은 주지 않는다."""
        for edge, index in ((10, 0), (20, 1), (30, 2)):
            for channel in (1, 2):
                value = (200, 600, 610)[index] if channel in openings else 200
                if disturbance is not None:
                    value = disturbance[channel][index]
                self.sample(channel, value, edges=edge)
        origin = self.nav.snapshot()["origin"]
        self.done(1, left=origin[0] + 70, right=origin[1] + 70)
        return self.last

    def observe_front(self, openings=(2,), *, front=(180, 180)):
        for index in range(2):
            for channel in (0, 1, 2):
                value = front[index] if channel == 0 else 610 if channel in openings else 200
                self.sample(channel, value)

    def complete_target(self):
        action = self.nav.snapshot()["action"]
        count = (
            round(abs(action["value"]) / self.settings["navigation"]["mm_per_edge"])
            if action["mode"] != "T"
            else abs(action["value"]) // 9000 * 14
        )
        return self.done(
            3 if action["mode"] == "T" else 2,
            left=self.last.left + count,
            right=self.last.right + count,
        )

    def finish_front_entry(self, testcase, openings=(2,)):
        self.approach(openings)
        testcase.assertEqual(self.nav.snapshot()["phase"], "FRONT_OBSERVE")
        self.observe_front(openings)
        testcase.assertEqual(self.nav.snapshot()["phase"], "FRONT_ALIGN")
        testcase.assertEqual(self.moves[-1][1], "A")
        testcase.assertLess(self.moves[-1][2], 0)
        self.complete_target()
        testcase.assertEqual(self.nav.snapshot()["phase"], "TURN")
        self.complete_target()
        testcase.assertEqual(self.nav.snapshot()["phase"], "ENTRY")
        self.complete_target()
        testcase.assertEqual(self.nav.snapshot()["phase"], "CRUISE")

    def dead_end(self):
        self.approach(())
        self.observe_front(())


class FrontJunctionTests(unittest.TestCase):
    def journey(self, settings=None):
        j = FrontJourney(settings)
        self.addCleanup(j.store.close)
        return j

    def test_t_right_then_stored_return_enters_opposite_exit_straight(self):
        j = self.journey()
        j.finish_front_entry(self, (1, 2))
        frame = j.nav.snapshot()["stack"][0]
        self.assertEqual(frame["ports"]["0"], "BLOCKED")
        self.assertEqual(frame["ports"]["3"], "UNVISITED")
        self.assertEqual(j.nav.snapshot()["heading"], 1)
        self.assertEqual(j.store.load_navigation()["stack"][0]["ports"], frame["ports"])
        j.dead_end()
        self.assertEqual(j.nav.snapshot()["phase"], "RETURN_TURN")
        self.assertEqual(j.moves[-1][1:3], ("T", 18000))
        j.complete_target()
        before = len(j.moves)
        j.finish_return()  # 복귀 중 측면 벽이 다시 나타나는 입력은 일부러 주지 않는다.
        self.assertEqual(j.nav.snapshot()["phase"], "ENTRY")
        self.assertEqual(j.nav.snapshot()["heading"], 3)
        self.assertEqual(j.nav.snapshot()["selected"]["port"], 3)
        self.assertTrue(all(mode != "T" for _, mode, _, _ in j.moves[before:]))
        j.complete_target()
        self.assertEqual(j.nav.snapshot()["phase"], "CRUISE")
        self.assertEqual(j.nav.snapshot()["stack"][0]["ports"]["1"], "EXPLORED")

    def test_left_and_right_corners_enter_only_confirmed_side(self):
        for channel, heading, angle in ((1, 3, 9000), (2, 1, -9000)):
            with self.subTest(channel=channel):
                j = self.journey()
                j.finish_front_entry(self, (channel,))
                self.assertEqual(j.nav.snapshot()["heading"], heading)
                self.assertEqual([v for _, m, v, _ in j.moves if m == "T"], [angle])
                ports = j.nav.snapshot()["stack"][0]["ports"]
                self.assertEqual(ports["0"], "BLOCKED")
                self.assertNotIn(str((heading + 2) % 4), ports)

    def test_nested_corner_is_reverse_passed_before_parent_pending_exit(self):
        j = self.journey()
        # 기존 ㅏ 분기를 부모로 두고, 처음 접근 때의 직진 출구는 미탐색으로 남긴다.
        j.crossing()
        j.clock += 800
        j.enter()
        self.assertEqual(j.nav.snapshot()["heading"], 1)
        j.finish_front_entry(self, (1,))  # 자식 분기에서 왼쪽으로 돌아 진행 방향 0이 된다.
        self.assertEqual(len(j.nav.snapshot()["stack"]), 2)
        child = j.nav.snapshot()["stack"][-1]["id"]
        j.dead_end()
        self.assertEqual(j.nav.snapshot()["phase"], "RETURN_TURN")
        j.complete_target()
        j.finish_return()
        self.assertEqual(j.nav.snapshot()["selected"]["frame_id"], child)
        self.assertTrue(j.nav.snapshot()["selected"]["pop"])
        self.assertEqual(j.nav.snapshot()["phase"], "TURN")
        j.complete_target()
        self.assertEqual(j.nav.snapshot()["phase"], "RETURN_DISTANCE")
        self.assertEqual(len(j.nav.snapshot()["stack"]), 2)
        j.finish_return()
        self.assertEqual(len(j.nav.snapshot()["stack"]), 1)
        self.assertEqual(j.nav.snapshot()["selected"]["frame_id"], 1)
        self.assertEqual(j.nav.snapshot()["selected"]["port"], 0)
        self.assertEqual(j.nav.snapshot()["passed_junctions"][-1]["id"], child)

    def test_front_arrives_without_side_closing_and_waits_for_all_fresh_channels(self):
        j = self.journey()
        terminal = j.approach((2,))
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_OBSERVE")
        old_count = len(j.moves)
        for channel in (0, 1, 2):
            j.sample(channel, 180 if channel == 0 else 610 if channel == 2 else 200)
        for channel in (0, 1):
            j.sample(channel, 180 if channel == 0 else 200)
        self.assertEqual(len(j.moves), old_count)
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_OBSERVE")
        j.sample(2, 610)
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_ALIGN")
        self.assertEqual([m for _, m, _, _ in j.moves], ["W", "A"])
        self.assertEqual(j.last, terminal)  # 완료하지 않은 가상의 이동 결과를 만들지 않는다.

    def test_pre_stop_candidate_can_be_confirmed_after_front_settlement(self):
        for channel, angle in ((1, 9000), (2, -9000)):
            with self.subTest(channel=channel):
                j = self.journey()
                for edge, index in ((10, 0), (20, 1)):
                    for observed in (1, 2):
                        mm = (200, 600)[index] if observed == channel else 200
                        j.sample(observed, mm, edges=edge)
                self.assertEqual(j.nav.snapshot()["stack"], [])
                j.done(1, left=70, right=70)
                self.assertEqual(j.nav.snapshot()["phase"], "FRONT_OBSERVE")
                j.observe_front((channel,))
                self.assertEqual(j.nav.snapshot()["phase"], "FRONT_ALIGN")
                j.complete_target()
                self.assertEqual(j.nav.snapshot()["phase"], "TURN")
                self.assertEqual(j.moves[-1][1:3], ("T", angle))

    def test_cached_or_pre_settlement_samples_cannot_release_front_wait(self):
        j = self.journey()
        terminal = j.approach((2,))
        for channel in (0, 1, 2):
            value = 180 if channel == 0 else 610 if channel == 2 else 200
            old = RangeSample(7, channel, 50, terminal.ms - 1, value, terminal.left, terminal.right)
            self.assertEqual(j.nav.on_range(old), [])
        first = j.sample(0, 180)
        self.assertEqual(j.nav.on_range(first), [])
        for channel in (1, 2):
            j.sample(channel, 610 if channel == 2 else 200)
            j.sample(channel, 610 if channel == 2 else 200)
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_OBSERVE")
        self.assertEqual(len(j.moves), 1)

    def test_dead_end_spikes_missing_and_baseline_gap_never_create_fake_exit(self):
        cases = (
            {1: (200, 200, 200), 2: (200, 200, 200)},
            {1: (200, 200, 200), 2: (200, 600, 200)},
            {1: (200, 200, 200), 2: (200, -1, 600)},
        )
        for disturbance in cases:
            with self.subTest(disturbance=disturbance):
                j = self.journey()
                j.approach((), disturbance=disturbance)
                j.observe_front(())
                self.assertFalse(
                    any(
                        p in ("UNVISITED", "SELECTED", "IN_PROGRESS")
                        for frame in j.nav.snapshot()["stack"]
                        for p in frame["ports"].values()
                    )
                )
                self.assertTrue(all(mode != "T" for _, mode, _, _ in j.moves))
        # 취득 순번이 건너뛰면 이전의 200mm 벽 기준을 끊어야 한다.
        j = self.journey()
        j.sample(2, 200, edges=10)
        j.sample(2, 600, edges=20, seq=4)
        j.sample(2, 610, edges=30, seq=5)
        self.assertEqual(j.nav.snapshot()["stack"], [])
        # 반사 신호가 빠져도 기준 벽의 연속성은 끊긴다. 이후 큰 값 두 개만으로는
        # 실제 벽이 어느 위치에서 끝났는지 알 수 없다.
        j = self.journey()
        for index, value in enumerate((200, -1, 600, 610), 1):
            j.sample(2, value, edges=index * 10)
        self.assertEqual(j.nav.snapshot()["stack"], [])
        j = self.journey()
        for index, value in enumerate((600, 610, 620), 1):
            j.sample(2, value, edges=index * 10)
        # 처음부터 열린 공간 옆에서 시작하면 벽에서 입구로 바뀐 관측 근거가 없다.
        self.assertEqual(j.nav.snapshot()["stack"], [])

    def test_missing_front_calibration_is_live_output_zero_hold(self):
        j = self.journey(configuration(False))
        j.approach((2,))
        j.observe_front((2,))
        snap = j.nav.snapshot()
        self.assertEqual(snap["phase"], "UNRESOLVED")
        self.assertTrue(any(word in snap["reason"].lower() for word in ("offset", "calibrat")))
        self.assertEqual([mode for _, mode, _, _ in j.moves], ["W"])
        self.assertEqual((j.last.pwm_left, j.last.pwm_right), (0, 0))
        self.assertIsNotNone(j.store.load_navigation())

    def test_incoherent_front_wall_cannot_authorize_turn(self):
        j = self.journey()
        j.approach((2,))
        j.observe_front((2,), front=(180, 260))
        self.assertNotIn(j.nav.snapshot()["phase"], ("FRONT_ALIGN", "TURN", "ENTRY"))
        self.assertEqual([mode for _, mode, _, _ in j.moves], ["W"])

    def test_alignment_settlement_and_duplicate_receipt_prevent_double_turn(self):
        j = self.journey()
        j.approach((2,))
        w_terminal = j.last
        j.observe_front((2,))
        snap = j.nav.snapshot()
        self.assertEqual(snap["phase"], "FRONT_ALIGN")
        settling = replace(
            status(snap["command_id"], "A", 3, target=snap["action"]["value"]), ms=j.clock + 10
        )
        self.assertEqual(j.nav.on_status(settling), [])
        self.assertEqual(j.nav.on_status(w_terminal), [])
        self.assertFalse(any(mode == "T" for _, mode, _, _ in j.moves))
        j.complete_target()
        a_terminal = j.last
        count = len(j.moves)
        self.assertEqual(j.nav.on_status(a_terminal), [])
        self.assertEqual(len(j.moves), count)
        self.assertEqual([value for _, mode, value, _ in j.moves if mode == "T"], [-9000])

    def test_saved_front_alignment_reloads_same_bound_command_without_replay(self):
        j = self.journey()
        j.approach((2,))
        completed_w = j.last
        j.observe_front((2,))
        before = j.nav.snapshot()
        self.assertEqual(before["phase"], "FRONT_ALIGN")
        restored = Navigator(j.store, j.settings)
        validate_resume(restored.snapshot())
        self.assertEqual(restored.on_status(completed_w), [])
        after = restored.snapshot()
        self.assertEqual(after["command_id"], before["command_id"])
        self.assertEqual(after["action"], before["action"])
        self.assertEqual(after["route_history"], before["route_history"])
        self.assertEqual(j.store.last_command()["id"], before["command_id"])

    def test_cancel_stop_and_reboot_do_not_restart_front_alignment(self):
        for operation in ("cancel", "stop", "reboot"):
            with self.subTest(operation=operation):
                j = self.journey()
                j.approach((2,))
                j.observe_front((2,))
                count = len(j.moves)
                snap = j.nav.snapshot()
                if operation == "cancel":
                    j.nav.cancel()
                elif operation == "stop":
                    j.nav.on_status(
                        replace(
                            status(snap["command_id"], "A", 4, 5, snap["action"]["value"]),
                            ms=j.clock + 10,
                        )
                    )
                else:
                    j.nav.on_boot_change(8)
                expected = "REBOOT_FROZEN" if operation == "reboot" else "CANCELLED"
                self.assertEqual(j.nav.snapshot()["phase"], expected)
                j.observe_front((2,))
                self.assertEqual(j.nav.on_status(j.last), [])
                self.assertEqual(j.nav.snapshot()["phase"], expected)
                self.assertEqual(len(j.moves), count)


class FrontGeometryEvidenceTests(unittest.TestCase):
    def observer(self, *, stopped=659, raw=(70, 70)):
        observer = FrontObserver(configuration())
        observer.data["settled_raw_edges"] = [70, 70]
        for seq in (1, 2):
            for channel in (0, 1, 2):
                observer.feed(
                    RangeSample(
                        7, channel, seq, 1000 + seq * 100 + channel, 180 if channel == 0 else 610, *raw
                    ),
                    settled_ms=1000,
                    current_ms=1300,
                    stopped_mm=stopped,
                )
        return observer

    @staticmethod
    def detectors(open_channels=(2,)):
        return {
            str(ch): dict(
                candidate=None,
                opening=(
                    dict(
                        before=94.25,
                        first=188.5,
                        last=282.75,
                        after=None,
                        closed=False,
                        baseline=200,
                        levels=[600, 610],
                    )
                    if ch in open_channels
                    else None
                ),
            )
            for ch in (1, 2)
        }

    def test_front_boundary_is_measured_interval_and_reverse_target(self):
        result = self.observer().evaluate(self.detectors(), 659)
        self.assertEqual(result["status"], "PLAN")
        plan = result["plan"]
        self.assertEqual(plan["far"], [200, 220])
        self.assertLess(plan["movement_mm"], 0)
        self.assertEqual(plan["fraction"], 2 / 3)
        self.assertFalse(plan["physical_pose_verified"])
        self.assertFalse(plan["openings"][2]["closed"])

    def test_forward_pivot_never_weakens_existing_uno_front_guard(self):
        result = self.observer(stopped=300).evaluate(self.detectors(), 300)
        self.assertEqual(result["status"], "HOLD")
        self.assertGreater(result["movement_mm"], 0)
        self.assertIn("unchanged front stop", result["reason"])

    def test_changed_stationary_counts_hold_with_or_without_side_exit(self):
        for channels in ((), (2,)):
            with self.subTest(channels=channels):
                result = self.observer(raw=(71, 70)).evaluate(self.detectors(channels), 659)
                self.assertEqual(result["status"], "HOLD")
                self.assertIn("encoder", result["reason"])


if __name__ == "__main__":
    unittest.main()
