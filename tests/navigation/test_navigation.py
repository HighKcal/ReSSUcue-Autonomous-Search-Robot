from tests.navigation.fixtures import legacy_settings

"""통신 값·SQLite·위치 계산을 장비 없이 시험한다. 실제 미로 주행의 검증은 아니다."""
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from ressucue.mission_control.core.geometry import (
    counter_delta,
    plan_alignment,
    travel_mm,
)
from ressucue.mission_control.core.navigation import Navigator, SideDetector
from ressucue.mission_control.core.protocol import RangeSample, Status, decode, encode
from ressucue.mission_control.core.storage import Store

SETTINGS = legacy_settings(False)


def status(
    identity=0, mode="I", phase=0, reason=0, target=0, progress=0, left=0, right=None, boot=7, **balance
):
    extension = dict(
        balance_stage=3 if phase == 4 and mode in ("W", "D", "A") else 0,
        balance_outcome=2 if phase == 4 and mode in ("W", "D", "A") else 0,
        start_left=0,
        start_right=0,
    )
    extension.update(balance)
    return Status(
        boot,
        identity,
        mode,
        phase,
        reason,
        target,
        progress,
        target - progress if mode != "W" else 0,
        progress if mode == "T" else 0,
        target - progress if mode == "T" else 0,
        left,
        left if right is None else right,
        1000,
        0,
        0,
        0,
        **extension,
    )


class Journey:
    def __init__(self, store=None):
        self.store = store or Store(":memory:")
        self.nav = Navigator(self.store, SETTINGS)
        self.last = status()
        self.intents = self.nav.begin(self.last)
        self.dispatch()

    def dispatch(self):
        if self.intents and self.intents[0].kind == "MOVE":
            item = self.intents[0]
            identity = self.store.reserve_command(7, item.mode, item.value, item.context)
            self.nav.on_dispatched(identity)
            self.action_start = (self.last.left, self.last.right)
        return self.intents

    def done(self, reason, *, left=None, right=None, observe=True):
        s = self.nav.snapshot()
        action = s["action"]
        final_left = self.last.left if left is None else left
        final_right = (
            self.last.right if right is None and left is None else right if right is not None else left
        )
        extension = {}
        progress = action["value"]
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
            progress = int(sum(edges) * 9.425 / 2) * (-1 if action["value"] < 0 else 1)
            if action["mode"] == "A" and reason == 2:
                reason = 8
        # 이 값은 합성 시험 입력이다. 구간에서 준 모든 초음파 취득 뒤에 완료 상태를
        # 보내고, 그 상태 이후에는 새 정착 관측을 보낸다.
        observed = [d["fingerprint"][0] for d in s["detectors"].values() if d.get("fingerprint")]
        now = max([self.last.ms] + observed) + 100
        self.last = replace(
            status(
                s["command_id"],
                action["mode"],
                4,
                reason,
                action["value"],
                progress,
                final_left,
                final_right,
                **extension,
            ),
            ms=now,
        )
        self.intents = self.nav.on_status(self.last)
        if observe and self.nav.snapshot()["phase"] == "FRONT_OBSERVE":
            return self.observe_settled()
        self.dispatch()
        return self.intents

    def observe_settled(self, openings=()):
        """전방 직진 뒤 정지해 있는 초음파를 합성한다. 현장 관측 근거가 아니다."""
        self.intents = []
        for _ in range(2):
            for channel in (0, 1, 2):
                snap = self.nav.snapshot()
                if snap["phase"] != "FRONT_OBSERVE":
                    break
                if channel:
                    old = snap["detectors"][str(channel)]["seq"]
                else:
                    old = (snap["front_observer"]["channels"].get("0", {}).get("last") or {}).get("seq")
                seq = ((old if old is not None else 0) + 1) & 0xFFFF
                self.last = replace(self.last, ms=self.last.ms + 25)
                mm = 180 if channel == 0 else 610 if channel in openings else 200
                self.intents += self.nav.on_range(
                    RangeSample(
                        self.last.boot, channel, seq, self.last.ms, mm, self.last.left, self.last.right
                    )
                )
        self.dispatch()
        return self.intents

    def crossing(self, channels=(2,)):
        origin = self.nav.snapshot()["origin"]
        result = []
        for seq, (edges, mm) in enumerate(
            ((0, 200), (5, 210), (10, 600), (20, 610), (45, 620), (50, 200), (55, 210)), 1
        ):
            for channel in channels:
                sample = RangeSample(
                    7, channel, seq, self.last.ms + seq * 100, mm, origin[0] + edges, origin[1] + edges
                )
                result += self.nav.on_range(sample)
        self.intents = result
        return result

    def enter(self):
        """정착 완료 계수의 시험 입력으로 현재 갈림길 통과를 마친다."""
        origin = self.nav.snapshot()["origin"]
        self.done(6, left=origin[0] + 60, right=origin[1] + 60)
        assert self.nav.snapshot()["phase"] == "REVERSE_ALIGN", self.nav.snapshot()
        count = round(abs(self.nav.snapshot()["action"]["value"]) / 9.425)
        self.done(2, left=self.last.left + count, right=self.last.right + count)
        if self.nav.snapshot()["phase"] == "TURN":
            self.done(3, left=self.last.left + 14, right=self.last.right + 14)
        assert self.nav.snapshot()["phase"] == "ENTRY", self.nav.snapshot()
        self.done(2, left=self.last.left + 34, right=self.last.right + 34)

    def finish_return(self):
        for _ in range(5):
            if self.nav.snapshot()["phase"] not in ("RETURN_DISTANCE", "RETURN_ALIGN"):
                return
            value = self.nav.snapshot()["action"]["value"]
            count = round(abs(value) / 9.425)
            self.done(2, left=self.last.left + count, right=self.last.right + count)
        raise AssertionError(self.nav.snapshot())


class DetectorTests(unittest.TestCase):
    def setUp(self):
        self.d = SideDetector(SETTINGS["navigation"])

    def feed(self, seq, mm, edges=0):
        # 실제 해석기를 거쳐 같은 취득 값의 재조회가 새 표본으로 바뀌지 않는지 확인한다.
        g = decode(encode(f"G,7,2,{seq},{seq * 100},{mm},{edges},{edges}"))
        return self.d.feed(g, edges * 9.425)

    def test_rise_two_samples_same_baseline_and_query_not_evidence(self):
        self.assertIsNone(self.feed(1, 204))
        self.assertIsNone(self.feed(2, 556, 10))
        self.assertIsNone(self.feed(2, 556, 10))
        self.assertEqual(self.feed(3, 566, 20), "opened")
        self.assertEqual(self.d.data["opening"]["before"], 0)
        self.assertEqual(self.d.data["opening"]["first"], 94.25)

    def test_missing_not_open_and_resets_candidate_continuity(self):
        for seq, mm in enumerate((204, 556, -1, 566), 1):
            self.assertIsNone(self.feed(seq, mm, seq))
        self.assertIsNone(self.d.data["opening"])
        self.assertIsNone(self.feed(5, 570, 5))
        self.assertIsNone(self.feed(6, 200, 6))
        self.assertIsNone(self.feed(7, 600, 7))
        self.assertEqual(self.feed(8, 610, 8), "opened")

    def test_gradual_rise_and_spike_not_open(self):
        for seq, mm in enumerate((204, 214, 250, 290, 330, 404, 600, 404), 1):
            self.assertIsNone(self.feed(seq, mm, seq))
        self.assertIsNone(self.d.data["opening"])

    def test_sequence_gap_duplicate_conflict_and_uint16_wrap(self):
        # 초음파 취득 순번과 Uno의 밀리초 시계는 서로 독립적으로 최댓값 뒤 0이 된다.
        self.d.feed(RangeSample(7, 2, 65534, 100, 200, 0, 0), 0)
        self.d.feed(RangeSample(7, 2, 65535, 200, 500, 1, 1), 9.425)
        self.assertEqual(self.d.feed(RangeSample(7, 2, 0, 300, 510, 2, 2), 18.85), "opened")
        other = SideDetector(SETTINGS["navigation"])
        for seq, mm in ((1, 200), (2, 500), (4, 510)):
            self.assertIsNone(other.feed(RangeSample(7, 2, seq, seq, mm, seq, seq), seq))
        self.assertIsNone(other.data["opening"])
        other.feed(RangeSample(7, 2, 4, 99, 999, 4, 4), 4)
        self.assertTrue(other.data["gap"])

    def test_full_sequence_wrap_reacquires_baseline_same_seq_new_trigger(self):
        self.d.feed(RangeSample(7, 2, 100, 100, 200, 0, 0), 0)
        self.d.feed(RangeSample(7, 2, 101, 200, 600, 1, 1), 9.425)
        self.assertIsNotNone(self.d.data["candidate"])
        # 16비트 취득 순번이 한 바퀴 돌았으므로 같은 순번도 같은 취득 표본은 아니다.
        self.assertIsNone(self.d.feed(RangeSample(7, 2, 101, 20000000, 200, 2, 2), 18.85))
        self.assertIsNone(self.d.data["candidate"])
        self.assertEqual(self.d.data["previous"]["mm"], 200)
        self.assertIsNone(self.d.feed(RangeSample(7, 2, 102, 20000100, 600, 3, 3), 28.275))
        self.assertEqual(self.d.feed(RangeSample(7, 2, 103, 20000200, 610, 4, 4), 37.7), "opened")

    def test_same_sequence_same_trigger_never_counts_as_second_high(self):
        self.d.feed(RangeSample(7, 2, 1, 100, 200, 0, 0), 0)
        self.d.feed(RangeSample(7, 2, 2, 200, 600, 1, 1), 9.425)
        self.assertIsNone(self.d.feed(RangeSample(7, 2, 2, 200, 600, 1, 1), 9.425))
        self.assertIsNone(self.d.data["opening"])
        # 같은 취득 번호인데 내용이 다르면 새 관측 근거로 세지 않는다.
        self.assertIsNone(self.d.feed(RangeSample(7, 2, 2, 200, 610, 2, 2), 18.85))
        self.assertIsNone(self.d.data["opening"])
        self.assertIsNone(self.d.data["candidate"])

    def test_confirmed_opening_survives_gap_but_closing_streak_restarts(self):
        for seq, mm in ((1, 200), (2, 600), (3, 610), (4, 200)):
            self.d.feed(RangeSample(7, 2, seq, seq * 100, mm, seq, seq), seq * 9.425)
        original = self.d.data["opening"]["first"]
        self.assertEqual(len(self.d.data["closing"]), 1)
        self.assertIsNone(self.d.feed(RangeSample(7, 2, 40004, 10000000, 200, 50, 50), 471.25))
        self.assertEqual(self.d.data["opening"]["first"], original)
        self.assertFalse(self.d.data["opening"]["closed"])
        self.assertEqual(
            self.d.feed(RangeSample(7, 2, 40005, 10000100, 210, 51, 51), 480.675), "closed"
        )

    def test_status_anchor_recovers_after_trigger_clock_half_range_gap(self):
        self.d.feed(RangeSample(7, 2, 1, 100, 200, 0, 0), 0)
        now = 0x80000100
        for index, mm in enumerate((200, 600, 610)):
            event = self.d.feed(
                RangeSample(7, 2, 2 + index, now + index, mm, index, index),
                index * 9.425,
                current_ms=now,
            )
        self.assertEqual(event, "opened")


class NavigationTests(unittest.TestCase):
    def test_t_junction_right_then_return_relative_right(self):
        j = Journey()
        self.assertEqual(j.crossing()[0].kind, "PLANNED_STOP")
        j.enter()
        self.assertEqual(j.nav.snapshot()["heading"], 1)
        j.done(1, left=j.last.left + 40, right=j.last.right + 40)
        self.assertEqual(j.intents[0].value, 18000)
        j.done(3, left=j.last.left + 28, right=j.last.right + 28)
        self.assertEqual(j.nav.snapshot()["heading"], 3)
        self.assertEqual(j.nav.snapshot()["phase"], "RETURN_DISTANCE")
        j.finish_return()  # 복귀 중의 측면 취득 값은 전혀 주지 않는다.
        self.assertEqual(j.nav.snapshot()["selected"]["port"], 0)
        self.assertEqual(j.nav.snapshot()["action"]["value"], -9000)
        j.done(3, left=j.last.left + 14, right=j.last.right + 14)
        j.done(2, left=j.last.left + 34, right=j.last.right + 34)
        self.assertEqual(j.nav.snapshot()["heading"], 0)
        self.assertEqual(j.nav.snapshot()["stack"][0]["ports"]["1"], "EXPLORED")

    def test_both_sides_prefers_right_and_defers_left_and_forward(self):
        j = Journey()
        j.crossing((1, 2))
        selected = j.nav.snapshot()["selected"]
        self.assertEqual(selected["port"], 1)
        self.assertEqual(
            j.nav.snapshot()["stack"][0]["ports"], {"0": "UNVISITED", "1": "SELECTED", "3": "UNVISITED"}
        )

    def test_current_location_stop_after_stored_work_exhausted(self):
        j = Journey()
        j.crossing()
        j.enter()
        # 시험 조건으로 이전 방문에서 나머지 알려진 출구는 이미 탐색했다고 둔다.
        j.nav.state["stack"][0]["ports"]["0"] = "EXPLORED"
        before = j.nav.snapshot()["serial"]
        self.assertEqual(j.done(1, left=j.last.left + 40, right=j.last.right + 40), [])
        self.assertEqual(j.nav.snapshot()["phase"], "EXHAUSTED")
        self.assertIn("whole maze not certified", j.nav.snapshot()["reason"])
        self.assertEqual(j.nav.snapshot()["serial"], before)  # 새 복귀 명령은 보내지 않는다.

    def test_nested_lifo_retains_exhausted_frame_until_physical_passage(self):
        j = Journey()
        j.crossing()
        j.enter()  # 부모 분기 1에서 출구 1로 나갔고 원래 직진 출구 0은 미탐색이다.
        j.crossing()
        j.enter()  # 자식 분기 2에서 진행 방향 1의 오른쪽인 방향 2로 진입한다.
        self.assertEqual([f["id"] for f in j.nav.snapshot()["stack"]], [1, 2])
        # 자식 분기의 직진은 이미 탐색했고 부모의 미탐색 출구만 남은 상태다.
        j.nav.state["stack"][1]["ports"]["1"] = "EXPLORED"
        j.done(1, left=j.last.left + 40, right=j.last.right + 40)
        self.assertEqual(j.nav.snapshot()["phase"], "RETURN_TURN")
        j.done(3, left=j.last.left + 28, right=j.last.right + 28)
        self.assertEqual(j.nav.snapshot()["return_plan"]["frame_id"], 2)
        j.finish_return()
        self.assertEqual(j.nav.snapshot()["selected"]["frame_id"], 2)
        self.assertTrue(j.nav.snapshot()["selected"]["pop"])
        self.assertEqual(len(j.nav.snapshot()["stack"]), 2)
        j.done(3, left=j.last.left + 14, right=j.last.right + 14)
        self.assertEqual(j.nav.snapshot()["phase"], "RETURN_DISTANCE")
        self.assertEqual([f["id"] for f in j.nav.snapshot()["stack"]], [1, 2])
        self.assertEqual(j.nav.snapshot()["return_plan"]["frame_id"], 1)
        self.assertTrue(j.nav.snapshot()["returning"])
        j.finish_return()
        self.assertEqual([f["id"] for f in j.nav.snapshot()["stack"]], [1])
        self.assertEqual(j.nav.snapshot()["selected"]["frame_id"], 1)
        self.assertEqual(j.nav.snapshot()["selected"]["port"], 0)
        self.assertEqual(j.nav.snapshot()["stack"][0]["ports"]["1"], "EXPLORED")

    def test_missing_and_unrelated_sequences_never_stop_cruise(self):
        j = Journey()
        for seq in range(1, 20):
            self.assertEqual(j.nav.on_range(RangeSample(7, 2, seq, seq * 100, -1, seq, seq)), [])
        self.assertEqual(j.nav.snapshot()["phase"], "CRUISE")
        self.assertEqual(j.nav.snapshot()["stack"], [])

    def test_incomplete_geometry_front_wall_stays_live_unresolved(self):
        j = Journey()
        for seq, mm in enumerate((200, 600, 610, -1, -1), 1):
            self.assertEqual(
                j.nav.on_range(RangeSample(7, 2, seq, 1000 + seq * 100, mm, seq * 10, seq * 10)), []
            )
        self.assertEqual(j.nav.snapshot()["phase"], "MEASURE")
        self.assertEqual(j.done(1, left=60, observe=False), [])
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_OBSERVE")
        self.assertEqual(j.observe_settled((2,)), [])
        self.assertEqual(j.nav.snapshot()["phase"], "UNRESOLVED")
        self.assertIn("requires measured front sensor", j.nav.snapshot()["reason"])

    def test_terminal_duplicate_wrong_id_and_crash_reload_no_stage_replay(self):
        with tempfile.TemporaryDirectory() as folder:
            store = Store(Path(folder) / "journal.sqlite")
            j = Journey(store)
            j.crossing()
            j.done(6, left=60)
            reverse_id = j.nav.snapshot()["command_id"]
            completed_w = j.last
            self.assertEqual(j.nav.on_status(completed_w), [])
            store.close()
            store = Store(Path(folder) / "journal.sqlite")
            restored = Navigator(store, SETTINGS)
            self.assertEqual(restored.snapshot()["command_id"], reverse_id)
            self.assertEqual(restored.on_status(completed_w), [])
            self.assertEqual(restored.snapshot()["phase"], "REVERSE_ALIGN")
            store.close()

    def test_boot_freezes_and_cancel_never_resumes_without_explicit_begin(self):
        j = Journey()
        j.nav.on_boot_change(8)
        self.assertEqual(j.nav.snapshot()["phase"], "REBOOT_FROZEN")
        self.assertEqual(j.nav.on_status(status(boot=8)), [])
        self.assertEqual(j.nav.begin(status(boot=8))[0].mode, "W")
        j.nav.cancel()
        self.assertEqual(j.nav.on_status(status(boot=8)), [])
        self.assertEqual(j.nav.snapshot()["phase"], "CANCELLED")

    def test_old_trig_samples_do_not_create_new_leg_opening(self):
        j = Journey()
        for seq, mm in enumerate((200, 600, 610, 200, 200), 1):
            self.assertEqual(j.nav.on_range(RangeSample(7, 2, seq, 500 + seq, mm, 0, 0)), [])
        self.assertEqual(j.nav.snapshot()["phase"], "CRUISE")
        self.assertEqual(j.nav.snapshot()["stack"], [])

    def test_live_status_releases_start_guard_after_long_same_boot_leg(self):
        j = Journey()
        identity = j.nav.snapshot()["command_id"]
        now = 0x80001000
        j.nav.on_status(replace(status(identity, "W", 1), ms=now))
        for seq, mm in enumerate((200, 600, 610), 1):
            self.assertEqual(j.nav.on_range(RangeSample(7, 2, seq, now + seq, mm, seq, seq)), [])
        self.assertEqual(j.nav.snapshot()["phase"], "MEASURE")
        self.assertFalse(j.nav.snapshot()["origin_guard"])

    def test_recent_status_excludes_cached_acquisitions_without_stopping(self):
        j = Journey()
        identity = j.nav.snapshot()["command_id"]
        j.nav.on_status(replace(status(identity, "W", 1), ms=100000))
        for seq, mm in enumerate((200, 600, 610), 1):
            self.assertEqual(j.nav.on_range(RangeSample(7, 2, seq, 1000 + seq, mm, seq, seq)), [])
        self.assertEqual(j.nav.snapshot()["phase"], "CRUISE")
        self.assertEqual(j.nav.snapshot()["stack"], [])
        for seq, mm in enumerate((200, 600, 610), 1):
            j.nav.on_range(RangeSample(7, 2, seq, 100000 + seq, mm, seq, seq))
        self.assertEqual(j.nav.snapshot()["phase"], "MEASURE")

    def test_range_clock_wrap_uses_recent_status_not_permanent_origin(self):
        store = Store(":memory:")
        nav = Navigator(store, SETTINGS)
        move = nav.begin(replace(status(), ms=0xFFFFFF00))[0]
        identity = store.reserve_command(7, move.mode, move.value, move.context)
        nav.on_dispatched(identity)
        nav.on_status(replace(status(identity, "W", 1), ms=1000))
        for seq, mm in enumerate((200, 600, 610), 1):
            nav.on_range(RangeSample(7, 2, seq, 1000 + seq, mm, seq, seq))
        self.assertEqual(nav.snapshot()["phase"], "MEASURE")
        store.close()

    def test_operator_pause_does_not_start_branch_transition(self):
        j = Journey()
        identity = j.nav.snapshot()["command_id"]
        j.nav.on_status(status(identity, "W", 2))
        self.assertEqual(j.crossing(), [])
        self.assertEqual(j.nav.snapshot()["phase"], "MEASURE")
        j.nav.on_status(status(identity, "W", 1))
        origin = j.nav.snapshot()["origin"]
        intents = j.nav.on_range(RangeSample(7, 2, 8, 1800, 210, origin[0] + 56, origin[1] + 56))
        self.assertEqual(intents[0].kind, "PLANNED_STOP")

    def test_reported_turn_residual_continues_and_short_entry_observes_front(self):
        j = Journey()
        j.crossing()
        j.done(6, left=60)
        count = round(abs(j.nav.snapshot()["action"]["value"]) / 9.425)
        j.done(2, left=j.last.left + count, right=j.last.right + count)
        self.assertEqual(j.nav.snapshot()["phase"], "TURN")
        self.assertEqual(j.done(4)[0].mode, "D")
        self.assertEqual(j.nav.snapshot()["phase"], "ENTRY")
        self.assertEqual(j.nav.snapshot()["last_completion_notice"]["code"], "TURN_CORRECTION_REPORTED")
        self.assertEqual(j.nav.on_status(j.last), [])
        # 별도 사례로 정상 회전 후 진입 거리보다 먼저 앞벽에 닿는 결과를 보낸다.
        j = Journey()
        j.crossing()
        j.done(6, left=60)
        count = round(abs(j.nav.snapshot()["action"]["value"]) / 9.425)
        j.done(2, left=j.last.left + count, right=j.last.right + count)
        j.done(3, left=j.last.left + 14, right=j.last.right + 14)
        self.assertEqual(j.nav.snapshot()["phase"], "ENTRY")
        self.assertEqual(j.done(1, left=j.last.left + 10, right=j.last.right + 10, observe=False), [])
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_OBSERVE")


class StorageGeometryTests(unittest.TestCase):
    def test_reservation_crash_rebind_global_ids_and_minimum(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "state.sqlite"
            store = Store(path)
            nav = Navigator(store, SETTINGS)
            move = nav.begin(status())[0]
            identity = store.reserve_command(7, "W", 0, move.context, minimum_id=50)
            self.assertEqual(identity, 51)
            store.close()  # 명령 번호를 저장했지만 탐색 단계와 연결하기 전에 프로그램이 끊긴 경우다.
            store = Store(path)
            nav = Navigator(store, SETTINGS)
            self.assertEqual(
                nav.snapshot()["pending_stage_key"], store.last_command()["context"]["stage_key"]
            )
            nav.on_dispatched(identity)
            self.assertEqual(nav.snapshot()["command_id"], 51)
            self.assertIsNone(nav.snapshot()["pending_stage_key"])
            self.assertEqual(store.reserve_command(8, "D", 10), 52)
            store.save_transport({"pending_control": {"op": "S", "boot": 7, "id": 51}})
            self.assertEqual(store.load_transport()["pending_control"]["op"], "S")
            store.update_command(status(identity, "W", 4, 1, boot=8))
            self.assertEqual(store.get_command(identity)["state"], "RESERVED")
            store.update_command(status(identity, "W", 4, 1))
            store.update_command(status(identity, "W", 1))
            self.assertEqual(store.get_command(identity)["state"], "DONE")
            store.close()

    def test_geometry_two_thirds_offset_settled_and_missing_boundary(self):
        cfg = SETTINGS["navigation"]
        opening = dict(before=50.0, first=100.0, last=450.0, after=500.0, closed=True)
        a = plan_alignment(opening, 600.0, cfg)
        self.assertIsNotNone(a)
        self.assertAlmostEqual(a.fraction, 2 / 3)
        # 계획 정지 뒤 관성 이동은 추가 후진량에 반영하며 옆길 폭을 늘리지는 않는다.
        b = plan_alignment(opening, 650.0, cfg)
        self.assertGreater(b.reverse_mm, a.reverse_mm)
        self.assertGreaterEqual(b.reverse_mm - a.reverse_mm, 35)
        opening["after"] = None
        self.assertIsNone(plan_alignment(opening, 600.0, cfg))
        self.assertAlmostEqual(travel_mm(5, 5, [0xFFFFFFFE, 0xFFFFFFFE], 9.425), 65.975)

    def test_provisional_interval_is_reported_not_old_acceptance_gate(self):
        cfg = SETTINGS["navigation"]
        opening = dict(before=50.0, first=100.0, last=110.0, after=160.0, closed=True)
        plan = plan_alignment(opening, 200.0, cfg)
        self.assertIsNotNone(plan)
        self.assertFalse(plan.predicted_within_window)
        self.assertGreater(plan.reverse_mm, 0)


class LinearBalanceTests(unittest.TestCase):
    def test_field_75_71_waits_for_balanced_done_before_return_turn(self):
        j = Journey()
        j.crossing()
        j.enter()
        history_before = len(j.nav.snapshot()["linear_history"])
        identity = j.nav.snapshot()["command_id"]
        correcting = status(
            identity,
            "W",
            3,
            1,
            0,
            687,
            left=1366,
            right=1353,
            start_left=1291,
            start_right=1282,
            balance_stage=1,
            balance_outcome=1,
            before_left=75,
            before_right=71,
            net_left=75,
            net_right=71,
            balance_attempt=1,
            balance_wheel=1,
            balance_target=4,
        )
        correcting = replace(correcting, ms=j.last.ms + 100)
        self.assertEqual(j.nav.on_status(correcting), [])
        self.assertEqual(j.nav.snapshot()["phase"], "CRUISE")
        # 초음파 원시 계수에는 역보정 펄스가 들어 있다. 이를 순이동 장부에 더하지 않는다.
        for seq, mm in enumerate((200, 600, 610), 1):
            self.assertEqual(
                j.nav.on_range(RangeSample(7, 2, seq, 1000 + seq, mm, 1366 + seq, 1353)), []
            )
        self.assertEqual(j.nav.snapshot()["detectors"]["2"]["seq"], None)
        done = replace(
            correcting,
            phase=4,
            progress=669,
            left=1370,
            ms=correcting.ms + 100,
            net_left=71,
            net_right=71,
            residual=0,
            balance_stage=3,
            balance_outcome=3,
        )
        intents = j.nav.on_status(done)
        self.assertEqual(intents, [])
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_OBSERVE")
        j.last = done
        intents = j.observe_settled()
        self.assertEqual((intents[0].mode, intents[0].value), ("T", 18000))
        proof = j.nav.snapshot()["last_linear_balance"]
        self.assertEqual(proof["reason"], 1)
        self.assertEqual(proof["before_net_edges"], [75, 71])
        self.assertEqual(proof["after_net_edges"], [71, 71])
        self.assertAlmostEqual(proof["axle_shift_mm"], -18.85)
        self.assertIsNotNone(proof["encoder_heading_change_cdeg"])
        self.assertEqual(j.store.get_command(identity)["last_status"]["balance_outcome"], 3)
        self.assertEqual(j.nav.on_status(done), [])
        self.assertEqual(len(j.nav.snapshot()["linear_history"]), history_before + 1)

    def test_planned_stop_uses_acceptance_origin_plus_signed_net_progress(self):
        j = Journey()
        j.crossing()
        identity = j.nav.snapshot()["command_id"]
        # 구간 원점에서 10펄스 더 간 뒤 명령이 수락됐다. 마지막 원시 85/75계수에는
        # 한 바퀴 역보정도 포함되지만 실제 순이동은 71/71계수, 669mm다.
        done = status(
            identity,
            "W",
            4,
            6,
            0,
            669,
            left=85,
            right=75,
            start_left=10,
            start_right=10,
            balance_stage=3,
            balance_outcome=3,
            before_left=75,
            before_right=71,
            net_left=71,
            net_right=71,
            balance_attempt=1,
            balance_wheel=1,
            balance_target=4,
        )
        intents = j.nav.on_status(done)
        self.assertEqual(intents[0].mode, "A")
        expected = 10 * 9.425 + 669
        self.assertAlmostEqual(j.nav.snapshot()["planned_stop_position_mm"], expected)
        self.assertNotAlmostEqual(expected, travel_mm(85, 75, [0, 0], 9.425))
        plan = plan_alignment(j.nav.snapshot()["opening"], expected, SETTINGS["navigation"])
        self.assertEqual(intents[0].value, -plan.reverse_mm)

    def test_stalled_normal_linear_result_is_live_and_keeps_original_reason(self):
        for mode, reason, target in (("W", 1, 0), ("D", 2, 100), ("A", 8, -100)):
            with self.subTest(mode=mode):
                j = Journey()
                if mode != "W":
                    # 번호를 임의로 만들지 말고 실제 저장 절차로 단계를 예약한다.
                    intents = j.nav._move("REVERSE_ALIGN" if mode == "A" else "ENTRY", mode, target)
                    item = intents[0]
                    identity = j.store.reserve_command(7, mode, target, item.context)
                    j.nav.on_dispatched(identity)
                identity = j.nav.snapshot()["command_id"]
                done = status(
                    identity,
                    mode,
                    4,
                    reason,
                    target,
                    90 if target >= 0 else -90,
                    before_left=12,
                    before_right=10,
                    net_left=11,
                    net_right=10,
                    balance_stage=3,
                    balance_outcome=4,
                    balance_attempt=1,
                    balance_wheel=1,
                    balance_target=2,
                )
                self.assertEqual(j.nav.on_status(done), [])
                self.assertEqual(
                    j.nav.snapshot()["phase"], "FRONT_OBSERVE" if mode == "W" else "UNRESOLVED"
                )
                self.assertEqual(j.nav.snapshot()["last_linear_balance"]["reason"], reason)
                self.assertEqual(j.nav.snapshot()["last_linear_balance"]["outcome"], 4)

    def test_terminal_without_final_balance_stage_cannot_advance(self):
        j = Journey()
        identity = j.nav.snapshot()["command_id"]
        incomplete = status(identity, "W", 4, 1, balance_stage=2, balance_outcome=1)
        self.assertEqual(j.nav.on_status(incomplete), [])
        self.assertEqual(j.nav.snapshot()["phase"], "UNRESOLVED")
        self.assertEqual(j.nav.snapshot()["serial"], 1)


if __name__ == "__main__":
    unittest.main()
