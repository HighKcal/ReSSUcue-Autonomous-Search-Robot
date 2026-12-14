from tests.navigation.fixtures import telemetry_values

"""PC 경로 장부의 반례를 SQLite와 해석한 상태 보고만으로 확인하는 검토 시험이다.

명령 진행 축의 합성 거리는 실제 차체 위치나 미로의 근거가 아니다.
장비·소켓을 사용하지 않고 펌웨어 수정·컴파일·업로드도 하지 않는다.
"""
import json
import tempfile
import unittest
from copy import deepcopy
from dataclasses import replace
from math import ceil
from pathlib import Path

CANDIDATE = Path(__file__).resolve().parents[1]
from ressucue.mission_control.core.navigation import Navigator
from ressucue.mission_control.core.protocol import RangeSample, body_of, encode
from ressucue.mission_control.core.route import (
    AXES,
    RouteError,
    checked_history,
    point,
    record_completion,
)
from ressucue.mission_control.core.runner import Runner
from ressucue.mission_control.core.storage import Store
from tests.navigation.test_navigation import SETTINGS, Journey, status


def wire(item):
    return encode(f"B,{item.boot},UC3M,11") + encode("R," + ",".join(map(str, telemetry_values(item))))


def commands(store):
    return store.db.execute("SELECT COUNT(*) FROM commands").fetchone()[0]


def output_commands(client):
    return [
        body_of(line)
        for blob in client.drain_output()
        for line in blob.splitlines()
        if line and body_of(line).startswith("C,")
    ]


def returning(store=None):
    j = Journey(store)
    j.crossing()
    j.enter()
    j.done(1, left=j.last.left + 40, right=j.last.right + 40)
    j.done(3, left=j.last.left + 28, right=j.last.right + 28)
    assert j.nav.snapshot()["phase"] == "RETURN_DISTANCE", j.nav.snapshot()
    return j


def terminal(j, edges, *, reason=None, corrected=False):
    """정착이 끝난 펌웨어 결과를 합성하며 역보정 원시 계수와 순계수를 구분한다."""
    s = j.nav.snapshot()
    mode, value = s["action"]["mode"], s["action"]["value"]
    sign = -1 if value < 0 else 1
    before = (edges + 4, edges) if corrected else (edges, edges)
    raw = (edges + 8, edges) if corrected else (edges, edges)
    return replace(
        status(
            s["command_id"],
            mode,
            4,
            reason if reason is not None else 8 if mode == "A" else 2,
            value,
            int(edges * SETTINGS["navigation"]["mm_per_edge"]) * sign,
            left=j.action_start[0] + raw[0],
            right=j.action_start[1] + raw[1],
            before_left=before[0],
            before_right=before[1],
            net_left=edges,
            net_right=edges,
            balance_outcome=3 if corrected else 2,
            balance_attempt=1 if corrected else 0,
            balance_wheel=1 if corrected else 0,
            balance_target=3 if corrected else 0,
            start_left=j.action_start[0],
            start_right=j.action_start[1],
        ),
        ms=j.last.ms + 100,
    )


def deliver(j, result, *, dispatch=True):
    j.last = result
    j.intents = j.nav.on_status(result)
    if dispatch:
        j.dispatch()
    return j.intents


class ReturnSafetyTests(unittest.TestCase):
    def test_distance_axis_is_bound_to_command_even_if_state_heading_changes(self):
        j = returning()
        before = j.nav.snapshot()
        heading = before["action"]["heading"]
        self.assertEqual(heading, 3)
        j.nav.state["heading"] = 0  # 이후 저장된 방향이 손상돼도 이미 받은 명령의 진행 축은 바뀌면 안 된다.
        result = terminal(j, 11)
        self.assertEqual(deliver(j, result), [])
        expected = [before["route_xy_mm"][i] + result.progress * AXES[heading][i] for i in (0, 1)]
        self.assertEqual(j.nav.snapshot()["route_xy_mm"], expected)
        self.assertEqual(j.nav.snapshot()["route_history"][-1]["heading"], heading)
        self.assertEqual(j.nav.snapshot()["phase"], "UNRESOLVED")
        j.store.close()

    def test_duplicate_done_and_real_sqlite_reload_do_not_sum_or_allocate_twice(self):
        folder = self.enterContext(tempfile.TemporaryDirectory())
        path = Path(folder) / "nav.sqlite"
        j = returning(Store(path))
        self.addCleanup(j.store.close)
        target = j.nav.snapshot()["action"]["value"]
        overshoot = terminal(j, ceil(target / 9.425) + 4)
        self.assertEqual(deliver(j, overshoot)[0].mode, "A")
        saved = j.nav.snapshot()
        count = commands(j.store)
        self.assertEqual(j.nav.on_status(overshoot), [])
        self.assertEqual(j.nav.snapshot()["route_xy_mm"], saved["route_xy_mm"])
        j.store.close()
        store = Store(path)
        self.addCleanup(store.close)
        nav = Navigator(store, SETTINGS)
        for _ in range(3):
            self.assertEqual(nav.on_status(overshoot), [])
        self.assertEqual(nav.snapshot(), json.loads(json.dumps(saved)))
        self.assertEqual(commands(store), count)
        self.assertEqual(store.last_command()["id"], saved["command_id"])
        # 조회 뒤 예약된 같은 번호를 다시 보낼 수는 있다. 이때 번호를 새로
        # 예약하거나 이미 반영한 완료 결과를 한 번 더 거리로 더하면 안 된다.
        runner = Runner(store, SETTINGS)
        runner.client.connected_to_transport()
        runner.client.drain_output()
        runner.receive(wire(overshoot))
        resent = output_commands(runner.client)
        self.assertTrue(all(int(row.split(",")[2]) == saved["command_id"] for row in resent))
        self.assertEqual(commands(store), count)
        self.assertEqual(runner.navigator.snapshot()["route_xy_mm"], saved["route_xy_mm"])
        store.close()

    def test_stop_cancel_reload_and_reboot_never_restart_saved_return(self):
        for kind in ("stop", "cancel", "reboot"):
            with self.subTest(kind=kind):
                folder = self.enterContext(tempfile.TemporaryDirectory())
                path = Path(folder) / "nav.sqlite"
                j = returning(Store(path))
                self.addCleanup(j.store.close)
                current = j.nav.snapshot()
                count = commands(j.store)
                runner = Runner(j.store, SETTINGS)
                runner.client.connected_to_transport()
                runner.client.drain_output()
                active = status(current["command_id"], "D", 1, 0, current["action"]["value"])
                runner.receive(wire(active))
                runner.client.drain_output()
                if kind == "reboot":
                    runner.receive(wire(status(boot=8)))
                    expected = "REBOOT_FROZEN"
                elif kind == "stop":
                    runner.cancel()
                    runner.client.drain_output()
                    runner.receive(
                        wire(replace(active, phase=4, reason=5, balance_stage=3, balance_outcome=5))
                    )
                    expected = "CANCELLED"
                else:
                    runner.navigator.cancel()
                    expected = "CANCELLED"
                j.store.close()
                store = Store(path)
                self.addCleanup(store.close)
                again = Runner(store, SETTINGS)
                again.client.connected_to_transport()
                again.client.drain_output()
                if kind == "reboot":
                    again.receive(wire(status(boot=8)))
                else:
                    # 늦게 도착한 정상 완료 결과가 취소를 되돌려서는 안 된다.
                    again.receive(wire(terminal(j, 74)))
                if kind == "cancel":
                    # 탐색 상태만 취소하면 송수신 장부에는 대기 명령이 남을 수 있다.
                    # 다시 실행기를 만들 때는 이 불일치를 보수적으로 보류할 수 있다.
                    self.assertIn(again.navigator.snapshot()["phase"], ("CANCELLED", "UNRESOLVED"))
                else:
                    self.assertEqual(again.navigator.snapshot()["phase"], expected)
                self.assertEqual(output_commands(again.client), [])
                self.assertEqual(commands(store), count)
                store.close()

    def test_missing_route_pivot_heading_or_receipt_order_is_live_unresolved(self):
        mutations = {
            "model": lambda s: s.pop("route_model"),
            "pivot": lambda s: s["stack"][-1]["departure"].pop("turn_point"),
            "departure": lambda s: s["stack"][-1].pop("departure"),
            "command_heading": lambda s: s["action"].pop("heading"),
            "receipt_order": lambda s: s["route_history"].__setitem__(
                slice(2, 4), list(reversed(s["route_history"][2:4]))
            ),
            "receipt_missing_heading": lambda s: s["route_history"][2].pop("heading"),
        }
        for name, mutate in mutations.items():
            with self.subTest(evidence=name):
                j = Journey()
                j.crossing()
                j.enter()
                mutate(j.nav.state)
                old_count = commands(j.store)
                result = terminal(j, 40, reason=1)
                self.assertEqual(deliver(j, result), [])
                self.assertEqual(j.nav.snapshot()["phase"], "UNRESOLVED")
                self.assertTrue(j.nav.snapshot()["reason"])
                self.assertEqual(commands(j.store), old_count)
                for _ in range(2):
                    self.assertEqual(j.nav.on_status(result), [])
                    self.assertEqual(j.nav.on_range(RangeSample(7, 2, 1, 2000, -1, 0, 0)), [])
                self.assertEqual(j.nav.snapshot()["phase"], "UNRESOLVED")
                j.store.close()

    def test_return_front_wall_before_saved_point_does_not_invent_remainder(self):
        j = returning()
        start = j.nav.snapshot()
        count = commands(j.store)
        result = terminal(j, 21, reason=1)
        self.assertEqual(deliver(j, result), [])
        state = j.nav.snapshot()
        self.assertEqual(state["phase"], "UNRESOLVED")
        self.assertIn("front wall stopped return before", state["reason"])
        self.assertEqual(state["return_steps"][-1]["net_progress_mm"], result.progress)
        self.assertGreater(state["return_steps"][-1]["remaining_mm"], 9.425)
        self.assertEqual(commands(j.store), count)
        self.assertNotEqual(state["route_xy_mm"], start["return_plan"]["target"]["xy_mm"])
        j.store.close()

    def test_reconnect_missing_saved_pivot_cannot_retransmit_reserved_return(self):
        j = returning()
        j.nav.state["stack"][-1]["departure"].pop("turn_point")
        j.nav._save()
        count = commands(j.store)
        runner = Runner(j.store, SETTINGS)
        runner.client.connected_to_transport()
        runner.client.drain_output()
        # 이전 회전의 무출력 상태는 프로그램 중단/재연결 직후에 받을 수 있다.
        # 보통은 이 상태를 보고 저장해 둔 다음 거리 명령 번호를 다시 대조한다.
        runner.receive(wire(j.last))
        self.assertEqual(output_commands(runner.client), [])
        self.assertEqual(runner.navigator.snapshot()["phase"], "UNRESOLVED")
        self.assertEqual(commands(j.store), count)
        j.store.close()

    def test_reserved_return_turn_and_align_missing_pivot_cannot_retransmit(self):
        for phase in ("RETURN_TURN", "RETURN_ALIGN"):
            with self.subTest(phase=phase):
                if phase == "RETURN_TURN":
                    j = Journey()
                    j.crossing()
                    j.enter()
                    j.done(1, left=j.last.left + 40, right=j.last.right + 40)
                else:
                    j = returning()
                    target = j.nav.snapshot()["action"]["value"]
                    deliver(j, terminal(j, ceil(target / 9.425) + 4))
                self.addCleanup(j.store.close)
                self.assertEqual(j.nav.snapshot()["phase"], phase)
                count = commands(j.store)
                j.nav.state["stack"][-1]["departure"].pop("turn_point")
                j.nav._save()
                runner = Runner(j.store, SETTINGS)
                runner.client.connected_to_transport()
                runner.client.drain_output()
                runner.receive(wire(j.last))
                self.assertEqual(output_commands(runner.client), [])
                self.assertEqual(runner.navigator.snapshot()["phase"], "UNRESOLVED")
                self.assertEqual(runner.client.hold_reason, "ROUTE_RECORD_REQUIRED")
                self.assertEqual(commands(j.store), count)

    def test_manual_reserved_move_keeps_same_id_recovery_without_navigation_binding(self):
        folder = self.enterContext(tempfile.TemporaryDirectory())
        path = Path(folder) / "manual.sqlite"
        store = Store(path)
        self.addCleanup(store.close)
        runner = Runner(store, SETTINGS)
        runner.client.connected_to_transport()
        runner.client.drain_output()
        runner.receive(wire(status()))
        runner.client.drain_output()
        identity = runner.manual("D", 100)
        self.assertEqual(output_commands(runner.client), [f"C,7,{identity},D,100"])
        self.assertEqual(runner.navigator.snapshot()["phase"], "CANCELLED")
        self.assertIsNone(runner.navigator.snapshot()["action"])
        store.close()  # 명령은 저장했지만 아직 수락 응답이나 완료 결과를 관측하지 않은 상태다.
        store = Store(path)
        self.addCleanup(store.close)
        again = Runner(store, SETTINGS)
        self.assertIsNone(again.client.hold_reason)
        again.client.connected_to_transport()
        again.client.drain_output()
        again.receive(wire(status()))
        self.assertEqual(output_commands(again.client), [f"C,7,{identity},D,100"])
        self.assertEqual(commands(store), 1)
        self.assertTrue(store.last_command()["context"]["manual"])
        done = status(
            identity,
            "D",
            4,
            2,
            100,
            94,
            left=10,
            right=10,
            before_left=10,
            before_right=10,
            net_left=10,
            net_right=10,
        )
        again.receive(wire(done))
        again.receive(wire(done))
        self.assertEqual(output_commands(again.client), [])
        self.assertEqual(again.navigator.snapshot()["phase"], "CANCELLED")
        self.assertEqual(again.navigator.snapshot()["route_xy_mm"], [0, 0])
        self.assertEqual(again.navigator.snapshot()["route_history"], [])

    def test_valid_receipts_with_unexplained_cross_axis_stay_unresolved(self):
        store = Store(":memory:")
        self.addCleanup(store.close)
        nav = Navigator(store, SETTINGS)
        s = nav.state
        s["boot"] = 7

        def completed(identity, mode, value, progress, heading):
            # 실제 통신 필드 값으로 만든 경로 입력이며 차체 자세를 측정한 모델은 아니다.
            s["action"] = dict(
                mode=mode,
                value=value,
                heading=heading,
                start_xy_mm=list(s["route_xy_mm"]),
                route_index=len(s["route_history"]),
            )
            record_completion(s, status(identity, mode, 4, 3 if mode == "T" else 2, value, progress))

        completed(1, "W", 0, 300, 0)
        pivot = point(s)
        completed(2, "T", -9000, -9000, 0)
        completed(3, "D", 200, 200, 1)
        completed(4, "T", 9000, 9000, 1)
        completed(5, "D", 100, 100, 0)
        completed(6, "T", 9000, 9000, 0)
        s["heading"] = 3
        frame = dict(id=1, departed_port=1, departure=dict(port=1, turn_point=pivot))
        s["stack"] = [frame]
        self.assertEqual(pivot["xy_mm"], [0, 300])
        self.assertEqual(s["route_xy_mm"], [200, 400])
        self.assertEqual(len(checked_history(s)), 6)  # 근거 기록 자체는 유효하다.
        self.assertEqual(nav._start_return(frame), [])
        self.assertEqual(nav.snapshot()["phase"], "UNRESOLVED")
        self.assertIn("different axis", nav.snapshot()["reason"])
        self.assertEqual(nav.snapshot()["route_xy_mm"], [200, 400])
        self.assertEqual(commands(store), 0)

    def test_nested_quantized_child_residual_is_evidenced_and_inherited_without_snap(self):
        j = Journey()
        self.addCleanup(j.store.close)
        j.crossing()
        j.enter()
        j.crossing()
        j.enter()
        j.nav.state["stack"][1]["ports"]["1"] = "EXPLORED"
        j.done(1, left=j.last.left + 40, right=j.last.right + 40)
        j.done(3, left=j.last.left + 28, right=j.last.right + 28)
        child_target = deepcopy(j.nav.snapshot()["return_plan"]["target"])
        self.assertEqual(j.nav.snapshot()["action"]["value"], 697)
        result = terminal(j, 73)  # 73 × 9.425를 정수로 바꾸면 688mm로, 경로 모델의 목표보다 9mm 짧다.
        deliver(j, result)
        child = j.nav.snapshot()
        expected = [child_target["xy_mm"][0], child_target["xy_mm"][1] - 9]
        self.assertEqual(child["route_xy_mm"], expected)
        self.assertNotEqual(child["route_xy_mm"], child_target["xy_mm"])
        self.assertEqual(child["route_offset_xy_mm"], [0, -9])
        event = child["route_offsets"][-1]
        self.assertEqual(event["after"], [result.boot, result.id])
        self.assertEqual(event["actual_xy_mm"], expected)
        self.assertEqual(event["target"], child_target)
        self.assertEqual(event["value_xy_mm"], [0, -9])
        self.assertEqual(j.store.load_navigation()["route_offsets"], child["route_offsets"])
        checked_history(child)
        j.done(3, left=j.last.left + 14, right=j.last.right + 14)
        parent = j.nav.snapshot()
        self.assertEqual(parent["phase"], "RETURN_DISTANCE")
        self.assertEqual(parent["return_plan"]["frame_id"], 1)
        self.assertEqual(parent["route_xy_mm"], expected)
        self.assertEqual(parent["return_plan"]["cross_axis_mm"], 9)
        self.assertEqual(parent["return_plan"]["known_offset_delta_xy_mm"], [0, -9])
        self.assertEqual(parent["return_plan"]["unexplained_cross_axis_mm"], 0)
        original_parent_target = deepcopy(parent["return_plan"]["target"]["xy_mm"])
        j.finish_return()
        final = j.nav.snapshot()
        self.assertEqual([f["id"] for f in final["stack"]], [1])
        self.assertEqual(final["route_xy_mm"], [0, child_target["xy_mm"][1] - 9])
        self.assertEqual(final["route_offset_xy_mm"], [0, -9])
        self.assertNotEqual(final["route_xy_mm"], original_parent_target)
        self.assertEqual(
            final["stack"][0]["returns"][-1]["plan"]["target"]["xy_mm"], original_parent_target
        )
        checked_history(final)
        for damage in ("after", "actual", "value", "current"):
            with self.subTest(damaged_offset=damage):
                broken = deepcopy(final)
                if damage == "after":
                    broken["route_offsets"][0]["after"] = [7, 99999]
                elif damage == "actual":
                    broken["route_offsets"][0]["actual_xy_mm"][1] += 1
                elif damage == "value":
                    broken["route_offsets"][0]["value_xy_mm"][1] += 1
                else:
                    broken["route_offset_xy_mm"][1] += 1
                with self.assertRaises(RouteError):
                    checked_history(broken)

    def test_overshoot_reverse_uses_actual_settled_net_without_position_snap(self):
        j = returning()
        target = j.nav.snapshot()["action"]["value"]
        deliver(j, terminal(j, ceil(target / 9.425) + 4))
        self.assertEqual(j.nav.snapshot()["phase"], "RETURN_ALIGN")
        self.assertEqual(j.nav.snapshot()["action"]["mode"], "A")
        before = j.nav.snapshot()
        goal = before["return_plan"]["target"]["xy_mm"]
        result = terminal(j, round(abs(before["action"]["value"]) / 9.425), corrected=True)
        deliver(j, result)
        current = j.nav.snapshot()
        axis = AXES[before["action"]["heading"]]
        actual = [before["route_xy_mm"][i] + axis[i] * result.progress for i in (0, 1)]
        self.assertEqual(current["route_xy_mm"], actual)
        self.assertNotEqual(actual, goal)  # 시험 입력에 남겨 둔 1mm 잔차를 보존한다.
        self.assertEqual(current["route_history"][-1]["distance_mm"], result.progress)
        self.assertEqual(
            current["last_linear_balance"]["after_net_edges"], [result.net_left, result.net_right]
        )
        self.assertNotEqual(result.left - result.start_left, result.net_left)
        self.assertFalse(current["stack"][-1]["returns"][-1]["plan"]["physical_position_verified"])
        j.store.close()

    def test_no_improvement_of_return_reverse_is_live_without_repeated_command(self):
        j = returning()
        target = j.nav.snapshot()["action"]["value"]
        deliver(j, terminal(j, ceil(target / 9.425) + 4))
        before = j.nav.snapshot()
        count = commands(j.store)
        # 후진 정렬은 한 바퀴만 목표 거리에 도달한 뒤 그 바퀴를 앞으로 되돌릴 수 있다.
        # 후진 9펄스 뒤 세 차례 각각 3펄스씩 역보정하는 입력에서는 최종 순계수가
        # 좌우 0/0이 되고 순이동도 0이 된다.
        result = replace(
            terminal(j, 0, corrected=True),
            before_left=9,
            before_right=0,
            left=j.action_start[0] + 18,
            right=j.action_start[1],
            balance_attempt=3,
            balance_target=3,
        )
        self.assertEqual(deliver(j, result), [])
        current = j.nav.snapshot()
        self.assertEqual(current["phase"], "UNRESOLVED")
        self.assertIn("did not improve", current["reason"])
        self.assertEqual(current["route_xy_mm"], before["route_xy_mm"])
        self.assertEqual(current["return_steps"][-1]["net_progress_mm"], 0)
        self.assertEqual(j.nav.on_status(result), [])
        self.assertEqual(commands(j.store), count)
        j.store.close()


if __name__ == "__main__":
    unittest.main()
