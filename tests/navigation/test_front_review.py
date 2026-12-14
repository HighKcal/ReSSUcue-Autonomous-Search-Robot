from tests.navigation.fixtures import telemetry_values

"""앞벽으로 끝나는 분기에서 실행기와 SQLite 기록 복구를 확인하는 검토 시험이다.

입력은 합성한 통신 기록이다. 장비에 접속하거나 실제 차체 기하를 증명하지
않으며, 검토용 시험에서 제품 소스를 바꾸지 않는다.
"""
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

HERE = Path(__file__).resolve()

from ressucue.mission_control.core.protocol import RangeSample, body_of, encode
from ressucue.mission_control.core.runner import Runner
from ressucue.mission_control.core.storage import Store
from tests.navigation.test_front_junctions import FrontJourney, configuration


def wire(item):
    return (b"" if isinstance(item, RangeSample) else encode(f"B,{item.boot},UC3M,11")) + encode(
        ("G" if isinstance(item, RangeSample) else "R")
        + ","
        + ",".join(map(str, telemetry_values(item)))
    )


def commands(client):
    return [
        body_of(line)
        for blob in client.drain_output()
        for line in blob.splitlines()
        if line and body_of(line).startswith("C,")
    ]


class FrontReviewTests(unittest.TestCase):
    def stopped(self):
        j = FrontJourney()
        self.addCleanup(j.store.close)
        j.approach((2,))
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_OBSERVE")
        return j

    def restart(self, j, mutate=None, edit_command=None):
        folder = self.enterContext(tempfile.TemporaryDirectory())
        store = Store(Path(folder) / "saved.sqlite3")
        self.addCleanup(store.close)
        j.store.db.backup(store.db)
        if mutate:
            state = store.load_navigation()
            mutate(state)
            store.save_navigation(state)
        if edit_command:
            with store.db:
                edit_command(store)
        runner = Runner(store, j.settings)
        runner.client.connected_to_transport()
        runner.client.drain_output()
        runner.receive(wire(j.last))
        return runner, store

    def fresh(self, runner, j, *, start=100):
        # 정지한 전방 직진의 상태를 다시 보고해 긴 연결 공백 뒤에도 초음파 취득
        # 시각을 현재 장치 시각에 맞춘다. 완료한 이동을 다시 실행하는 입력은 아니다.
        now = j.last.ms + start
        runner.receive(wire(replace(j.last, ms=now)))
        for seq in (1, 2):
            for ch in (0, 1, 2):
                now += 20
                runner.receive(
                    wire(
                        RangeSample(
                            7,
                            ch,
                            j.sequences[ch] + seq,
                            now,
                            180 if ch == 0 else 610 if ch == 2 else 200,
                            j.last.left,
                            j.last.right,
                        )
                    )
                )

    def test_restart_observation_wait_never_replays_completed_w(self):
        j = self.stopped()
        runner, store = self.restart(j)
        self.assertEqual(commands(runner.client), [])
        for ch in (0, 1, 2):
            runner.receive(
                wire(
                    RangeSample(
                        7,
                        ch,
                        j.sequences[ch],
                        j.last.ms - 1,
                        180 if ch == 0 else 610,
                        j.last.left,
                        j.last.right,
                    )
                )
            )
        self.assertEqual(commands(runner.client), [])
        self.fresh(runner, j, start=10000)
        sent = commands(runner.client)
        self.assertEqual(len(sent), 1, runner.snapshot())
        self.assertEqual(sent[0].split(",")[3], "A")
        self.assertEqual(store.last_command()["id"], 2)
        self.fresh(runner, j, start=11000)
        # 뒤늦은 과거 전방 직진 응답 뒤에는 예약된 동일 후진 정렬 번호만 재송신할 수 있다.
        # Uno가 같은 명령 번호의 중복 실행을 막으므로 새 번호는 만들지 않는다.
        self.assertTrue(all(row == sent[0] for row in commands(runner.client)))
        self.assertEqual(store.last_command()["id"], 2)

    def test_stop_while_observing_persists_across_restart(self):
        j = self.stopped()
        runner, store = self.restart(j)
        runner.cancel()
        self.assertEqual(commands(runner.client), [])
        self.fresh(runner, j)
        restored = Runner(store, j.settings)
        restored.client.connected_to_transport()
        restored.client.drain_output()
        restored.receive(wire(j.last))
        self.fresh(restored, j, start=10000)
        self.assertEqual(commands(restored.client), [])
        self.assertEqual(restored.navigator.snapshot()["phase"], "CANCELLED")
        self.assertEqual(store.last_command()["id"], 1)

    def test_boot_change_while_observing_does_not_release_alignment(self):
        j = self.stopped()
        runner, store = self.restart(j)
        runner.receive(wire(replace(j.last, boot=8, id=0, mode="I", target=0, progress=0, phase=0)))
        self.fresh(runner, j)
        self.assertEqual(commands(runner.client), [])
        self.assertEqual(runner.navigator.snapshot()["phase"], "REBOOT_FROZEN")
        self.assertEqual(store.last_command()["id"], 1)

    def test_incomplete_saved_stop_context_cannot_release_alignment(self):
        j = self.stopped()
        runner, store = self.restart(j, lambda state: state["front_context"].pop("stopped_mm"))
        self.fresh(runner, j)
        self.assertEqual(commands(runner.client), [])
        self.assertEqual(store.last_command()["id"], 1)
        self.assertEqual(runner.navigator.snapshot()["phase"], "UNRESOLVED")

    def test_saved_heading_must_match_receipt_before_alignment(self):
        j = self.stopped()
        runner, store = self.restart(j, lambda state: state.update(heading=1))
        self.fresh(runner, j)
        self.assertEqual(
            commands(runner.client),
            [],
            (runner.navigator.snapshot()["phase"], runner.navigator.snapshot()["heading"]),
        )
        self.assertEqual(store.last_command()["id"], 1)
        self.assertEqual(runner.navigator.snapshot()["phase"], "UNRESOLVED")

    def test_pending_alignment_cannot_change_measured_target_on_restart(self):
        j = self.stopped()
        j.observe_front((2,))
        self.assertEqual(j.nav.snapshot()["phase"], "FRONT_ALIGN")
        old = j.nav.snapshot()["action"]["value"]

        # 예약된 목표와 명령 장부를 동시에 바꾼다. 둘이 같다는 확인만으로는
        # 원래 관측 기하에서 구한 목표가 사라졌다는 문제를 숨길 수 없어야 한다.
        def alter(state):
            state["action"]["value"] = old - 10

        runner, store = self.restart(
            j,
            alter,
            lambda saved: saved.db.execute("UPDATE commands SET value=? WHERE id=2", (old - 10,)),
        )
        self.assertEqual(commands(runner.client), [])
        self.assertEqual(runner.navigator.snapshot()["phase"], "UNRESOLVED")

    def test_front_alignment_pause_preserves_pending_id_and_unfinished_target(self):
        j = self.stopped()
        j.observe_front((2,))
        runner, store = self.restart(j)
        commands(runner.client)  # 같은 명령 번호로 다시 대조하는 것은 허용한다.
        saved = runner.navigator.snapshot()
        paused = replace(
            j.last,
            id=2,
            mode="A",
            phase=2,
            reason=0,
            target=saved["action"]["value"],
            progress=-9,
            remaining=saved["action"]["value"] + 9,
            balance_stage=0,
            balance_outcome=0,
            ms=j.last.ms + 500,
        )
        runner.receive(wire(paused))
        runner.receive(wire(replace(paused, ms=paused.ms + 15000)))
        self.assertEqual(commands(runner.client), [])
        self.assertEqual(runner.navigator.snapshot()["phase"], "FRONT_ALIGN")
        self.assertEqual(runner.navigator.snapshot()["command_id"], 2)
        self.assertEqual(runner.navigator.snapshot()["action"], saved["action"])
        self.assertEqual(store.last_command()["id"], 2)

    def test_real_closed_boundary_before_front_stop_preserves_forward_exit_without_calibration(self):
        j = FrontJourney(configuration(False))
        self.addCleanup(j.store.close)
        # 연속 취득 값으로 옆길의 입구부터 끝까지 실제 관측한 형태를 합성한다.
        for edge, mm in ((0, 200), (5, 210), (10, 600), (20, 610), (45, 620), (50, 200), (55, 210)):
            j.sample(2, mm, edges=edge)
        self.assertEqual(j.nav.snapshot()["phase"], "WAIT_PLANNED_STOP")
        self.assertEqual(j.nav.snapshot()["stack"][-1]["ports"]["0"], "UNVISITED")
        self.assertTrue(j.nav.snapshot()["opening"]["closed"])
        # 계획 정지보다 앞벽 정지가 먼저 완료된 경우다. 전방 센서 보정값이 없어도
        # 이미 관측한 옆길 입구/끝으로 구한 기존 정렬 경로는 계속 쓸 수 있어야 한다.
        j.done(1, left=60, right=60)
        self.assertEqual(j.nav.snapshot()["phase"], "REVERSE_ALIGN")
        self.assertEqual(j.nav.snapshot()["route_history"][-1]["result"]["reason"], 1)
        self.assertNotIn("front_plan", j.nav.snapshot())
        self.assertEqual(j.moves[-1][1], "A")
        j.complete_target()
        self.assertEqual(j.nav.snapshot()["phase"], "TURN")
        frame = j.nav.snapshot()["stack"][-1]
        self.assertEqual(frame["ports"]["0"], "UNVISITED")
        self.assertEqual(frame["first_visit"]["ports_at_turn"]["0"], "UNVISITED")

    def test_unclosed_side_never_marks_forward_unvisited(self):
        j = self.stopped()
        self.assertEqual(j.nav.snapshot()["stack"][-1]["ports"]["0"], "UNKNOWN")
        j.observe_front((2,))
        self.assertEqual(j.nav.snapshot()["stack"][-1]["ports"]["0"], "BLOCKED")
        self.assertFalse(
            any(frame["ports"].get("0") == "UNVISITED" for frame in j.nav.snapshot()["stack"])
        )


if __name__ == "__main__":
    unittest.main()
