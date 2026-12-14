from tests.navigation.fixtures import telemetry_values

"""명령 장부를 대조하기 전에 손상된 탐색 의도를 거부해야 한다."""
import unittest

from ressucue.mission_control.core.protocol import body_of, encode
from ressucue.mission_control.core.runner import Runner
from tests.navigation.test_navigation import SETTINGS, Journey


def pending_turn():
    j = Journey()
    j.crossing()
    j.done(6, left=60)
    count = round(abs(j.nav.snapshot()["action"]["value"]) / 9.425)
    j.done(2, left=j.last.left + count, right=j.last.right + count)
    assert j.nav.snapshot()["phase"] == "TURN"
    return j


class RouteBindingTests(unittest.TestCase):
    def assert_no_replay(self, j):
        j.nav._save()
        runner = Runner(j.store, SETTINGS)
        runner.client.connected_to_transport()
        runner.client.drain_output()
        runner.receive(
            encode(f"B,{j.last.boot},UC3M,11")
            + encode("R," + ",".join(map(str, telemetry_values(j.last))))
        )
        commands = [
            body_of(line) for blob in runner.client.drain_output() for line in blob.splitlines() if line
        ]
        self.assertFalse(any(command.startswith("C,") for command in commands), commands)
        self.assertEqual(runner.client.hold_reason, "ROUTE_RECORD_REQUIRED")
        self.assertEqual(runner.navigator.snapshot()["phase"], "UNRESOLVED")
        j.store.close()

    def test_opposite_turn_in_both_action_and_command_still_conflicts_with_saved_exit(self):
        j = pending_turn()
        j.nav.state["action"]["value"] = 9000
        with j.store.db:
            j.store.db.execute(
                "UPDATE commands SET value=9000 WHERE id=?", (j.nav.state["command_id"],)
            )
        self.assert_no_replay(j)

    def test_changed_entry_in_action_and_command_conflicts_with_mission_distance(self):
        j = pending_turn()
        j.done(3, left=j.last.left + 14, right=j.last.right + 14)
        self.assertEqual(j.nav.snapshot()["phase"], "ENTRY")
        j.nav.state["action"]["value"] = 400
        with j.store.db:
            j.store.db.execute("UPDATE commands SET value=400 WHERE id=?", (j.nav.state["command_id"],))
        self.assert_no_replay(j)

    def test_saved_action_heading_cannot_disagree_with_completed_turn(self):
        j = pending_turn()
        j.done(3, left=j.last.left + 14, right=j.last.right + 14)
        self.assertEqual(j.nav.state["action"]["heading"], 1)
        j.nav.state["action"]["heading"] = 3
        self.assert_no_replay(j)


if __name__ == "__main__":
    unittest.main()
