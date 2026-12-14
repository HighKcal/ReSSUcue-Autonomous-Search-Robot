"""버전·부팅·연결 세대와 STOP의 경계. 실제 소켓/장비를 열지 않는다."""

import unittest
from dataclasses import replace

from ressucue.mission_control.core.client import NotReady
from ressucue.mission_control.core.protocol import body_of, encode
from ressucue.mission_control.core.runner import Runner
from ressucue.mission_control.core.storage import Store
from tests.navigation.fixtures import submission_settings
from tests.navigation.test_signed_geometry import active, state, wire
from tests.navigation.test_submission_navigation import SignedJourney


def bodies(client):
    return [body_of(line) for raw in client.drain_output() for line in raw.splitlines() if line]


class CapabilitySafetyTests(unittest.TestCase):
    def make(self):
        store = Store(":memory:")
        self.addCleanup(store.close)
        runner = Runner(store, submission_settings())
        runner.client.connected_to_transport()
        bodies(runner.client)
        return runner

    def test_only_eleven_both_message_orders_all_motion_paths_and_stop(self):
        for version in (1, 2, 8, 9, 10, 11, 12):
            for order in ("RB", "BR"):
                with self.subTest(version=version, order=order):
                    runner = self.make()
                    r = wire(state())
                    b = encode(f"B,7,UC3M,{version}")
                    runner.receive(r + b if order == "RB" else b + r)
                    client = runner.client
                    self.assertEqual(client.ready, version == 11)
                    self.assertEqual(client.manual_capable, version == 11)
                    if version != 11:
                        for action in (
                            lambda: client.reserve_move("W", 0),
                            lambda: client.reserve_manual("J", 1, 400),
                            lambda: runner.manual("T", 9000),
                            lambda: runner.manual_leased("T", -316, 400),
                            runner.start,
                        ):
                            with self.assertRaises(NotReady):
                                action()
                        self.assertFalse(runner.start_requested)
                        self.assertFalse(any(row.startswith(("C,", "M,")) for row in bodies(client)))
                    client.request_control("S", 0)
                    self.assertIn("S,7,0", bodies(client))

    def test_no_capability_or_wrong_boot_never_readies_and_query_stop_still_work(self):
        runner = self.make()
        runner.receive(wire(state()))
        with self.assertRaises(NotReady):
            runner.start()
        runner.receive(encode("B,8,UC3M,11"))
        self.assertFalse(runner.client.ready)
        self.assertFalse(runner.client.manual_capable)
        runner.client.poll()
        runner.cancel()
        self.assertIn("S,7,0", bodies(runner.client))

    def test_late_capability_unblocks_bound_stage_once(self):
        runner = self.make()
        runner.receive(wire(state()) + encode("B,7,UC3M,11"))
        runner.start()
        self.assertEqual(bodies(runner.client), ["C,7,1,W,0"])
        # 수락 직전 연결 단절: 저장된 동일 명령만 대조하고 새 번호는 만들지 않는다.
        runner.client.disconnected()
        runner.client.connected_to_transport()
        bodies(runner.client)
        runner.receive(wire(state()))
        self.assertEqual(bodies(runner.client), [])
        runner.receive(encode("B,7,UC3M,9"))
        self.assertEqual(bodies(runner.client), [])
        runner.receive(encode("B,7,UC3M,11"))
        self.assertEqual(bodies(runner.client), ["C,7,1,W,0"])
        self.assertEqual(runner.store.last_command()["id"], 1)

    def test_queued_motion_is_discarded_if_capability_changes_before_send(self):
        runner = self.make()
        runner.receive(wire(state()) + encode("B,7,UC3M,11"))
        runner.start()
        runner.receive(encode("B,7,UC3M,9"))
        self.assertEqual(bodies(runner.client), [])
        runner.cancel()
        self.assertEqual(bodies(runner.client), ["S,7,0"])

    def test_reboot_clears_pending_and_never_replays_old_move(self):
        runner = self.make()
        runner.receive(wire(state()) + encode("B,7,UC3M,11"))
        runner.start()
        bodies(runner.client)
        runner.receive(wire(active()))
        runner.receive(encode("B,8,UC3M,11") + wire(state(boot=8, ms=10)))
        self.assertEqual(bodies(runner.client), [])
        self.assertEqual(runner.navigator.snapshot()["phase"], "REBOOT_FROZEN")
        self.assertEqual(runner.client.hold_reason, "REBOOT")
        self.assertFalse(runner.start_requested)
        runner.receive(wire(state(boot=8, ms=100)))
        self.assertEqual(bodies(runner.client), [])

    def test_rejected_disconnected_start_does_not_start_after_connect(self):
        runner = self.make()
        runner.client.disconnected()
        with self.assertRaises(NotReady):
            runner.start()
        runner.client.connected_to_transport()
        bodies(runner.client)
        runner.receive(encode("B,7,UC3M,11") + wire(state()))
        self.assertEqual(bodies(runner.client), [])
        self.assertEqual(runner.navigator.snapshot()["phase"], "READY")

    def test_manual_lease_disconnect_and_stop_never_resend_m(self):
        runner = self.make()
        runner.receive(encode("B,7,UC3M,11") + wire(state()))
        ident = runner.manual_leased("J", 1, 400)
        self.assertEqual(bodies(runner.client), ["M,7,1,J,1,400"])
        self.assertTrue(runner.client.renew_manual(ident, 1))
        self.assertEqual(bodies(runner.client), ["K,7,1,1"])
        runner.client.disconnected()
        runner.client.connected_to_transport()
        bodies(runner.client)
        runner.receive(encode("B,7,UC3M,11") + wire(active(mode="J", target=1)))
        rows = bodies(runner.client)
        self.assertFalse(any(row.startswith(("M,", "K,", "C,")) for row in rows))
        self.assertTrue(any(row.startswith("S,") for row in rows))
        self.assertFalse(runner.client.renew_manual(ident, 2))
        self.assertEqual(runner.client.hold_reason, "CANCELLED")

    def test_geometry_hold_reconnect_resends_only_same_p_then_stays_live_stopped(self):
        j = SignedJourney()
        self.addCleanup(j.store.close)
        for edge, right, left in (
            (0, 200, 200),
            (5, 210, 200),
            (10, 600, 200),
            (20, 610, 200),
            (30, 620, 600),
            (40, 620, 610),
        ):
            j.sample(1, left, edges=edge)
            j.sample(2, right, edges=edge)
        runner = Runner(j.store, submission_settings())
        runner.client.connected_to_transport()
        bodies(runner.client)
        live = active(
            ms=j.clock + 100, left=40, right=40, net_left=40, net_right=40, start_left=0, start_right=0
        )
        runner.receive(encode("B,7,UC3M,11") + wire(live))
        rows = bodies(runner.client)
        self.assertEqual(rows.count("P,7,1"), 1)
        self.assertFalse(any(row.startswith(("C,", "M,")) for row in rows))
        # 정착 상태가 여러 번 들어와도 P와 R이 서로 응답을 계속 만들지 않는다.
        for elapsed in (50, 100, 150):
            runner.receive(wire(replace(live, phase=3, reason=6, ms=live.ms + elapsed)))
            self.assertNotIn("P,7,1", bodies(runner.client))
        runner.client.poll()
        self.assertEqual(bodies(runner.client).count("P,7,1"), 1)
        runner.client.disconnected()
        runner.client.connected_to_transport()
        bodies(runner.client)
        runner.receive(encode("B,7,UC3M,11") + wire(replace(live, phase=3, reason=6, ms=live.ms + 250)))
        again = bodies(runner.client)
        self.assertEqual(again.count("P,7,1"), 1)
        self.assertFalse(any(row.startswith(("C,", "M,")) for row in again))
        done = replace(
            live,
            phase=4,
            reason=6,
            ms=live.ms + 500,
            left=45,
            right=45,
            net_left=45,
            net_right=45,
            before_left=45,
            before_right=45,
            progress=int(45 * 9.425),
            pwm_left=0,
            pwm_right=0,
            balance_stage=3,
            balance_outcome=2,
        )
        runner.receive(wire(done))
        self.assertEqual(runner.navigator.snapshot()["phase"], "UNRESOLVED")
        self.assertFalse(any(row.startswith(("C,", "M,")) for row in bodies(runner.client)))

    def test_geometry_hold_stop_or_reboot_never_releases_alignment(self):
        for stop in (True, False):
            with self.subTest(stop=stop):
                j = SignedJourney()
                self.addCleanup(j.store.close)
                for edge, right, left in (
                    (0, 200, 200),
                    (5, 210, 200),
                    (10, 600, 200),
                    (20, 610, 200),
                    (30, 620, 600),
                    (40, 620, 610),
                ):
                    j.sample(1, left, edges=edge)
                    j.sample(2, right, edges=edge)
                runner = Runner(j.store, submission_settings())
                runner.client.connected_to_transport()
                bodies(runner.client)
                runner.receive(encode("B,7,UC3M,11") + wire(active(ms=j.clock + 100)))
                bodies(runner.client)
                if stop:
                    runner.cancel()
                else:
                    runner.receive(encode("B,8,UC3M,11") + wire(state(boot=8, ms=10)))
                bodies(runner.client)
                runner.receive(wire(active(ms=j.clock + 500)))
                self.assertFalse(any(row.startswith(("C,", "M,")) for row in bodies(runner.client)))
                self.assertEqual(
                    runner.navigator.snapshot()["phase"], "CANCELLED" if stop else "REBOOT_FROZEN"
                )
