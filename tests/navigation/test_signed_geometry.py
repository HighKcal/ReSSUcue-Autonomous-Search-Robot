"""PC에서만 실행하는 중간 직선 보정 계약 시험. 소켓이나 장비에 접근하지 않는다."""

import unittest
from copy import deepcopy
from dataclasses import astuple, replace

from ressucue.mission_control.core.client import Client, NotReady
from ressucue.mission_control.core.navigation import Navigator
from ressucue.mission_control.core.protocol import (
    LineDecoder,
    ProtocolError,
    RangeSample,
    Status,
    body_of,
    decode,
    encode,
)
from ressucue.mission_control.core.runner import Runner
from ressucue.mission_control.core.storage import Store
from tests.navigation.fixtures import submission_settings

SETTINGS = submission_settings()
SETTINGS["navigation"]["mm_per_edge"] = 1
SETTINGS["navigation"]["encoder_quantization_mm"] = 1
SETTINGS["motion"]["track_mm"] = 100


def state(**changes):
    base = Status(
        7,
        0,
        "I",
        0,
        7,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        1000,
        0,
        0,
        0,
        balance_stage=0,
        balance_outcome=0,
        mid_balance=False,
        mid_count=0,
        straight_trim=0,
        straight_difference=0,
    )
    return replace(base, **changes)


def active(**changes):
    base = state(id=1, mode="W", phase=1, reason=0, ms=1100, pwm_left=178, pwm_right=202)
    return replace(base, **changes)


def sample(seq, ms, x, mm=200, **changes):
    base = RangeSample(7, 2, seq, ms, mm, x, x, 1, 1, x, x)
    return replace(base, **changes)


def wire(message):
    values = list(astuple(message))
    while values and values[-1] is None:
        values.pop()
    values = [int(v) if isinstance(v, bool) else v for v in values]
    return encode(("R" if isinstance(message, Status) else "G") + "," + ",".join(map(str, values)))


class MidStraightProtocolTests(unittest.TestCase):
    def test_legacy_status17_alignment25_linear28_and_range8_remain_readable(self):
        r17 = decode(encode("R,7,1,D,1,0,100,0,100,0,0,0,0,1100,190,190,0"))
        self.assertIsNone(r17.mid_balance)
        self.assertIsNone(r17.balance_outcome)
        r25 = decode(encode("R,7,1,A,3,8,-100,-100,0,0,0,10,10,1200,0,0,0,3,10,10,10,10,0,0,0"))
        self.assertEqual(r25.net_left, 10)
        self.assertIsNone(r25.mid_balance)
        old = replace(
            active(), mid_balance=None, mid_count=None, straight_trim=None, straight_difference=None
        )
        self.assertEqual(len(body_of(wire(old)).split(",")), 28)
        self.assertEqual(decode(wire(old)), old)
        g = RangeSample(7, 2, 1, 1101, 200, 0, 0)
        self.assertEqual(decode(wire(g)), g)
        self.assertIsNone(g.anchor_id)

    def test_r32_g12_roundtrip_bounds_and_streaming(self):
        r = active(
            phase=3,
            mid_balance=True,
            mid_count=2,
            straight_trim=-18,
            straight_difference=-4,
            balance_stage=2,
            net_left=97,
            net_right=100,
        )
        g = sample(2, 1200, 113, net_left=107, net_right=107, forward_epoch=2)
        self.assertEqual(len(body_of(wire(r)).split(",")), 32)
        self.assertEqual(len(body_of(wire(g)).split(",")), 12)
        decoder = LineDecoder()
        data = wire(r) + wire(g)
        self.assertEqual(decoder.feed(data[:15]), [])
        self.assertEqual(decoder.feed(data[15:]), [r, g])
        for message, index, value in (
            (r, 28, "2"),
            (r, 30, "32768"),
            (r, 31, "2147483648"),
            (g, 8, "-1"),
            (g, 10, "2147483648"),
        ):
            parts = body_of(wire(message)).split(",")
            parts[index] = value
            with self.subTest(index=index), self.assertRaises(ProtocolError):
                decode(encode(",".join(parts)))

    def test_manual_capability_eleven_only_and_stop_reboot_no_replay(self):
        for version in (9, 11, 12):
            with self.subTest(version=version):
                store = Store(":memory:")
                self.addCleanup(store.close)
                client = Client(store)
                client.connected_to_transport()
                client.receive(wire(state()) + encode(f"B,7,UC3M,{version}"))
                client.drain_output()
                self.assertEqual(client.manual_capable, version == 11)
                if version != 11:
                    with self.assertRaises(NotReady):
                        client.reserve_manual("J", 1, 400)
                    continue
                ident = client.reserve_manual("J", 1, 400)
                self.assertEqual([body_of(x) for x in client.drain_output()], ["M,7,1,J,1,400"])
                client.receive(wire(active(mode="J", target=1, mid_balance=True, phase=3)))
                client.dispatch_reserved()
                self.assertEqual(client.drain_output(), [])
                client.request_control("S", 0)
                self.assertFalse(client.renew_manual(ident, 1))
                client.drain_output()
                client.receive(wire(state(boot=8)))
                self.assertEqual(client.hold_reason, "REBOOT")
                self.assertEqual(client.drain_output(), [])


class MidStraightNavigationTests(unittest.TestCase):
    def make(self, **idle_changes):
        store = Store(":memory:")
        self.addCleanup(store.close)
        runner = Runner(store, SETTINGS)
        runner.client.connected_to_transport()
        runner.receive(encode("B,7,UC3M,11") + wire(state(**idle_changes)))
        runner.client.drain_output()
        runner.start()
        runner.client.drain_output()
        return runner, store

    def bind(self, **changes):
        runner, store = self.make()
        runner.receive(wire(active(**changes)))
        return runner, store, runner.navigator

    def test_raw100_undo3_forward10_uses_net107_not_raw113(self):
        runner, _, nav = self.bind()
        runner.receive(wire(sample(1, 1150, 100)))
        runner.receive(
            wire(
                active(
                    ms=1200,
                    phase=3,
                    mid_balance=True,
                    mid_count=1,
                    balance_stage=1,
                    left=100,
                    right=100,
                    net_left=100,
                    net_right=100,
                    pwm_left=-170,
                    pwm_right=0,
                )
            )
        )
        # 재개됐다는 상태 보고는 보내지 않는다. 인증된 확장 초음파 취득만으로 재개를 확인한다.
        runner.receive(wire(sample(2, 1250, 113, net_left=107, net_right=107, forward_epoch=2)))
        self.assertEqual(nav.detectors["2"].data["previous"]["x"], 107)
        self.assertEqual(nav.state["range_position_watermark"], 107)
        self.assertEqual(nav.state["command_id"], 1)
        self.assertEqual(nav.state["route_history"], [])
        self.assertEqual(runner.client.drain_output(), [])

    def test_first_status_already_progressed_binds_start_not_live_raw(self):
        runner, _ = self.make(left=50, right=60)
        runner.receive(
            wire(
                active(
                    start_left=55,
                    start_right=65,
                    left=155,
                    right=165,
                    net_left=100,
                    net_right=100,
                    ms=1150,
                )
            )
        )
        runner.receive(wire(sample(1, 1200, 168, left=168, right=178, net_left=107, net_right=107)))
        self.assertEqual(runner.navigator.state["range_net_binding"]["offset_mm"], 5)
        self.assertEqual(runner.navigator.detectors["2"].data["previous"]["x"], 112)

    def test_raw_start_offset_wraps_u32(self):
        runner, _ = self.make(left=0xFFFFFFFD, right=0xFFFFFFFD)
        runner.receive(
            wire(active(start_left=2, start_right=2, left=102, right=102, net_left=100, net_right=100))
        )
        runner.receive(wire(sample(1, 1150, 115, net_left=107, net_right=107)))
        self.assertEqual(runner.navigator.detectors["2"].data["previous"]["x"], 112)

    def test_uno_millisecond_wrap_preserves_cutoff_and_resumed_epoch_order(self):
        runner, _ = self.make(ms=0xFFFFFE00)
        runner.receive(wire(active(ms=0xFFFFFF00)))
        runner.receive(wire(sample(1, 0xFFFFFF20, 10)))
        runner.receive(
            wire(
                active(
                    ms=0xFFFFFFF0,
                    phase=3,
                    mid_balance=True,
                    balance_stage=1,
                    pwm_left=-170,
                    pwm_right=0,
                )
            )
        )
        runner.receive(wire(sample(2, 0xFFFFFFE0, 20, 600)))
        self.assertIsNone(runner.navigator.detectors["2"].data["previous"])
        runner.receive(wire(sample(3, 0x20, 30, 610, forward_epoch=2)))
        self.assertEqual(runner.navigator.detectors["2"].data["previous"]["x"], 30)
        self.assertEqual(runner.navigator.state["range_forward_epoch"], 2)

    def test_g12_before_matching_r32_cannot_infer_start_from_raw_minus_net(self):
        runner, _ = self.make(left=50, right=50)
        runner.receive(wire(sample(1, 1100, 160, net_left=100, net_right=100)))
        self.assertIsNone(runner.navigator.detectors["2"].data["previous"])
        self.assertIsNone(runner.navigator.state["range_net_binding"])
        runner.receive(
            wire(
                active(
                    ms=1150,
                    start_left=55,
                    start_right=55,
                    left=165,
                    right=165,
                    net_left=105,
                    net_right=105,
                )
            )
        )
        runner.receive(wire(sample(2, 1200, 170, net_left=110, net_right=110)))
        self.assertEqual(runner.navigator.detectors["2"].data["previous"]["x"], 115)

    def test_binding_and_watermarks_survive_pc_navigation_restore(self):
        runner, store, nav = self.bind(
            left=101, right=100, start_left=5, start_right=5, net_left=96, net_right=95
        )
        runner.receive(wire(sample(1, 1150, 110, net_left=100, net_right=100)))
        saved = deepcopy(nav.state["range_net_binding"])
        nav = Navigator(store, SETTINGS)
        nav.on_status(
            active(
                ms=1200, left=116, right=115, start_left=5, start_right=5, net_left=102, net_right=101
            )
        )
        nav.on_range(sample(2, 1250, 120, net_left=107, net_right=107))
        self.assertEqual(nav.state["range_net_binding"], saved)
        self.assertEqual(nav.detectors["2"].data["previous"]["x"], 112)

    def test_epoch_gap_cannot_join_unconfirmed_rise(self):
        runner, _, nav = self.bind()
        runner.receive(wire(sample(1, 1120, 10, 200)))
        runner.receive(wire(sample(2, 1140, 20, 600)))
        self.assertIsNotNone(nav.detectors["2"].data["candidate"])
        runner.receive(wire(sample(3, 1160, 30, 610, forward_epoch=2)))
        self.assertIsNone(nav.detectors["2"].data["opening"])
        self.assertIsNone(nav.detectors["2"].data["candidate"])
        self.assertEqual(nav.state["phase"], "CRUISE")

    def test_confirmed_opening_survives_mid_and_backtrack_catchup(self):
        runner, _, nav = self.bind()
        for seq, (x, mm) in enumerate(((10, 200), (20, 600), (30, 610)), 1):
            runner.receive(wire(sample(seq, 1100 + seq * 20, x, mm)))
        saved = deepcopy(nav.detectors["2"].data["opening"])
        self.assertEqual(nav.state["phase"], "MEASURE")
        runner.receive(
            wire(
                active(
                    ms=1180,
                    phase=3,
                    mid_balance=True,
                    balance_stage=1,
                    left=30,
                    right=30,
                    net_left=30,
                    net_right=30,
                    pwm_left=-170,
                    pwm_right=0,
                )
            )
        )
        runner.receive(wire(sample(4, 1200, 34, 200, net_left=28, net_right=28, forward_epoch=2)))
        self.assertEqual(nav.detectors["2"].data["opening"], saved)
        runner.receive(wire(sample(5, 1220, 37, 610, net_left=31, net_right=31, forward_epoch=2)))
        self.assertEqual(nav.detectors["2"].data["opening"]["before"], 10)
        self.assertEqual(nav.detectors["2"].data["opening"]["first"], 20)
        self.assertEqual(nav.detectors["2"].data["opening"]["last"], 31)
        self.assertFalse(nav.detectors["2"].data["opening"]["closed"])

    def test_mid_status_breaks_closing_continuity(self):
        runner, _, nav = self.bind()
        for seq, (x, mm) in enumerate(((10, 200), (20, 600), (30, 610), (40, 200)), 1):
            runner.receive(wire(sample(seq, 1100 + seq * 20, x, mm)))
        self.assertEqual(len(nav.detectors["2"].data["closing"]), 1)
        runner.receive(
            wire(active(ms=1200, phase=3, mid_balance=True, pwm_left=0, pwm_right=0, balance_stage=2))
        )
        runner.receive(wire(sample(5, 1220, 44, 210, forward_epoch=2)))
        self.assertFalse(nav.detectors["2"].data["opening"]["closed"])
        self.assertEqual(len(nav.detectors["2"].data["closing"]), 1)

    def test_id0_wrong_id_old_epoch_delayed_duplicate_wrong_boot_are_discarded(self):
        for invalid in (
            dict(anchor_id=0, forward_epoch=0, net_left=0, net_right=0),
            dict(anchor_id=2),
            dict(boot=6),
        ):
            with self.subTest(invalid=invalid):
                runner, _, nav = self.bind()
                runner.receive(wire(sample(1, 1120, 10, 200)))
                runner.receive(wire(sample(2, 1140, 20, 600)))
                runner.receive(wire(sample(3, 1160, 30, 610, **invalid)))
                self.assertIsNone(nav.detectors["2"].data["opening"])
        runner, _, nav = self.bind()
        good = sample(1, 1200, 50, forward_epoch=2)
        runner.receive(wire(good))
        saved = nav.snapshot()
        for g in (
            good,
            sample(2, 1190, 60),
            sample(3, 1220, 70, forward_epoch=1),
            sample(65535, 1180, 100),
            sample(1, 1200, 50, boot=6),
        ):
            runner.receive(wire(g))
        self.assertEqual(nav.detectors["2"].data, saved["detectors"]["2"])
        self.assertEqual(nav.state["range_position_watermark"], 50)

    def test_id0_and_nonforward_status_cutoff_block_cached_pre_correction_g(self):
        runner, _, nav = self.bind()
        runner.receive(wire(sample(1, 1120, 10, 200)))
        runner.receive(
            wire(sample(2, 1200, 0, -1, anchor_id=0, forward_epoch=0, net_left=0, net_right=0))
        )
        runner.receive(wire(sample(2, 1180, 20, 600)))
        self.assertIsNone(nav.detectors["2"].data["previous"])
        runner.receive(
            wire(
                active(ms=1250, phase=3, mid_balance=True, pwm_left=-170, pwm_right=0, balance_stage=1)
            )
        )
        runner.receive(wire(sample(3, 1240, 30, 600, forward_epoch=2)))
        self.assertIsNone(nav.detectors["2"].data["previous"])
        runner.receive(wire(sample(4, 1270, 35, 610, forward_epoch=2)))
        self.assertEqual(nav.detectors["2"].data["previous"]["x"], 35)
        self.assertIsNone(nav.detectors["2"].data["opening"])

    def test_ineligible_front_trigger_also_breaks_side_observation_continuity(self):
        runner, _, nav = self.bind()
        runner.receive(wire(sample(1, 1120, 10, 200)))
        runner.receive(wire(sample(2, 1140, 20, 600)))
        self.assertIsNotNone(nav.detectors["2"].data["candidate"])
        runner.receive(
            wire(
                sample(
                    1, 1200, 0, 180, channel=0, anchor_id=0, forward_epoch=0, net_left=0, net_right=0
                )
            )
        )
        runner.receive(wire(sample(3, 1180, 30, 610)))
        self.assertIsNone(nav.detectors["2"].data["candidate"])
        self.assertIsNone(nav.detectors["2"].data["opening"])
        self.assertEqual(nav.state["range_cutoff_ms"], 1200)

    def test_older_mid_r_after_resume_g_does_not_refreeze_or_cut_new_stream(self):
        runner, _, nav = self.bind()
        runner.receive(
            wire(
                active(ms=1200, phase=3, mid_balance=True, balance_stage=1, pwm_left=-170, pwm_right=0)
            )
        )
        runner.receive(wire(sample(1, 1250, 20, 200, forward_epoch=2)))
        runner.receive(wire(sample(2, 1270, 30, 600, forward_epoch=2)))
        runner.receive(
            wire(active(ms=1220, phase=3, mid_balance=True, balance_stage=2, pwm_left=0, pwm_right=0))
        )
        runner.receive(wire(sample(3, 1290, 40, 610, forward_epoch=2)))
        self.assertEqual(nav.state["phase"], "MEASURE")
        self.assertEqual(nav.detectors["2"].data["opening"]["last"], 40)

    def test_r32_forbids_raw_g8_but_legacy_r28_g8_path_is_preserved(self):
        runner, _, nav = self.bind()
        runner.receive(wire(RangeSample(7, 2, 1, 1150, 200, 10, 10)))
        self.assertIsNone(nav.detectors["2"].data["previous"])
        runner, store = self.make(
            mid_balance=None, mid_count=None, straight_trim=None, straight_difference=None
        )
        legacy = replace(
            active(), mid_balance=None, mid_count=None, straight_trim=None, straight_difference=None
        )
        runner.receive(wire(legacy))
        runner.receive(wire(RangeSample(7, 2, 1, 1150, 200, 10, 10)))
        self.assertEqual(runner.navigator.detectors["2"].data["previous"]["x"], 10)

    def test_true_finalizing_reason_cannot_be_resumed_by_positive_g(self):
        runner, _, nav = self.bind()
        runner.receive(wire(active(ms=1200, phase=3, reason=1, pwm_left=0, pwm_right=0)))
        runner.receive(wire(sample(1, 1250, 20)))
        self.assertIsNone(nav.detectors["2"].data["previous"])
        self.assertTrue(nav.state["range_terminal_latched"])

    def test_same_mid_command_waits_then_only_real_completion_commits_route_once(self):
        runner, store, nav = self.bind()
        for ms, stage in ((1200, 0), (1300, 1), (1400, 2), (1500, 0)):
            runner.receive(
                wire(
                    active(
                        ms=ms,
                        phase=3 if stage else 1,
                        mid_balance=stage != 0,
                        mid_count=1,
                        balance_stage=stage,
                        balance_attempt=1,
                        left=113,
                        right=113,
                        net_left=107,
                        net_right=107,
                        progress=107,
                    )
                )
            )
            self.assertEqual(nav.state["route_history"], [])
            self.assertEqual(store.last_command()["id"], 1)
            self.assertEqual(runner.client.drain_output(), [])
        done = active(
            ms=1600,
            phase=4,
            reason=1,
            balance_stage=3,
            balance_outcome=3,
            mid_count=1,
            balance_attempt=2,
            progress=107,
            left=113,
            right=113,
            net_left=107,
            net_right=107,
            pwm_left=0,
            pwm_right=0,
        )
        for _ in range(2):
            runner.receive(wire(done))
        self.assertEqual(len(nav.state["route_history"]), 1)
        self.assertEqual(nav.state["route_history"][0]["distance_mm"], 107)
        self.assertEqual(nav.state["phase"], "FRONT_OBSERVE")
        self.assertEqual(nav.state["last_linear_balance"]["mid_count"], 1)
        self.assertEqual(nav.state["last_linear_balance"]["reason"], 1)

    def test_planned_stop_position_uses_settled_signed_progress(self):
        runner, _, nav = self.bind(start_left=5, start_right=5)
        nav.state.update(
            phase="WAIT_PLANNED_STOP", opening=dict(before=10, first=20, last=60, after=70, closed=True)
        )
        done = active(
            ms=1300,
            phase=4,
            reason=6,
            balance_stage=3,
            balance_outcome=3,
            start_left=5,
            start_right=5,
            progress=107,
            left=118,
            right=118,
            net_left=107,
            net_right=107,
            pwm_left=0,
            pwm_right=0,
            mid_count=1,
        )
        runner.receive(wire(done))
        self.assertEqual(nav.state["planned_stop_position_mm"], 112)
        self.assertEqual(nav.state["phase"], "REVERSE_ALIGN")
        self.assertTrue(any(body_of(x).startswith("C,7,2,A,-") for x in runner.client.drain_output()))

    def test_stop_cancel_reboot_never_resume_old_mid_command(self):
        for cancel in ("stop", "cancel", "reboot"):
            with self.subTest(cancel=cancel):
                runner, _, nav = self.bind()
                runner.receive(
                    wire(
                        active(
                            ms=1200,
                            phase=3,
                            mid_balance=True,
                            balance_stage=1,
                            pwm_left=-170,
                            pwm_right=0,
                        )
                    )
                )
                if cancel == "stop":
                    runner.cancel()
                elif cancel == "cancel":
                    nav.cancel()
                else:
                    runner.receive(wire(state(boot=8, ms=10)))
                runner.client.drain_output()
                runner.receive(wire(active(ms=1250)))
                runner.receive(wire(sample(1, 1270, 20, 610, forward_epoch=2)))
                self.assertEqual(nav.state["route_history"], [])
                self.assertEqual(runner.client.drain_output(), [])
                self.assertEqual(
                    nav.state["phase"], "REBOOT_FROZEN" if cancel == "reboot" else "CANCELLED"
                )

    def test_auto_disconnect_keeps_pending_same_id_and_net_binding(self):
        runner, _, nav = self.bind()
        runner.receive(
            wire(
                active(ms=1200, phase=3, mid_balance=True, balance_stage=1, pwm_left=-170, pwm_right=0)
            )
        )
        saved = deepcopy(nav.state["range_net_binding"])
        runner.client.disconnected()
        runner.client.connected_to_transport()
        runner.client.drain_output()
        runner.receive(wire(active(ms=1250, mid_count=1, net_left=97, net_right=100)))
        self.assertEqual(runner.client.drain_output(), [])
        self.assertEqual(nav.state["range_net_binding"], saved)
        self.assertEqual(nav.state["command_id"], 1)
