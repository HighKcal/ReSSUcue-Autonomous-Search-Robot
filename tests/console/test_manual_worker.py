"""수동 명령의 유효 시간을 확인하는 모의 Uno에 실제 PC 작업자와 임시 SQLite를 연결한다.

이 시험은 PC의 제어 정책을 확인한다. 실제 펌웨어는 별도 AVR 시험에서 확인한다.
통신은 이 컴퓨터 안에서만 이루어지고 원격 접속과 직렬 포트는 사용하지 않는다.
"""

import json
import queue
import socket
import sqlite3
import tempfile
import threading
import time
import unittest
from contextlib import closing
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from ressucue.mission_control.core.protocol import RangeSample, body_of, encode
from ressucue.mission_control.worker import ControlWorker

from .test_mission_worker import SETTINGS, state, wait_for, wire


class LeasedUno:
    def __init__(self, *, capable=True):
        self.listener = socket.socket()
        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen(2)
        self.listener.settimeout(0.01)
        self.port = self.listener.getsockname()[1]
        self.lock = threading.RLock()
        self.status = state()
        self.records, self.executed = [], []
        self.capable = capable
        self.accept_moves = self.stop_applied = True
        self.silence = False
        self.closed, self.drop = threading.Event(), threading.Event()
        self.outgoing = queue.Queue()
        self.connections = 0
        self.peer = None
        self.lease_deadline = None
        self.sequence = 0
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _send_status(self):
        self.status = replace(self.status, ms=(self.status.ms + 10) & 0xFFFFFFFF)
        if self.peer is not None and not self.silence:
            self.peer.sendall(wire(self.status))

    def _finish(self, reason=5):
        self.status = replace(
            self.status,
            phase=4,
            reason=reason,
            pwm_left=0,
            pwm_right=0,
            balance_stage=3,
            balance_outcome=5 if reason == 5 else 0,
        )
        self.lease_deadline = None

    def _run(self):
        buffer = bytearray()
        while not self.closed.is_set():
            try:
                with self.lock:
                    if self.lease_deadline is not None and time.monotonic() >= self.lease_deadline:
                        self._finish()
                        self._send_status()
                if self.peer is None:
                    self.peer, _ = self.listener.accept()
                    self.peer.settimeout(0.005)
                    self.peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    self.connections += 1
                    buffer.clear()
                if self.drop.is_set():
                    self.drop.clear()
                    raise OSError("simulated loss")
                while not self.outgoing.empty():
                    self.peer.sendall(self.outgoing.get_nowait())
                try:
                    data = self.peer.recv(4096)
                except socket.timeout:
                    continue
                if not data:
                    raise OSError("closed")
                buffer.extend(data)
                while b"\n" in buffer:
                    raw, _, rest = buffer.partition(b"\n")
                    buffer[:] = rest
                    if not raw:
                        continue
                    try:
                        body = body_of(raw)
                    except ValueError:
                        continue
                    p = body.split(",")
                    with self.lock:
                        self.records.append(body)
                        if p[0] == "Q" and self.capable and not self.silence:
                            self.peer.sendall(encode(f"B,{self.status.boot},UC3M,11"))
                        elif p[0] in {"M", "C"} and self.accept_moves:
                            boot, ident, mode, value = int(p[1]), int(p[2]), p[3], int(p[4])
                            if (
                                boot == self.status.boot
                                and ident > self.status.id
                                and not self.status.active
                            ):
                                self.executed.append(body)
                                self.status = state(
                                    boot=boot,
                                    id=ident,
                                    mode=mode,
                                    target=value,
                                    phase=1,
                                    reason=0,
                                    pwm_left=190,
                                    pwm_right=190,
                                    left=self.status.left,
                                    right=self.status.right,
                                    start_left=self.status.left,
                                    start_right=self.status.right,
                                    ms=self.status.ms,
                                )
                                self.sequence = 0
                                self.ttl = int(p[5]) / 1000 if p[0] == "M" else None
                                self.lease_deadline = time.monotonic() + self.ttl if self.ttl else None
                        elif p[0] == "K":
                            if (
                                self.lease_deadline is not None
                                and self.status.active
                                and int(p[1]) == self.status.boot
                                and int(p[2]) == self.status.id
                                and int(p[3]) > self.sequence
                            ):
                                self.sequence = int(p[3])
                                self.lease_deadline = time.monotonic() + self.ttl
                        elif p[0] == "S" and self.stop_applied:
                            if self.status.active:
                                self._finish()
                        self._send_status()
            except (OSError, socket.timeout):
                if self.peer is not None:
                    self.peer.close()
                    self.peer = None
        if self.peer is not None:
            self.peer.close()

    def records_for(self, letter):
        with self.lock:
            return [x for x in self.records if x.startswith(letter + ",")]

    def inject(self, msg):
        with self.lock:
            if not isinstance(msg, RangeSample):
                self.status = msg
            self.outgoing.put(wire(msg))

    def finish(self):
        with self.lock:
            self._finish(3)
            self.outgoing.put(wire(replace(self.status, ms=self.status.ms + 10)))

    def close(self):
        self.closed.set()
        self.thread.join(2)
        self.listener.close()


class ManualWorkerTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.db = Path(self.tmp.name) / "manual.sqlite3"
        self.uno = LeasedUno()
        self.settings = json.loads(json.dumps(SETTINGS))
        self.settings["transport"].update(
            poll_seconds=0.03,
            reconnect_seconds=0.15,
            status_timeout_seconds=0.15,
            close_flush_seconds=0.05,
        )
        self.settings["manual"] = dict(lease_ms=400, heartbeat_seconds=0.04, input_fresh_seconds=0.12)
        self.worker = ControlWorker(self.settings, self.db, port=self.uno.port)
        self.worker.start()
        wait_for(lambda: self.worker.snapshot()["ready"])

    def tearDown(self):
        self.worker.close()
        self.worker.join(2)
        self.uno.close()
        self.tmp.cleanup()

    def manual(self):
        self.assertTrue(self.worker.submit("mode", mode="manual"))
        wait_for(
            lambda: (
                self.worker.manual_input_state()["control_mode"] == "manual"
                and self.worker.manual_input_state()["ready"]
            )
        )

    def begin(self, *, direction=1, turn=None):
        self.manual()
        self.assertTrue(
            self.worker.submit("jog", direction=direction)
            if turn is None
            else self.worker.submit("manual_turn", value=turn)
        )
        token = self.worker.manual_input_state()["manual_token"]
        self.assertIsInstance(token, int)
        wait_for(lambda: self.uno.records_for("M"))
        wait_for(lambda: self.worker.snapshot()["status"]["phase"] == 1)
        return token

    def pump(self, token, seconds=0.25):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            self.assertTrue(self.worker.renew_manual_input(token))
            time.sleep(0.02)

    def test_mode_choice_only_stops_and_handoff_waits_for_observed_zero(self):
        self.worker.submit("start")
        wait_for(lambda: self.worker.snapshot()["status"]["phase"] == 1)
        self.uno.stop_applied = False
        self.assertTrue(self.worker.submit("mode", mode="manual"))
        wait_for(lambda: self.worker.manual_input_state()["mode_transition"])
        time.sleep(0.08)
        self.assertEqual(self.worker.manual_input_state()["control_mode"], "auto")
        self.assertFalse(self.worker.submit("jog", direction=1))
        self.uno.stop_applied = True
        wait_for(lambda: self.worker.manual_input_state()["control_mode"] == "manual")
        self.assertEqual(self.uno.records_for("M"), [])
        self.assertEqual(len([x for x in self.uno.executed if x.startswith("C,")]), 1)

    def test_held_forward_then_release_stop_and_no_postbalance(self):
        token = self.begin()
        self.pump(token)
        self.assertGreaterEqual(len(self.uno.records_for("K")), 3)
        self.assertEqual(len(self.uno.records_for("M")), 1)
        self.assertIn(",J,1,400", self.uno.records_for("M")[0])
        self.assertTrue(self.worker.submit("stop"))
        self.assertFalse(self.worker.renew_manual_input(token))
        wait_for(lambda: self.worker.snapshot()["stop_confirmed"])
        self.assertEqual(self.worker.snapshot()["status"]["pwm_left"], 0)
        self.assertEqual(self.worker.snapshot()["status"]["balance_outcome"], 5)
        time.sleep(0.15)
        self.assertEqual(len(self.uno.records_for("M")), 1)

    def test_held_reverse_input_expiry_stops_and_old_token_cannot_restart(self):
        token = self.begin(direction=-1)
        wait_for(lambda: not self.worker.manual_input_state()["manual_active"])
        wait_for(lambda: self.worker.snapshot()["stop_confirmed"])
        self.assertFalse(self.worker.renew_manual_input(token))
        self.assertIn(",J,-1,400", self.uno.records_for("M")[0])
        self.assertEqual(len(self.uno.records_for("M")), 1)
        self.assertTrue(
            any(x["kind"] == "MANUAL_INPUT_EXPIRED" for x in self.worker.snapshot()["events"])
        )

    def test_manual_turn_single_execution_lease_renew_then_normal_finish(self):
        token = self.begin(turn=-1000)
        for _ in range(6):
            self.assertFalse(self.worker.submit("manual_turn", value=-1000))
        self.pump(token)
        self.uno.finish()
        wait_for(lambda: not self.worker.manual_input_state()["manual_active"])
        self.assertFalse(self.worker.renew_manual_input(token))
        wait_for(lambda: self.worker.manual_input_state()["ready"])
        self.assertEqual(len(self.uno.records_for("M")), 1)
        self.assertIn(",T,-1000,400", self.uno.records_for("M")[0])

    def test_turn_input_expiry_also_stops(self):
        self.begin(turn=9000)
        wait_for(lambda: self.worker.snapshot()["status"]["phase"] == 4)
        self.assertEqual(self.worker.snapshot()["status"]["reason"], 5)
        self.assertEqual(len(self.uno.records_for("M")), 1)

    def test_no_conflicting_move_queue_and_old_manual_api_is_rejected(self):
        token = self.begin()
        self.assertFalse(self.worker.submit("jog", direction=-1))
        self.assertFalse(self.worker.submit("manual_turn", value=9000))
        self.assertFalse(self.worker.submit("start"))
        self.assertFalse(self.worker.submit("manual", mode="D", value=100))
        self.pump(token, 0.08)
        self.assertEqual(len(self.uno.records_for("M")), 1)

    def test_disconnect_revokes_token_and_never_replays_or_renews_on_reconnect(self):
        token = self.begin()
        before = self.uno.connections
        self.uno.drop.set()
        wait_for(lambda: not self.worker.manual_input_state()["connected"])
        self.assertFalse(self.worker.renew_manual_input(token))
        wait_for(
            lambda: self.uno.connections > before and self.worker.manual_input_state()["connected"]
        )
        wait_for(lambda: self.worker.snapshot()["status"]["phase"] == 4)
        time.sleep(0.12)
        self.assertEqual(len(self.uno.records_for("M")), 1)
        self.assertFalse(self.worker.manual_input_state()["manual_active"])
        self.assertTrue(self.uno.records_for("S"))

    def test_unaccepted_manual_cannot_be_replayed_after_disconnect(self):
        self.uno.accept_moves = False
        self.manual()
        self.assertTrue(self.worker.submit("jog", direction=1))
        wait_for(lambda: self.uno.records_for("M"))
        before = self.uno.connections
        self.uno.drop.set()
        wait_for(lambda: self.uno.connections > before)
        time.sleep(0.15)
        self.assertEqual(len(self.uno.records_for("M")), 1)
        with closing(sqlite3.connect(self.db)) as db:
            saved = json.loads(db.execute("SELECT state FROM transport").fetchone()[0])
        self.assertEqual(saved["cancelled"], [20, 1])

    def test_reboot_clears_input_and_never_replays(self):
        token = self.begin()
        self.uno.inject(state(boot=21, ms=self.uno.status.ms + 10))
        wait_for(lambda: self.worker.snapshot()["status"]["boot"] == 21)
        self.assertFalse(self.worker.renew_manual_input(token))
        self.assertFalse(self.worker.manual_input_state()["manual_active"])
        self.assertEqual(self.worker.snapshot()["navigation"]["phase"], "REBOOT_FROZEN")
        time.sleep(0.1)
        self.assertEqual(len(self.uno.records_for("M")), 1)

    def test_manual_to_auto_choice_stops_and_waits_for_new_explicit_start(self):
        token = self.begin()
        self.worker.submit("mode", mode="auto")
        self.assertFalse(self.worker.renew_manual_input(token))
        wait_for(
            lambda: (
                self.worker.manual_input_state()["control_mode"] == "auto"
                and self.worker.manual_input_state()["ready"]
            )
        )
        self.assertEqual(self.uno.records_for("C"), [])
        self.assertEqual(self.worker.snapshot()["navigation"]["phase"], "CANCELLED")
        self.assertTrue(self.worker.submit("start"))
        wait_for(lambda: self.uno.records_for("C"))
        self.assertEqual(self.uno.records_for("C")[0], "C,20,2,W,0")

    def test_mapping_receives_manual_net_motion_and_mode_does_not_reset_origin(self):
        before = self.worker.snapshot()["map"]["map_key"]
        token = self.begin()
        current = self.uno.status
        self.uno.inject(
            replace(current, left=5, right=5, net_left=5, net_right=5, progress=47, ms=current.ms + 80)
        )
        self.worker.renew_manual_input(token)
        wait_for(lambda: self.worker.snapshot()["map"]["distance_mm"] > 40)
        self.assertEqual(self.worker.snapshot()["map"]["map_key"], before)
        self.worker.submit("stop")
        wait_for(lambda: self.worker.snapshot()["stop_confirmed"])
        self.uno.inject(RangeSample(20, 0, 1, self.uno.status.ms, 345, 5, 5))
        wait_for(lambda: self.worker.snapshot()["map"]["ranges"]["front"]["mm"] == 345)

    def test_old_firmware_manual_mode_visible_but_motion_blocked(self):
        self.uno.capable = False
        before = self.uno.connections
        self.uno.drop.set()
        wait_for(lambda: self.uno.connections > before)
        self.worker.submit("mode", mode="manual")
        wait_for(lambda: self.worker.manual_input_state()["control_mode"] == "manual")
        self.assertFalse(self.worker.manual_input_state()["manual_capable"])
        self.assertFalse(self.worker.submit("jog", direction=1))
        self.assertFalse(self.worker.submit("manual_turn", value=9000))
        self.assertFalse(self.worker.snapshot()["stopped"])
        self.assertEqual(self.uno.records_for("M"), [])

    def test_close_cancels_and_stale_renew_does_not_restart(self):
        token = self.begin(turn=-9000)
        self.worker.close()
        self.worker.join(2)
        self.assertTrue(self.worker.manual_input_state()["stopped"])
        self.assertFalse(self.worker.renew_manual_input(token))
        self.assertEqual(len(self.uno.records_for("M")), 1)

    def test_scalar_input_state_never_deepcopies_map(self):
        with self.worker._lock:
            self.worker._state["map"] = object()
        with patch("ressucue.mission_control.worker.deepcopy", side_effect=AssertionError("map copy")):
            snap = self.worker.manual_input_state()
            self.assertTrue(snap["connected"])

    def test_delayed_gui_renew_cannot_revive_already_expired_token(self):
        token = self.begin()
        with self.worker._lock:
            # 주기적인 만료 처리보다 늦게 도착한 화면의 갱신 요청을 먼저 실행하도록
            # 입력 잠금을 잡아 둔다. 기한이 지나면 이 경우에도 갱신을 거부해야 한다.
            self.worker._manual_input_at = time.monotonic() - 0.5
            self.assertFalse(self.worker.renew_manual_input(token))
            self.assertIsNone(self.worker._manual_token)
        wait_for(lambda: self.worker.snapshot()["stop_confirmed"])
        self.assertEqual(len(self.uno.records_for("M")), 1)


if __name__ == "__main__":
    unittest.main()
