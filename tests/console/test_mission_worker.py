"""관제 작업자를 같은 컴퓨터의 모의 Uno와 임시 SQLite 데이터베이스에 연결한다."""

import json
import queue
import socket
import sqlite3
import tempfile
import threading
import time
import unittest
from contextlib import closing
from dataclasses import astuple, replace
from pathlib import Path
from unittest.mock import Mock, patch

from ressucue.mission_control.core.protocol import RangeSample, Status, body_of, encode
from ressucue.mission_control.worker import ControlWorker

from ressucue.project_paths import PROJECT_ROOT as ROOT
SETTINGS = json.loads((ROOT / "configs/motion.json").read_text(encoding="utf-8"))


def state(**changes):
    return replace(
        Status(20, 0, "I", 0, 7, 0, 0, 0, 0, 0, 0, 0, 100, 0, 0, 0, balance_stage=0, balance_outcome=0),
        **changes,
    )


def wire(status):
    return encode(
        ("R" if isinstance(status, Status) else "G")
        + ","
        + ",".join(map(str, tuple(x for x in astuple(status) if x is not None)))
    )


class FakeUno:
    """수락된 명령은 완료나 정지를 알릴 때까지 실행 중으로 보고한다."""

    def __init__(self):
        self.listener = socket.socket()
        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen(2)
        self.listener.settimeout(0.02)
        self.port = self.listener.getsockname()[1]
        self.status = state()
        self.records = []
        self.executed = []
        self.lock = threading.RLock()
        self.outgoing = queue.Queue()
        self.closed = threading.Event()
        self.drop = threading.Event()
        self.accept_moves = True
        self.respond_queries = True
        self.version = 11
        self.peer = None
        self.connections = 0
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        buffer = bytearray()
        while not self.closed.is_set():
            try:
                if self.peer is None:
                    self.peer, _ = self.listener.accept()
                    self.peer.settimeout(0.01)
                    self.connections += 1
                    buffer.clear()
                if self.drop.is_set():
                    self.drop.clear()
                    raise OSError("fake drop")
                while not self.outgoing.empty():
                    self.peer.sendall(self.outgoing.get_nowait())
                try:
                    data = self.peer.recv(4096)
                    if not data:
                        raise OSError("closed")
                    buffer.extend(data)
                except socket.timeout:
                    continue
                while b"\n" in buffer:
                    raw, _, rest = buffer.partition(b"\n")
                    buffer[:] = rest
                    if not raw:
                        continue
                    try:
                        body = body_of(raw)
                    except ValueError:
                        continue
                    parts = body.split(",")
                    with self.lock:
                        self.records.append(body)
                        if parts[0] == "C" and self.accept_moves:
                            _, boot, ident, mode, value = parts
                            # 부팅 번호와 명령 번호가 같으면 같은 명령의 재전송이다.
                            # 상태만 회신하고 바퀴를 두 번 움직이지 않는다.
                            if int(boot) == self.status.boot and int(ident) > self.status.id:
                                self.executed.append(body)
                                self.status = state(
                                    boot=int(boot),
                                    id=int(ident),
                                    mode=mode,
                                    phase=1,
                                    reason=0,
                                    target=int(value),
                                    remaining=int(value),
                                    pwm_left=190,
                                    pwm_right=190,
                                    ms=self.status.ms + 10,
                                )
                        elif parts[0] in {"U", "V"}:
                            self.status = replace(
                                self.status, phase=2 if parts[0] == "U" else 1, ms=self.status.ms + 10
                            )
                        elif parts[0] == "S":
                            self.status = replace(
                                self.status,
                                phase=4,
                                reason=3,
                                pwm_left=0,
                                pwm_right=0,
                                ms=self.status.ms + 10,
                            )
                        if parts[0] != "Q" or self.respond_queries:
                            version = (
                                encode(f"B,{self.status.boot},UC3M,{self.version}")
                                if parts[0] == "Q"
                                else b""
                            )
                            self.peer.sendall(version + wire(self.status))
            except (OSError, socket.timeout):
                if self.peer is not None:
                    self.peer.close()
                    self.peer = None
        if self.peer is not None:
            self.peer.close()

    def moves(self):
        with self.lock:
            return [body for body in self.records if body.startswith("C,")]

    def controls(self, letter):
        with self.lock:
            return [body for body in self.records if body.startswith(letter + ",")]

    def executions(self):
        with self.lock:
            return list(self.executed)

    def inject(self, status):
        with self.lock:
            if isinstance(status, Status):
                self.status = status
            self.outgoing.put(wire(status))

    def finish(self):
        with self.lock:
            done = replace(
                self.status,
                phase=4,
                reason=2,
                progress=self.status.target,
                remaining=0,
                pwm_left=0,
                pwm_right=0,
                balance_stage=3,
                balance_outcome=2,
                ms=self.status.ms + 100,
            )
        self.inject(done)

    def close(self):
        self.closed.set()
        self.thread.join(1)
        self.listener.close()


def wait_for(predicate, timeout=2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(0.01)
    raise AssertionError("local simulated condition did not arrive")


class WorkerTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.db = Path(self.tmp.name) / "mission.sqlite3"
        self.uno = FakeUno()
        self.settings = json.loads(json.dumps(SETTINGS))
        self.settings["transport"].update(
            poll_seconds=0.03,
            reconnect_seconds=0.03,
            status_timeout_seconds=0.15,
            close_flush_seconds=0.08,
        )
        self.worker = ControlWorker(self.settings, self.db, port=self.uno.port)
        self.worker.start()
        wait_for(lambda: self.worker.snapshot()["ready"])

    def tearDown(self):
        self.worker.close()
        self.worker.join(2)
        self.uno.close()
        self.tmp.cleanup()

    def test_startup_is_observation_only_and_snapshot_is_detached(self):
        time.sleep(0.1)
        self.assertEqual(self.uno.moves(), [])
        snap = self.worker.snapshot()
        self.assertEqual(snap["navigation"]["schema"], 2)
        snap["status"]["id"] = 999
        snap["navigation"]["stack"].append({"fake": True})
        snap["map"]["path"].append([999, 999])
        self.assertEqual(self.worker.snapshot()["status"]["id"], 0)
        self.assertEqual(self.worker.snapshot()["navigation"]["stack"], [])
        self.assertNotIn([999, 999], self.worker.snapshot()["map"]["path"])

    def test_auto_busy_is_rejected_never_delayed_until_completion(self):
        self.assertTrue(self.worker.submit("start"))
        self.assertFalse(self.worker.submit("start"))
        wait_for(lambda: self.uno.moves())
        self.assertFalse(self.worker.submit("start"))
        self.uno.finish()
        wait_for(lambda: self.worker.snapshot()["ready"])
        time.sleep(0.1)
        self.assertEqual(self.uno.executions(), ["C,20,1,W,0"])

    def test_stop_purges_not_yet_consumed_gui_move_and_is_durable(self):
        with self.worker._lock:
            self.assertTrue(self.worker.submit("start"))
            self.assertTrue(self.worker.submit("stop"))
        wait_for(lambda: self.uno.controls("S"))
        self.assertEqual(self.uno.moves(), [])
        with closing(sqlite3.connect(self.db)) as db:
            saved = json.loads(db.execute("SELECT state FROM transport").fetchone()[0])
            self.assertEqual(saved["hold_reason"], "CANCELLED")
            self.assertEqual(db.execute("SELECT COUNT(*) FROM commands").fetchone()[0], 0)
        self.assertFalse(self.worker.submit("resume"))

    def test_active_stop_never_automatically_resumes(self):
        self.worker.submit("start")
        wait_for(lambda: self.worker.snapshot()["status"]["phase"] == 1)
        self.worker.submit("stop")
        wait_for(lambda: self.worker.snapshot()["stop_confirmed"] and self.uno.controls("S"))
        self.assertFalse(self.worker.submit("resume"))
        time.sleep(0.1)
        self.assertEqual(self.uno.executions(), ["C,20,1,W,0"])
        # 정지 확인 뒤 새로 입력한 이동은 실행할 수 있다.
        wait_for(lambda: self.worker.snapshot()["ready"])
        self.assertTrue(self.worker.submit("start"))
        wait_for(lambda: len(self.uno.executions()) == 2)
        self.assertEqual(self.uno.executions()[-1], "C,20,2,W,0")

    def test_pause_resume_preserves_same_command_progress(self):
        self.worker.submit("start")
        wait_for(lambda: self.worker.snapshot()["status"]["phase"] == 1)
        self.uno.inject(replace(self.uno.status, progress=110, remaining=190))
        wait_for(lambda: self.worker.snapshot()["status"]["progress"] == 110)
        self.assertTrue(self.worker.submit("pause"))
        wait_for(lambda: self.worker.snapshot()["status"]["phase"] == 2)
        self.assertTrue(self.worker.submit("resume"))
        wait_for(lambda: self.worker.snapshot()["status"]["phase"] == 1)
        status = self.worker.snapshot()["status"]
        self.assertEqual((status["id"], status["progress"], status["remaining"]), (1, 110, 190))
        self.assertEqual(self.uno.executions(), ["C,20,1,W,0"])

    def test_disconnect_reconciles_accepted_move_without_stop_or_duplicate(self):
        self.worker.submit("start")
        wait_for(lambda: self.worker.snapshot()["status"]["phase"] == 1)
        connections = self.uno.connections
        self.uno.drop.set()
        wait_for(lambda: self.uno.connections > connections)
        wait_for(lambda: self.worker.snapshot()["connected"] and not self.worker.snapshot()["stale"])
        self.assertEqual(self.uno.controls("S"), [])
        self.assertEqual(self.uno.executions(), ["C,20,1,W,0"])
        self.assertFalse(self.worker.snapshot()["stopped"])

    def test_unaccepted_move_reconnect_reuses_exact_same_id(self):
        self.uno.accept_moves = False
        self.worker.submit("start")
        wait_for(lambda: self.uno.moves())
        connections = self.uno.connections
        self.uno.drop.set()
        wait_for(lambda: self.uno.connections > connections and len(self.uno.moves()) > 1)
        self.assertEqual(set(self.uno.moves()), {"C,20,1,W,0"})
        self.assertEqual(self.uno.controls("S"), [])

    def test_reboot_freezes_and_never_replays_or_resumes_old_move(self):
        self.worker.submit("start")
        wait_for(lambda: self.worker.snapshot()["status"]["phase"] == 1)
        self.uno.inject(state(boot=21))
        wait_for(lambda: self.worker.snapshot()["navigation"]["phase"] == "REBOOT_FROZEN")
        time.sleep(0.15)
        self.assertEqual(self.uno.executions(), ["C,20,1,W,0"])
        self.assertFalse(self.worker.submit("resume"))
        self.assertFalse(self.worker.snapshot()["stopped"])

    def test_status_delay_does_not_stop_or_end_and_recovers_without_restart(self):
        self.uno.respond_queries = False
        wait_for(lambda: self.worker.snapshot()["stale"])
        self.assertFalse(self.worker.submit("start"))
        self.assertFalse(self.worker.snapshot()["stopped"])
        self.assertEqual(self.uno.controls("S"), [])
        self.uno.respond_queries = True
        wait_for(lambda: self.worker.snapshot()["ready"])
        self.assertEqual(self.uno.moves(), [])

    def test_autonomous_requires_explicit_start_and_settled_completion(self):
        self.assertTrue(self.worker.submit("start"))
        wait_for(lambda: self.uno.moves())
        self.assertEqual(self.uno.executions(), ["C,20,1,W,0"])
        balancing = replace(
            self.uno.status,
            phase=3,
            reason=1,
            progress=669,
            left=71,
            right=71,
            net_left=71,
            net_right=71,
            before_left=71,
            before_right=71,
            balance_stage=1,
            balance_outcome=1,
            pwm_left=-170,
            pwm_right=0,
        )
        self.uno.inject(balancing)
        time.sleep(0.1)
        self.assertEqual(len(self.uno.executions()), 1)
        self.assertFalse(self.worker.submit("start"))
        self.uno.inject(replace(balancing, phase=4, balance_stage=3, balance_outcome=3, pwm_left=0))
        # 정착 후 실제로 막힌 앞면과 열리지 않은 양쪽을 새 표본으로 확인한다.
        wait_for(lambda: self.worker.snapshot()["navigation"]["phase"] == "FRONT_OBSERVE")
        for seq in (1, 2):
            for channel, mm in enumerate((146, 207, 211)):
                self.uno.inject(
                    RangeSample(20, channel, seq, balancing.ms + seq * 90 + channel, mm, 71, 71)
                )
        wait_for(lambda: self.worker.snapshot()["navigation"]["phase"] == "EXHAUSTED")
        self.assertEqual(self.uno.executions(), ["C,20,1,W,0"])
        wait_for(lambda: self.worker.snapshot()["ready"])
        self.assertTrue(self.worker.submit("start"))
        wait_for(lambda: len(self.uno.executions()) == 2)
        self.assertEqual(self.uno.executions()[1], "C,20,2,W,0")

    def test_bypass_firmware_is_observed_but_cannot_move(self):
        before = self.uno.connections
        self.uno.version = 9
        self.uno.drop.set()
        wait_for(
            lambda: self.uno.connections > before and self.worker.snapshot().get("firmware") == "UC3M/9"
        )
        self.assertFalse(self.worker.snapshot()["ready"])
        self.assertFalse(self.worker.submit("start"))
        self.assertTrue(self.worker.submit("stop"))
        wait_for(lambda: self.uno.controls("S"))
        self.assertFalse(self.uno.moves())

    def test_mapping_keeps_receiving_ranges_after_stop(self):
        self.worker.submit("stop")
        wait_for(lambda: self.uno.controls("S"))
        self.uno.inject(RangeSample(20, 0, 12, self.uno.status.ms, 345, 0, 0))
        wait_for(lambda: self.worker.snapshot()["map"]["ranges"]["front"]["mm"] == 345)

    def test_close_is_nonblocking_clears_pending_and_persists_stop(self):
        with self.worker._lock:
            self.worker.submit("start")
            started = time.monotonic()
            self.worker.close()
            self.assertLess(time.monotonic() - started, 0.05)
        self.worker.join(2)
        self.assertTrue(self.worker.snapshot()["stopped"])
        self.assertFalse(self.worker.snapshot()["connected"])
        self.assertFalse(self.worker.submit("start"))
        self.assertEqual(self.uno.moves(), [])
        with closing(sqlite3.connect(self.db)) as db:
            saved = json.loads(db.execute("SELECT state FROM transport").fetchone()[0])
        self.assertEqual(saved["hold_reason"], "CANCELLED")

    def test_all_sqlite_operations_have_one_worker_thread_owner(self):
        import ressucue.mission_control.worker as worker_module
        from ressucue.mission_control.core.storage import Store

        owner = []

        class CheckedStore(Store):
            def __init__(self, path):
                owner.append(threading.get_ident())
                super().__init__(path)

            def close(self):
                self_test.assertEqual(threading.get_ident(), owner[0])
                super().close()

        self_test = self
        self.worker.close()
        self.worker.join(2)
        with patch.object(worker_module, "Store", CheckedStore):
            other = ControlWorker(
                self.settings, Path(self.tmp.name) / "other.sqlite3", port=self.uno.port
            )
            other.start()
            wait_for(lambda: other.snapshot()["ready"])
            other.close()
            other.join(2)
        self.assertNotEqual(owner[0], threading.get_ident())
        self.assertTrue(other.snapshot()["stopped"])

    def test_failed_managed_tunnel_never_attaches_to_unrelated_open_listener(self):
        self.worker.close()
        self.worker.join(2)
        settings = json.loads(json.dumps(self.settings))
        settings["tunnel"] = {"enabled": True, "reuse_existing": False}
        settings["tunnel"]["retry_seconds"] = 0.05
        connections = self.uno.connections
        other = ControlWorker(settings, Path(self.tmp.name) / "occupied.sqlite3", port=self.uno.port)
        other.start()
        try:
            wait_for(lambda: other.snapshot()["error"])
            time.sleep(0.15)
            self.assertEqual(self.uno.connections, connections)
            self.assertGreaterEqual(other.snapshot()["tunnel"]["attempts"], 2)
            self.assertFalse(other.snapshot()["connected"])
            self.assertFalse(other.snapshot()["stopped"])
        finally:
            other.close()
            other.join(2)

    def test_unreachable_endpoint_and_pending_connect_close_are_bounded(self):
        self.worker.close()
        self.worker.join(2)
        # 이 컴퓨터에서 포트만 확보하고 연결 요청을 받지 않는다.
        # 이름 조회나 외부 접속 없이 연결 실패를 재현한다.
        with socket.socket() as held:
            held.bind(("127.0.0.1", 0))
            settings = json.loads(json.dumps(self.settings))
            settings["transport"]["connect_timeout_seconds"] = 0.05
            other = ControlWorker(
                settings, Path(self.tmp.name) / "unavailable.sqlite3", port=held.getsockname()[1]
            )
            other.start()
            try:
                wait_for(lambda: other.snapshot()["error"])
                self.assertFalse(other.submit("start"))
                self.assertFalse(other.submit("start"))
                before = time.monotonic()
                other.close()
                self.assertLess(time.monotonic() - before, 0.05)
                other.join(1)
                self.assertTrue(other.snapshot()["stopped"])
            finally:
                other.close()
                other.join(2)
        with closing(sqlite3.connect(Path(self.tmp.name) / "unavailable.sqlite3")) as db:
            saved = json.loads(db.execute("SELECT state FROM transport").fetchone()[0])
        self.assertEqual(saved["hold_reason"], "CANCELLED")

    def _crash_journal(self, name, *, active):
        from ressucue.mission_control.core.storage import Store

        self.worker.close()
        self.worker.join(2)
        path = Path(self.tmp.name) / name
        store = Store(path)
        ident = store.reserve_command(20, "D", 100, {"manual": True})
        store.close()
        self.assertEqual(ident, 1)
        self.uno.inject(
            state(
                id=1,
                mode="D",
                phase=1,
                target=100,
                progress=40,
                remaining=60,
                pwm_left=190,
                pwm_right=190,
            )
            if active
            else state()
        )
        # 대기 중인 측정 자료는 새로 연결한 장치의 것이다.
        # 상태 조회 때도 현재 연결된 장치의 응답을 기준으로 한다.
        other = ControlWorker(self.settings, path, port=self.uno.port)
        return other

    def test_crash_db_attach_observes_active_command_without_stop_replay_or_resume(self):
        other = self._crash_journal("active-crash.sqlite3", active=True)
        before_moves = len(self.uno.moves())
        before_stops = len(self.uno.controls("S"))
        other.start()
        try:
            wait_for(lambda: other.snapshot()["connected"] and other.snapshot()["status"])
            self.assertTrue(other.snapshot()["startup_hold"])
            self.assertFalse(other.submit("start"))
            self.assertFalse(other.submit("resume"))
            time.sleep(0.1)
            self.assertEqual(len(self.uno.moves()), before_moves)
            self.assertEqual(len(self.uno.controls("S")), before_stops)
            self.uno.finish()
            wait_for(lambda: other.snapshot()["ready"])
            self.assertTrue(other.submit("start"))
            wait_for(lambda: len(self.uno.moves()) > before_moves)
            self.assertEqual(self.uno.executions()[-1], "C,20,2,W,0")
            # 서버가 명령을 받은 직후라면 작업자가 아직 화면용 상태를 갱신하지 않았을 수 있다.
            # 그 순간에 단정하지 않고 변경된 상태가 실제로 전달될 때까지 확인한다.
            wait_for(lambda: not other.snapshot()["startup_hold"])
        finally:
            other.close()
            other.join(2)

    def test_crash_db_unaccepted_pending_requires_cancel_then_new_id(self):
        other = self._crash_journal("pending-crash.sqlite3", active=False)
        before_moves = len(self.uno.moves())
        other.start()
        try:
            wait_for(lambda: other.snapshot()["connected"] and other.snapshot()["status"])
            time.sleep(0.1)
            self.assertEqual(len(self.uno.moves()), before_moves)
            self.assertFalse(other.submit("start"))
            self.assertTrue(other.submit("stop"))
            wait_for(lambda: other.snapshot()["ready"])
            self.assertTrue(other.submit("start"))
            wait_for(lambda: len(self.uno.moves()) > before_moves)
            self.assertEqual(self.uno.executions()[-1], "C,20,2,W,0")
        finally:
            other.close()
            other.join(2)

    def test_owned_ssh_absence_then_recovery_and_later_loss_preserves_stop(self):
        from ressucue.mission_control.transport import ManagedTunnel

        self.worker.close()
        self.worker.join(2)
        settings = json.loads(json.dumps(self.settings))
        settings["tunnel"] = {"enabled": True, "retry_seconds": 0.2}
        absent, alive, recovered = Mock(), Mock(), Mock()
        absent.poll.return_value = 255
        alive.poll.return_value = recovered.poll.return_value = None
        before_connections = self.uno.connections
        before_stops = len(self.uno.controls("S"))
        with (
            patch.object(ManagedTunnel, "_free_port", return_value=True),
            patch.object(ManagedTunnel, "_arguments", return_value=["fake-ssh"]),
            patch(
                "ressucue.mission_control.transport.subprocess.Popen",
                side_effect=[absent, alive, recovered],
            ) as popen,
        ):
            other = ControlWorker(
                settings, Path(self.tmp.name) / "ssh-recovery.sqlite3", port=self.uno.port
            )
            other.start()
            try:
                wait_for(lambda: other.snapshot()["tunnel"] and other.snapshot()["tunnel"]["error"])
                self.assertEqual(self.uno.connections, before_connections)
                self.assertFalse(other.snapshot()["stopped"])
                wait_for(lambda: other.snapshot()["ready"])
                self.assertEqual(popen.call_count, 2)
                self.assertEqual(self.uno.moves(), [])
                self.assertTrue(other.submit("start"))
                wait_for(lambda: other.snapshot()["status"]["phase"] == 1)
                alive.poll.return_value = 255
                wait_for(lambda: not other.snapshot()["connected"])
                # 연결이 끊어진 사실만으로 정지를 요청하지 않는다. 단절 중 사용자가 직접
                # 누른 정지는 터널이 복구될 때까지 반드시 기억해야 한다.
                self.assertEqual(len(self.uno.controls("S")), before_stops)
                self.assertTrue(other.submit("stop"))
                wait_for(lambda: other.snapshot()["connected"] and other.snapshot()["stop_confirmed"])
                self.assertEqual(popen.call_count, 3)
                self.assertEqual(self.uno.executions(), ["C,20,1,W,0"])
                self.assertTrue(self.uno.controls("S"))
                self.assertFalse(other.submit("resume"))
                self.assertFalse(other.snapshot()["stopped"])
            finally:
                other.close()
                other.join(2)
            self.assertTrue(other.snapshot()["stopped"])
            recovered.terminate.assert_called_once()

    def test_close_during_failed_ssh_wait_never_starts_another_process(self):
        from ressucue.mission_control.transport import ManagedTunnel

        self.worker.close()
        self.worker.join(2)
        settings = json.loads(json.dumps(self.settings))
        settings["tunnel"] = {"enabled": True, "retry_seconds": 0.2}
        absent = Mock()
        absent.poll.return_value = 255
        with (
            patch.object(ManagedTunnel, "_free_port", return_value=True),
            patch.object(ManagedTunnel, "_arguments", return_value=["fake-ssh"]),
            patch("ressucue.mission_control.transport.subprocess.Popen", return_value=absent) as popen,
        ):
            other = ControlWorker(
                settings, Path(self.tmp.name) / "ssh-close.sqlite3", port=self.uno.port
            )
            other.start()
            try:
                wait_for(lambda: other.snapshot()["error"])
                other.close()
                other.join(1)
                self.assertTrue(other.snapshot()["stopped"])
                time.sleep(0.25)
                self.assertEqual(popen.call_count, 1)
            finally:
                other.close()
                other.join(2)

    def test_resume_is_blocked_during_stop_commit_before_status_snapshot_updates(self):
        from ressucue.mission_control.core.runner import Runner

        self.worker.submit("start")
        wait_for(lambda: self.worker.snapshot()["status"]["phase"] == 1)
        original = Runner.cancel
        committed = threading.Event()
        release = threading.Event()

        def blocked_cancel(runner):
            original(runner)
            committed.set()
            release.wait(1)

        with patch.object(Runner, "cancel", blocked_cancel):
            try:
                self.assertTrue(self.worker.submit("stop"))
                self.assertFalse(self.worker.snapshot()["stop_confirmed"])
                self.assertTrue(committed.wait(1))
                # 이 시점에 저장된 상태는 의도적으로 실행 중으로 남겨 둔다.
                self.assertEqual(self.worker.snapshot()["status"]["phase"], 1)
                self.assertFalse(self.worker.submit("resume"))
                self.assertFalse(self.worker.submit("pause"))
            finally:
                release.set()
            wait_for(lambda: self.uno.controls("S") and self.worker.snapshot()["stop_confirmed"])
        self.assertEqual(self.uno.controls("V"), [])
        self.assertEqual(self.uno.controls("U"), [])
        self.assertFalse(self.worker.submit("resume"))
        self.assertTrue(self.worker.snapshot()["operator_cancelled"])


if __name__ == "__main__":
    unittest.main()
