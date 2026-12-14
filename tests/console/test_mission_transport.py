"""같은 컴퓨터의 소켓과 모의 SSH 연결만 사용한다. Pi나 직렬 포트에는 접속하지 않는다."""

import json
import socket
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from ressucue.mission_control.core.protocol import body_of, command, control
from ressucue.mission_control.transport import ManagedTunnel, NonblockingConnection


class TransportTests(unittest.TestCase):
    def test_real_loopback_nonblocking_connect_and_receive(self):
        with socket.socket() as listener:
            listener.bind(("127.0.0.1", 0))
            listener.listen(1)
            connection = NonblockingConnection(*listener.getsockname())
            try:
                connection.begin()
                peer, _ = listener.accept()
                with peer:
                    deadline = time.monotonic() + 1
                    while not connection.finish_connect() and time.monotonic() < deadline:
                        time.sleep(0.005)
                    self.assertTrue(connection.connected)
                    connection.queue([command(20, 1, "D", 100)])
                    connection.send_ready()
                    self.assertEqual(body_of(peer.recv(1024)), "C,20,1,D,100")
                    peer.sendall(b"test")
                    deadline = time.monotonic() + 1
                    received = b""
                    while not received and time.monotonic() < deadline:
                        received = connection.receive_ready()
                    self.assertEqual(received, b"test")
            finally:
                connection.close()

    def test_stop_discards_unsent_suffix_of_partial_move(self):
        sent = bytearray()
        peer = Mock()

        def partial(payload):
            length = min(7, len(payload))
            sent.extend(payload[:length])
            return length

        peer.send.side_effect = partial
        connection = NonblockingConnection("127.0.0.1", 18831)
        connection.peer, connection.connected = peer, True
        connection.queue([command(20, 1, "D", 100), command(20, 2, "T", 9000)])
        connection.send_ready()
        self.assertEqual(bytes(sent), b"C,20,1,")
        connection.replace_for_stop()
        connection.queue([control("S", 20, 1)])
        while connection.pending_bytes:
            connection.send_ready()
        lines = bytes(sent).splitlines()
        self.assertEqual(lines[0], b"C,20,1,")
        self.assertEqual(body_of(lines[1]), "S,20,1")
        self.assertEqual(len(lines), 2)
        self.assertNotIn(b",D,100", sent)

    def test_blocking_send_and_backlog_are_bounded(self):
        connection = NonblockingConnection("127.0.0.1", 18831, max_wire=10)
        connection.peer, connection.connected = Mock(), True
        connection.peer.send.side_effect = BlockingIOError()
        connection.queue([b"1234567890"])
        connection.send_ready()
        self.assertEqual(connection.pending_bytes, 10)
        with self.assertRaises(OSError):
            connection.queue([b"!"])
        connection.close()
        self.assertEqual(connection.pending_bytes, 0)
        self.assertFalse(connection.connected)

    def test_connect_timeout_and_hostname_dont_block(self):
        with self.assertRaises(ValueError):
            NonblockingConnection("a-hostname.invalid", 18831)
        connection = NonblockingConnection("127.0.0.1", 18831)
        connection.peer = Mock()
        connection.connecting = True
        connection.deadline = 1
        with self.assertRaises(OSError):
            connection.finish_connect(2)


class TunnelTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.key = self.root / "identity"
        self.key.write_text("fake test identity")
        (self.root / "remote.json").write_text(
            json.dumps(
                {
                    "target": "test@host.invalid",
                    "identity_file": str(self.key),
                    "password": "MUST_NOT_BE_LOGGED",
                }
            )
        )
        self.cfg = dict(enabled=True, config_path="remote.json", remote_port=18831)

    def tearDown(self):
        self.tmp.cleanup()

    def test_owned_ssh_has_strict_options_and_only_own_process_is_closed(self):
        process = Mock()
        process.poll.return_value = None
        with (
            patch.object(ManagedTunnel, "_free_port", return_value=True),
            patch("ressucue.mission_control.transport.subprocess.Popen", return_value=process) as popen,
        ):
            tunnel = ManagedTunnel(self.cfg, self.root)
            tunnel.start()
            args = popen.call_args.args[0]
            for value in [
                "StrictHostKeyChecking=yes",
                "IdentitiesOnly=yes",
                "BatchMode=yes",
                "ExitOnForwardFailure=yes",
                "-N",
                "-T",
            ]:
                self.assertIn(value, args)
            self.assertEqual(args[-2:], ["--", "test@host.invalid"])
            self.assertNotIn("MUST_NOT_BE_LOGGED", repr(popen.call_args))
            self.assertFalse(popen.call_args.kwargs.get("shell", False))
            self.assertTrue(tunnel.snapshot()["owned"])
            tunnel.close()
            process.terminate.assert_called_once()

    def test_existing_listener_default_refused_explicit_reuse_untouched(self):
        with (
            patch.object(ManagedTunnel, "_free_port", return_value=False),
            patch("ressucue.mission_control.transport.subprocess.Popen") as popen,
        ):
            refused = ManagedTunnel(self.cfg, self.root)
            refused.start()
            self.assertTrue(refused.snapshot()["error"])
            self.assertFalse(refused.snapshot()["reused"])
            reused = ManagedTunnel({**self.cfg, "reuse_existing": True}, self.root)
            reused.start()
            self.assertTrue(reused.snapshot()["reused"])
            self.assertIsNone(reused.snapshot()["error"])
            reused.close()
            popen.assert_not_called()

    def test_disabled_import_start_and_failed_ssh_never_mutate_remote(self):
        with patch("ressucue.mission_control.transport.subprocess.Popen") as popen:
            tunnel = ManagedTunnel({}, self.root)
            tunnel.start()
            tunnel.close()
            popen.assert_not_called()
            process = Mock()
            process.poll.return_value = 255
            popen.return_value = process
            with patch.object(ManagedTunnel, "_free_port", return_value=True):
                tunnel = ManagedTunnel(self.cfg, self.root)
                tunnel.start()
            self.assertIn("255", tunnel.snapshot()["error"])
            self.assertFalse(tunnel.snapshot()["owned"])
            tunnel.close()
            process.terminate.assert_not_called()

    def test_invalid_target_is_not_a_command_or_secret_in_error(self):
        (self.root / "remote.json").write_text(
            json.dumps({"target": "-oProxyCommand=secret", "identity_file": str(self.key)})
        )
        with (
            patch.object(ManagedTunnel, "_free_port", return_value=True),
            patch("ressucue.mission_control.transport.subprocess.Popen") as popen,
        ):
            tunnel = ManagedTunnel(self.cfg, self.root)
            tunnel.start()
            popen.assert_not_called()
            self.assertNotIn("secret", tunnel.snapshot()["error"])

    def test_dead_ssh_retries_after_interval_until_alive_and_close_stops_retries(self):
        clock = [10.0]
        failed, recovered = Mock(), Mock()
        failed.poll.return_value = 255
        recovered.poll.return_value = None
        with (
            patch.object(ManagedTunnel, "_free_port", return_value=True) as probe,
            patch(
                "ressucue.mission_control.transport.subprocess.Popen", side_effect=[failed, recovered]
            ) as popen,
        ):
            tunnel = ManagedTunnel({**self.cfg, "retry_seconds": 1}, self.root, clock=lambda: clock[0])
            tunnel.start()
            self.assertIn("255", tunnel.snapshot()["error"])
            clock[0] = 10.99
            tunnel.maintain()
            self.assertEqual(popen.call_count, 1)
            clock[0] = 11.01
            tunnel.maintain()
            self.assertEqual(popen.call_count, 2)
            self.assertEqual(probe.call_count, 2)
            self.assertTrue(tunnel.snapshot()["owned"])
            self.assertIsNone(tunnel.snapshot()["error"])
            for call in popen.call_args_list:
                self.assertIn("StrictHostKeyChecking=yes", call.args[0])
                self.assertIn("ExitOnForwardFailure=yes", call.args[0])
            tunnel.close()
            clock[0] = 100
            recovered.poll.return_value = 255
            tunnel.maintain()
            tunnel.start()
            self.assertEqual(popen.call_count, 2)
            self.assertTrue(tunnel.snapshot()["closed"])
            recovered.terminate.assert_called_once()
            failed.terminate.assert_not_called()

    def test_repeated_failures_have_no_retry_limit_and_occupied_retry_is_not_reused(self):
        clock = [0.0]
        dead = Mock()
        dead.poll.return_value = 255
        # 직접 실행한 터널이 끝나면 기존 연결 재사용을 허용했더라도,
        # 뒤늦게 같은 포트를 연 다른 프로그램으로 연결 상대를 바꾸면 안 된다.
        with (
            patch.object(ManagedTunnel, "_free_port", side_effect=[True, False, True, True, True]),
            patch("ressucue.mission_control.transport.subprocess.Popen", return_value=dead) as popen,
        ):
            tunnel = ManagedTunnel(
                {**self.cfg, "reuse_existing": True, "retry_seconds": 1},
                self.root,
                clock=lambda: clock[0],
            )
            tunnel.start()
            tunnel.snapshot()
            clock[0] = 1.1
            tunnel.maintain()
            self.assertIn("occupied", tunnel.snapshot()["error"])
            self.assertFalse(tunnel.snapshot()["reused"])
            self.assertEqual(popen.call_count, 1)
            for value in (2.2, 3.3, 4.4):
                clock[0] = value
                tunnel.maintain()
                tunnel.snapshot()
            self.assertGreaterEqual(popen.call_count, 3)
            self.assertFalse(tunnel.snapshot()["closed"])
            tunnel.close()

    def test_corrected_local_config_is_loaded_again_on_retry(self):
        clock = [0.0]
        config = {**self.cfg, "config_path": "missing.json", "retry_seconds": 1}
        alive = Mock()
        alive.poll.return_value = None
        with (
            patch.object(ManagedTunnel, "_free_port", return_value=True),
            patch("ressucue.mission_control.transport.subprocess.Popen", return_value=alive) as popen,
        ):
            tunnel = ManagedTunnel(config, self.root, clock=lambda: clock[0])
            tunnel.start()
            self.assertTrue(tunnel.snapshot()["error"])
            popen.assert_not_called()
            (self.root / "missing.json").write_bytes((self.root / "remote.json").read_bytes())
            clock[0] = 1.1
            tunnel.maintain()
            self.assertTrue(tunnel.snapshot()["owned"])
            self.assertIsNone(tunnel.snapshot()["error"])
            popen.assert_called_once()
            tunnel.close()


if __name__ == "__main__":
    unittest.main()
