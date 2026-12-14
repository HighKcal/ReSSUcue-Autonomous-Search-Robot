"""가짜 USB·소켓만 사용한다. 포트/네트워크/실제 Uno를 열지 않는다."""

from collections import deque
from pathlib import Path
import contextlib
import io
import sys
import unittest
from unittest.mock import patch

# 이 파일만 실행해도 옆 폴더에 있는 제출용 Pi 코드를 읽는다.
CODE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(CODE))
from pi import bridge


class FakeSerial:
    def __init__(self, reads=(), write_limit=4096):
        self.reads = deque(reads)
        self.written = bytearray()
        self.write_limit = write_limit
        self.close_count = 0
        self.dtr = True

    @property
    def in_waiting(self):
        return len(self.reads[0]) if self.reads else 0

    def read(self, count):
        if not self.reads:
            return b""
        value = self.reads.popleft()
        if len(value) > count:
            self.reads.appendleft(value[count:])
        return value[:count]

    def write(self, data):
        count = min(len(data), self.write_limit)
        self.written.extend(data[:count])
        return count

    def close(self):
        self.close_count += 1


class FakePeer:
    def __init__(self, incoming=(), send_limit=4096):
        self.incoming = deque(incoming)
        self.sent = bytearray()
        self.send_limit = send_limit
        self.closed = False

    def setblocking(self, value):
        self.blocking = value

    def recv(self, count):
        if not self.incoming:
            raise BlockingIOError()
        value = self.incoming.popleft()
        if len(value) > count:
            self.incoming.appendleft(value[count:])
        return value[:count]

    def send(self, data):
        count = min(len(data), self.send_limit)
        self.sent.extend(data[:count])
        return count

    def close(self):
        self.closed = True


def fake_select(reads, writes, errors, timeout):
    return ([obj for obj in reads if getattr(obj, "incoming", ())], list(writes), [])


class BridgeTests(unittest.TestCase):
    def setUp(self):
        patcher = patch.object(bridge.select, "select", fake_select)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_raw_bytes_and_partial_writes_preserve_order(self):
        command = b"\nC,12,4,D,450*abcd\nS,12,4*ef01\n"
        status = b"B,12,UC3M,11\nR,12,0,150\n"
        uart = FakeSerial([status], write_limit=3)
        peer = FakePeer([command[:5], command[5:]], send_limit=2)
        session = bridge.RelaySession(uart, peer)
        for _ in range(60):
            session.step()
        self.assertEqual(bytes(uart.written), command)
        self.assertEqual(bytes(peer.sent), status)
        self.assertLessEqual(len(session.to_serial), bridge.MAX_BUFFER)
        self.assertFalse(session.closed)

    def test_tcp_loss_drops_pending_without_stop_or_usb_reset(self):
        uart = FakeSerial(write_limit=0)
        peer = FakePeer([b"partial command", b""])
        session = bridge.RelaySession(uart, peer)
        session.step()
        session.step()
        self.assertTrue(session.closed)
        self.assertEqual(uart.written, b"")
        self.assertEqual(session.to_serial, b"")
        self.assertEqual(uart.close_count, 0)
        self.assertTrue(uart.dtr)

    def test_reconnect_does_not_replay_old_commands_or_status(self):
        uart = FakeSerial(write_limit=0)
        old = bridge.RelaySession(uart, FakePeer([b"old"]))
        old.step()
        old.to_peer.extend(b"old status")
        old.close()
        uart.write_limit = 100
        new_peer = FakePeer([b"\nQ\n"])
        new = bridge.RelaySession(uart, new_peer)
        for _ in range(3):
            new.step()
        self.assertEqual(uart.written, b"\nQ\n")
        self.assertEqual(new_peer.sent, b"")

    def test_slow_consumer_is_closed_at_bounded_buffer(self):
        uart = FakeSerial([b"x" * 10])
        session = bridge.RelaySession(uart, FakePeer())
        session.to_peer.extend(b"z" * (bridge.MAX_BUFFER - 5))
        session.step()
        self.assertTrue(session.closed)
        self.assertEqual(session.to_peer, b"")
        self.assertEqual(uart.written, b"")

    def test_full_command_buffer_applies_backpressure(self):
        uart = FakeSerial(write_limit=0)
        peer = FakePeer([b"x" * (bridge.MAX_BUFFER * 2)])
        session = bridge.RelaySession(uart, peer)
        for _ in range(8):
            session.step()
        self.assertEqual(len(session.to_serial), bridge.MAX_BUFFER)
        self.assertEqual(len(peer.incoming[0]), bridge.MAX_BUFFER)

    def test_eagain_uart_still_drains_telemetry(self):
        uart = FakeSerial([b"state\n"])
        peer = FakePeer([b"Q\n"])

        def blocked(data):
            raise BlockingIOError()

        session = bridge.RelaySession(uart, peer, serial_write=blocked)
        for _ in range(3):
            session.step()
        self.assertEqual(peer.sent, b"state\n")
        self.assertEqual(session.to_serial, b"Q\n")

    def test_second_controller_rejected_and_no_extra_commands_generated(self):
        first, second = FakePeer([b"Q\n"]), FakePeer([b"unexpected\n"])

        class Listener:
            incoming = deque([first, second])

            def accept(self):
                return self.incoming.popleft(), ("test", 0)

        calls = iter([True, True, True, False])
        uart = FakeSerial()
        bridge.serve(uart, listener=Listener(), running=lambda: next(calls))
        self.assertTrue(second.closed)
        self.assertTrue(first.closed)
        self.assertEqual(uart.written, b"Q\n")
        self.assertEqual(uart.close_count, 0)

    def test_no_controller_drains_serial_without_creating_commands(self):
        class Listener:
            incoming = ()

        uart = FakeSerial([b"old telemetry\n"])
        calls = iter([True, False])
        bridge.serve(uart, listener=Listener(), running=lambda: next(calls))
        self.assertFalse(uart.reads)
        self.assertEqual(uart.written, b"")

    def test_zero_tcp_write_closes_session(self):
        peer = FakePeer(send_limit=0)
        session = bridge.RelaySession(FakeSerial(), peer)
        session.to_peer.extend(b"status")
        session.step()
        self.assertTrue(session.closed)

    def test_cli_defaults_and_invalid_settings(self):
        args = bridge.parse_args(["--serial", "/dev/ttyACM0"])
        self.assertEqual((args.host, args.port, args.baud), ("127.0.0.1", 18831, 115200))
        for option, value in (("--port", "0"), ("--baud", "0"), ("--retry-seconds", "nan")):
            with self.subTest(option=option), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                bridge.parse_args(["--serial", "/dev/mock", option, value])


if __name__ == "__main__":
    unittest.main()
