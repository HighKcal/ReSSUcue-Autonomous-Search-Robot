"""JPEG 프레이밍·최신 슬롯·인코더 경계 모의. Picamera2/Pillow 설치 불필요."""

from collections import deque
from pathlib import Path
import contextlib
import io
import sys
import threading
import time
import unittest
from unittest.mock import patch

# 이 파일만 실행해도 옆 폴더에 있는 제출용 Pi 코드를 읽는다.
CODE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(CODE))
from pi import pi_stream, stream_protocol as wire

JPEG = b"\xff\xd8fake-jpeg\xff\xd9"


def header(frame_id=0):
    return {"session_id": "a" * 32, "frame_id": frame_id, "width": 640, "height": 480,
            "jpeg_bytes": len(JPEG), "encoded_monotonic_ns": 100,
            "encoded_utc_ns": 200, "sender_age_ns": 0}


class MemorySocket:
    def __init__(self, incoming=b"", chunk=3):
        self.incoming = bytearray(incoming)
        self.sent = bytearray()
        self.chunk = chunk
        self.timeouts = []

    def settimeout(self, value):
        self.timeouts.append(value)

    def setsockopt(self, *args):
        pass

    def recv(self, count):
        count = min(count, self.chunk, len(self.incoming))
        value = bytes(self.incoming[:count])
        del self.incoming[:count]
        return value

    def send(self, data):
        count = min(len(data), self.chunk)
        self.sent.extend(data[:count])
        return count


class ProtocolTests(unittest.TestCase):
    def test_partial_and_contiguous_frames(self):
        data = wire.pack_frame(header(4), JPEG) + wire.pack_frame(header(5), JPEG)
        sock = MemorySocket(data, chunk=1)
        first, image = wire.recv_frame(sock)
        second, _ = wire.recv_frame(sock)
        self.assertEqual((first["frame_id"], second["frame_id"], image), (4, 5, JPEG))

    def test_partial_eof_and_deadline(self):
        data = wire.pack_frame(header(), JPEG)
        with self.assertRaises(EOFError):
            wire.recv_frame(MemorySocket(data[:-1]))
        with self.assertRaises(TimeoutError):
            wire.recv_exact(MemorySocket(b"x"), 1, time.monotonic() - 1)

    def test_reject_magic_header_length_json_and_payload_length(self):
        samples = [wire.PREFIX.pack(b"BAD!", 1, 1), wire.PREFIX.pack(wire.MAGIC, 9, 1),
                   wire.PREFIX.pack(wire.MAGIC, 1, wire.MAX_HEADER + 1),
                   wire.PREFIX.pack(wire.MAGIC, 1, 1) + b"{"]
        for data in samples:
            with self.subTest(data=data), self.assertRaises(wire.ProtocolError):
                wire.recv_frame(MemorySocket(data))
        bad = header()
        bad["jpeg_bytes"] = wire.MAX_JPEG + 1
        with self.assertRaises(wire.ProtocolError):
            wire.pack_frame(bad, JPEG)
        with self.assertRaises(wire.ProtocolError):
            wire.pack_frame(header(), JPEG[:-1])

    def test_invalid_required_fields_and_optional_settings(self):
        for field, value in (("frame_id", True), ("width", 1), ("session_id", "bad"),
                             ("encoded_monotonic_ns", -1), ("target_fps", float("nan")),
                             ("jpeg_quality", 100)):
            value_header = header()
            value_header[field] = value
            with self.subTest(field=field), self.assertRaises(wire.ProtocolError):
                wire.validate_header(value_header)


class CameraTests(unittest.TestCase):
    def test_latest_slot_replaces_old_frame_and_is_not_capture_time(self):
        latest = pi_stream.LatestJPEG()
        with patch.object(pi_stream.time, "monotonic_ns", return_value=123), \
             patch.object(pi_stream.time, "time_ns", return_value=456):
            latest.write(JPEG)
            latest.write(JPEG + b"invalid")
        self.assertEqual(latest.frame.encoded_monotonic_ns, 123)
        self.assertEqual(latest.frame.encoded_utc_ns, 456)
        self.assertEqual(latest.completed, 1)
        self.assertIn("invalid", latest.failure)

    def test_latest_slot_no_duplicates_stale_frame_and_watchdog(self):
        latest = pi_stream.LatestJPEG()
        latest.write(JPEG)
        latest.write(JPEG)
        self.assertEqual(latest.frame.frame_id, 1)
        frame = latest.wait_after(0, time.monotonic() + 1, threading.Event())
        self.assertEqual(frame.frame_id, 1)
        with self.assertRaises(TimeoutError):
            latest.wait_after(1, time.monotonic() - 1, threading.Event())
        with patch.object(pi_stream.time, "monotonic_ns", return_value=frame.encoded_monotonic_ns + 2_000_000_000):
            with self.assertRaises(TimeoutError):
                latest.wait_after(-1, time.monotonic() - 1, threading.Event())
        with patch.object(pi_stream.time, "monotonic", return_value=frame.encoded_monotonic_ns / 1e9 + 6):
            with self.assertRaises(RuntimeError):
                latest.check_health()

    def test_next_requests_fresh_frames_and_new_connection_gets_new_session(self):
        class Latest:
            def __init__(self):
                self.frames = deque([pi_stream.Frame(JPEG, 8, 100, 200),
                                     pi_stream.Frame(JPEG, 9, 101, 201)])
                self.previous = []

            def check_health(self):
                pass

            def wait_after(self, frame_id, deadline, stop):
                self.previous.append(frame_id)
                return self.frames.popleft()

        sessions = []
        for _ in range(2):
            latest = Latest()
            sock = MemorySocket(b"NEXTNEXT", chunk=2)
            with self.assertRaises(EOFError):
                pi_stream.serve_client(sock, latest, threading.Event(), 640, 480,
                                       capture_settings={"target_fps": 10, "jpeg_quality": 75})
            decoded = MemorySocket(sock.sent)
            first, _ = wire.recv_frame(decoded)
            second, _ = wire.recv_frame(decoded)
            self.assertEqual((first["frame_id"], second["frame_id"]), (8, 9))
            self.assertEqual(latest.previous, [-1, 8])
            self.assertEqual(first["session_id"], second["session_id"])
            self.assertEqual(first["target_fps"], 10)
            sessions.append(first["session_id"])
        self.assertNotEqual(*sessions)

    def test_invalid_request_and_stop_during_send(self):
        latest = pi_stream.LatestJPEG()
        latest.write(JPEG)
        with self.assertRaises(wire.ProtocolError):
            pi_stream.serve_client(MemorySocket(b"WRNG"), latest, threading.Event(), 640, 480)
        stop = threading.Event()
        stop.set()
        with self.assertRaises(InterruptedError):
            pi_stream.send_until(MemorySocket(), JPEG, time.monotonic() + 1, stop)

    def test_encoder_queue_bound_failure_drain_and_request_release(self):
        class Encoder:
            def __init__(self, **options):
                self.options = options
                self.output = True

            def _timestamp(self, request):
                return 1

            def encode_func(self, request, stream):
                raise ValueError("synthetic encode failure")

        class Request:
            released = False

            def release(self):
                self.released = True

        class FailedTask:
            def result(self):
                raise ValueError("synthetic future failure")

        latest = pi_stream.LatestJPEG()
        encoder = pi_stream.bounded_jpeg_encoder(Encoder, latest, 75)
        self.assertEqual(encoder.tasks.maxsize, 4)
        request = Request()
        with self.assertRaises(ValueError):
            encoder.do_encode(request, "main")
        self.assertTrue(request.released)
        encoder.tasks.put(FailedTask())
        encoder.tasks.put(None)
        encoder.output_thread()
        self.assertIn("synthetic future failure", latest.failure)
        self.assertTrue(encoder.tasks.empty())

    def test_camera_options_defaults_and_validation(self):
        args = pi_stream.parse_args([])
        self.assertEqual((args.width, args.height, args.fps, args.quality, args.port),
                         (640, 480, 10, 75, 8765))
        for option, value in (("--fps", "nan"), ("--quality", "96"), ("--port", "0")):
            with self.subTest(option=option), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                pi_stream.parse_args([option, value])


if __name__ == "__main__":
    unittest.main()
