"""Raspberry Pi 카메라가 만든 최신 JPEG 한 장을 요청마다 돌려준다.

카메라 패키지는 촬영을 시작할 때만 읽는다. 촬영과 전송 속도가 달라도
지난 영상이 쌓이지 않게 하고, 영상이나 프레임별 로그는 따로 저장하지 않는다.
"""

import argparse
import io
import json
import math
import queue
import signal
import socket
import sys
import threading
import time
import uuid
from dataclasses import dataclass

if __package__:
    from .stream_protocol import ProtocolError, pack_frame, recv_exact
else:  # Pi 폴더만 복사한 독립 실행도 지원한다.
    from stream_protocol import ProtocolError, pack_frame, recv_exact


MAX_JPEG_BYTES = 2_097_152
STALE_SECONDS = 1.5
RESPONSE_TIMEOUT = 2.0
NEXT_TIMEOUT = 5.0
CAMERA_WATCHDOG = 5.0
ENCODE_QUEUE_CAPACITY = 4


@dataclass(frozen=True)
class Frame:
    jpeg: bytes
    frame_id: int
    encoded_monotonic_ns: int
    encoded_utc_ns: int


class LatestJPEG(io.BufferedIOBase):
    """최신 JPEG 한 장만 보관한다. 인코더 콜백에서 네트워크를 기다리지 않는다."""

    def __init__(self):
        super().__init__()
        self.condition = threading.Condition()
        self.frame = None
        self.completed = 0
        self.published = 0
        self.failure = None
        self.started_at = time.monotonic()

    def fail(self, message):
        with self.condition:
            self.failure = message
            self.condition.notify_all()

    def write(self, jpeg):
        # 이 시각은 완성 JPEG가 애플리케이션 콜백에 도착한 시각이다.
        # 센서 노출·촬영 시작 시각으로 해석하지 않는다.
        mono, utc = time.monotonic_ns(), time.time_ns()
        if not (4 <= len(jpeg) <= MAX_JPEG_BYTES) or not (
            jpeg.startswith(b"\xff\xd8") and jpeg.endswith(b"\xff\xd9")
        ):
            self.fail("encoder produced an invalid or oversized JPEG")
            return len(jpeg)
        with self.condition:
            self.frame = Frame(bytes(jpeg), self.completed, mono, utc)
            self.completed += 1
            self.published += 1
            self.condition.notify_all()
        return len(jpeg)

    def check_health(self):
        with self.condition:
            if self.failure:
                raise RuntimeError(self.failure)
            last = (self.frame.encoded_monotonic_ns / 1e9 if self.frame
                    else self.started_at)
            if time.monotonic() - last > CAMERA_WATCHDOG:
                raise RuntimeError("no completed camera JPEG for 5 seconds")

    def wait_after(self, frame_id, deadline, stop):
        with self.condition:
            while not stop.is_set():
                if self.failure:
                    raise RuntimeError(self.failure)
                frame = self.frame
                if (frame is not None and frame.frame_id > frame_id
                        and time.monotonic_ns() - frame.encoded_monotonic_ns
                        <= int(STALE_SECONDS * 1e9)):
                    return frame
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("no fresh new JPEG before response deadline")
                self.condition.wait(min(remaining, 0.2))
        raise InterruptedError("server stopping")


def bounded_jpeg_encoder(encoder_class, output, quality):
    """Picamera2 0.3.38의 다중 인코더가 한꺼번에 맡는 영상 수를 제한한다.

    대기열에 네 장, 처리 중 한 장, 대기열 진입을 기다리는 한 장으로 최대 여섯 장이다.
    대기열이 가득 차면 빈자리가 생길 때까지 다음 영상을 기다리게 한다.
    라이브러리 내부 구조에 의존하므로 버전을 바꾸면 동작을 다시 확인한다.
    """
    class BoundedJpegEncoder(encoder_class):
        def __init__(self):
            super().__init__(q=quality, num_threads=2)
            self.tasks = queue.Queue(maxsize=ENCODE_QUEUE_CAPACITY)

        def do_encode(self, request, stream):
            # 압축에 실패해도 카메라가 다음 영상을 담을 수 있도록 사용한 버퍼를 반납한다.
            try:
                timestamp = self._timestamp(request)
                return self.encode_func(request, stream), timestamp
            finally:
                request.release()

        def output_thread(self):
            while True:
                task = self.tasks.get()
                if task is None:
                    return
                try:
                    buffer, timestamp = task.result()
                    if self.output:
                        self.outputframe(buffer, timestamp=timestamp)
                except Exception as exc:
                    # 실패한 뒤에도 대기열을 비워 종료 신호가 처리되도록 한다.
                    # 메인 루프가 실패를 확인해 정상 정리 절차로 종료한다.
                    output.fail("JPEG encoder/output failed: " + str(exc))

    return BoundedJpegEncoder()


class CameraSource:
    """카메라와 JPEG 인코더를 함께 관리하고 종료할 때 남은 작업까지 회수한다."""
    def __init__(self, output, width, height, fps, quality):
        self.output = output
        self.width, self.height = width, height
        self.fps, self.quality = fps, quality
        self.camera = None
        self.encoder = None

    def start(self):
        try:
            from picamera2 import Picamera2
            from picamera2.encoders import JpegEncoder
            from picamera2.outputs import FileOutput
        except ImportError as exc:
            raise RuntimeError("Picamera2/libcamera unavailable; use the Pi OS apt "
                               "python3-picamera2 package and system Python") from exc

        self.camera = Picamera2()
        config = self.camera.create_video_configuration(
            main={"size": (self.width, self.height), "format": "RGB888"},
            controls={"FrameRate": self.fps}, buffer_count=4,
        )
        self.camera.configure(config)
        camera_config = self.camera.camera_configuration()
        print("camera configuration: " + json.dumps({
            key: str(camera_config.get(key)) for key in ("main", "raw", "sensor", "controls")
        }), flush=True)
        # 현재 카메라의 첫 메타데이터만 읽는다. 촬영 중 다른 카메라를 열지 않는다.
        def first_metadata(request):
            metadata = request.get_metadata()
            print("camera first metadata: " + json.dumps({
                key: metadata.get(key) for key in ("ScalerCrop", "ExposureTime", "AnalogueGain", "FrameDuration", "LensPosition")
            }, default=str), flush=True)
            self.camera.post_callback = None
        self.camera.post_callback = first_metadata
        actual = self.camera.camera_configuration()["main"]["size"]
        if tuple(actual) != (self.width, self.height):
            raise RuntimeError("camera changed requested dimensions to " + str(actual))
        self.encoder = bounded_jpeg_encoder(JpegEncoder, self.output, self.quality)
        self.camera.start_recording(self.encoder, FileOutput(self.output))

    def close(self):
        try:
            if self.camera is not None:
                try:
                    self.camera.stop_recording()
                except Exception as exc:
                    print("camera stop: " + str(exc), file=sys.stderr, flush=True)
                finally:
                    self.camera.close()
        finally:
            if self.encoder is not None:
                # 영상 출력 스레드와 별개로 인코더가 만든 작업 스레드 둘도 종료한다.
                self.encoder.threads.shutdown(wait=True)


def send_until(sock, data, deadline, stop):
    view = memoryview(data)
    while view and not stop.is_set():
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("response deadline exceeded")
        sock.settimeout(remaining)
        sent = sock.send(view)
        if not sent:
            raise ConnectionError("connection closed while sending")
        view = view[sent:]
    if stop.is_set():
        raise InterruptedError("server stopping")


def serve_client(sock, latest, stop, width, height, on_sent=None, capture_settings=None):
    """접속마다 새 세션을 만들어 한 PC에 응답한다. NEXT마다 새 최신 프레임만 보낸다."""
    session_id = uuid.uuid4().hex
    previous_id = -1
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65_536)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65_536)
    while not stop.is_set():
        latest.check_health()
        request = recv_exact(sock, 4, time.monotonic() + NEXT_TIMEOUT)
        if request != b"NEXT":
            raise ProtocolError("expected NEXT request")
        deadline = time.monotonic() + RESPONSE_TIMEOUT
        frame = latest.wait_after(previous_id, deadline, stop)
        header = {
            "session_id": session_id, "frame_id": frame.frame_id,
            "width": width, "height": height, "jpeg_bytes": len(frame.jpeg),
            "encoded_monotonic_ns": frame.encoded_monotonic_ns,
            "encoded_utc_ns": frame.encoded_utc_ns,
            "sender_age_ns": max(0, time.monotonic_ns() - frame.encoded_monotonic_ns),
        }
        if capture_settings:
            header.update(capture_settings)
        send_until(sock, pack_frame(header, frame.jpeg), deadline, stop)
        previous_id = frame.frame_id
        if on_sent is not None:
            on_sent(len(frame.jpeg))


class Metrics:
    """구간별 촬영 처리량과 실제 전송량을 따로 기록해 어느 단계가 밀리는지 확인한다."""
    def __init__(self, latest):
        self.latest = latest
        self.sent = 0
        self.connections = 0
        self.last_report = time.monotonic()
        self.last_cpu = time.process_time()
        self.last_sent = self.last_callbacks = self.jpeg_bytes = self.last_bytes = 0

    def sent_frame(self, jpeg_bytes=0):
        self.sent += 1
        self.jpeg_bytes += jpeg_bytes
        self.report()

    def report(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_report < 5:
            return
        elapsed = now - self.last_report
        cpu = time.process_time()
        rss = "unavailable"
        try:
            with open("/proc/self/status", encoding="ascii") as status:
                for line in status:
                    if line.startswith("VmRSS:"):
                        rss = "%.1fMiB" % (int(line.split()[1]) / 1024)
                        break
        except OSError:
            pass
        with self.latest.condition:
            completed, published = self.latest.completed, self.latest.published
        print("stats callbacks=%d published=%d sent=%d connections=%d rss=%s" %
              (completed, published, self.sent, self.connections, rss), flush=True)
        temperature = None
        try:
            with open("/sys/class/thermal/thermal_zone0/temp", encoding="ascii") as sensor:
                temperature = int(sensor.read()) / 1000
        except (OSError, ValueError):
            pass
        print("metrics " + json.dumps({
            "seconds": round(elapsed, 3), "capture_fps": (completed-self.last_callbacks)/max(elapsed,1e-9),
            "sent_fps": (self.sent-self.last_sent)/max(elapsed,1e-9),
            "jpeg_bytes_per_second": (self.jpeg_bytes-self.last_bytes)/max(elapsed,1e-9),
            "cpu_percent_one_core": 100*(cpu-self.last_cpu)/max(elapsed,1e-9),
            "temperature_c": temperature, "rss": rss,
        }), flush=True)
        self.last_report, self.last_cpu = now, cpu
        self.last_callbacks, self.last_sent, self.last_bytes = completed, self.sent, self.jpeg_bytes


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=10)
    parser.add_argument("--quality", type=int, default=75)
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535:
        parser.error("port must be 1..65535")
    if not (16 <= args.width <= 1920 and 16 <= args.height <= 1920
            and args.width * args.height <= 2_073_600):
        parser.error("dimensions must be 16..1920 and at most 2073600 pixels")
    if not (math.isfinite(args.fps) and 1 <= args.fps <= 30):
        parser.error("fps must be finite and 1..30")
    if not 1 <= args.quality <= 95:
        parser.error("quality must be 1..95")
    return args


def main(argv=None, *, source_class=CameraSource, source_name="Pi camera"):
    """영상 공급원과 송신 연결을 시작하고 종료 시 양쪽 자원을 모두 정리한다."""
    args = parse_args(argv)
    stop = threading.Event()
    latest = LatestJPEG()
    source = source_class(latest, args.width, args.height, args.fps, args.quality)
    metrics = Metrics(latest)
    active = {"listener": None, "client": None}

    def request_stop(signum, frame):
        stop.set()
        # 부분 NEXT 수신이나 전송 대기도 종료 신호로 즉시 끊는다.
        for sock in tuple(active.values()):
            if sock is not None:
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                sock.close()
        with latest.condition:
            latest.condition.notify_all()

    old_handlers = {}
    for signum in (signal.SIGINT, signal.SIGTERM):
        old_handlers[signum] = signal.signal(signum, request_stop)
    result = 0
    try:
        source.start()
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
            active["listener"] = listener
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind((args.bind, args.port))
            listener.listen(1)
            listener.settimeout(0.5)
            print("%s JPEG server %s:%d %dx%d fps=%g quality=%d; "
                  "one latest slot, one client; Ctrl+C stops" %
                  (source_name, args.bind,
                   args.port, args.width, args.height, args.fps, args.quality),
                  flush=True)
            while not stop.is_set():
                latest.check_health()
                metrics.report()
                try:
                    client, address = listener.accept()
                except socket.timeout:
                    continue
                with client:
                    active["client"] = client
                    metrics.connections += 1
                    print("client connected: " + str(address), flush=True)
                    try:
                        serve_client(client, latest, stop, args.width, args.height,
                                     metrics.sent_frame,
                                     {"target_fps": args.fps, "jpeg_quality": args.quality})
                    except (OSError, EOFError, ProtocolError) as exc:
                        if not stop.is_set():
                            print("client disconnected: " + str(exc), flush=True)
                    finally:
                        active["client"] = None
    except (OSError, RuntimeError, ImportError) as exc:
        if not stop.is_set():
            print("ERROR: " + str(exc), file=sys.stderr, flush=True)
            result = 1
    finally:
        stop.set()
        try:
            source.close()
        except Exception as exc:
            print("ERROR during camera cleanup: " + str(exc), file=sys.stderr,
                  flush=True)
            result = 1
        latest.close()
        metrics.report(force=True)
        for signum, handler in old_handlers.items():
            signal.signal(signum, handler)
    return result


if __name__ == "__main__":
    sys.exit(main())
