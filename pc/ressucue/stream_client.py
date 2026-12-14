"""Pi가 보낸 JPEG를 복원하고 가장 최근 영상 한 장만 읽기 전용으로 보관한다.

연결 세대와 세션을 구분한다. 다른 컴퓨터의 단조 시각끼리 뺄셈하지 않는다."""

import io
import ipaddress
import socket
import threading
import time
from dataclasses import dataclass
from datetime import datetime, timezone

import cv2
import numpy as np
from PIL import Image

from .stream_protocol import REQUEST, ProtocolError, close_socket, recv_frame


@dataclass(frozen=True)
class Frame:
    """한 장의 영상과 PC 수신 시각. 재연결 전후의 영상을 구분하도록 연결 회차도 식별자에 포함한다."""

    header: dict
    bgr: np.ndarray
    epoch: int
    received_mono: float
    age_at_receive: float
    received_utc: str

    @property
    def key(self):
        return self.epoch, self.header["session_id"], self.header["frame_id"]

    def age(self):
        # 먼저 PC 내부의 두 시각으로 경과 시간만 구한다. 큰 시각에 짧은
        # 수신 지연을 먼저 더하면 반올림 때문에 경계값이 줄어들 수 있다.
        return self.age_at_receive + (time.monotonic() - self.received_mono)

    def selection_metadata(self):
        metadata = dict(self.header)
        metadata.update(
            connection_epoch=self.epoch,
            received_utc=self.received_utc,
            selected_utc=datetime.now(timezone.utc).isoformat(),
            freshness_age_seconds=self.age(),
            timestamp_event="Complete JPEG delivered to Pi application output callback; not exposure",
            color_order="BGR",
            source="Pi JPEG/TCP v1",
        )
        return metadata

    def snapshot(self):
        return self.bgr.copy(), self.selection_metadata()


def decode_frame(header, jpeg):
    # 디코딩할 메모리를 잡기 전에 실제 파일 형식과 JPEG 크기를 검사한다.
    """헤더의 크기와 JPEG의 실제 크기를 대조하고 BGR 배열로 복원한다."""
    if not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
        raise ProtocolError("Incomplete JPEG markers")
    try:
        with Image.open(io.BytesIO(jpeg)) as image:
            if image.format != "JPEG" or image.size != (header["width"], header["height"]):
                raise ProtocolError("JPEG dimensions/format mismatch")
            image.load()  # 일부가 잘린 영상도 읽는 디코더에 넘기기 전에 파일이 온전한지 확인한다.
        raw = cv2.imdecode(
            np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION
        )
    except (OSError, ValueError, cv2.error, Image.DecompressionBombError) as exc:
        raise ProtocolError(f"Cannot decode JPEG: {exc}") from exc
    if raw is None or raw.shape != (header["height"], header["width"], 3):
        raise ProtocolError("Decoded image dimensions mismatch")
    raw.setflags(write=False)
    return raw


class StreamClient:
    """수신과 화면 표시의 속도가 달라도 최신 프레임 한 장만 공유한다."""

    def __init__(self, host, port=8765, timeout=2.0, retry=1.0, stale=1.5):
        # 종료할 때 주소 변환을 오래 기다리지 않도록 숫자로 된 IPv4 주소를 사용한다.
        self.host, self.port = str(ipaddress.IPv4Address(host)), port
        self.timeout, self.retry, self.stale = timeout, retry, stale
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.sock = None
        self.thread = None
        self.latest = None
        self.epoch = 0
        self.state, self.detail = "disconnected", "연결 안 됨"
        self.received = self.overwritten = self.source_skipped = self.reconnects = 0
        self.consumed_key = None
        self.jpeg_bytes_received = 0
        self.last_receive_seconds = self.last_decode_seconds = 0.0

    def start(self):
        self.thread = threading.Thread(target=self._run, name="stream-receiver", daemon=True)
        self.thread.start()

    def _status(self, state, detail, clear=False):
        with self.lock:
            self.state, self.detail = state, detail
            if clear:
                self.latest = None

    def read(self):
        with self.lock:
            frame = self.latest
            if frame:
                self.consumed_key = frame.key
            return frame, self.state, self.detail, self.epoch

    def is_current(self, frame):
        with self.lock:
            return bool(
                frame is not None
                and self.state == "streaming"
                and frame.epoch == self.epoch
                and frame.age() < self.stale
            )

    def stop(self):
        self.stop_event.set()
        with self.lock:
            sock = self.sock
            self.sock = None
        close_socket(sock)
        self._status("disconnected", "연결 해제", clear=True)

    def join(self, timeout=3):
        if self.thread:
            self.thread.join(timeout)

    def _run(self):
        """연결이 끊기면 이전 연결의 영상을 폐기하고 새 세션을 기다린다."""
        while not self.stop_event.is_set():
            with self.lock:
                self.epoch += 1
                epoch = self.epoch
            self._status("connecting", f"{self.host}:{self.port} 연결 중", clear=True)
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            with self.lock:
                self.sock = sock
            try:
                sock.settimeout(self.timeout)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
                sock.connect((self.host, self.port))
                sid, last_id = None, None
                while not self.stop_event.is_set():
                    started = time.monotonic()
                    started_perf = time.perf_counter()
                    sock.settimeout(self.timeout)
                    sock.sendall(REQUEST)
                    header, jpeg = recv_frame(sock, self.timeout - (time.monotonic() - started))
                    received_packet = time.perf_counter()
                    if sid is not None and (
                        header["session_id"] != sid or header["frame_id"] <= last_id
                    ):
                        raise ProtocolError("Session changed or frame ID did not increase")
                    raw = decode_frame(header, jpeg)
                    received = time.monotonic()
                    age = header["sender_age_ns"] / 1e9 + received - started
                    if age >= self.stale:
                        raise ProtocolError("프레임 수신 지연/정체: 연결을 새로 시도합니다")
                    frame = Frame(
                        header, raw, epoch, received, age, datetime.now(timezone.utc).isoformat()
                    )
                    with self.lock:
                        if self.stop_event.is_set():
                            break
                        if self.latest and self.latest.key != self.consumed_key:
                            self.overwritten += 1
                        if last_id is not None:
                            self.source_skipped += header["frame_id"] - last_id - 1
                        self.latest = frame
                        self.received += 1
                        self.jpeg_bytes_received += len(jpeg)
                        self.last_receive_seconds = received_packet - started_perf
                        self.last_decode_seconds = time.perf_counter() - received_packet
                        self.state, self.detail = "streaming", "수신 중"
                    sid, last_id = header["session_id"], header["frame_id"]
            except (OSError, EOFError, ValueError) as exc:
                if not self.stop_event.is_set():
                    self.reconnects += 1
                    self._status("retrying", f"연결 대기/자동 재연결: {exc}", clear=True)
            finally:
                close_socket(sock)
                with self.lock:
                    if self.sock is sock:
                        self.sock = None
            if self.stop_event.wait(self.retry):
                break
        self._status("disconnected", "연결 해제", clear=True)
