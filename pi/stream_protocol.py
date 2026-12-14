"""카메라 요청 한 건과 JPEG 응답 한 건의 통신 규칙. 읽기 길이와 대기 시간을 제한한다."""

import json
import math
import re
import socket
import struct
import time

MAGIC = b"RSSC"
VERSION = 1
PREFIX = struct.Struct("!4sBI")
MAX_HEADER = 4096
MAX_JPEG = 2 * 1024 * 1024
MAX_PIXELS = 1920 * 1080
REQUEST = b"NEXT"


class ProtocolError(ValueError):
    pass


def validate_header(header):
    """잘못된 해상도, 프레임 번호, 시각, 본문 길이를 수신 직후에 걸러 낸다."""
    if not isinstance(header, dict):
        raise ProtocolError("Header must be an object")
    sid = header.get("session_id")
    if not isinstance(sid, str) or not re.fullmatch(r"[0-9a-f]{32}", sid):
        raise ProtocolError("Invalid session ID")
    for key in (
        "frame_id",
        "width",
        "height",
        "jpeg_bytes",
        "encoded_monotonic_ns",
        "encoded_utc_ns",
        "sender_age_ns",
    ):
        val = header.get(key)
        if type(val) is not int or val < 0 or val > 2**63 - 1:
            raise ProtocolError(f"Invalid {key}")
    w, h = header["width"], header["height"]
    if not (16 <= w <= 1920 and 16 <= h <= 1920 and w * h <= MAX_PIXELS):
        raise ProtocolError("Image dimensions exceed bounds")
    if not 4 <= header["jpeg_bytes"] <= MAX_JPEG:
        raise ProtocolError("JPEG length exceeds bounds")
    # 송신 설정은 이전 버전과 호환하기 위한 선택 항목이다. 실제 수신 속도는 따로 잰다.
    if "target_fps" in header:
        fps = header["target_fps"]
        if type(fps) not in (int, float) or not 1 <= fps <= 30 or not math.isfinite(fps):
            raise ProtocolError("Invalid target_fps")
    if "jpeg_quality" in header:
        quality = header["jpeg_quality"]
        if type(quality) is not int or not 1 <= quality <= 95:
            raise ProtocolError("Invalid jpeg_quality")
    return header


def pack_frame(header, jpeg):
    validate_header(header)
    if len(jpeg) != header["jpeg_bytes"]:
        raise ProtocolError("JPEG length mismatch")
    data = json.dumps(header, separators=(",", ":"), allow_nan=False).encode("utf-8")
    if not 1 <= len(data) <= MAX_HEADER:
        raise ProtocolError("Header length exceeds bounds")
    return PREFIX.pack(MAGIC, VERSION, len(data)) + data + jpeg


def recv_exact(sock, n, deadline):
    """TCP 수신 단위는 프레임 단위와 다르므로 필요한 바이트 수만큼 모은다."""
    chunks = bytearray()
    while len(chunks) < n:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("Frame deadline exceeded")
        sock.settimeout(remaining)
        part = sock.recv(n - len(chunks))
        if not part:
            raise EOFError("Connection closed during message")
        chunks.extend(part)
    return bytes(chunks)


def recv_frame(sock, timeout=2.0):
    """프레임의 식별자와 실제 JPEG를 한 묶음으로 읽는다."""
    deadline = time.monotonic() + timeout
    magic, version, length = PREFIX.unpack(recv_exact(sock, PREFIX.size, deadline))
    if magic != MAGIC or version != VERSION:
        raise ProtocolError("Unsupported stream magic/version")
    if not 1 <= length <= MAX_HEADER:
        raise ProtocolError("Header length exceeds bounds")
    try:
        header = json.loads(recv_exact(sock, length, deadline))
    except (UnicodeError, json.JSONDecodeError) as exc:
        raise ProtocolError("Invalid JSON header") from exc
    validate_header(header)
    return header, recv_exact(sock, header["jpeg_bytes"], deadline)


def close_socket(sock):
    if sock is not None:
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        sock.close()
