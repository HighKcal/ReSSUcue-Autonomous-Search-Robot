"""연결을 막지 않는 TCP 소켓과 프로그램이 직접 시작한 SSH 터널을 관리한다.

모듈을 불러오는 동안에는 장비에 접속하지 않는다. 타 프로그램의 터널은 임의로 사용하지 않는다."""

from __future__ import annotations

import errno
import ipaddress
import json
import math
import select
import socket
import subprocess
import time
from copy import deepcopy
from pathlib import Path


class NonblockingConnection:
    """연결 재시도와 송신 버퍼 크기를 제한한 비동기 TCP 연결 하나를 관리한다."""

    def __init__(self, host: str, port: int, *, connect_timeout=2.0, max_wire=8192):
        # 제어 스레드가 주소 변환을 기다리지 않도록 숫자 주소를 사용한다.
        # 기본 경로는 이 PC에서 SSH 터널로 전달하는 포트다.
        address = ipaddress.ip_address(host)
        self.endpoint = (str(address), int(port))
        self.family = socket.AF_INET6 if address.version == 6 else socket.AF_INET
        if not 1 <= self.endpoint[1] <= 65535:
            raise ValueError("control port must be in 1..65535")
        self.connect_timeout = float(connect_timeout)
        self.max_wire = int(max_wire)
        self.peer = None
        self.connected = False
        self.connecting = False
        self.deadline = 0.0
        self._wire = bytearray()

    def begin(self, now=None):
        """소켓 연결을 시작만 하고 즉시 반환한다. 완료 여부는 제어 루프에서 확인한다."""
        if self.peer is not None:
            return
        now = time.monotonic() if now is None else now
        peer = socket.socket(self.family, socket.SOCK_STREAM)
        peer.setblocking(False)
        try:
            code = peer.connect_ex(self.endpoint)
            allowed = {
                0,
                errno.EINPROGRESS,
                errno.EWOULDBLOCK,
                errno.EALREADY,
                getattr(errno, "WSAEWOULDBLOCK", 10035),
                10036,
                10037,
            }
            if code not in allowed:
                raise OSError(code, "control connection unavailable")
        except BaseException:
            peer.close()
            raise
        self.peer = peer
        self.connecting = code != 0
        self.connected = code == 0
        self.deadline = now + self.connect_timeout

    def finish_connect(self, now=None):
        """연결이 끝났는지만 확인하고 즉시 돌아가서 대기 중에도 정지 요청을 처리할 수 있게 한다."""
        if self.connected:
            return True
        if self.peer is None:
            return False
        now = time.monotonic() if now is None else now
        if now >= self.deadline:
            raise OSError("control connection timed out")
        _, writable, failed = select.select([], [self.peer], [self.peer], 0)
        if not writable and not failed:
            return False
        code = self.peer.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
        if code:
            raise OSError(code, "control connection unavailable")
        self.connecting, self.connected = False, True
        return True

    def queue(self, frames):
        data = b"".join(frames)
        if len(self._wire) + len(data) > self.max_wire:
            raise OSError("control transport backlog; reconnect and reconcile")
        self._wire.extend(data)

    def replace_for_stop(self):
        # 전송 중인 이동 명령을 정지 요청 뒤에 완성하면 안 된다. 먼저 줄을 끝내 불완전한
        # 내용을 버리게 한 뒤 검증값이 포함된 정지 명령 한 줄을 새로 보낸다.
        """덜 보낸 이동 명령을 버리고 개행으로 부분 프레임을 끝낸 뒤 STOP을 먼저 보낸다."""
        self._wire.clear()
        self._wire.extend(b"\n")

    @property
    def pending_bytes(self):
        return len(self._wire)

    def send_ready(self):
        if not self.connected or not self._wire:
            return
        try:
            sent = self.peer.send(self._wire)
        except BlockingIOError:
            return
        if sent == 0:
            raise OSError("control connection closed during send")
        del self._wire[:sent]

    def receive_ready(self):
        if not self.connected:
            return b""
        try:
            data = self.peer.recv(4096)
        except BlockingIOError:
            return b""
        if not data:
            raise OSError("control connection closed")
        return data

    def close(self):
        peer, self.peer = self.peer, None
        self.connected = self.connecting = False
        self._wire.clear()
        if peer is not None:
            peer.close()


class ManagedTunnel:
    """직접 시작한 SSH 터널의 수명만 관리한다. 사용 중인 포트를 기본값으로 인수하지 않는다."""

    def __init__(
        self, config: dict, project_root: Path, *, host="127.0.0.1", port=18831, clock=time.monotonic
    ):
        self.config = deepcopy(config)
        self.project_root = Path(project_root)
        self.host, self.port = host, int(port)
        self.process = None
        self._reused = False
        self._error = None
        self._started = False
        self._closed = False
        self._clock = clock
        self._retry_seconds = float(config.get("retry_seconds", 1.0))
        if not math.isfinite(self._retry_seconds) or self._retry_seconds <= 0:
            raise ValueError("SSH retry_seconds must be finite and positive")
        self._retry_seconds = max(0.05, self._retry_seconds)
        self._retry_at = 0.0
        self._attempts = 0
        self._termination_requested = False

    def _free_port(self):
        address = ipaddress.ip_address(self.host)
        if not address.is_loopback:
            raise ValueError("SSH forwarding must bind to a loopback address")
        family = socket.AF_INET6 if address.version == 6 else socket.AF_INET
        with socket.socket(family, socket.SOCK_STREAM) as probe:
            if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            try:
                probe.bind((self.host, self.port))
            except OSError:
                return False
        return True

    def _arguments(self):
        """키 파일 경로는 지역 설정에서 읽는다. 셸에 문자열을 넘기지 않고 인수 배열을 만든다."""
        path = Path(self.config.get("config_path", ".local/pi-remote.json"))
        if not path.is_absolute():
            path = self.project_root / path
        with path.open(encoding="utf-8-sig") as handle:
            remote = json.load(handle)
        target = remote.get("target", "")
        identity = remote.get("identity_file", "")
        if (
            not isinstance(target, str)
            or not target
            or target.startswith("-")
            or any(c.isspace() for c in target)
        ):
            raise ValueError("SSH target is missing or invalid")
        if not isinstance(identity, str) or not identity:
            raise ValueError("SSH identity_file is missing")
        key = Path(identity).expanduser()
        if not key.is_absolute():
            key = self.project_root / key
        if not key.is_file():
            raise ValueError("SSH identity file does not exist")
        remote_host = self.config.get("remote_host", "127.0.0.1")
        ipaddress.ip_address(remote_host)
        remote_port = int(self.config.get("remote_port", 18831))
        if not 1 <= remote_port <= 65535:
            raise ValueError("SSH remote port must be in 1..65535")
        # 인수를 직접 전달한다. 원격 명령을 실행하거나 서비스 설정을 바꾸지 않는다.
        args = [
            "ssh",
            "-N",
            "-T",
            "-i",
            str(key),
            "-o",
            "BatchMode=yes",
            "-o",
            "IdentitiesOnly=yes",
            "-o",
            "StrictHostKeyChecking=yes",
            "-o",
            "ExitOnForwardFailure=yes",
            "-o",
            "ConnectTimeout=5",
            "-o",
            "ServerAliveInterval=5",
            "-o",
            "ServerAliveCountMax=2",
        ]
        if self.config.get("known_hosts_file"):
            known = Path(self.config["known_hosts_file"]).expanduser()
            if not known.is_absolute():
                known = self.project_root / known
            args += ["-o", f"UserKnownHostsFile={known}"]
        local = f"[{self.host}]" if ":" in self.host else self.host
        remote_address = f"[{remote_host}]" if ":" in remote_host else remote_host
        args += ["-L", f"{local}:{self.port}:{remote_address}:{remote_port}", "--", target]
        return args

    def start(self):
        if self._closed or self._started or not self.config.get("enabled", False):
            return
        self._started = True
        self._attempt(self._clock())

    def _attempt(self, now):
        """현재 프로그램이 직접 시작한 SSH 터널만 관리한다."""
        self._attempts += 1
        self._retry_at = now + self._retry_seconds
        try:
            if not self._free_port():
                # 처음부터 지정한 기존 터널만 재사용한다. 직접 연 연결이 실패한 뒤 같은 포트에
                # 새로 나타난 프로그램을 기존 연결 상대로 간주하지 않는다.
                if self.config.get("reuse_existing", False) and self._attempts == 1:
                    self._reused = True
                    self._error = None
                    return
                self._error = "Local control port is occupied; close that tunnel or explicitly enable reuse_existing"
                return
            args = self._arguments()
            self.process = subprocess.Popen(
                args,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
            self._termination_requested = False
            self._error = None
        except (OSError, ValueError, TypeError, KeyError):
            # 로컬 설정, 키 경로, SSH가 돌려준 임의의 문구를 그대로 노출하지 않는다.
            self._error = (
                "SSH tunnel could not start; check port, local config, identity and known host"
            )

    def _observe_exit(self, now):
        code = self.process.poll() if self.process is not None else None
        if code is not None:
            self.process = None  # 직접 시작한 프로세스가 종료된 것만 확인했다.
            self._error = f"SSH tunnel exited ({code}); check connectivity and verified host key"
            self._retry_at = now + self._retry_seconds

    def maintain(self, now=None):
        """직접 연 터널이 끊기면 제어 루프를 멈추지 않고 다음 재시도 시각에 다시 연다.

        작업자가 살아 있을 때만 호출한다. 마지막 상태를 화면에 전달하는 과정에서
        이미 닫은 연결이 되살아나지 않도록 상태 조회는 SSH를 시작하지 않는다.
        """
        if self._closed or not self._started or not self.config.get("enabled", False):
            return
        now = self._clock() if now is None else now
        self._observe_exit(now)
        if not self._reused and self.process is None and now >= self._retry_at:
            self._attempt(now)

    def snapshot(self):
        now = self._clock()
        self._observe_exit(now)
        return {
            "enabled": bool(self.config.get("enabled", False)),
            "owned": not self._closed and self.process is not None,
            "reused": self._reused and not self._closed,
            "error": self._error,
            "closed": self._closed,
            "attempts": self._attempts,
            "retry_in_seconds": (
                max(0.0, self._retry_at - now) if self._error and not self._closed else None
            ),
        }

    def close(self):
        # 정지 명령의 전송 대기가 끝난 다음 호출한다. 재사용한 터널은 그대로 두며
        # 직접 연 터널도 종료 요청 뒤 이 자리에서 기다리지 않는다.
        self._closed = True
        if self.process is not None and self.process.poll() is None and not self._termination_requested:
            self._termination_requested = True
            try:
                self.process.terminate()
            except OSError:
                pass  # 이미 끝난 프로세스다. 다른 프로세스에 종료 신호를 보내지 않는다.
