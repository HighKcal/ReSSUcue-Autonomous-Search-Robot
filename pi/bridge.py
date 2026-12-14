"""Pi↔Uno 투명 중계. 명령을 해석하거나 주행·PWM·STOP을 생성하지 않는다.

TCP가 끊겨도 USB를 닫지 않는다. 자동 명령의 계속 실행과 수동 입력 만료
정지는 Uno가 담당한다. 이 모듈을 불러오는 것만으로 장치가 열리지 않는다.
"""

import argparse
import os
import select
import signal
import socket
import threading

MAX_BUFFER = 8192
IO_CHUNK = 4096


class RelaySession:
    """제어 PC 하나의 양방향 유계 버퍼. 다음 접속에 대기 명령을 넘기지 않는다."""

    def __init__(self, serial_port, peer, *, serial_write=None):
        self.serial = serial_port
        self.peer = peer
        self.serial_write = serial_write or serial_port.write
        self.peer.setblocking(False)
        self.to_serial = bytearray()
        self.to_peer = bytearray()
        self.closed = False

    def close(self):
        if not self.closed:
            self.closed = True
            self.to_serial.clear()
            self.to_peer.clear()
            self.peer.close()

    def step(self):
        """한 번씩만 읽고 쓴다. 일부 전송·일시적인 EAGAIN은 다음 차례에 잇는다."""
        if self.closed:
            return
        try:
            readable, writable, _ = select.select(
                [self.peer] if len(self.to_serial) < MAX_BUFFER else [],
                [self.peer] if self.to_peer else [], [], 0)
            if readable:
                data = self.peer.recv(min(IO_CHUNK, MAX_BUFFER - len(self.to_serial)))
                if not data:
                    self.close()
                    return
                self.to_serial.extend(data)
            if self.to_serial:
                try:
                    written = self.serial_write(self.to_serial)
                except BlockingIOError:
                    written = 0
                if written:
                    del self.to_serial[:written]
            data = self.serial.read(min(IO_CHUNK, max(1, self.serial.in_waiting)))
            if len(self.to_peer) + len(data) > MAX_BUFFER:
                # 느린 PC에 오래된 위치가 누적되면 접속을 닫는다. 재접속 후 Q로 조회한다.
                self.close()
                return
            self.to_peer.extend(data)
            if writable and self.to_peer:
                sent = self.peer.send(self.to_peer)
                if not sent:
                    self.close()
                    return
                del self.to_peer[:sent]
        except BlockingIOError:
            pass
        except (OSError, ValueError):
            self.close()


def make_listener(host, port):
    """USB보다 먼저 포트를 확보하여 중복 프로세스의 불필요한 Uno 재설정을 막는다."""
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((host, port))
        listener.listen(1)
        listener.setblocking(False)
        return listener
    except BaseException:
        listener.close()
        raise


def serve(serial_port, host="127.0.0.1", port=18831, *, running=lambda: True,
          listener=None, serial_write=None):
    """동시에 제어 PC 하나만 허용한다. USB 수명은 호출자가 소유한다."""
    owns_listener = listener is None
    listener = listener or make_listener(host, port)
    session = None
    try:
        while running():
            readable, _, _ = select.select([listener], [], [], 0.01)
            if readable:
                peer, _ = listener.accept()
                if session and not session.closed:
                    peer.close()  # 기존 제어권을 새 접속이 빼앗지 않는다.
                else:
                    session = RelaySession(serial_port, peer, serial_write=serial_write)
            if session and not session.closed:
                session.step()
            else:
                # 관측자가 없어도 Uno가 이미 받은 자동 동작은 계속된다.
                # 오래된 상태를 다음 PC에 재생하지 않도록 UART만 비운다.
                serial_port.read(min(IO_CHUNK, max(1, serial_port.in_waiting)))
    finally:
        if session:
            session.close()
        if owns_listener:
            listener.close()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", required=True, help="Uno USB 장치 경로(가능하면 /dev/serial/by-id/...)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--host", default="127.0.0.1", help="기본은 SSH 터널 전용 loopback")
    parser.add_argument("--port", type=int, default=18831)
    parser.add_argument("--retry-seconds", type=float, default=1.0)
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535 or args.baud <= 0:
        parser.error("port는 1..65535, baud는 양수여야 합니다")
    if not 0.05 <= args.retry_seconds <= 60:
        parser.error("retry-seconds는 0.05..60이어야 합니다")
    return args


def main(argv=None):
    """중계 서버를 먼저 연다. PC가 다시 접속해도 같은 직렬 연결을 유지해 Uno 재부팅을 줄인다."""
    args = parse_args(argv)
    import serial  # Pi에서 실행할 때만 pyserial이 필요하다.

    stopping = threading.Event()
    old_handlers = {}
    for signum in (signal.SIGINT, signal.SIGTERM):
        old_handlers[signum] = signal.signal(signum, lambda *_: stopping.set())
    try:
        # 이 포트가 이미 사용 중이면 USB를 열기 전에 실패한다.
        with make_listener(args.host, args.port) as listener:
            print(f"중계 대기 {args.host}:{args.port}, USB {args.serial}, {args.baud} baud", flush=True)
            while not stopping.is_set():
                try:
                    options = {"exclusive": True} if os.name == "posix" else {}
                    # 기존과 같은 DTR 설정에서 USB를 처음 열거나 다시 열면
                    # Uno가 재부팅될 수 있다. TCP만 다시 연결할 때는 이 구간으로 오지 않는다.
                    with serial.Serial(args.serial, args.baud, timeout=0,
                                       write_timeout=0, **options) as uart:
                        writer = uart.write
                        if os.name == "posix":
                            # 버퍼가 가득 찼을 때 직렬 통신 모듈이 내부에서 계속 재시도하지 않도록
                            # 한 차례에 한 번만 쓰기를 시도하고 바로 수신 처리로 돌아간다.
                            fd = uart.fileno()
                            os.set_blocking(fd, False)
                            writer = lambda data: os.write(fd, data)
                        serve(uart, running=lambda: not stopping.is_set(),
                              listener=listener, serial_write=writer)
                except (OSError, serial.SerialException) as exc:
                    print(f"USB 중계 오류; {args.retry_seconds:g}초 뒤 다시 열기: {exc}", flush=True)
                    stopping.wait(args.retry_seconds)
    except OSError as exc:
        print(f"중계 시작 실패: {exc}", flush=True)
        return 1
    finally:
        for signum, handler in old_handlers.items():
            signal.signal(signum, handler)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
