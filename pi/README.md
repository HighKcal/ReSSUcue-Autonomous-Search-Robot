# Raspberry Pi 3B+ · 카메라와 USB 중계

[장치별 준비](../docs/setup.md) · [프로토콜](../docs/communication.md)

이 폴더만 Pi에 복사할 수 있다. 두 프로세스는 독립적이다. 카메라만 쓰면 `pi_stream.py`와 `stream_protocol.py` 두 파일로 충분하다. 길 찾기, AI 추론, 모터 PWM 계산은 Pi의 역할에 포함하지 않았다.

## 설치 상태 확인

```bash
python3 -c 'import picamera2, serial; print(picamera2.__file__, serial.__version__)'
ls -l /dev/serial/by-id/
```

기존 Pi에서 사용한 기록은 64비트 Debian 13 계열, Python 3.13.5, Picamera2 0.3.38-1이다. 새 Raspberry Pi OS에서 두 모듈이 없다면 시스템 Python용 `sudo apt install python3-picamera2 python3-serial`을 사용할 수 있다. 가상환경은 시스템의 카메라 모듈을 읽을 수 있어야 한다. [requirements.txt](requirements.txt)는 중계용 모듈만 지정한다.

## 실행

각각 다른 터미널에서 이 디렉터리를 열고 실행한다. 먼저 기존 서비스가 카메라나 Uno를 사용 중인지 확인한다.

```bash
python3 bridge.py --serial /dev/ttyACM0
```

예시 장치명은 연결 순서에 따라 달라진다. 가능하면 확인한 `/dev/serial/by-id/` 경로를 사용한다. [bridge.py](bridge.py)는 루프백 18831 포트와 USB 115200 baud 사이에서 바이트를 중계한다. 제어 포트를 외부에 직접 노출할 필요가 없다.

```bash
python3 pi_stream.py --width 640 --height 480 --fps 10 --quality 75
```

[pi_stream.py](pi_stream.py)의 영상 포트는 8765다. 기본 바인딩은 모든 인터페이스다. 신뢰한 내부망에서만 사용하고 특정 주소로 제한할 때는 `--bind`를 지정한다. 인코딩 대기열을 제한하기 위해 Picamera2의 내부 MultiEncoder 동작을 이용하므로 버전을 바꾸면 요청 해제·작업 대기열·종료를 다시 확인한다.

PC의 `python run.py camera`는 로컬 합성 영상 시험용이다. 실제 Pi 송신과 구분한다. 양쪽 [프레임 규격](stream_protocol.py)을 수정할 때는 [PC 사본](../pc/ressucue/stream_protocol.py)과 [독립 실행 시험](../tests/pi/test_standalone.py)도 함께 대조한다.
