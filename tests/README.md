# 장비 없이 재현하기

[프로젝트 홈](../README.md) · [검증 결과](../docs/validation.md) · [자료 해석](../evidence/README.md)

모든 예시는 저장소 루트에서 실행한다. PC만 확인할 때는 Python 3.12, 최종 Uno HEX까지 실행할 때는 Node.js 24와 AVR8js 0.21.1을 사용했다. 실물 드라이버, SSH, Pi 연결은 필요하지 않다.

## 1. 표준 라이브러리만 사용

```bash
python run.py --help
python run.py evidence
python run.py simulate --case ㅏ
python run.py simulate --case ㅜ
python run.py test --suite navigation
python run.py test --suite pi
python run.py test --suite evidence
python uno/build_firmware.py --check-settings
```

[빠른 예제](integration/simulate.py)는 합성 거리 표본과 이상적으로 끝나는 이동 결과를 PC에 보낸다. 반대편에 진입한 뒤 다시 탐색하는 단계까지 보는 예제다. 아래 가상 보드의 완주 시험과 결과 거리가 다를 수 있다.

## 2. 실제 펌웨어 바이트를 가상 Uno에서 실행

```bash
npm ci --prefix tests/avr --ignore-scripts
python tests/avr/run_tests.py --firmware-only
python run.py simulate --full --case ㅜ --right-depth-mm 1200
python run.py replay-avr
```

- [가상 보드](avr/avr_board.cjs)는 [기준 HEX](fixtures/uno/ressucue.ino.hex)를 읽는다. [펌웨어 시험](avr/firmware_test.cjs)은 UART 메시지와 센서 입력을 넣고 출력 방향, 정지·재개, 중복 방지 등을 검사한다.
- [통합 실행기](integration/avr_link.py)는 PC와 Pi의 실제 중계 코드를 사용하고 USB와 TCP 입출력을 메모리로 대체한다. [가상 통로](integration/avr_peer.cjs)는 벽 선분에 쏜 광선으로 Echo 폭을 만들고 출력 방향으로 바퀴를 이동시킨다. 실제 마찰, 속도 곡선, 관성, 반사의 확률 분포까지 모사하지 않는다.
- [9조건 재실행](integration/replay_avr.py)은 설정과 HEX 지문을 확인하고 시험을 다시 돌린다. `evidence/simulation.json`의 명령 목록을 PC 경로로 넣지 않는다. 각 실행 뒤에 고유 명령 순서와 양쪽 출력 0, 드라이버 비활성화를 확인한다.
- `avr8js`를 따로 설치했다면 `--avr8js` 뒤에 해당 패키지 폴더를 줄 수 있다.

[Arduino CLI 준비](../uno/README.md)까지 마치면 새 빌드를 만들고 정수 경계용 별도 스케치도 검사할 수 있다.

```bash
python uno/build_firmware.py
python tests/avr/run_tests.py
```

기본 실행은 `uno_build/`의 새 파일로 기준 HEX를 교체하지 않는다. 펌웨어를 바꿨다면 새 빌드 지문과 [검사 대상](fixtures/uno/memory_report.json)을 먼저 대조한다.

## 3. 관제 화면과 영상

```bash
python -m pip install -r requirements.txt
python run.py test
python run.py preview
```

전체 시험에는 Tk 창을 열 수 있는 환경이 필요하다. `python run.py test --headless`는 창을 여는 항목을 건너뛴다. `--suite console` 또는 `--suite integration`으로 범위를 좁힐 수 있다. Linux에서 창을 열지 않아도 Python에 Tk 모듈이 필요할 수 있다.

```bash
python -m pip install -r requirements-yolo.txt
python run.py check-yolo
python run.py check-video
```

[영상 시험](integration/vision_loopback.py)은 PC 내부에서 JPEG 송신, 수신, CPU 추론, 결과 프레임과 핀을 연결한다. 별도의 훈련 사진을 자동으로 다운로드하지 않는다. [모델 안내](../models/yolo-final/README.md)에 본인 사진을 넣는 방법이 있다.

[GitHub Actions](../.github/workflows/verify.yml)는 표준 라이브러리 시험, 설정 대조, 기준 HEX와 9개 통합 조건을 실행한다. GUI, 재컴파일, 실제 YOLO와 물리 장치는 이 자동 검사 범위에서 제외했다.
