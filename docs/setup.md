# 장치별 준비와 실행 순서

[ReSSUcue](../README.md) / [설계 문서](README.md) / 실행

장비가 없으면 [모의시험](../tests/README.md)만으로 탐색과 통신을 확인할 수 있다. 아래 실제 장치 경로는 운영자가 실행할 절차다. 공개 패키지를 만들면서 새로 실물에 업로드하거나 구동하지 않았다.

## 1. PC에서 먼저 화면과 추론 확인

프로젝트 루트에서 실행한다. 확인한 환경은 Windows 64비트 Python 3.12.10과 Tcl/Tk 8.6이다. 아래는 PowerShell 예시다.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe run.py preview
```

별도 카메라 없이 지도가 보이면 창을 닫는다. 목표 탐지까지 쓸 때만 CPU 패키지를 추가한다. 가중치 파일은 [모델 폴더](../models/yolo-final/README.md)에 있다.

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-yolo.txt
.\.venv\Scripts\python.exe run.py check-yolo
.\.venv\Scripts\python.exe run.py check-video
```

기본 검사용 검은 화면에서는 검출 0개가 정상이다. 기존 추론 환경이 있다면 `--yolo-python`으로 별도 인터프리터를 지정할 수 있다. 이후 명령의 `python`은 준비한 가상환경의 실행 파일을 뜻한다.

## 2. 차체와 Uno 확인

[Uno 핀과 빌드](../uno/README.md)를 따라 보드, 핀, 모터의 좌우 방향, 펌웨어를 맞춘다. [설정](../configs/README.md)에서 바퀴 환산값과 센서 위치를 실제 조립 상태와 대조한다. 회전 지점 계산에 사용한 전방 센서 위치 80 mm는 가정이다. 펌웨어가 같아도 다른 차체에 그대로 적용하면 회전 지점이 달라진다.

## 3. Pi에서 중계와 카메라 시작

[pi/](../pi/README.md) 폴더만 복사해도 실행할 수 있다. 다음은 Pi의 해당 디렉터리에서 각각 다른 터미널에 넣는 예다. USB 경로는 실제 연결된 Uno에 맞춘다.

```bash
python3 bridge.py --serial /dev/ttyACM0
```

```bash
python3 pi_stream.py
```

## 4. PC와 Pi 연결

```powershell
Copy-Item -LiteralPath .\configs\pi.example.json -Destination .\configs\pi.local.json -ErrorAction Stop
```

이미 개인 설정이 있다면 그 파일을 사용한다. `target`에 실제 `계정@Pi주소`, `identity_file`에 해당 PC에서 읽을 수 있는 SSH 키의 경로를 적는다. 키 내용은 넣지 않는다. PC가 Pi의 호스트 키를 확인했고 키 인증으로 접속할 수 있어야 한다. 카메라 기본 주소는 이 대상에서 가져온다.

```powershell
python run.py gui --no-yolo
```

추론 패키지를 설치했다면 `python run.py gui`로 연다. **연결 관리 → 연결**에서 제어와 영상을 독립적으로 확인한다. `--host`는 카메라 주소만 지정한다. 이미 제어 포워딩이 있으면 `--no-tunnel`과 준비된 제어 포트를 사용한다.

## 5. 실물 시험의 경계

- 최초 점검은 구동 전원을 분리하거나 바퀴가 차체를 이동시키지 못하게 고정한 상태에서 한다. 같은 부팅의 `UC3M/11`, 정지 출력 0/0, 전·좌·우 거리와 좌우 엔코더 대응을 확인한다.
- 손이 닿는 물리적 전원 차단 수단과 확보된 공간이 필요하다. 후방 센서가 없다. 전방 정지 기준은 센서 면에서의 측정값이고 제동 후 최종 간격은 별도다. 자동 전진 도중 통신을 끊는 방법을 비상정지로 사용하지 않는다.
- 자동 모드를 고르는 것만으로 출발하지 않는다. [수동 조작](../pc/README.md)과 STOP을 확인한 후 자동 시작을 별도로 선택한다. 다른 전원·바닥·배선에서 처음부터 전체 탐색을 반복하면 편차의 원인을 나누기 어렵다.

| 증상 | 먼저 확인할 것 |
|---|---|
| 카메라만 보임 | SSH 인증, PC 18841 포트 중복, Pi 18831 중계, USB 소유권과 판본 |
| 제어만 연결됨 | Pi 카메라 프로세스, 영상 주소, TCP 8765, 카메라 중복 사용 |
| 부팅 번호가 바뀜 | 전원·USB·재시작 이력 확인. 이전 명령 자동 실행 금지 |
| 직진은 되는데 분기에서 대기 | 정착 후 세 채널의 새 측정, 입구 연속 상승, 장착 위치와 경로 근거 확인 |
| 영상에 물체가 있으나 핀이 없음 | 탐지 클래스와 원본 프레임, 직진 중 확인 여부, 같은 접근의 180° 회전 시작 확인 |
