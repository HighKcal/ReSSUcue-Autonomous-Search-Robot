# PC · 관제와 자율 탐색

[전체 구성](../README.md) · [설치와 연결](../docs/setup.md) · [시험](../tests/README.md)

저장소 루트의 `run.py`가 `pc/`를 패키지 검색 경로에 추가한다. GUI는 [gui.py](ressucue/mission_control/gui.py)에서 시작한다. 작업 디렉터리와 별개로 [project_paths.py](ressucue/project_paths.py)가 공통 설정과 모델을 찾는다.

| 명령 | 용도 |
|---|---|
| `python run.py preview` | 합성 지도와 센서 표본으로 미리보기 |
| `python run.py gui --demo` | 장비·카메라·추론 연결 없이 화면만 열기 |
| `python run.py gui --no-yolo` | 추론을 끄고 일반 관제 실행 |
| `python run.py gui` | 기본 YOLO 설정으로 일반 관제 실행 |

## 운전자 입력

Windows에서 키를 누른 상태를 독립적으로 확인한다. 수동과 자동은 같은 지도와 영상 연결을 공유한다. 진행 중 모드를 바꾸면 취소를 보내고 정지 확인 후 제어권을 넘긴다. 모드 선택과 출발을 구분했다.

| 키 | 수동 모드에서의 동작 |
|---|---|
| W / S | 누르는 동안 전진 / 후진. 키를 떼면 취소한다. |
| A / D | 한 번 누를 때 좌 / 우 90° 목표를 한 번 보낸다. |
| R | 화면에서 고른 쪽으로 10° 목표를 한 번 보낸다. 방향 선택만으로는 움직이지 않는다. |
| Esc / STOP | 두 모드에서 동작 취소. 이전 키 입력으로 다시 출발하지 않는다. |

각도는 엔코더 기반 목표다. 주소를 입력하는 동안에는 이동 키를 가로채지 않는다. 키 자동 반복, 상충하는 키, 포커스 이탈은 [manual_input.py](ressucue/mission_control/manual_input.py)와 [worker.py](ressucue/mission_control/worker.py)에서 처리한다.

## 실행 경로

- [Runner](ressucue/mission_control/core/runner.py)가 수신 결과와 탐색 단계를 연결한다. [Client](ressucue/mission_control/core/client.py)는 통신 단절과 명령 중복을, [Navigator](ressucue/mission_control/core/navigation.py)는 다음 출구와 이동 목표를 관리한다.
- [경로 계산](ressucue/mission_control/core/route.py)은 직각 통로에서 완료한 동작을 기준으로 복귀한다. [화면 지도](ressucue/mission_control/mapping.py)는 차체 계산각과 순이동으로 이동 경로와 벽 후보를 그린다. 화면 픽셀에서 다음 동작을 정하지 않는다.
- [영상](ressucue/mission_control/vision.py)은 실시간 표시와 [CPU 탐지 작업자](ressucue/yolo_worker.py)를 분리한다. [발견 핀](ressucue/mission_control/discovery.py)은 직진 중 확인한 목표에 대응하는 다음 180° 회전 시작 위치를 기록한다.
- 실행 기록은 기본 `outputs/` 하위 회차별 폴더에 남는다. `mission.sqlite3`에는 명령과 탐색·통신 상태가 있다. `--db`로 과거 기록을 조회해도 그것만으로 이전 주행을 실행할 권한이 생기지 않는다. 원시 기록과 영상은 Git에서 제외한다.
