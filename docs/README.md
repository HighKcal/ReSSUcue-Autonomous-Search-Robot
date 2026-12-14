# ReSSUcue 기술 문서

[프로젝트 홈](../README.md) · [실행과 배선](setup.md) · [시험 명령](../tests/README.md)

| 궁금한 점 | 읽을 문서 |
|---|---|
| 초음파가 튈 때 출구를 판별하는 과정, 복귀 거리와 방향 계산 | [초음파에서 DFS까지](navigation.md) |
| 직진 중 쏠림, 한쪽 바퀴 되돌림, 회전 잔차 | [바퀴를 맞추는 세 순간](motion.md) |
| 네트워크 지연, 재부팅, 초음파와 엔코더 시점, 영상 적체 | [통신과 센서](communication.md) |
| 어느 숫자가 실차에서 나왔고 어디까지 재현했는지 | [검증과 한계](validation.md) · [공개 데이터 설명](../evidence/README.md) |
| 모델의 학습 데이터, 목표 핀의 의미 | [YOLO11n 모델](../models/yolo-final/README.md) |

코드를 따라가려면 [Uno의 거리 보고](../uno/ressucue/ressucue.ino)에서 시작해 [Pi 중계](../pi/bridge.py), [PC 수신](../pc/ressucue/mission_control/core/client.py), [관측과 탐색](../pc/ressucue/mission_control/core/navigation.py), [다음 명령 발행](../pc/ressucue/mission_control/core/runner.py), [바퀴 제어](../uno/ressucue/engine.h) 순으로 읽으면 한 번의 이동이 연결된다.
