# Arduino Uno R3 · 한 동작을 끝까지 실행하기

[제어 알고리즘](../docs/motion.md) · [센서·통신](../docs/communication.md) · [장치 준비](../docs/setup.md)

대상은 ATmega328P, 16 MHz의 Uno R3이다. Pi에서 보낸 다음 목표 하나를 받아 센서 취득, 출력 조정, 정지와 정착, 보정 결과 보고를 담당한다. 지도나 탐색 스택은 PC에 둔다.

## 연결과 소스

| 부품 | Uno 핀 | 쓰임 |
|---|---|---|
| HC-020K 단일 채널 엔코더 2개 | D2, D3 | 좌우 상승 에지 누계 |
| HC-SR04 전방 | D4 / D7 | TRIG / ECHO, 전진 종료와 앞벽 위치 |
| HC-SR04 왼쪽 | D8 / D12 | TRIG / ECHO, 옆길 경계와 회전 근접 확인 |
| HC-SR04 오른쪽 | A0 / A1 | 디지털 TRIG / ECHO, 옆길 경계와 회전 근접 확인 |
| DRV8833와 DC 모터 2개 | D5·D6 / D9·D10 | A와 B 채널의 정·역회전 PWM |
| 드라이버 활성 | D11 | 출력 변경 전 비활성화하고 필요한 경우만 켬 |

LM2596으로 조정한 모터 전원과 보드 전원을 구분했다. 모터 전압을 바꾸면 같은 PWM에서 이동량과 관성도 달라진다. 최종 제어는 IMU와 ToF를 사용하지 않는다. `mapping = 12`는 이 차체 양쪽 모터의 부호 반전을 반영한다. 조립 상태가 달라지면 좌우 채널과 방향을 모두 확인한다.

| 파일 | 담당 |
|---|---|
| [ressucue.ino](ressucue/ressucue.ino) | 초기화, 시점이 맞는 센서 복사, 제어와 UART 작업 배분 |
| [sensing.h](ressucue/sensing.h) | 타이머·인터럽트, 거리 계산과 결측, 원시 엔코더 |
| [engine.h](ressucue/engine.h) | 명령 수락과 정지, 펄스 귀속, PWM 및 회전 잔차 |
| [motor_io.h](ressucue/motor_io.h) | 두 모터 출력의 방향과 활성 핀 |
| [codec.h](ressucue/codec.h) | 메시지 길이·검사값·숫자 범위 확인 |
| [boot_generation.h](ressucue/boot_generation.h) | EEPROM 마지막 144바이트를 16슬롯으로 사용해 부팅 번호 기록. 모순 시 이동 거절 |
| [settings_generated.h](ressucue/settings_generated.h) | JSON에서 생성한 정수 상수 |

## 빌드

저장소 루트에서 실행한다. 대조한 도구는 Arduino CLI 1.6.0, Arduino AVR Boards 1.8.6이다. 코어가 설치된 환경에서는 설치 명령을 건너뛴다.

```bash
arduino-cli core install arduino:avr@1.8.6
python uno/build_firmware.py --check-settings
python uno/build_firmware.py
```

[빌드 도구](build_firmware.py)는 기본 `uno_build/`에 HEX와 메모리 보고서를 쓴다. 컴파일만 수행하며 업로드하지 않는다. 설정만 갱신할 때는 `--settings-only`를 쓴다. Arduino IDE에서는 헤더를 먼저 갱신하고 `uno/ressucue/ressucue.ino`를 연다.

| 자원 | 최종 빌드 | 한도 |
|---|---:|---:|
| Flash | 28,170 B | 32,256 B |
| 정적 SRAM | 1,305 B | 2,048 B |

정적 배정 뒤의 743 B는 실행 중 스택도 써야 한다. AVR 모의에서 관측한 최소 여유는 285 B였다. 향후 필드를 추가한다면 긴 상태 문자열의 최대 길이와 스택을 함께 다시 시험해야 한다. [기준 빌드 지문](../tests/fixtures/uno/memory_report.json) · [실행 시험](../tests/README.md)
