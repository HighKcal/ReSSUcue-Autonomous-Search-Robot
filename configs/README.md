# 설정을 바꿀 때

[운동·탐색](motion.json) · [관제](mission_control.json) · [개인 접속 예시](pi.example.json)

| 기준 | 현재 값 | 적용 위치 |
|---|---|---|
| `motion.front_stop_mm` | 150 mm | Uno의 유효 전방 측정에 대한 전진 정지 기준 |
| `motion.turn_clearance_mm` | 80 mm | Uno가 회전 중 근접을 판단하는 기준 |
| `navigation.front_geometry.front_sensor_offset_mm` | 80 mm | PC가 앞벽 위치를 구할 때 쓰는 차축~전방 센서 면 거리. 가정값 |
| `navigation.sensor_offset_mm` | −20 mm | 측면 센서의 차축 기준 앞뒤 위치 |
| `motion.um_per_edge` / `navigation.mm_per_edge` | 9425 μm / 9.425 mm | Uno와 PC의 동일한 펄스 환산값 |
| `motion.track_mm` | 171 mm | 회전 추정의 좌우 바퀴 간격 |
| `navigation.entry_distance_mm` | 320 mm | 새 통로의 진입 목표 |
| `navigation.opening_rise_mm` | 100 mm | 직전 벽 대비 측면 거리 상승량 |

80 mm 두 항목은 의미가 다르다. 전방 센서 위치를 실측해 바꿔도 회전 보호 기준은 자동으로 바뀌지 않는다. 전진 정지 기준 150 mm도 최종 차체 여유 거리와 구분한다.

- `motion`을 바꾸면 루트에서 `python uno/build_firmware.py --settings-only`로 헤더를 만들고 펌웨어를 다시 컴파일한다. 보드에는 별도 적용이 필요하다. PC의 [설정 로더](../pc/ressucue/mission_control/config.py)가 거리 환산 단위와 초음파 우회 여부를 검사한다.
- `navigation`은 PC의 판단에, `transport`는 제어 통신에 쓰인다. `mission_control.json`에는 화면, 카메라와 모델, 수동 입력 유지 시간을 둔다. 같은 주행 설정을 GUI 쪽에서 중복 정의할 수 없다.
- `pi.local.json`은 개인 장비에서만 만든다. 예시의 대상과 SSH 키 경로는 각자 바꾼다. 이 파일은 Git에서 제외된다.
- 기준 시험은 최종 설정과 HEX에 묶였다. 값을 바꾼 빌드는 별도 출력 경로에서 비교하고 기준 파일을 덮어쓰지 않는다.
