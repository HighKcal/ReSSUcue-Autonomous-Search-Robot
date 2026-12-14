/*
 * 논리 좌/우 PWM을 기존 배선의 레지스터로 반영한다. cfg::mapping=12 유지.
 * 매 변경 전에 STBY를 끄고 PWM 핀을 정리한 뒤 새 출력을 걸어 순간 역출력을 피한다.
 * D5/D6(모터A), D9/D10(모터B), D11(STBY). Timer2는 센서/제어 시계에 사용한다.
 * 출력0은 드라이버 입력 해제이며 물리 제동거리0이나 모터 전원 차단을 뜻하지 않는다.
 */
#pragma once
#include <Arduino.h>
#include <util/atomic.h>
#include "settings_generated.h"
// 기존 통합 제어의 모터 핀 의미만 가져왔다. 예전 보호 판단은 이 모듈에 넣지 않는다.
namespace motor_io {
inline void offUnsafe() {
  PORTB &= ~_BV(PB3);
  TCCR0A &= ~(_BV(COM0A1) | _BV(COM0A0) | _BV(COM0B1) | _BV(COM0B0));
  TCCR1A &= ~(_BV(COM1A1) | _BV(COM1A0) | _BV(COM1B1) | _BV(COM1B0));
  PORTD &= ~(_BV(PD5) | _BV(PD6));
  PORTB &= ~(_BV(PB1) | _BV(PB2));
}
inline void begin() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    offUnsafe(); DDRD |= _BV(PD5) | _BV(PD6);
    DDRB |= _BV(PB1) | _BV(PB2) | _BV(PB3);
  }
}
inline void write(int16_t left, int16_t right) {
  if (cfg::mapping & 4) left = -left;
  if (cfg::mapping & 8) right = -right;
  const int16_t a = cfg::mapping & 1 ? right : left;
  const int16_t b = cfg::mapping & 1 ? left : right;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    // 비교 출력 연결을 바꾸기 전에 모터 드라이버를 비활성화한다. 일시정지·정지·후보정
    // 방향 반전 중 모터에 잠깐 반대 방향 조합이 걸리지 않게 한다.
    offUnsafe();
    if (a > 0) { OCR0B = a; TCCR0A |= _BV(COM0B1); }
    if (a < 0) { OCR0A = -a; TCCR0A |= _BV(COM0A1); }
    if (b > 0) { OCR1A = b; TCCR1A |= _BV(COM1A1); }
    if (b < 0) { OCR1B = -b; TCCR1A |= _BV(COM1B1); }
    if (a || b) PORTB |= _BV(PB3);
  }
}
} // 모터 출력 이름공간 끝
