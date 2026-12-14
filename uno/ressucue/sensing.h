/*
 * 센서 취득 전담. Timer2 1ms 인터럽트가 초음파 발사/만료를 진행한다.
 * 앞→좌→앞→우 순서이며 발사 간격을 지켜 센서끼리의 간섭을 줄인다.
 * Echo는 핀 변화 인터럽트, 양 바퀴는 INT0/INT1 상승 에지로 센다.
 * 무응답/잘못된 펄스는 INVALID/TIMEOUT이며 거리 -1로 전달한다.
 * 결측을 0mm 또는 열린 길이라고 만들지 않는다. 정지 판단은 engine.h가 맡는다.
 * 거리(mm)는 초음파 센서 기준이다. 차체 앞끝까지의 여유 거리와 같지 않다.
 * 초기 배선/핀·측정 알고리즘은 전시판 그대로이며 IMU/ToF는 사용하지 않는다.
 */
#ifndef RESSUCUE_INTEGRATED_SENSING_H
#define RESSUCUE_INTEGRATED_SENSING_H

#include <Arduino.h>
#include <avr/interrupt.h>

#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error "Integrated control requires Uno R3 / ATmega328P / 16 MHz"
#endif

// 주 스케치의 nowMsUnsafe() 정의 뒤에 한 번만 포함한다.
// Timer2는 주 스케치가 관리하며 주행 보호 판단보다 먼저 tickUnsafe()를 호출한다.
namespace sense {
enum RangeStatus : uint8_t { EMPTY = 0, OK = 1, TIMEOUT = 2, INVALID = 3 };
struct Range {
  // 발사시각·발사 순간 좌우 계수를 함께 보관한다. 나중에 응답이 도착한 위치와
  // 섞지 않는다. 수신시각은 마이크로초, 발사시각은 밀리초 단위다.
  uint32_t triggerMs, captureUs, left, right;
  uint16_t seq, widthUs;
  uint8_t status;
};
struct GuardRange {
  uint32_t triggerMs;
  uint16_t widthUs;
  uint8_t status;
};
// micros() 해상도는4μs다. 이 한 단위를 더해 양자화가 있어도 실제 초음파
// 발사 간격을71ms 이상으로 지킨다. 따라서1kHz주기에서는72번 기다릴 수 있다.
constexpr uint32_t GAP_US = 71004UL, DEADLINE_US = 30000UL;
constexpr uint16_t GAP_MS = 71, MIN_WIDTH_US = 114, MAX_WIDTH_US = 23326;
constexpr uint16_t FRESH_WINDOW_MS = 1000;
constexpr uint8_t ENCODER_IRQ_BUDGET = 8;

static volatile Range latest[3];
static volatile int16_t sideMm[2] = {-1, -1};
static volatile uint16_t remaining[3] = {};
static volatile uint32_t produced[3] = {};
static volatile uint32_t totals[2] = {}, encoderIrqs[2] = {};
static volatile uint8_t encoderBudget[2] = {}, overflow = 0;
static volatile uint32_t triggers = 0, acquisitions = 0, echoIrqs = 0;
static volatile bool initialized = false;
static volatile int8_t active = -1;
static volatile uint8_t phase = 0; // 1은 상승 에지 대기, 2는 하강 에지 대기다.
static volatile uint32_t triggerUs = 0, riseUs = 0, slotMs = 0, slotLeft = 0, slotRight = 0;
static uint32_t lastSlotMs = 0, lastSlotUs = 0;
static uint8_t nextSlot = 0;

// Unsafe이름 함수는 호출 전에 인터럽트를 막아야 한다. 복사는 짧게 끝내고
// 인터럽트를 막은 구간에서 상태 문자열 서식화까지 함께 하지 않는다.
inline void disableEchoUnsafe() {
  PCICR = 0;
  PCMSK0 = PCMSK1 = PCMSK2 = 0;
  PCIFR = _BV(PCIF0) | _BV(PCIF1) | _BV(PCIF2);
}

// widthUs*343/2000을 정확히 반올림한다.11239/65536근사는343/2000보다
// 작거나 같고16비트 폭 전 범위에서 차이는1mm 미만이다. 마지막 한 단계를
// 보정해 센서 취득 인터럽트에32비트 소프트웨어 나눗셈을 넣지 않는다.
inline uint16_t mm(uint16_t widthUs) {
  const uint16_t lower = (uint32_t(widthUs) * 11239UL + 32768) >> 16;
  return lower + (uint32_t(lower + 1) * 2000UL <= uint32_t(widthUs) * 343UL + 1000);
}

inline void publishUnsafe(uint8_t index, uint8_t status,
                          uint32_t captureUs, uint16_t widthUs = 0) {
  // 정상·결측·오류도 새 순번으로 공개한다. 과거 정상값을 새 표본처럼 재사용하지 않는다.
  latest[index].triggerMs = slotMs;
  latest[index].left = slotLeft; latest[index].right = slotRight;
  latest[index].captureUs = captureUs;
  latest[index].widthUs = widthUs;
  ++latest[index].seq;
  ++produced[index];
  latest[index].status = status;
  if (index) sideMm[index - 1] = status == OK ? int16_t(mm(widthUs)) : -1;
  const uint32_t age = (uint32_t)(nowMsUnsafe() - slotMs);
  remaining[index] = status == OK && age < FRESH_WINDOW_MS
      ? FRESH_WINDOW_MS - (uint16_t)age : 0;
  ++acquisitions;
  disableEchoUnsafe();
  active = -1;
  phase = 0;
}

inline bool echoHighUnsafe(uint8_t index) {
  if (index == 0) return PIND & _BV(PD7); // 전방 반사파 입력(D7)
  if (index == 1) return PINB & _BV(PB4); // 왼쪽 반사파 입력(D12)
  return PINC & _BV(PC1);                // 오른쪽 반사파 입력(A1)
}

// 세션을 바꾸면 이전 취득을 취소하고 공개한 모든 거리값을 무효로 만든다.
// 실제 발사 간격·수명 누적 계수·한 번 기록한 이상 표시는 초기화하지 않는다.
inline void resetUnsafe() {
  disableEchoUnsafe();
  active = -1;
  phase = 0;
  nextSlot = 0;
  sideMm[0] = sideMm[1] = -1;
  for (uint8_t i = 0; i != 3; ++i) {
    latest[i].triggerMs = latest[i].captureUs = 0;
    latest[i].seq = latest[i].widthUs = 0;
    latest[i].status = EMPTY;
    produced[i] = 0;
    remaining[i] = 0;
  }
}

inline void begin() {
  const uint8_t saved = SREG;
  cli();
  if (!initialized) {
    EIMSK &= ~(_BV(INT0) | _BV(INT1));
    disableEchoUnsafe();
    // 기존 엔코더 내부 풀업은 유지하며 반사파 입력에는 풀업을 걸지 않는다.
    PORTD = (PORTD & ~(_BV(PD4) | _BV(PD7))) | _BV(PD2) | _BV(PD3);
    PORTB &= ~(_BV(PB0) | _BV(PB4));
    PORTC &= ~(_BV(PC0) | _BV(PC1));
    DDRD = (DDRD | _BV(PD4)) & ~(_BV(PD7) | _BV(PD2) | _BV(PD3));
    DDRB = (DDRB | _BV(PB0)) & ~_BV(PB4);
    DDRC = (DDRC | _BV(PC0)) & ~_BV(PC1);
    EICRA = (EICRA & ~(_BV(ISC00) | _BV(ISC01) | _BV(ISC10) | _BV(ISC11)))
          | _BV(ISC00) | _BV(ISC01) | _BV(ISC10) | _BV(ISC11);
    resetUnsafe();
    lastSlotMs = nowMsUnsafe() - GAP_MS;
    lastSlotUs = micros() - GAP_US;
    EIFR = _BV(INTF0) | _BV(INTF1);
    initialized = true; // 인터럽트 처리 함수와 상승 에지 설정이 준비됐다.
    EIMSK |= _BV(INT0) | _BV(INT1);
  }
  SREG = saved;
}

inline void tickUnsafe(uint32_t nowMs, bool frontOnly) {
  if (!initialized) return;
  if (remaining[0]) --remaining[0];
  if (remaining[1]) --remaining[1];
  if (remaining[2]) --remaining[2];
  encoderBudget[0] = encoderBudget[1] = 0;
  // 초과 표시는 진단용이다. 엔코더 인터럽트는 계속 켜 둔다.
  const uint32_t nowUs = micros();
  if (active >= 0 && (uint32_t)(nowUs - triggerUs) >= DEADLINE_US) {
    publishUnsafe((uint8_t)active, TIMEOUT, nowUs);
  }
  if (active >= 0 || (uint32_t)(nowMs - lastSlotMs) < GAP_MS
      || (uint32_t)(nowUs - lastSlotUs) < GAP_US) return;

  // 시작부터 높은 신호를 거절한 경우에도 발사 간격을 지켜 빠른 재시도를 막는다.
  lastSlotMs = nowMs;
  lastSlotUs = nowUs;
  const uint8_t order[4] = {0, 1, 0, 2};
  const uint8_t index = frontOnly ? 0 : order[nextSlot];
  nextSlot = frontOnly ? 0 : (nextSlot + 1) & 3;
  slotMs = nowMs;
  slotLeft = totals[0]; slotRight = totals[1];
  if (echoHighUnsafe(index)) {
    publishUnsafe(index, INVALID, micros());
    return;
  }
  disableEchoUnsafe();
  active = index;
  phase = 1;
  triggerUs = micros();
  lastSlotUs = triggerUs;
  // 인터럽트 중첩을 끈 상태에서 포트로 직접12μs펄스를 내므로 길이에 상한이 있다.
  // 전경·UART진행과 독립시키기 위해 Timer2인터럽트 안에서 발사한다.
  if (index == 0) {
    PORTD |= _BV(PD4); delayMicroseconds(12); PORTD &= ~_BV(PD4);
  } else if (index == 1) {
    PORTB |= _BV(PB0); delayMicroseconds(12); PORTB &= ~_BV(PB0);
  } else {
    PORTC |= _BV(PC0); delayMicroseconds(12); PORTC &= ~_BV(PC0);
  }
  ++triggers;
  // 발사가 끝날 때 이미 높은 신호는 시간을 믿을 수 없다.
  // 뒤의 하강 에지를 새 반사파로 오인하지 않도록 무효로 처리한다.
  if (echoHighUnsafe(index)) {
    publishUnsafe(index, INVALID, micros());
    return;
  }
  PCIFR = _BV(PCIF0) | _BV(PCIF1) | _BV(PCIF2);
  if (index == 0) { PCMSK2 = _BV(PCINT23); PCICR = _BV(PCIE2); }
  else if (index == 1) { PCMSK0 = _BV(PCINT4); PCICR = _BV(PCIE0); }
  else { PCMSK1 = _BV(PCINT9); PCICR = _BV(PCIE1); }
}

inline void echoEdgeUnsafe(uint8_t index, bool high) {
  ++echoIrqs;
  if (active != (int8_t)index) return;
  const uint32_t captured = micros();
  const uint32_t elapsed = captured - triggerUs;
  if (elapsed >= DEADLINE_US) {
    publishUnsafe(index, INVALID, captured); // 무응답 만료가 아니라 너무 늦게 들어온 에지다.
  } else if (phase == 1 && high && elapsed > 0) {
    riseUs = captured;
    phase = 2;
  } else if (phase == 2 && !high) {
    const uint32_t width = captured - riseUs;
    const uint8_t status = width >= MIN_WIDTH_US && width <= MAX_WIDTH_US ? OK : INVALID;
    publishUnsafe(index, status, captured, (uint16_t)width);
  } else {
    publishUnsafe(index, INVALID, captured); // 순서가 틀리거나 겹치거나 반복된 에지다.
  }
}

inline void encoderEdgeUnsafe(uint8_t index) {
  // 모든 상승 펄스를 누적한다. 방향 판단은 이 함수가 아니라 실행기가 맡는다.
  ++encoderIrqs[index];
  ++totals[index];
  if (encoderBudget[index] < ENCODER_IRQ_BUDGET) ++encoderBudget[index];
  else overflow |= (uint8_t)(1U << index); // 진단만 기록하고 인터럽트를 막거나 정지시키지 않는다.
}

inline Range rangeUnsafe(uint8_t index) {
  Range result = {};
  if (index < 3) {
    result.triggerMs = latest[index].triggerMs;
    result.left = latest[index].left; result.right = latest[index].right;
    result.captureUs = latest[index].captureUs;
    result.seq = latest[index].seq;
    result.widthUs = latest[index].widthUs;
    result.status = latest[index].status;
  }
  return result;
}
// 보호 주기에는 발사시각·폭·유효상태만 필요하므로 수신시각·순번은 복사하지 않는다.
inline GuardRange guardRangeUnsafe(uint8_t index) {
  GuardRange result = {};
  if (index < 3) {
    result.triggerMs = latest[index].triggerMs;
    result.widthUs = latest[index].widthUs;
    result.status = latest[index].status;
  }
  return result;
}
inline uint32_t countUnsafe(uint8_t index) { return index < 2 ? totals[index] : 0; }
inline uint16_t remainingUnsafe(uint8_t index) { return index < 3 ? remaining[index] : 0; }
inline uint16_t widthUnsafe(uint8_t index) { return index < 3 ? latest[index].widthUs : 0; }
inline uint16_t seqUnsafe(uint8_t index) { return latest[index].seq; }
inline int16_t sideMmUnsafe(uint8_t side) { return sideMm[side]; }
inline uint8_t statusUnsafe(uint8_t index) { return latest[index].status; }
inline uint32_t producedUnsafe(uint8_t index) { return index < 3 ? produced[index] : 0; }
inline uint8_t overflowUnsafe() { return overflow; }
inline uint32_t triggerCountUnsafe() { return triggers; }
inline uint32_t acquisitionCountUnsafe() { return acquisitions; }
inline uint32_t echoIrqCountUnsafe() { return echoIrqs; }
inline uint32_t encoderIrqCountUnsafe(uint8_t index) { return index < 2 ? encoderIrqs[index] : 0; }
} // 센서 취득 이름공간 끝

ISR(PCINT2_vect) { sense::echoEdgeUnsafe(0, PIND & _BV(PD7)); }
ISR(PCINT0_vect) { sense::echoEdgeUnsafe(1, PINB & _BV(PB4)); }
ISR(PCINT1_vect) { sense::echoEdgeUnsafe(2, PINC & _BV(PC1)); }
ISR(INT0_vect) { sense::encoderEdgeUnsafe(0); }
ISR(INT1_vect) { sense::encoderEdgeUnsafe(1); }

#endif
