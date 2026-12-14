/*
 * 제출 engine.h를 AVR로 직접 컴파일하는 경계 시험.
 * 실제 Echo 경로는 firmware_test.cjs에서 별도로 검증한다.
 * 여기서는 ISR 지연과 거리 환산 오차를 섞지 않고 정확한 정수mm를 입력한다.
 */
#include <Arduino.h>
#include "engine.h"

static uint16_t checks = 0;
static bool failed = false;
static void check(bool ok, const __FlashStringHelper* message) {
  ++checks;
  if (!ok) { failed = true; Serial.print(F("FAIL,")); Serial.println(message); }
}
static void start(uc3::Engine& e, char mode, int32_t value) {
  e.begin(1, 1000, 0, 0);
  const uc3::Error result = mode == 'J' ? e.manualCommand(1, 1, mode, value, 2000) : e.command(1, 1, mode, value);
  check(result == uc3::ACCEPTED, F("admission"));
  for (uint32_t t = 1020; t <= 1400; t += 20) e.tick(t, 0, 0);
  check(e.phase == uc3::RUNNING && e.pwmLeft && e.pwmRight, F("started"));
}

void setup() {
  Serial.begin(115200);
  const char modes[] = {'W', 'D', 'J'};
  const int16_t values[] = {-1, 149, 150, 151};
  for (uint8_t m = 0; m < 3; ++m) for (uint8_t r = 0; r < 4; ++r) {
    uc3::Engine e;
    start(e, modes[m], modes[m] == 'W' ? 0 : modes[m] == 'J' ? 1 : 1000);
    e.range(0, 1, 1400, values[r]);
    const bool near = values[r] == 149 || values[r] == 150;
    check(near ? (e.reason == uc3::FRONT_WALL && !e.pwmLeft && !e.pwmRight) :
                 (e.reason == uc3::NONE && e.pwmLeft && e.pwmRight), F("exact149150151"));
  }
  // 1000ms 미만의 표본만 유효하다. 오래된 가까운 값이 새 명령을 막지 않는다.
  for (uint8_t m = 0; m < 3; ++m) for (uint8_t age = 0; age < 2; ++age) {
    uc3::Engine e;
    start(e, modes[m], modes[m] == 'W' ? 0 : modes[m] == 'J' ? 1 : 1000);
    e.range(0, 1, age ? 400 : 401, 150);
    check(age ? e.reason == uc3::NONE : e.reason == uc3::FRONT_WALL, F("fresh999stale1000"));
  }
  // 후진 D/A/J는 앞150mm에 멈추지 않는다. 좌우 거리도 전진 종료 조건이 아니다.
  const char reverseModes[] = {'D', 'A', 'J'};
  for (char mode : reverseModes) {
    uc3::Engine e; start(e, mode, mode == 'J' ? -1 : -1000);
    e.range(0, 1, 1400, 150);
    check(e.reason == uc3::NONE && e.pwmLeft < 0 && e.pwmRight < 0, F("reverseNotBlocked"));
  }
  for (uint8_t channel = 1; channel < 3; ++channel) {
    uc3::Engine e; start(e, 'D', 1000); e.range(channel, 1, 1400, 20);
    check(e.reason == uc3::NONE && e.pwmLeft > 0 && e.pwmRight > 0, F("sideNotFront"));
  }
  // 80mm 회전 보호와100mm 회복을 정확한 값으로 확인한다.
  const int16_t turnRanges[] = {80, 81};
  for (int16_t mm : turnRanges) {
    uc3::Engine e; start(e, 'T', 9000); e.range(1, 1, 1400, mm);
    check(mm == 80 ? e.phase == uc3::PAUSED : e.phase == uc3::RUNNING, F("turn80boundary"));
    if (mm == 80) {
      e.range(1, 2, 1401, 99); e.tick(1640, 0, 0);
      check(e.phase == uc3::PAUSED, F("turn99NoResume"));
      e.range(1, 3, 1640, 100); e.tick(1660, 0, 0);
      check(e.phase == uc3::PAUSED, F("turnOneSampleNoResume"));
      e.range(1, 4, 1660, 100); e.tick(1680, 0, 0);
      check(e.phase == uc3::RUNNING && e.pwmLeft && e.pwmRight, F("turnTwoFreshResume"));
    }
  }
  Serial.print(failed ? F("FAILED,") : F("PASS,")); Serial.println(checks);
}
void loop() {}
