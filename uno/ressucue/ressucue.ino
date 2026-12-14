/*
 * ReSSUcue 센서 기반 Uno R3 펌웨어 · UC3M/11
 *
 * PC는 초음파 관측과 방문 기록을 보고 다음 이동 하나를 정한다. Pi는 명령과 영상을 중계한다.
 * Uno는 그 동작이 끝날 때까지 엔코더와 초음파를 읽어 모터 출력, 주행 보정과 정지를 맡는다.
 * 전시 UC3M/9의 실행 엔진을 유지하고, 우회됐던 초음파 입력을 다시 연결했다.
 * 최근에 측정한 유효한 전방 거리가 150mm 이하면 앞벽까지 전진(W), 거리 전진(D), 수동 전진(J)을 멈춘다.
 * 후진은 이 전방 조건으로 막지 않으며 회전은 기존 80mm 별도 보호를 따른다.
 *
 * 한 번의 loop: 원자적 센서 복사 → 이전 출력에 펄스 귀속 → 거리 판단 →
 * 20ms 제어 → 실제 핀 반영 → 제한량 UART 수신/송신 순이다.
 * 긴 출력문이나 초음파 pulseIn()으로 주행 제어를 기다리게 하지 않는다.
 * 부팅 직후 출력을 0으로 맞춘다. 부팅 번호와 명령 번호로 이전 명령의 중복 실행을 막는다.
 * 설정 원본은 configs/motion.json이다.
 * uno/build_firmware.py가 이 원본의 motion 항목으로 settings_generated.h를 만든다.
 */
#include <Arduino.h>
#include <util/atomic.h>
#include <stdio.h>
#include "engine.h"
#include "codec.h"
#include "motor_io.h"
#include "boot_generation.h"

volatile uint32_t uc3Millis = 0;
inline uint32_t nowMsUnsafe() { return uc3Millis; }
#include "sensing.h"
ISR(TIMER2_COMPA_vect) { ++uc3Millis; sense::tickUnsafe(uc3Millis, false); }

uc3::Engine engine;
uc3::Decoder decoder;
static sense::Range readings[3];
static uint16_t seenSeq[3];
static uint8_t rangePending = 0, errorPending = 0;
static uint32_t errorId = 0, lastTelemetry = 0, lastControl = 0;
static bool statusPending = true;
static bool capabilityPending = false;
// R32에는 중간 정렬 진단값도 포함하며 정수 최대 자릿수에서도290바이트 미만이다.
// 긴 전송 위치값을 써 극단적인 부호 있는 순펄스에서도 CRC를 온전히 보낸다.
static char tx[300];
static_assert(sizeof(tx) >= 290, "status must fit without truncation");
static uint16_t txLength = 0, txOffset = 0;
static int16_t committedLeft = 0, committedRight = 0;

static void commit() {
  if (engine.pwmLeft != committedLeft || engine.pwmRight != committedRight) {
    motor_io::write(engine.pwmLeft, engine.pwmRight);
    committedLeft = engine.pwmLeft; committedRight = engine.pwmRight;
  }
}
// 인터럽트를 잠깐 막아 시계/좌우 펄스/거리 세 개를 같은 시점에 복사한다.
static void snapshot(uint32_t& ms, uint32_t& l, uint32_t& r, uint8_t& flags) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    ms = nowMsUnsafe();
    l = sense::countUnsafe(cfg::mapping & 2 ? 1 : 0);
    r = sense::countUnsafe(cfg::mapping & 2 ? 0 : 1);
    flags = sense::overflowUnsafe();
    for (uint8_t i = 0; i < 3; ++i) readings[i] = sense::rangeUnsafe(i);
  }
}
static const char* errorName(uint8_t e) {
  switch (e) {
    case uc3::WRONG_BOOT: return "WRONG_BOOT";
    case uc3::BOOT_UNKNOWN: return "BOOT_UNKNOWN";
    case uc3::BUSY: return "BUSY";
    case uc3::STALE: return "STALE";
    case uc3::ID_CONFLICT: return "ID_CONFLICT";
    case uc3::BAD_COMMAND: return "BAD_COMMAND";
    default: return "BAD_FRAME";
  }
}
static void suffix() {
  const uint16_t n = strlen(tx);
  const uint16_t value = uc3::crc(tx);
  snprintf(tx + n, sizeof(tx) - n, "*%04X\n", value);
  txLength = strlen(tx); txOffset = 0;
}
// R32: 진행량과 원래 종료 이유, 후보정 전후 순이동·잔차를 함께 보낸다.
static void status() {
  snprintf(tx, sizeof(tx), "R,%lu,%lu,%c,%u,%u,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%lu,%d,%d,%u",
    (unsigned long)engine.boot, (unsigned long)engine.id, engine.mode, engine.phase, engine.reason,
    (long)engine.target, (long)engine.progress(), (long)engine.remaining(), (long)engine.angle(),
    (long)engine.residual(), (unsigned long)engine.left, (unsigned long)engine.right,
    (unsigned long)engine.now, engine.pwmLeft, engine.pwmRight, engine.encoderFlags);
  {
    const uint16_t n = strlen(tx);
    snprintf(tx + n, sizeof(tx) - n, ",%u,%ld,%ld,%ld,%ld,%lu,%u,%u,%u,%lu,%lu,%u,%lu,%d,%ld",
      engine.balanceStage, (long)engine.beforeLeft, (long)engine.beforeRight,
      (long)engine.netLeft, (long)engine.netRight, (unsigned long)engine.balanceAttempt,
      engine.balanceWheel, engine.balanceTarget, engine.balanceOutcome,
      (unsigned long)engine.startLeft, (unsigned long)engine.startRight,
      unsigned(engine.midBalance), (unsigned long)engine.midCount,
      engine.straightTrim(), (long)engine.straightDifference());
  }
  suffix(); statusPending = false;
}
// G: 거리의 발사 시점 엔코더를 보고한다. 정착/역후보정은 전진 위치 근거로 쓰지 않는다.
static void rangeMessage(uint8_t i) {
  // 순이동 귀속과 누적 계수는 같은 시점으로 맞춘다. 초음파 발사 시점이
  // 직전20ms 제어보다 새로울 수 있어 오래된 계수에서 부호 없이 빼면
  // 실제로 없던 수십억 펄스를 만들어낼 수 있다.
  uint32_t ms, currentLeft, currentRight; uint8_t flags;
  snapshot(ms, currentLeft, currentRight, flags);
  engine.observe(ms, currentLeft, currentRight, flags);
  const sense::Range& s = readings[i];
  const uint32_t l = cfg::mapping & 2 ? s.right : s.left;
  const uint32_t r = cfg::mapping & 2 ? s.left : s.right;
  // 끊기지 않은 전진 출력 구간에서만 초음파 발사 위치를 연결한다.
  // 정지·관성·되돌림·같은 밀리초의 방향 경계 표본은 거리 관측으로만 남기고
  // anchor_id=0으로 보내 탐색 위치의 기하 근거로 쓰지 않는다.
  const uint32_t since = s.triggerMs - engine.forwardSince;
  const bool anchored = engine.forwardLive && engine.phase == uc3::RUNNING &&
    !engine.reason && !engine.midBalance && engine.balanceStage == 0 &&
    since > 0 && since < 0x80000000UL && uint32_t(ms - s.triggerMs) < cfg::range_age_ms;
  const int32_t netL = anchored ? uc3::bounded(int64_t(engine.netLeft) - uint32_t(currentLeft - l)) : 0;
  const int32_t netR = anchored ? uc3::bounded(int64_t(engine.netRight) - uint32_t(currentRight - r)) : 0;
  snprintf(tx, sizeof(tx), "G,%lu,%u,%u,%lu,%d,%lu,%lu,%lu,%lu,%ld,%ld", (unsigned long)engine.boot,
    i, s.seq, (unsigned long)s.triggerMs, s.status == sense::OK ? int(sense::mm(s.widthUs)) : -1,
    (unsigned long)l, (unsigned long)r, (unsigned long)(anchored ? engine.id : 0),
    (unsigned long)(anchored ? engine.forwardEpoch : 0), (long)netL, (long)netR);
  suffix(); rangePending &= ~(1 << i);
}
// UART 버퍼가 가득 차도 제어가 멎지 않도록 한 번에 최대16바이트만 보낸다.
static void flushOutput() {
  // 전체 응답을 한 번에 출력하지 않는다. 가득 찬 UART송신 버퍼가
  // 주행 제어를 막지 않도록 전경 실행 한 번에 최대16바이트만 복사한다.
  if (txOffset == txLength) {
    txLength = txOffset = 0;
    if (errorPending) {
      snprintf(tx, sizeof(tx), "E,%lu,%lu,%s", (unsigned long)engine.boot,
        (unsigned long)errorId, errorName(errorPending));
      suffix(); errorPending = 0;
    } else if (statusPending) status();
    else if (capabilityPending) {
      snprintf(tx, sizeof(tx), "B,%lu,UC3M,11", (unsigned long)engine.boot);
      suffix(); capabilityPending = false;
    }
    else for (uint8_t i = 0; i < 3; ++i) if (rangePending & (1 << i)) { rangeMessage(i); break; }
  }
  uint8_t budget = 16;
  while (budget-- && txOffset < txLength && Serial.availableForWrite() > 0)
    Serial.write(uint8_t(tx[txOffset++]));
}
// CRC/형식이 맞은 요청만 실행기로 보내고, 결과 출력은 다음 loop에서 나눠 보낸다.
static void request(uint8_t decoded) {
  uc3::Request r;
  if (decoded != 1) { errorPending = 255; errorId = 0; return; }
  if (!uc3::parse(decoder.body, r)) { errorPending = uc3::BAD_COMMAND; errorId = 0; return; }
  uint8_t result = uc3::ACCEPTED;
  if (r.op == 'Q') { rangePending = 7; capabilityPending = true; }
  else if (r.op == 'C') result = engine.command(r.boot, r.id, r.mode, r.value);
  else if (r.op == 'M') result = engine.manualCommand(r.boot, r.id, r.mode, r.value, r.extra);
  else if (r.op == 'O') result = engine.rawCommand(r.boot, r.id, r.mode, r.value, r.extra);
  else if (r.op == 'F') result = engine.feedbackCommand(r.boot, r.id, r.mode, r.value, r.extra);
  else if (r.op == 'K') result = engine.renew(r.boot, r.id, r.extra);
  else result = engine.control(r.op, r.boot, r.id);
  if (result) { errorPending = result; errorId = r.id; }
  statusPending = true; commit();
}

// 전원 인가/재부팅: 먼저 핀 출력0 → 부팅번호 예약 → 센서/시계 → 빈 실행기.
void setup() {
  motor_io::begin(); // 부팅 기록을 읽거나 예약하기 전에 실제 출력을0으로 만든다.
  const uint32_t boot = boot_generation::reserve();
  Serial.begin(115200);
  sense::begin();
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    TCCR2A = _BV(WGM21); TCCR2B = _BV(CS22);
    OCR2A = 249; TCNT2 = 0; TIFR2 = _BV(OCF2A); TIMSK2 = _BV(OCIE2A);
  }
  engine.begin(boot, 0, 0, 0);
}
// 수신 여부와 독립적으로 센서를 확인하고 엔진을 주기적으로 실행한다.
void loop() {
  uint32_t ms, l, r; uint8_t flags;
  snapshot(ms, l, r, flags);
  const uint8_t previousPhase = engine.phase, previousReason = engine.reason;
  // 거리 판단 전에 마지막으로 핀에 반영한 방향으로 관성 펄스를 귀속한다.
  // 순이동의 방향을 바꾼 뒤 새 앞벽 관측이 같은 주기의 첫 전후진 출력 제안을
  // 지워 실제 출력과 계수 방향이 어긋나는 일을 막는다.
  engine.observe(ms, l, r, flags);
  for (uint8_t i = 0; i < 3; ++i) if (readings[i].seq != seenSeq[i]) {
    const sense::Range& s = readings[i];
    seenSeq[i] = s.seq; rangePending |= 1 << i;
    // 측정값을 항상 실행기로 전달한다. 무응답/비정상 펄스는 -1(결측)이다.
    // 전진 정지와 회전 중 근접 여부를 판단할 수 있도록 새 초음파 표본을 주행 제어기에 넘긴다.
    engine.range(i, s.seq, s.triggerMs, s.status == sense::OK ? int16_t(sense::mm(s.widthUs)) : -1);
  }
  if (uint32_t(ms - lastControl) >= cfg::control_period_ms) {
    engine.tick(ms, l, r, flags); lastControl = ms;
  }
  // 다른 거리·UART사건이 취소하기 전에 계산한 출력을 핀에 반영한다.
  commit();
  if (engine.phase != previousPhase || engine.reason != previousReason ||
      uint32_t(ms - lastTelemetry) >= cfg::telemetry_ms) {
    statusPending = true; lastTelemetry = ms;
  }
  uint8_t budget = 16;
  while (budget-- && Serial.available()) {
    const uint8_t decoded = decoder.feed(char(Serial.read()));
    if (decoded) {
      // 새 명령을 받기 전까지의 펄스는 이전 동작에 귀속한다.
      // 다음 U/S/P가 핀 반영 전에 지울 PWM을 새로 제안하지 않고 관측만 한다.
      // UART수신 때문에 정규 제어·출력 점증의 기준 시계가 초기화되지 않게 한다.
      snapshot(ms, l, r, flags); engine.observe(ms, l, r, flags);
      request(decoded);
    }
  }
  flushOutput();
}
