/*
 * Uno가 맡는 한 동작의 실행기. 전시 UC3M/9와 실행 코드는 동일하다.
 * 시계/엔코더/거리 입력을 받아 PWM을 계산하며 핀·UART·EEPROM은 직접 만지지 않는다.
 *
 * W: 전방 벽까지 전진, D: 부호 있는 거리(mm), A: 분기 정렬용 후진(mm),
 * T: 부호 있는 계산각(0.01도), J: 만료시간이 있는 수동 전후진.
 * RUNNING → 정상 도달/계획정지 → SETTLING(관성 정착) → 한쪽 후보정 →
 * 다시 정착 → DONE. 다음 명령은 후보정까지 끝나야 받을 수 있다.
 * U/V 또는 회전 근접 보호의 PAUSED는 진행량·남은 목표를 보존한다.
 * S/수동 만료는 CANCELLED로 끝나며 후보정이나 늦은 갱신으로 재출발하지 않는다.
 *
 * 단일 채널 엔코더의 순이동은 마지막으로 지시한 방향에 따라 추정한다.
 * 펄스 환산 거리/각은 실제 차체 거리/각의 측정값이 아니다.
 * 자동 C는 통신 단절만으로 취소하지 않는다. 수동 M/O/F는 K 갱신 만료로 정지한다.
 */
#pragma once
#include <stdint.h>
#include <limits.h>
#include "settings_generated.h"

// 장치 입출력과 분리된 실행기다. 계수는 논리적 좌우 바퀴를 기준으로 한다.
// 시계·직렬 포트·EEPROM·대기열·모터 핀은 바깥 코드가 맡는다.
namespace uc3 {
// 대기→주행→정착→완료가 기본 흐름이다. 일시정지는 같은 명령의 남은 목표를 보존한다.
// 완료와 취소는 다르다. 취소된 명령은 재개나 중복 수신으로 되살리지 않는다.
enum Phase : uint8_t { IDLE, RUNNING, PAUSED, SETTLING, DONE };
enum Reason : uint8_t { NONE, FRONT_WALL, DISTANCE_DONE, TURN_DONE,
                        CORRECTION_STALLED, CANCELLED, PLANNED_STOP, BOOT,
                        ALIGN_DONE, ALIGN_STALLED };
enum Error : uint8_t { ACCEPTED, WRONG_BOOT, BOOT_UNKNOWN, BUSY, STALE,
                       ID_CONFLICT, BAD_COMMAND };
enum BalanceOutcome : uint8_t { NOT_REQUESTED, BALANCE_PENDING, BALANCE_SKIPPED,
                               BALANCED, BALANCE_STALLED, BALANCE_CANCELLED };
inline int64_t magnitude(int64_t a) { return a < 0 ? -a : a; }
inline int32_t bounded(int64_t a) { return a > INT32_MAX ? INT32_MAX : a < INT32_MIN ? INT32_MIN : int32_t(a); }
inline int32_t cap(int64_t a, int32_t low, int32_t high) { return a < low ? low : a > high ? high : int32_t(a); }
inline int64_t accumulate(int64_t a, int64_t b) {
  // 10^9mm를 넘는 누적값은 명령의 정상 수치 범위를 훨씬 벗어난다.
  const int64_t bound = 1000000000000LL;
  const int64_t n = a + b; // 각 32비트 계수 증가분의 환산값은4.1e13μm 미만이다.
  return n < -bound ? -bound : n > bound ? bound : n;
}
struct Range {
  // 시각은 Uno 내부 밀리초다. PC나 카메라의 시계와 직접 빼지 않는다.
  // seq는 같은 표본의 반복 수신을 걸러내며 mm=-1은 유효한 거리가 없다는 뜻이다.
  uint32_t ms;
  uint16_t seq;
  int16_t mm;
};
class Engine {
 public:
  uint32_t boot = 0, id = 0, now = 0, left = 0, right = 0;
  char mode = 'I';
  uint8_t phase = IDLE, reason = BOOT, encoderFlags = 0;
  int32_t target = 0;
  bool manual = false, raw = false, feedback = false;
  int16_t pwmLeft = 0, pwmRight = 0;
  Range ranges[3] = {};
  uint8_t blocked = 0;
  // 직선 진단값이다. 순펄스는 최초 명령 방향을 양수로 삼으며
  // 위의 누적 엔코더 계수와 별개로 후보정의 반대 이동을 차감한다.
  uint8_t balanceStage = 0, balanceWheel = 0, balanceTarget = 0;
  uint32_t balanceAttempt = 0;
  int32_t beforeLeft = 0, beforeRight = 0, netLeft = 0, netRight = 0;
  uint8_t balanceOutcome = NOT_REQUESTED;
  uint32_t startLeft = 0, startRight = 0;
  // 주행 중간 정렬도 같은 명령에 속한다. 별도 완료 동작으로 취급하지 않는다.
  bool midBalance = false, forwardLive = false;
  uint32_t midCount = 0, forwardEpoch = 0, forwardSince = 0;

  int16_t straightTrim() const { return trim; }
  int32_t straightDifference() const { return difference; }

  // 부팅별 실행 상태를 초기화한다. 저장한 PC 경로를 여기서 재개하지 않는다.
  void begin(uint32_t generation, uint32_t ms, uint32_t l, uint32_t r) {
    *this = Engine(); boot = generation; now = tickAt = sampleAt = quietAt = ms;
    left = sampleLeft = l; right = sampleRight = r;
    for (uint8_t i = 0; i < 3; ++i) ranges[i].mm = -1;
  }
  bool active() const { return phase == RUNNING || phase == PAUSED || phase == SETTLING; }
  bool linear() const { return mode == 'W' || mode == 'D' || mode == 'A' || mode == 'J'; }
  int32_t angle() const {
    return mode == 'T' ? bounded((turnUm * 57296LL) / (int64_t(cfg::track_mm) * 10000LL)) : 0;
  }
  int32_t progress() const {
    if (linear()) return bounded(direction * (int64_t(netLeft) + netRight) * cfg::um_per_edge / 2000LL);
    return mode == 'T' ? angle() : 0;
  }
  int32_t remaining() const { return mode == 'W' || mode == 'J' ? 0 : bounded(int64_t(target) - progress()); }
  int32_t residual() const {
    if (linear()) return bounded(int64_t(netLeft) - netRight);
    return mode == 'T' ? remaining() : 0;
  }

  // 자동 동작: 한 번 받은 목표를 끝내고 다음 명령을 기다린다.
  Error command(uint32_t b, uint32_t n, char m, int32_t value) {
    return admit(b, n, m, value, false, 0);
  }
  // 수동 동작: ttl 동안만 유효하며 새 K 순번으로 유지해야 한다.
  Error manualCommand(uint32_t b, uint32_t n, char m, int32_t value, uint32_t ttl) {
    if (ttl < 200 || ttl > 2000 || (m != 'J' && m != 'T') ||
        (m == 'J' && value != 1 && value != -1)) return BAD_COMMAND;
    return admit(b, n, m, value, true, uint16_t(ttl));
  }
  // 독립 PWM 시험용이다. 부호는 방향, 크기의 두 바이트는 좌우 출력을 담는다.
  // 설정 편향·출력 점증·엔코더 피드백·종료 후보정을 적용하지 않는다.
  Error rawCommand(uint32_t b, uint32_t n, char m, int32_t value, uint32_t ttl) {
    if (m != 'J' || ttl < 200 || ttl > 2000 || !value || magnitude(value) > 65535LL)
      return BAD_COMMAND;
    return admit(b, n, m, value, true, uint16_t(ttl), true);
  }
  // 좌우 입력 PWM 각각에 기존 엔코더 직진 보정을 적용한다.
  // 입력 기본값은 모두0보다 커야 하지만 보정 결과는0까지 내려갈 수 있다.
  Error feedbackCommand(uint32_t b, uint32_t n, char m, int32_t value, uint32_t ttl) {
    const int64_t packed = magnitude(value);
    if (m != 'J' || ttl < 200 || ttl > 2000 || packed > 65535LL ||
        !(packed >> 8) || !(packed & 255)) return BAD_COMMAND;
    return admit(b, n, m, value, true, uint16_t(ttl), false, true);
  }
  Error renew(uint32_t b, uint32_t n, uint32_t seq) {
    if (!boot) return BOOT_UNKNOWN;
    if (b != boot) return WRONG_BOOT;
    if (n != id) return n < id ? STALE : BAD_COMMAND;
    expireManual(); // 늦은 갱신으로 만료된 동작을 되살리지 않는다.
    if (!manual || !active() || reason == CANCELLED || seq <= leaseSeq) return STALE;
    leaseSeq = seq; leaseAt = now;
    return ACCEPTED;
  }

 private:
  // 같은 boot/id·같은 내용은 확인만 한다. 동작 중 다음 id는 BUSY다.
  Error admit(uint32_t b, uint32_t n, char m, int32_t value, bool leased, uint16_t ttl, bool rawPwm = false, bool feedbackPwm = false) {
    // 부팅번호가 맞아야 움직인다. 명령번호가 같고 내용도 같으면 확인만 반환하고
    // 진행량을 지우지 않는다. 작은 번호는 과거 명령이고 진행 중 다음 번호는
    // 대기열에 쌓지 않고 거절한다.
    if (!boot) return BOOT_UNKNOWN;
    if (b != boot) return WRONG_BOOT;
    if (!n || (m != 'W' && m != 'D' && m != 'T' && m != 'A' && !(leased && m == 'J')) ||
        (m == 'W' ? value != 0 : value == 0) ||
        (m == 'D' && magnitude(value) > 1000000LL) ||
        (m == 'A' && (value >= 0 || value < -1000000L)) ||
        (m == 'T' && magnitude(value) > 36000LL)) return BAD_COMMAND;
    if (n == id) return m == mode && value == target && leased == manual && rawPwm == raw && feedbackPwm == feedback &&
                           (!leased || ttl == leaseTtl) ? ACCEPTED : ID_CONFLICT;
    if (n < id) return STALE;
    if (active()) return BUSY;
    id = n; mode = m; target = value; phase = RUNNING; reason = NONE;
    manual = leased; raw = rawPwm; feedback = feedbackPwm; leaseTtl = ttl; leaseAt = now; leaseSeq = 0;
    turnUm = 0; segmentLeft = segmentRight = 0;
    segmentGoalUm = uint64_t(cfg::track_mm) * magnitude(value) * 1571UL / 18000UL;
    direction = value < 0 ? -1 : 1;
    correction = operatorPause = false; blocked = 0;
    good[0] = good[1] = good[2] = 0;
    trim = difference = 0;
    sampleAt = tickAt = quietAt = now; sampleLeft = left; sampleRight = right;
    pwmLeft = pwmRight = 0;
    balanceStage = balanceWheel = balanceTarget = 0; balanceAttempt = 0;
    beforeLeft = beforeRight = netLeft = netRight = 0;
    balanceOutcome = NOT_REQUESTED; startLeft = left; startRight = right;
    midBalance = forwardLive = false; midCount = 0; balanceAttemptBase = 0;
    netSignLeft = netSignRight = 1;
    balanceStart = 0; previousBalanceError = 0; balanceQuotaStarted = false;
    // 명령 전에 얻은 유효하고 새 가까운 거리도 수락 시 정지 판단에 반영한다.
    for (uint8_t i = 0; i < 3; ++i) inspect(i);
    return ACCEPTED;
  }

 public:

  // STOP은 잔여 동작과 후보정을 취소한다. 계획정지만 정상 후보정을 거친다.
  Error control(char op, uint32_t b, uint32_t n) {
    if (!boot) return BOOT_UNKNOWN;
    if (b != boot) return WRONG_BOOT;
    if (op != 'S' && op != 'P' && op != 'U' && op != 'V') return BAD_COMMAND;
    if (!(op == 'S' && n == 0) && n != id) return n < id ? STALE : BAD_COMMAND;
    if (!active()) return ACCEPTED;
    // 취소·계획 종료로 이미 정착 중인 동작을 되살리지 않는다.
    if (op == 'S') { if (reason != CANCELLED) finish(CANCELLED); return ACCEPTED; }
    if (reason == CANCELLED || (reason && !linear())) return ACCEPTED;
    if (op == 'P') {
      if (!reason) { if (linear() && mode != 'J') finishLinear(PLANNED_STOP); else finish(PLANNED_STOP); }
      return ACCEPTED; // 반복된 P로 후보정을 재시작하거나 취소하지 않는다.
    }
    if (op == 'U') { operatorPause = true; pause(); }
    if (op == 'V') operatorPause = false;
    return ACCEPTED;
  }

  // 같은 표본의 중복은 무시한다. 회전 보호 해제는 새 유효 표본으로만 센다.
  void range(uint8_t channel, uint16_t seq, uint32_t ms, int16_t mm) {
    if (channel >= 3 || (seen[channel] && ranges[channel].seq == seq)) return;
    seen[channel] = true;
    ranges[channel] = {ms, seq, mm};
    if (!active() || reason) return;
    inspect(channel);
    if (mode != 'T' || !(blocked & (1 << channel))) return;
    if (fresh(channel) && mm >= cfg::turn_clearance_mm + cfg::resume_margin_mm) {
      if (good[channel] < cfg::recovery_samples) ++good[channel];
      if (good[channel] >= cfg::recovery_samples) blocked &= ~(1 << channel);
    } else good[channel] = 0;
  }

  // UART 명령 직전에도 관측할 수 있다. 펄스의 귀속만 갱신하고
  // 출력 제안·상태 전이·보정 구간 시작·출력 점증 시간 적립은 하지 않는다.
  // 따라서 U/S/P가 아직 핀에 반영하지 않은 전진 출력 제안을 덮어쓰지 않는다.
  // 이미 실제 출력에 반영했던 방향으로 새 펄스를 먼저 귀속한다.
  void observe(uint32_t ms, uint32_t l, uint32_t r, uint8_t flags = 0) {
    now = ms; encoderFlags = flags;
    const uint32_t dl = l - left, dr = r - right;
    left = l; right = r;
    if (active()) {
      if (dl || dr) quietAt = now;
      const int64_t sum = int64_t(dl) + int64_t(dr); // 더하기 전에64비트로 넓혀 넘침을 막는다.
      if (mode == 'T') {
        turnUm = accumulate(turnUm, sum * cfg::um_per_edge * direction);
        segmentLeft = segmentLeft + dl > 100000000ULL ? 100000000ULL : segmentLeft + dl;
        segmentRight = segmentRight + dr > 100000000ULL ? 100000000ULL : segmentRight + dr;
      } else if (linear()) {
        // 단일채널 엔코더는 회전 방향을 측정할 수 없다. 출력이 없는 바퀴도
        // 관성 이동·정착·일시정지 동안 마지막 비영 출력의 지시 방향을 유지한다.
        // 예상하지 못한 펄스도 버리지 않고 기록한다. 이 값만으로
        // 새 보호 조건이나 강제 종료 규칙을 만들지는 않는다.
        netLeft = bounded(int64_t(netLeft) + int64_t(dl) * netSignLeft);
        netRight = bounded(int64_t(netRight) + int64_t(dr) * netSignRight);
      }
    }
  }

  // 정지 대기시간을 모터 출력시간으로 적립하지 않고 남은 진행량만 이어간다.
  void tick(uint32_t ms, uint32_t l, uint32_t r, uint8_t flags = 0) {
    observe(ms, l, r, flags);
    const uint32_t elapsed = now - tickAt;
    tickAt = now;
    if (!active()) return;
    expireManual();
    if (phase == PAUSED) {
      if (operatorPause || blocked || uint32_t(now - quietAt) < cfg::settle_ms) return;
      phase = pausedFrom; pwmLeft = pwmRight = 0;
      // 오래 기다린 시간을 출력 점증이나 직진 표본 간격으로 쌓지 않는다.
      sampleAt = now; sampleLeft = left; sampleRight = right;
      // 출력 전에 아래에서 완료 여부를 다시 확인한다. 정지 중 관성 펄스로
      // 남은 거리나 회전량을 이미 채웠을 수도 있기 때문이다.
    }
    // 중간 정렬을 위해 멈추는 동안의 전진 관성만으로 D목표에 닿을 수도 있다.
    // 되돌릴 바퀴를 고르거나 구동하기 전에 원래 동작의 완료부터 판단한다.
    if (!reason && linear() && mode != 'W' && mode != 'J' &&
        (int64_t(netLeft) + netRight) * cfg::um_per_edge >= magnitude(target) * 2000LL) {
      finishLinear(mode == 'A' ? ALIGN_DONE : DISTANCE_DONE); return;
    }
    if (phase == SETTLING) {
      if (uint32_t(now - quietAt) < cfg::settle_ms) return;
      if (linear() && (mode != 'J' || midBalance) && reason != CANCELLED) { settleAlignment(); return; }
      if (reason || mode != 'T') {
        phase = DONE;
        if (linear()) {
          if (balanceStage == 0) { beforeLeft = netLeft; beforeRight = netRight; }
          balanceStage = 3;
        }
        return;
      }
      settleTurn(); return;
    }
    if (raw) { driveRaw(); return; }
    if (linear()) {
      if (balanceStage == 1) {
        // 바퀴 선택만으로 이동했다고 보지 않는다. 후진 정렬에서 처음 전진 출력을
        // 걸기 전까지 남은 후진 관성은 순이동에만 반영하고 보정 목표에 넣지 않는다.
        const uint32_t measured = balanceQuotaStarted ?
          (balanceWheel == 1 ? left : right) - balanceStart : 0;
        // 전진 후 되돌림은 기존 허용 차이를 남긴 채 출력을 끊는다.
        // U/V 중에도 무출력 바퀴가 관성으로 움직일 수 있으므로
        // 선택 바퀴의 앞섬이 사라지면 시작했던 목표가 남아도 다시 구동하지 않는다.
        const int64_t selectedLead = balanceWheel == 1 ?
          int64_t(netLeft) - netRight : int64_t(netRight) - netLeft;
        if (measured >= balanceTarget || (forward() && balanceQuotaStarted &&
                                         selectedLead <= cfg::align_tolerance_edges)) {
          balanceStage = 2; phase = SETTLING; pwmLeft = pwmRight = 0;
          quietAt = now; return;
        }
        driveAlignment(elapsed > cfg::control_period_ms ? cfg::control_period_ms : elapsed);
        return;
      }
    }
    if (mode == 'T') {
      const uint64_t sum = segmentLeft + segmentRight;
      const uint64_t meanUm = sum * cfg::um_per_edge / 2;
      if (correction ? (segmentLeft >= correctionEdges && segmentRight >= correctionEdges)
                     : meanUm + uint32_t(cfg::turn_coast_mm) * 1000UL >= segmentGoalUm) {
        pwmLeft = pwmRight = 0; phase = SETTLING; quietAt = now; return;
      }
    } else if (uint32_t(now - sampleAt) >= uint32_t(forward() ? cfg::forward_straight_sample_ms : cfg::straight_sample_ms)) {
      const int64_t error = int64_t(right - sampleRight) - int64_t(left - sampleLeft);
      difference = cap(int64_t(difference) + error, -1000000L, 1000000L);
      sampleAt = now; sampleLeft = left; sampleRight = right;
      const int32_t absolute = magnitude(difference);
      const int16_t deadband = forward() ? cfg::forward_straight_deadband_edges : cfg::straight_deadband_edges;
      const int16_t gain = forward() ? cfg::forward_straight_pwm_per_edge : cfg::straight_pwm_per_edge;
      const int16_t limit = forward() ? cfg::forward_straight_trim_limit : cfg::straight_trim_limit;
      const int16_t slew = forward() ? cfg::forward_straight_slew_pwm : cfg::straight_slew_pwm;
      int16_t desired = absolute <= deadband ? 0 :
        cap(int64_t(absolute - deadband) * gain, 0, limit) * (difference < 0 ? -1 : 1);
      trim += cap(int32_t(desired) - trim, -slew, slew);
      if (!feedback && !reason && forward() && limit > 0 && magnitude(trim) == limit) {
        startMiddleAlignment(); return;
      }
    }
    drive(elapsed > cfg::control_period_ms ? cfg::control_period_ms : elapsed);
  }

 private:
  int64_t turnUm = 0;
  uint64_t segmentLeft = 0, segmentRight = 0, segmentGoalUm = 0;
  uint32_t tickAt = 0, quietAt = 0, sampleAt = 0, sampleLeft = 0, sampleRight = 0;
  int32_t difference = 0, previousResidual = 0;
  int16_t trim = 0;
  int8_t direction = 1;
  uint32_t correctionEdges = 0;
  uint8_t good[3] = {}, pausedFrom = RUNNING;
  bool seen[3] = {}, correction = false, operatorPause = false;
  int8_t netSignLeft = 1, netSignRight = 1;
  uint32_t balanceStart = 0;
  uint32_t balanceAttemptBase = 0;
  int64_t previousBalanceError = 0;
  bool balanceQuotaStarted = false;
  uint32_t leaseAt = 0, leaseSeq = 0;
  uint16_t leaseTtl = 0;

  bool forward() const { return linear() && direction > 0; }

  // 전진 중 PWM 보정이 한계에 닿으면 정착 후 한쪽 정렬을 하고 같은 임무를 이어간다.
  void startMiddleAlignment() {
    midBalance = true; forwardLive = false;
    if (midCount != UINT32_MAX) ++midCount;
    balanceStage = balanceWheel = balanceTarget = 0;
    balanceAttemptBase = balanceAttempt;
    balanceOutcome = BALANCE_PENDING; balanceQuotaStarted = false;
    pwmLeft = pwmRight = 0; phase = SETTLING; quietAt = now;
  }

  // 중간 정렬이면 재개, 정상 종료 후보정이면 완료한다. 누적 순이동은 보존한다.
  void alignmentFinished(uint8_t outcome) {
    balanceOutcome = outcome;
    if (!midBalance) { phase = DONE; balanceStage = 3; return; }
    // 원래 명령·시작 계수·부호 있는 순이동은 보존한다. 이전 구간의
    // 표본·PWM조정값·출력 점증 대기시간은 버린다. 미개선 후보정 후에도
    // 원래 동작으로 한 번 돌아가되 멈춰 있던 과거 오차만으로 재정렬하지 않는다.
    midBalance = forwardLive = false;
    balanceStage = 0; phase = RUNNING; pwmLeft = pwmRight = 0;
    trim = difference = 0;
    sampleAt = tickAt = quietAt = now; sampleLeft = left; sampleRight = right;
  }

  void expireManual() {
    // 수동 유지 갱신은 받는 동안만 유효하다. 만료는 일시정지가 아니라 취소이므로
    // 나중에 도착한 유지 신호나 통신 회복만으로 다시 움직이지 않는다.
    if (manual && active() && reason != CANCELLED && uint32_t(now - leaseAt) >= leaseTtl)
      finish(CANCELLED);
  }

  // 출력0 뒤 220ms 무펄스 정착을 확인하고 실제 순펄스로 차이를 다시 계산한다.
  void settleAlignment() {
    if (balanceStage == 0) { beforeLeft = netLeft; beforeRight = netRight; }
    const int64_t difference = int64_t(netLeft) - netRight;
    const int64_t error = magnitude(difference);
    // 관성 펄스까지 포함해 정착 후의 실제 결과를 비교한다.
    if (balanceStage == 2 && balanceQuotaStarted && error >= previousBalanceError) {
      // 같은 보정으로 차이가 줄지 않으면 반복 구동을 끝내고 결과를 보고한다.
      alignmentFinished(BALANCE_STALLED); return;
    }
    if (error <= cfg::align_tolerance_edges) {
      alignmentFinished(balanceAttempt != balanceAttemptBase ? BALANCED : BALANCE_SKIPPED); return;
    }
    selectAlignment(difference, error);
    balanceQuotaStarted = false;
    balanceStage = 1; phase = RUNNING; pwmLeft = pwmRight = 0;
  }
  // 더 많이 간 바퀴만 원래 이동 반대로 구동한다. 목표3 고정이 아니라 오차 기반 상한3이다.
  void selectAlignment(int64_t difference, int64_t error) {
    balanceWheel = difference > 0 ? 1 : 2;
    // 전진에서는 마지막 관성을 고려해 출력 차단 시 기존 허용 차이를 남긴다.
    // 후진 D/A는 원래대로 오차 전체를 보정 목표 계산에 사용한다.
    const int64_t quota = error - (forward() ? cfg::align_tolerance_edges : 0);
    balanceTarget = quota > cfg::align_max_edges ? cfg::align_max_edges : uint8_t(quota);
  }
  // 반대 바퀴는 반드시 출력0. 첫 실제 비영 출력 때 구간 원점/오차를 확정한다.
  void driveAlignment(uint32_t elapsed) {
    // 명시적 일시정지·재개 뒤에도0부터 출력을 높이되 이미 시작한 펄스 목표는
    // 초기화하지 않는다. 전진 후 되돌림만 더 낮은 후보정 PWM을 사용한다.
    if (!balanceQuotaStarted) {
      // 아직 보정 출력을 걸지 않았다. 대기·관성으로 앞선 바퀴가 바뀔 수 있어
      // 구동 직전의 현재 순펄스로 다시 고른다. 보정을 시작한 뒤에는
      // U/V가 이 선택이나 구간 원점을 다시 설정하지 못한다.
      const int64_t difference = int64_t(netLeft) - netRight;
      const int64_t error = magnitude(difference);
      if (error <= cfg::align_tolerance_edges) {
        balanceWheel = balanceTarget = 0; pwmLeft = pwmRight = 0;
        balanceStage = 2; phase = SETTLING; quietAt = now; return;
      }
      selectAlignment(difference, error);
    }
    const int16_t pwm = forward() ? cfg::forward_align_pwm : cfg::align_pwm;
    if (balanceWheel == 1) {
      pwmLeft = -direction * ramp(magnitude(pwmLeft), pwm, elapsed); pwmRight = 0;
      if (pwmLeft) { startAlignmentQuota(); netSignLeft = -1; }
    } else {
      pwmRight = -direction * ramp(magnitude(pwmRight), pwm, elapsed); pwmLeft = 0;
      if (pwmRight) { startAlignmentQuota(); netSignRight = -1; }
    }
  }
  void startAlignmentQuota() {
    if (balanceQuotaStarted) return; // 일시정지·재개 시 이미 시작한 펄스 목표를 보존한다.
    balanceStart = balanceWheel == 1 ? left : right;
    // 실제 후보정 시작 전의 무출력·관성 펄스는 이미 순이동에 반영했다.
    // 개선 여부는 이 시점의 오차를 기준으로 비교한다. 위에서 현재 순이동으로
    // 바퀴와 목표를 다시 골랐지만 최초의 before_* 기록은 그대로 둔다.
    previousBalanceError = magnitude(int64_t(netLeft) - netRight);
    if (balanceAttempt != UINT32_MAX) ++balanceAttempt; // 실제 비영 출력을 건 시도만 센다.
    balanceQuotaStarted = true;
  }

  bool fresh(uint8_t i) const { return ranges[i].mm >= 0 && uint32_t(now - ranges[i].ms) < cfg::range_age_ms; }
  // 유효·신선 전방 <=front_stop_mm: 전진 종료. 후진은 제외. T는 별도80mm 보호.
  void inspect(uint8_t i) {
    if (!fresh(i) || reason) return;
    if (mode == 'T' && ranges[i].mm <= cfg::turn_clearance_mm) {
      blocked |= 1 << i; good[i] = 0; pause();
    } else if (!i && (mode == 'W' || ((mode == 'D' || mode == 'J') && target > 0)) &&
               ranges[i].mm <= cfg::front_stop_mm) {
      if (mode == 'J') finish(FRONT_WALL);
      else finishLinear(FRONT_WALL);
    }
  }
  void pause() {
    if (phase != PAUSED) { pausedFrom = phase; phase = PAUSED; quietAt = now; }
    pwmLeft = pwmRight = 0; forwardLive = false;
  }
  void finish(uint8_t why) {
    // STOP·수동 만료는 여기서 양쪽 출력을 즉시0으로 만든다.
    // 이후의 정착은 남은 관성 펄스를 기록하려는 과정이며 재출발 예약이 아니다.
    if (midBalance) balanceOutcome = BALANCE_CANCELLED;
    midBalance = forwardLive = false;
    reason = why; phase = SETTLING; pwmLeft = pwmRight = 0;
    quietAt = now; operatorPause = false; blocked = 0;
    if (linear() && why == CANCELLED) balanceOutcome = BALANCE_CANCELLED;
  }
  // 앞벽/거리/계획정지라는 첫 종료 이유는 후보정이 끝나도 유지한다.
  void finishLinear(uint8_t why) {
    if (reason) return; // 첫 정상 종료 이유는 바꾸지 않는다.
    if (midBalance) balanceStage = 0;
    midBalance = forwardLive = false;
    balanceAttemptBase = balanceAttempt; balanceQuotaStarted = false;
    reason = why; balanceOutcome = BALANCE_PENDING;
    if (phase == PAUSED) pausedFrom = SETTLING;
    else phase = SETTLING;
    pwmLeft = pwmRight = 0; quietAt = now; blocked = 0;
  }
  // 정착 후 남은 각도를 다시 계산한다. 직전 보정으로 오차가 줄지 않았다면 여기서 끝낸다.
  void settleTurn() {
    const int32_t residual = remaining();
    if (correction && magnitude(residual) >= magnitude(previousResidual)) {
      reason = CORRECTION_STALLED; phase = DONE; return;
    }
    // 좌우 바퀴가 각각 한 펄스씩 움직이면 한 쌍으로 센다. 남은 각도에 가장 가까운 정수 목표를 고른다.
    const uint32_t quantum = (uint64_t(cfg::um_per_edge) * 2 * 57296UL +
                              uint32_t(cfg::track_mm) * 5000UL) /
                             (uint32_t(cfg::track_mm) * 10000UL);
    const uint32_t edges = (magnitude(residual) + quantum / 2) / quantum;
    const int64_t predicted = magnitude(residual) - int64_t(edges) * quantum;
    if (!edges || magnitude(predicted) >= magnitude(residual)) {
      reason = TURN_DONE; phase = DONE; return;
    }
    correction = true; correctionEdges = edges; previousResidual = residual;
    direction = residual < 0 ? -1 : 1;
    segmentLeft = segmentRight = 0; pwmLeft = pwmRight = 0;
    phase = RUNNING; quietAt = now;
    // 새 회전 후보정도 최신 가까운 거리의 보호 조건을 건너뛰지 못한다.
    for (uint8_t i = 0; i < 3; ++i) inspect(i);
  }
  int16_t ramp(int16_t current, int16_t desired, uint32_t elapsed) const {
    const int16_t step = uint32_t(cfg::ramp_pwm_per_second) * elapsed / 1000;
    return current + cap(int32_t(desired) - current, -step, step);
  }
  void driveRaw() {
    const uint16_t packed = uint16_t(magnitude(target));
    pwmLeft = int16_t(packed >> 8) * direction;
    pwmRight = int16_t(packed & 255) * direction;
    if (pwmLeft) netSignLeft = 1;
    if (pwmRight) netSignRight = 1;
    if (forward() && pwmLeft > 0 && pwmRight > 0 && !forwardLive) {
      forwardLive = true; ++forwardEpoch; forwardSince = now;
    }
  }
  // 기본 전후진174/192, 엔코더 차이로 PWM 보정. 회전 본출력190/최소170 유지.
  void drive(uint32_t elapsed) {
    if (mode != 'T') {
      const int16_t base = direction > 0 ? cfg::base_pwm : cfg::reverse_pwm;
      const uint16_t packed = uint16_t(magnitude(target));
      // F는 입력한 좌우 기본값을 그대로 쓰며 숨은 편향을 더하지 않는다.
      const int16_t adjustment = feedback ? trim :
        (forward() ? cfg::forward_straight_bias : cfg::straight_bias) + trim;
      const int16_t baseLeft = feedback ? packed >> 8 : base;
      const int16_t baseRight = feedback ? packed & 255 : base;
      pwmLeft = ramp(magnitude(pwmLeft), cap(baseLeft + adjustment, 0, 255), elapsed) * direction;
      pwmRight = ramp(magnitude(pwmRight), cap(baseRight - adjustment, 0, 255), elapsed) * direction;
      // 직전 무출력 관성 구간의 펄스 방향 귀속을 바꾸지 않는다.
      if (pwmLeft) netSignLeft = 1;
      if (pwmRight) netSignRight = 1;
      if (forward() && pwmLeft > 0 && pwmRight > 0 && !forwardLive) {
        forwardLive = true; ++forwardEpoch; forwardSince = now;
      }
      return;
    }
    if (!correction) segmentGoalUm = uint64_t(cfg::track_mm) * magnitude(target) * 1571UL / 18000UL;
    const int64_t average = (segmentLeft + segmentRight) * cfg::um_per_edge / 2;
    const int64_t remainingUm = int64_t(segmentGoalUm) - average;
    int16_t base = correction ? cfg::turn_min_pwm : cfg::turn_pwm;
    if (!correction && remainingUm < int32_t(cfg::turn_decel_mm) * 1000L)
      base = cfg::turn_min_pwm + cap(remainingUm - int32_t(cfg::turn_coast_mm) * 1000L,
                    0, int32_t(cfg::turn_decel_mm - cfg::turn_coast_mm) * 1000L) *
             int32_t(cfg::turn_pwm - cfg::turn_min_pwm) /
             (int32_t(cfg::turn_decel_mm - cfg::turn_coast_mm) * 1000L);
    const int16_t adjust = correction ? 0 : cap((int64_t(segmentLeft) - int64_t(segmentRight)) *
                                                cfg::um_per_edge * 4 / 1000, -255, 255);
    const int16_t l = cap(base - adjust, cfg::turn_min_pwm, cfg::turn_pwm);
    const int16_t r = cap(base + adjust, cfg::turn_min_pwm, cfg::turn_pwm);
    pwmLeft = correction && segmentLeft >= correctionEdges ? 0 :
      -direction * ramp(magnitude(pwmLeft), l, elapsed);
    pwmRight = correction && segmentRight >= correctionEdges ? 0 :
      direction * ramp(magnitude(pwmRight), r, elapsed);
  }
};
} // 실행기 이름공간 끝
