/*
 * 줄 단위 ASCII 프로토콜: 본문*CRC16(4자리 대문자)\n.
 * CRC는 CCITT(0x1021, 초기0xffff). 개행과 CRC 검증 전에는 명령을 실행하지 않는다.
 * 길이/정수 범위/형식 오류는 버리고 다음 줄부터 다시 받는다.
 * C=자동 동작, M=수동 동작, K=수동 유지, S=취소, P=계획정지,
 * U/V=일시정지/재개, Q=상태 조회. O/F는 기존 PWM 시험 명령 호환용이다.
 * 명령 식별(boot,id)과 동작 중복/정지 정책은 실행 엔진에서 검증한다.
 */
#pragma once
#include <stdint.h>
#include <string.h>
#include <limits.h>
namespace uc3 {
inline uint16_t crc(const char* p) {
  uint16_t v = 0xffff;
  while (*p) {
    v ^= uint16_t(uint8_t(*p++)) << 8;
    for (uint8_t i = 0; i < 8; ++i) v = v & 0x8000 ? (v << 1) ^ 0x1021 : v << 1;
  }
  return v;
}
struct Request { char op, mode; uint32_t boot, id, extra; int32_t value; };
inline bool unsignedDecimal(char*& p, uint32_t& value, char delimiter) {
  // 한 자리씩 읽으며 곱셈 전에 범위를 검사해 큰 숫자의 정수 넘침을 막는다.
  if (*p < '0' || *p > '9') return false;
  value = 0;
  while (*p >= '0' && *p <= '9') {
    const uint8_t digit = *p++ - '0';
    if (value > (UINT32_MAX - digit) / 10) return false;
    value = value * 10 + digit;
  }
  if (*p != delimiter) return false;
  if (delimiter) ++p;
  return true;
}
inline bool parse(char* body, Request& r) {
  // 문자형식이 맞아도 바로 실행하지 않는다. 아래에서 정수를 확인한 뒤
  // 실행기가 부팅번호·명령 중복·현재 상태를 다시 검사한다.
  r = {};
  r.op = *body++;
  if (r.op == 'Q') return !*body;
  if ((r.op != 'C' && r.op != 'M' && r.op != 'O' && r.op != 'F' && r.op != 'K' && r.op != 'S' && r.op != 'P' && r.op != 'U' && r.op != 'V') || *body++ != ',') return false;
  const bool withLease = r.op == 'M' || r.op == 'O' || r.op == 'F';
  const bool withValue = r.op == 'C' || withLease;
  if (!unsignedDecimal(body, r.boot, ',') || !unsignedDecimal(body, r.id, withValue || r.op == 'K' ? ',' : 0)) return false;
  if (r.op == 'K') return unsignedDecimal(body, r.extra, 0);
  if (!withValue) return true;
  r.mode = *body++;
  if (!r.mode || *body++ != ',') return false;
  const bool negative = *body == '-';
  if (negative) ++body;
  uint32_t value;
  if (!unsignedDecimal(body, value, withLease ? ',' : 0) || value > (negative ? 2147483648UL : 2147483647UL)) return false;
  r.value = negative ? int32_t(0UL - value) : int32_t(value);
  return !withLease || unsignedDecimal(body, r.extra, 0);
}
// feed() 반환값: 0은 수신 중, 1은 본문 검증 완료, 2는 폐기다. 줄바꿈 전에는 실행하지 않는다.
class Decoder {
 public:
  char body[86] = {};
  uint8_t length = 0;
  bool dropping = false;
  uint8_t feed(char c) {
    // 잘못된 문자나 길이 초과를 만나면 그 줄 전체를 버린다.
    // 다음 줄바꿈에서 수신 상태를 정리하므로 이후 정상 명령은 다시 받을 수 있다.
    if (c == '\r') return 0;
    if (c != '\n') {
      if (uint8_t(c) < 32 || uint8_t(c) > 126 || length >= sizeof(body) - 1) dropping = true;
      if (!dropping) body[length++] = c;
      return 0;
    }
    const uint8_t n = length;
    length = 0;
    if (dropping) { dropping = false; return 2; }
    if (n < 6 || body[n - 5] != '*') return 2;
    uint16_t expected = 0;
    for (uint8_t i = n - 4; i < n; ++i) {
      const char h = body[i];
      if (!((h >= '0' && h <= '9') || (h >= 'A' && h <= 'F'))) return 2;
      expected = (expected << 4) | (h <= '9' ? h - '0' : h - 'A' + 10);
    }
    body[n - 5] = 0;
    return crc(body) == expected ? 1 : 2;
  }
};
} // 실행기 이름공간 끝
