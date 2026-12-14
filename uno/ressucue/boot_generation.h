/*
 * 재부팅을 구분하는 EEPROM 저널. 모터 출력0을 만든 setup()에서만 호출한다.
 * 이전 슬롯을 보존한 채 다음 부팅번호를 기록·검증한 뒤 COMMITTED 표시를 쓴다.
 * 마지막 144바이트(16슬롯)를 사용하므로 이 영역을 다른 설정 저장에 쓰지 않는다.
 * 손상/모순이면 boot=0으로 명령을 거절한다. 재부팅 전 명령은 자동 재실행하지 않는다.
 */
#pragma once

#include <avr/eeprom.h>
#include <avr/io.h>
#include <stdint.h>

namespace boot_generation {
// ATmega328P의 1KiB EEPROM 중 마지막144바이트를 부팅 기록으로 사용한다.
// 드라이버를 끈 setup()에서만 접근한다. 다음 기록을 예약하는 중에도
// 완료 표시가 있는 이전 슬롯은 읽을 수 있게 보존한다.
constexpr uint8_t SLOT_COUNT = 16, SLOT_BYTES = 9, COMMITTED = 0xa5, PENDING = 0x00;
constexpr uint16_t BASE = E2END + 1 - SLOT_COUNT * SLOT_BYTES;

inline uint8_t *address(uint8_t slot) {
  return reinterpret_cast<uint8_t *>(BASE + uint16_t(slot) * SLOT_BYTES);
}

inline uint32_t reserve() {
  uint32_t highest = 0;
  uint8_t newest = SLOT_COUNT - 1;
  bool blank = true;
  for (uint8_t slot = 0; slot < SLOT_COUNT; ++slot) {
    uint8_t *p = address(slot);
    const uint8_t mark = eeprom_read_byte(p);
    const uint32_t value = eeprom_read_dword(reinterpret_cast<uint32_t *>(p + 1));
    const uint32_t inverse = eeprom_read_dword(reinterpret_cast<uint32_t *>(p + 5));
    if (mark == 0xff && value == UINT32_MAX && inverse == UINT32_MAX) continue;
    blank = false;
    if (mark == PENDING) continue;
    // 모르는 값·표시, 서로 맞지 않는 완료 기록, 다른 프로그램이 쓴 기록을
    // 발견하면 새 부팅번호를 허용하지 않는다.
    if (mark != COMMITTED || !value || inverse != ~value ||
        (value - 1) % SLOT_COUNT != slot) return 0;
    if (value > highest) { highest = value; newest = slot; }
  }
  if ((!highest && !blank) || highest == UINT32_MAX) return 0;
  const uint32_t next = highest + 1;
  uint8_t *p = address((newest + 1) % SLOT_COUNT);
  eeprom_update_byte(p, PENDING);
  if (eeprom_read_byte(p) != PENDING) return 0;
  eeprom_update_dword(reinterpret_cast<uint32_t *>(p + 1), next);
  eeprom_update_dword(reinterpret_cast<uint32_t *>(p + 5), ~next);
  if (eeprom_read_dword(reinterpret_cast<uint32_t *>(p + 1)) != next ||
      eeprom_read_dword(reinterpret_cast<uint32_t *>(p + 5)) != ~next) return 0;
  eeprom_update_byte(p, COMMITTED);
  return eeprom_read_byte(p) == COMMITTED ? next : 0;
}
}  // 부팅번호 이름공간 끝
