/*
 * 제출 HEX → 실제 AVR 명령 → Echo/INT0/INT1 → R/G/B 응답과 PWM/STBY 검사.
 * 실제 장비를 열지 않는다. 실행: npm install 후 npm test(또는 node firmware_test.cjs).
 * 물리 거리·관성·배선·제동거리·모터 부하의 실차 검증을 대신하지 않는다.
 */
'use strict';
const assert = require('node:assert/strict');
const path = require('node:path');
const fs = require('node:fs');
const { Board, loadImage } = require('./avr_board.cjs');
const image = loadImage(process.argv[2] || path.resolve(__dirname, '../fixtures/uno/ressucue.ino.hex'));
const memory = JSON.parse(fs.readFileSync(path.resolve(__dirname, '../fixtures/uno/memory_report.json'), 'utf8'));
let checks = 0;
function check(value, message) { ++checks; assert(value, message); }
function crc(s) {
  let c = 0xffff;
  for (const x of Buffer.from(s)) { c ^= x << 8; for (let i = 0; i < 8; ++i) c = ((c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1) & 65535; }
  return c;
}
function frame(s) { return s + '*' + crc(s).toString(16).toUpperCase().padStart(4, '0'); }
function records(b, type) {
  return b.receipts.map(x => {
    const [s, h] = x.line.split('*');
    assert.equal(Number('0x' + h), crc(s), '응답 CRC');
    return s.split(',');
  }).filter(r => r[0] === type);
}
function state(b) {
  const r = records(b, 'R').at(-1); assert(r, '상태 응답'); assert.equal(r.length, 32);
  return { boot: +r[1], id: +r[2], mode: r[3], phase: +r[4], reason: +r[5], target: +r[6],
    progress: +r[7], remaining: +r[8], angle: +r[9], residual: +r[10], lp: +r[14], rp: +r[15],
    stage: +r[17], beforeL: +r[18], beforeR: +r[19], netL: +r[20], netR: +r[21],
    attempt: +r[22], wheel: +r[23], quota: +r[24], outcome: +r[25],
    midCount: +r[29], trim: +r[30], difference: +r[31] };
}
function create(previousMemory) {
  const board = new Board(image, previousMemory); board.advance(180); return board;
}
function send(b, text, ms = 60) { b.send(frame(text)); b.advance(ms); return state(b); }
function outputs(b) {
  const d = b.cpu.data, l = d[0x44] & 0xf0, r = d[0x80] & 0xf0;
  return [l === 0x80 ? d[0x47] : l === 0x20 ? -d[0x48] : 0,
          r === 0x20 ? d[0x8a] : r === 0x80 ? -d[0x88] : 0];
}
function hardware(b, left, right) {
  check(outputs(b)[0] === left && outputs(b)[1] === right, `실제 PWM ${outputs(b)}, 기대 ${[left, right]}`);
  check(b.enabled === Boolean(left || right), '실제 STBY는 출력과 일치');
}
function pulses(b, left, right) {
  for (let i = 0; i < Math.max(left, right); ++i) { b.pulse(i < left, i < right); b.advance(3); }
}
function stop(b, id) {
  send(b, `S,1,${id}`, 50); check(!b.enabled && state(b).reason === 5, 'STOP 즉시 출력0');
  b.advance(300); check(state(b).phase === 4 && !b.enabled, 'STOP 정착 뒤 취소 완료');
}
function latestFront(b) { return Number(records(b, 'G').filter(r => r[2] === '0').at(-1)?.[5]); }
const b = create();
send(b, 'Q');
check(records(b, 'B').at(-1).join(',') === 'B,1,UC3M,11', '엄격한 UC3M/11 식별');
check(memory.hex_sha256 === image.sha256, '시험 HEX와 빌드 요약 해시 일치');
let id = 0;

// 전시 기본PWM·직진 중 엔코더 피드백·진행량·중복·취소가 그대로인지 확인.
for (const sign of [1, -1]) for (const faster of [-1, 1]) {
  let s = send(b, `C,1,${++id},D,${sign * 1000}`, 400);
  check(s.phase === 1 && s.lp === sign * 174 && s.rp === sign * 192 && !s.trim, 'D 전시 기본174/192');
  hardware(b, sign * 174, sign * 192);
  pulses(b, faster < 0 ? 2 : 0, faster > 0 ? 2 : 0); b.advance(250); s = state(b);
  const trim = faster * (sign > 0 ? 6 : 4);
  check(s.trim === trim && s.difference === faster * 2, '전진/후진 기존 엔코더 보정값');
  hardware(b, sign * (174 + trim), sign * (192 - trim));
  send(b, `C,1,${id},D,${sign * 1000}`);
  check(state(b).netL === s.netL && state(b).netR === s.netR, '동일 명령 중복은 진행량을 초기화하지 않음');
  stop(b, id); send(b, `C,1,${id},D,${sign * 1000}`); send(b, `V,1,${id}`);
  check(state(b).phase === 4 && !b.enabled, 'STOP 뒤 동일C/V로 재출발하지 않음');
}

// 전후진 모두 정상 거리 도달 뒤 정착→더 간 한 바퀴만 반대 구동→재정착.
for (const sign of [1, -1]) {
  send(b, `C,1,${++id},D,${sign * 100}`, 400);
  pulses(b, 10, 10); pulses(b, sign > 0 ? 4 : 0, sign > 0 ? 0 : 4); b.advance(30);
  let s = send(b, 'Q', 35);
  check(s.phase === 3 && s.reason === 2 && s.outcome === 1 && !b.enabled, '거리 도달 후 먼저 무출력 정착');
  send(b, `C,1,${id + 1},T,9000`, 35);
  check(records(b, 'E').at(-1)[3] === 'BUSY' && state(b).id === id, '정착 전 다음 회전 금지');
  b.advance(220); s = send(b, 'Q', 35);
  check(s.phase === 1 && s.stage === 1 && s.attempt === 1 && s.quota === 3, '오차에서 계산한 상한3 후보정');
  check(sign > 0 ? s.beforeL === 14 && s.beforeR === 10 : s.beforeL === 10 && s.beforeR === 14, '정착한 실제 전후 펄스');
  check(sign > 0 ? s.lp < 0 && !s.rp : s.rp > 0 && !s.lp, '전진 좌측만 후진 / 후진 우측만 전진');
  b.advance(220); hardware(b, sign > 0 ? -150 : 0, sign > 0 ? 0 : 170);
  pulses(b, sign > 0 ? 3 : 0, sign > 0 ? 0 : 3); b.advance(35); s = send(b, 'Q', 35);
  check(s.phase === 3 && s.stage === 2 && !b.enabled, '후보정 후에도 무출력 정착');
  send(b, `C,1,${id + 1},T,9000`, 35);
  check(records(b, 'E').at(-1)[3] === 'BUSY', '후보정 재정착 전 회전 금지');
  b.advance(240); s = send(b, 'Q', 35);
  check(s.phase === 4 && s.reason === 2 && s.outcome === 3 && s.attempt === 1 && !b.enabled, '원래 거리 완료 이유 보존');
  check(sign > 0 ? s.netL === 11 && s.netR === 10 && s.progress > 0 : s.netL === 10 && s.netR === 11 && s.progress < 0, '후보정 반대 펄스를 순이동에서 차감');
}

// 계획 정지 P와 정렬 후진 A도 전시 후보정을 유지한다.
send(b, `C,1,${++id},D,1000`, 350); pulses(b, 6, 6);
send(b, `P,1,${id}`); b.advance(300);
check(state(b).phase === 4 && state(b).reason === 6 && state(b).outcome === 2 && !b.enabled, '계획정지 P: 허용차 내 후보정 생략');
send(b, `C,1,${++id},A,-100`, 350); pulses(b, 11, 11); b.advance(330);
check(state(b).phase === 4 && state(b).reason === 8 && state(b).outcome === 2 && !b.enabled, 'A 후진 정렬 정상완료·후보정 생략');

// 기존 회전 양방향/90·180도와 잔차 보정. 직선 후보정은 붙지 않는다.
for (const angle of [9000, -9000, 18000, -18000]) {
  let s = send(b, `C,1,${++id},T,${angle}`, 400);
  hardware(b, angle > 0 ? -190 : 190, angle > 0 ? 190 : -190);
  let sawSettling = false;
  for (let n = 0; n < 180 && state(b).phase !== 4; ++n) {
    const [l, r] = outputs(b); if (l && r) b.pulse(true, true);
    b.advance(25); if (!b.enabled) sawSettling = true;
  }
  s = send(b, 'Q');
  check(sawSettling && s.phase === 4 && s.reason === 3 && !b.enabled, 'T 기존 정착·잔차 보정 완료');
  check(Math.sign(s.angle) === Math.sign(angle) && Math.abs(s.angle - angle) <= 316, '엔코더 계산각의 기존 양자화');
  check(!s.attempt && !s.stage && !s.outcome && !s.midCount, 'T에 직선 후보정 중복 없음');
}

// 실제 Echo → ISR → sense::mm → engine.range → 모터 출력0 경로.
// 센서149/150/151mm는 차량 앞끝의 여유거리가 아닌 센서 측정값이다.
for (const [mode, target, op] of [['W', 0, 'C'], ['D', 1000, 'C'], ['J', 1, 'M']]) {
  b.width = [2915, 2915, 2915]; b.advance(450);
  const motionId = ++id, lease = op === 'M' ? ',2000' : '';
  send(b, `${op},1,${motionId},${mode},${target}${lease}`, 300);
  check(b.enabled, `${mode} 유효 먼 거리에서 출발`);
  // ISR 지연으로 명목 Echo 폭과 측정값은 다를 수 있어 계속 주행 쪽은 약171mm로 둔다.
  // 정확한151/150/149 정수 경계는 engine_boundary.ino에서도 별도로 검사한다.
  b.width[0] = 1000; b.advance(260); send(b, 'Q');
  check(latestFront(b) > 150 && b.enabled && state(b).reason === 0, `${mode}: 151mm 이상은 정지시키지 않음 (${latestFront(b)})`);
  const nearStart = b.receipts.length;
  b.width[0] = 875; b.advance(260); send(b, 'Q');
  const actualNear = records({ receipts: b.receipts.slice(nearStart) }, 'G').filter(r => r[2] === '0').map(r => +r[5]);
  check(actualNear.includes(150), `${mode}: 실제 전방 G 응답에 정확히150mm (관측 ${actualNear}; 상태 ${JSON.stringify(state(b))})`);
  check(!b.enabled && state(b).reason === 1, `${mode}: 유효150mm에 실제 출력0`);
  b.advance(300); send(b, 'Q');
  check(state(b).phase === 4 && !b.enabled, `${mode}: 앞벽 종료 완료`);
  send(b, `${op},1,${motionId},${mode},${target}${lease}`); send(b, `V,1,${motionId}`);
  check(!b.enabled && state(b).phase === 4, '장애물 치워도 완료한 명령은 반복하지 않음');
}

// 더 가까운 실제 관측과 명령 전 관측, 유효하지 않은 짧은 Echo/무응답 구분.
b.width[0] = 760; b.advance(300);
send(b, `C,1,${++id},D,1000`, 350);
check(latestFront(b) > 0 && latestFront(b) < 150 && !b.enabled && state(b).reason === 1, '명령수신 전150mm 미만 유효표본은 출발 차단');
b.width[0] = 50; b.advance(450); send(b, 'Q');
send(b, `C,1,${++id},D,1000`, 300);
check(latestFront(b) === -1 && b.enabled && !state(b).reason, '비정상 Echo는0mm로 오인하지 않음');
stop(b, id);
b.width[0] = 0; b.advance(450); send(b, 'Q');
send(b, `C,1,${++id},D,1000`, 300);
check(latestFront(b) === -1 && b.enabled, '무응답을 유효 가까운 거리로 만들지 않음(기존 정책)');
stop(b, id);

// 전방이 가까워도 일반 후진·수동 후진·정렬후진은 막지 않는다.
b.width = [875, 2915, 2915]; b.advance(400); send(b, 'Q');
for (const [mode, target, op] of [['D', -1000, 'C'], ['A', -1000, 'C'], ['J', -1, 'M']]) {
  send(b, `${op},1,${++id},${mode},${target}${op === 'M' ? ',600' : ''}`, 350);
  check(state(b).phase === 1 && !state(b).reason, `${mode} 후진은 전방150mm에 방해받지 않음`);
  hardware(b, -174, -192); stop(b, id);
}

// W 앞벽 정지는 전진 후 정상 후보정을 한다. 반대 방향1펄스는 전진에서 뺀다.
b.width[0] = 2915; b.advance(400); send(b, `C,1,${++id},W,0`, 350);
pulses(b, 12, 10); b.width[0] = 875; b.advance(190); send(b, 'Q');
check(state(b).reason === 1 && !b.enabled, 'W 앞벽 정착 단계');
b.advance(240); send(b, 'Q');
check(state(b).stage === 1 && state(b).wheel === 1 && state(b).quota === 1, 'W 오차2는 좌 한바퀴1펄스 후보정(고정3 아님)');
check(outputs(b)[0] < 0 && outputs(b)[1] === 0, 'W 앞벽 뒤에는 좌만 뒤로');
pulses(b, 1, 0); b.advance(330); send(b, 'Q');
check(state(b).phase === 4 && state(b).reason === 1 && state(b).netL === 11 && state(b).netR === 10 && !b.enabled, 'W 후보정 뒤 순이동·앞벽 이유 보존');

// T의 별도80mm 근접 보호가 다시 연결돼야 한다. 150mm 전진 기준과 혼동하지 않는다.
b.width = [2915, 2915, 2915]; b.advance(450);
send(b, `C,1,${++id},T,9000`, 350);
pulses(b, 2, 2); const beforePause = state(b).angle;
b.width[1] = 410; b.advance(400); send(b, 'Q');
check(state(b).phase === 2 && !b.enabled && state(b).reason === 0, '회전 중 측면약70mm이면 일시정지');
const retained = state(b).angle;
b.width[1] = 0; b.advance(450); send(b, 'Q');
check(state(b).phase === 2 && !b.enabled && state(b).angle === retained, '회전 결측은 보호를 해제하지 않으며 진행량 유지');
b.width[1] = 2915; b.advance(700); send(b, 'Q');
check(state(b).phase === 1 && b.enabled && state(b).angle === retained && retained >= beforePause, '새 유효 회복표본으로 같은 잔여 회전 재개');
stop(b, id);

// U/V 대기 중에도 이미 한 거리는 유지. 재개 뒤 전부를 다시 하지 않는다.
send(b, `C,1,${++id},D,1000`, 350); pulses(b, 5, 5); send(b, `U,1,${id}`);
const paused = state(b); b.advance(1500); send(b, 'Q');
check(state(b).phase === 2 && !b.enabled && state(b).progress === paused.progress, '일시정지시간은 진행량에서 빠지지 않음');
send(b, `V,1,${id}`, 260);
check(state(b).phase === 1 && b.enabled && state(b).progress === paused.progress, 'U/V 남은 동작 재개');
stop(b, id);

// 자동 C와 수동 M의 통신 단절 정책을 분리한다.
send(b, `C,1,${++id},D,1000`, 1800);
check(state(b).phase === 1 && b.enabled, '자동C는 통신 단절만으로 새 만료정지를 추가하지 않음');
stop(b, id);
for (const [mode, target] of [['J', 1], ['J', -1], ['T', 9000], ['T', -9000]]) {
  send(b, `M,1,${++id},${mode},${target},400`, 140);
  check(state(b).phase === 1 && b.enabled, '수동 입력 출발');
  send(b, `K,1,${id},1`, 180); b.advance(140);
  check(state(b).phase === 1 && b.enabled, '새 K는 최초 만료시간 이후까지 유지');
  b.advance(480); send(b, 'Q');
  check(state(b).phase === 4 && state(b).reason === 5 && !b.enabled && state(b).attempt === 0, '수동 만료는 취소·후보정 없음');
  send(b, `K,1,${id},2`); send(b, `M,1,${id},${mode},${target},400`);
  check(state(b).phase === 4 && !b.enabled, '늦은 K/중복M은 재출발하지 않음');
}

// 후보정 중 STOP도 즉시 끊고 다음 정착 후 자동 재구동하지 않는다.
send(b, `C,1,${++id},D,100`, 350); pulses(b, 14, 10); b.advance(300); send(b, 'Q');
check(state(b).stage === 1 && outputs(b)[0] < 0, 'STOP 시험을 위해 실제 후보정에 진입');
stop(b, id); send(b, `V,1,${id}`);
check(!b.enabled && state(b).phase === 4 && state(b).outcome === 5, '후보정 STOP 뒤 비재개');

send(b, `C,1,${++id},D,-1000`, 350);
const reboot = create(b.memory); send(reboot, 'Q');
check(state(reboot).boot === 2 && state(reboot).id === 0 && !reboot.enabled, 'EEPROM 부팅번호 증가·출력0·명령 없음');
send(reboot, `C,1,${id},D,-1000`);
check(records(reboot, 'E').at(-1)[3] === 'WRONG_BOOT' && !reboot.enabled, '이전 부팅 명령 거절');
check(b.rxOverruns === 0 && reboot.rxOverruns === 0, '시험 중 UART 수신 오버런 없음');
const gap = b.minSp - (0x100 + memory.static_sram_bytes);
check(gap > 100, '모의 중 관측한 정적영역/스택 사이 여유');
console.log(JSON.stringify({ passed: true, checks, firmware: 'UC3M/11', hex_sha256: image.sha256,
  flash_bytes: memory.flash_bytes, static_sram_bytes: memory.static_sram_bytes,
  observed_stack_gap_bytes: gap, hardware_access: false,
  scope: '최종 HEX AVR 명령/센서 Echo/엔코더 ISR/UART/PWM/STBY 모의. 실차 거리·각·제동거리 미확인.' }, null, 2));
