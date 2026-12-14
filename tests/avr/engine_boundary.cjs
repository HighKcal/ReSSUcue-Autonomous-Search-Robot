'use strict';
const assert = require('node:assert/strict');
const { Board, loadImage } = require('./avr_board.cjs');
const board = new Board(loadImage(process.argv[2]));
board.advance(350);
const lines = board.receipts.map(row => row.line);
assert(!lines.some(line => line.startsWith('FAIL')), lines.join('\n'));
const passed = lines.find(line => /^PASS,\d+$/.test(line));
assert(passed, `AVR 경계시험 완료 응답 없음: ${lines}`);
console.log(JSON.stringify({ passed: true, avr_engine_checks: Number(passed.split(',')[1]),
  hardware_access: false, scope: '동일 제출 엔진의 정수149/150/151mm·신선도999/1000ms·회전80/81mm 경계' }, null, 2));
