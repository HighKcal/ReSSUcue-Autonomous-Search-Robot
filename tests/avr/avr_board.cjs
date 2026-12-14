/*
 * 실제 HEX의 AVR 명령을 실행하는 무장비 시험기. 네트워크/직렬/업로드 API 없음.
 * ATmega328P 16MHz, 타이머·포트·UART·EEPROM은 AVR8js 0.21.1에서 실행한다.
 * 센서/바퀴의 물리 거동은 모형이다. Echo 폭과 엔코더 상승 에지를 시험이 넣는다.
 */
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const crypto = require('node:crypto');
// 기본은 npm install한 모듈. 검증 환경의 별도 설치본을 명시할 수도 있다.
const avr = require(process.env.RESSUCUE_AVR8JS || 'avr8js');
const CYCLES_MS = 16000;

function loadImage(hex) {
  const flash = new Uint8Array(32768);
  for (const line of fs.readFileSync(hex, 'utf8').trim().split(/\r?\n/)) {
    assert(line.startsWith(':'), 'Intel HEX record');
    const row = Buffer.from(line.slice(1), 'hex');
    assert.equal(row.length, row[0] + 5);
    assert.equal(row.reduce((sum, n) => sum + n, 0) & 255, 0, 'HEX checksum');
    if (row[3] === 0) flash.set(row.subarray(4, 4 + row[0]), row.readUInt16BE(1));
    else assert([1, 3, 5].includes(row[3]) || (row[3] === 4 && row.readUInt16BE(4) === 0));
  }
  return { flash, sha256: crypto.createHash('sha256').update(fs.readFileSync(hex)).digest('hex') };
}

class Board {
  constructor(image, memory) {
    const cpu = this.cpu = new avr.CPU(new Uint16Array(image.flash.buffer.slice(0)));
    this.b = new avr.AVRIOPort(cpu, avr.portBConfig);
    this.c = new avr.AVRIOPort(cpu, avr.portCConfig);
    this.d = new avr.AVRIOPort(cpu, avr.portDConfig);
    this.timers = [new avr.AVRTimer(cpu, avr.timer0Config), new avr.AVRTimer(cpu, avr.timer1Config), new avr.AVRTimer(cpu, avr.timer2Config)];
    this.memory = memory || new avr.EEPROMMemoryBackend(1024);
    this.eeprom = new avr.AVREEPROM(cpu, this.memory);
    const uart = this.uart = new avr.AVRUSART(cpu, avr.usart0Config, 16000000);

    // AVR8js 0.21.1의 UART 호환 보완. 읽기 전용 플래그를 Arduino 초기화가
    // 지우지 않게 하며 실제 ATmega의 2단계 수신 FIFO+시프트레지스터를 반영한다.
    // 설치된 모듈 파일이나 제품 펌웨어를 바꾸지 않는다.
    const wa = cpu.writeHooks[0xc0], wb = cpu.writeHooks[0xc1];
    cpu.writeHooks[0xc0] = (v, o, a, m) => {
      const result = wa(v, o, a, m); cpu.data[0xc0] |= o & 0xbc;
      if (!(v & 0x40)) cpu.data[0xc0] |= o & 0x40;
      if (o & 0x80) cpu.setInterruptFlag(uart.RXC);
      return result;
    };
    cpu.writeHooks[0xc1] = (v, o, a, m) => {
      const pending = cpu.data[0xc0] & 0x80, result = wb(v, o, a, m);
      if (pending && (v & 0x10) && (o & 0x10)) cpu.setInterruptFlag(uart.RXC);
      return result;
    };
    this.rxFifo = []; this.rxOverruns = 0;
    const receive = uart.writeByte.bind(uart);
    uart.writeByte = (value, immediate = false) => {
      if (!immediate) {
        if (this.rxFifo.length >= 3) { this.rxFifo.pop(); ++this.rxOverruns; cpu.data[0xc0] |= 8; }
        return receive(value, false);
      }
      if (this.rxFifo.length >= 3) { ++this.rxOverruns; cpu.data[0xc0] |= 8; return; }
      this.rxFifo.push(value); uart.rxByte = this.rxFifo[0]; cpu.setInterruptFlag(uart.RXC);
    };
    cpu.readHooks[0xc6] = () => {
      const value = this.rxFifo.shift() ?? 0;
      if (this.rxFifo.length) { uart.rxByte = this.rxFifo[0]; cpu.setInterruptFlag(uart.RXC); }
      else { uart.rxByte = 0; cpu.clearInterrupt(uart.RXC); cpu.data[0xc0] &= ~8; }
      return value;
    };
    this.receipts = []; this.outgoing = []; this.rxAt = 0;
    this.width = [2915, 2915, 2915]; // 기본 약500mm
    this.triggers = []; this.transitions = []; this.minSp = 0x8ff;
    uart.onLineTransmit = line => this.receipts.push({ ms: this.ms, line: line.trim() });
    this.b.addListener((v, o) => {
      if ((v ^ o) & 8) this.transitions.push({ ms: this.ms, enabled: Boolean(v & 8) });
      if (!(v & 1) && (o & 1)) this.echo(1, this.b, 4);
    });
    this.d.addListener((v, o) => { if (!(v & 16) && (o & 16)) this.echo(0, this.d, 7); });
    this.c.addListener((v, o) => { if (!(v & 1) && (o & 1)) this.echo(2, this.c, 1); });
    this.d.setPin(2, true); this.d.setPin(3, true);
  }
  get ms() { return this.cpu.cycles / CYCLES_MS; }
  get enabled() { return this.b.pinState(3) === avr.PinState.High; }
  echo(sensor, port, pin) {
    this.triggers.push({ sensor, ms: this.ms });
    const width = this.width[sensor];
    if (!width) return;
    this.cpu.addClockEvent(() => port.setPin(pin, true), 3200);
    this.cpu.addClockEvent(() => port.setPin(pin, false), 3200 + width * 16);
  }
  advance(ms) {
    const cpu = this.cpu, until = cpu.cycles + ms * CYCLES_MS;
    while (cpu.cycles < until) {
      if (this.outgoing.length && cpu.cycles >= this.rxAt && this.uart.rxEnable && !this.uart.rxBusy) {
        this.uart.writeByte(this.outgoing.shift()); this.rxAt = cpu.cycles + 1400;
      }
      avr.avrInstruction(cpu); cpu.tick();
      if (cpu.SP > 0x100) this.minSp = Math.min(this.minSp, cpu.SP);
    }
  }
  send(line) { this.outgoing.push(...Buffer.from(line + '\n', 'ascii')); }
  pulse(left = true, right = true) {
    if (left) this.d.setPin(2, false); if (right) this.d.setPin(3, false);
    this.advance(0.2);
    if (left) this.d.setPin(2, true); if (right) this.d.setPin(3, true);
    this.advance(0.2);
  }
}
module.exports = { Board, loadImage };
