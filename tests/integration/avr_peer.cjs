// Python이 만든 바이트만 보드에 입력한다. 시험 PC의 USB나 네트워크는 열지 않는다.
'use strict';
const path = require('node:path');
const readline = require('node:readline');
const { Board, loadImage } = require('../avr/avr_board.cjs');
const image = loadImage(path.resolve(__dirname, '../fixtures/uno/ressucue.ino.hex'));
const board = new Board(image);
const rl = readline.createInterface({ input: process.stdin });
let position = 0;
let nextPulse = 0;
let x = 0, y = 0, heading = 0;  // 출발 방향은 +x, 왼쪽은 +y다.

// 실험용 직각 벽 선분. 목적지나 회전 목록을 PC에 알려주지 않는다.
// 각 변에 광선을 쏴 가장 가까운 교점까지의 거리로 모의 Echo 폭을 만든다.
function mazeRanges(msg) {
  const end = msg.start_range + msg.offset, start = end - msg.width;
  const h = msg.width / 2;
  const walls = [[-480,-h]];
  if (msg.sides.includes(2)) walls.push([start,-h], [start,-msg.right_depth], [end,-msg.right_depth]);
  walls.push([end,-h]);
  if (!msg.wall) walls.push([1800,-h], [1800,h]);
  walls.push([end,h]);
  if (msg.sides.includes(1)) walls.push([end,1100], [start,1100], [start,h]);
  walls.push([-480,h], [-480,-h]);
  return [0,1,-1].map(side => {
    const beam = heading + side*Math.PI/2;
    const dx = Math.cos(beam), dy = Math.sin(beam);
    const along = side ? msg.side_offset : msg.offset;
    // 측면 센서의 좌우 간격은 이 가상 로봇에서만 ±90 mm라고 놓는다.
    const sx = x + along*Math.cos(heading) - side*90*Math.sin(heading);
    const sy = y + along*Math.sin(heading) + side*90*Math.cos(heading);
    let distance = Infinity;
    for (let i=1; i<walls.length; i++) {
      const [ax,ay] = walls[i-1], [bx,by] = walls[i];
      const ex = bx-ax, ey = by-ay, det = dx*ey-dy*ex;
      if (Math.abs(det) < 1e-8) continue;
      const alongRay = ((ax-sx)*ey-(ay-sy)*ex)/det;
      const alongWall = ((ax-sx)*dy-(ay-sy)*dx)/det;
      if (alongRay>0 && alongWall>=0 && alongWall<=1) distance = Math.min(distance,alongRay);
    }
    if (!Number.isFinite(distance)) throw new Error('가상 차체가 벽 경계를 벗어났습니다.');
    return distance;
  });
}

function signs() {
  const d = board.cpu.data, left = d[0x44] & 0xf0, right = d[0x80] & 0xf0;
  const l = left === 0x80 ? d[0x47] : left === 0x20 ? -d[0x48] : 0;
  const r = right === 0x20 ? d[0x8a] : right === 0x80 ? -d[0x88] : 0;
  return board.enabled ? [Math.sign(l), Math.sign(r)] : [0, 0];
}

// 가상 직각 통로 안에서 두 바퀴가 명령 방향대로 일정한 속도로 움직인다고 가정한다.
// 실제 관성·바닥 마찰·빔 반사·전원 강하를 모사하지 않는다. Echo/TRIG와 PWM은 실제 HEX가 처리한다.
rl.on('line', line => {
  const msg = JSON.parse(line);
  board.outgoing.push(...Buffer.from(msg.input, 'ascii'));
  const end = board.ms + msg.interval;
  while (board.ms < end) {
    const [l,r] = signs();
    if (!l && !r) {
      nextPulse = board.ms + msg.period;
    } else if (board.ms >= nextPulse) {
      board.pulse(Boolean(l), Boolean(r));
      const delta = (l+r) * msg.mm_per_edge / 2;
      const yaw = (r-l) * msg.mm_per_edge / msg.track_mm;
      x += Math.cos(heading+yaw/2)*delta;
      y += Math.sin(heading+yaw/2)*delta;
      heading += yaw;
      position += delta;
      nextPulse += msg.period;
    }
    // 60 cm 통로의 입구를 지나야 옆길이 감지된다. 명령 번호나 PC 판단을 참조하지 않는다.
    const front = Math.max(100, msg.start_range - position);
    const inOpening = front + msg.offset - msg.side_offset <= msg.width;
    const mm = msg.full ? mazeRanges(msg) :
      [front, ...[1, 2].map(ch => inOpening && msg.sides.includes(ch) ? 710 : 200)];
    board.width = mm.map(v => Math.round(2000 * v / 343));
    board.advance(1);
  }
  const result = {
    lines: board.receipts.splice(0).map(x => x.line), ms: board.ms,
    enabled: board.enabled, overrun: board.rxOverruns, position, pwm: signs(), x, y, heading,
  };
  process.stdout.write(JSON.stringify(result) + '\n');
});
