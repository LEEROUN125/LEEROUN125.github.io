{
// 스팸 수집을 줄이려고 이메일 주소를 스크립트로 조립합니다.
const mail = document.getElementById('email');
mail.href = 'mailto:' + ['rounlee', 'vt.edu'].join('@');

// ---------- 첫 화면: 모르는 곳을 찾아다니며 해안과 해저를 매핑하는 무인 보트 ----------
const cv = document.getElementById('terrain'), g = cv.getContext('2d');
const still = matchMedia('(prefers-reduced-motion: reduce)');
const WARM = 15;                                        // 첫 장면까지 미리 진행해 둘 시간(초)
const SPEED = 1.35, SWATH = 1.5, LIDAR = 4.2, FOV = 2.3; // 보트 속도, 소나 반폭, LiDAR 거리와 시야각
const X0 = 21, YA = -5, YB = 6.2, NX = 250, NY = 70;    // 점군 격자
const CELL = .5, YMIN = -2.2;                           // 경로 계획 격자

const sm = v => 1 / (1 + Math.exp(-v));
const shore = x => 3.3 + .75 * Math.sin(x * .55 + .4) + .4 * Math.sin(x * 1.15 + 1);
const height = (x, y) => {                              // 0이 수면, 음수는 해저, 양수는 육지
  const d = y - shore(x);
  return -1.45 + .3 * Math.sin(x * .7 + y * .5) + .22 * Math.sin(x * 1.4 - y * 1.2) + 1.75 * sm(d * 2.6)
    + Math.max(0, d) * (.2 + .13 * Math.sin(x * .9 + 2) + .07 * Math.sin(x * 2.1))
    + 2.2 * Math.exp(-((x - 3) ** 2 / .9 + (y - .7) ** 2 / .5));
};
const stops = [[-1.9, 158, 104, 196], [-.5, 246, 142, 178], [0, 240, 138, 60], [.9, 255, 241, 223]];
const colour = z => {
  let i = 0; while (i < 2 && z > stops[i + 1][0]) i++;
  const a = stops[i], b = stops[i + 1], f = Math.min(1, Math.max(0, (z - a[0]) / (b[0] - a[0])));
  return [1, 2, 3].map(k => Math.round(a[k] + (b[k] - a[k]) * f)).join();
};
const pts = [];
for (let j = NY; j--;) for (let i = 0; i < NX; i++) {
  const x = -X0 + 2 * X0 * (i + (j % 2) / 2) / NX, y = YA + (YB - YA) * j / NY, z = height(x, y);
  pts.push({ x, y, z, rgb: colour(z), seen: -1e9, old: false });
}
const sample = pts.filter((p, i) => i % 5 === 0 && p.y > YMIN - .8 && p.z < 1.2);

// ---------- 투영 ----------
let W = 0, H = 0, S = 1, cx = 0, cy = 0, XL = 0;
const project = (x, y, z) => {
  const dy = y + 13, dz = z - 7, depth = dy * .9 - dz * .436;
  return [cx + S * x / depth, cy - S * (dy * .436 + dz * .9) / depth, depth];
};
const resize = () => {
  const r = cv.getBoundingClientRect(), d = Math.min(devicePixelRatio || 1, 2);
  W = r.width; H = r.height; cv.width = W * d; cv.height = H * d; g.setTransform(d, 0, 0, d, 0, 0);
  S = Math.min(Math.max(W * .6, 390), 780); cx = W / 2; cy = 0; cy = H - 74 - project(0, YMIN, 0)[1];
  for (const p of pts) p.s = project(p.x, p.y, p.z);
  const xl = Math.min(10, Math.floor(W / 2 / S * 12.2 * .86 / CELL) * CELL);
  if (xl !== XL) { XL = xl; begin(); }
};

// ---------- 탐사 ----------
let t = 0, boat, path, goal, goalGain, planned, wake, resetAt, nodes;
const free = (x, y) => Math.abs(x) <= XL && y >= YMIN && [0, 1, 2, 3, 4, 5, 6, 7].every(k => height(x + .9 * Math.cos(k * .785), y + .9 * Math.sin(k * .785)) < -.12);
const gain = (x, y) => {                                // 그 자리에서 새로 볼 수 있는 점의 수
  let n = 0;
  for (const p of sample) if (p.seen < 0 && Math.abs(p.x) < XL + 1) {
    const d = (p.x - x) ** 2 + (p.y - y) ** 2;
    if (p.z < 0 ? d < SWATH * SWATH : d < 9) n++;
  }
  return n;
};
const plan = () => {                                    // 이득 / 이동 거리가 가장 큰 곳으로 (Dijkstra)
  const list = nodes.map(n => Object.assign(n, { d: Infinity, from: null, done: false }));
  let s = list[0]; for (const n of list) if (Math.hypot(n.x - boat.x, n.y - boat.y) < Math.hypot(s.x - boat.x, s.y - boat.y)) s = n;
  s.d = 0; const open = [s];
  while (open.length) {
    let k = 0; for (let i = 1; i < open.length; i++) if (open[i].d < open[k].d) k = i;
    const n = open.splice(k, 1)[0]; if (n.done) continue; n.done = true;
    for (const m of n.near) { const d = n.d + Math.hypot(m.x - n.x, m.y - n.y); if (d < m.d) { m.d = d; m.from = n; open.push(m); } }
  }
  let best = null, top = 0;
  for (const n of list) if (n.d < Infinity && n.d > .9) { n.g = gain(n.x, n.y); const v = n.g / (n.d + 2.2); if (n.g > 14 && v > top) { top = v; best = n; } }
  planned = t; goal = best; path = [];
  if (best) { goalGain = best.g; for (let n = best; n; n = n.from) path.unshift(n); }
};
const begin = () => {                                   // 새 탐사 시작
  const at = new Map(); nodes = [];
  for (let i = -XL / CELL; i <= XL / CELL; i++) for (let j = 0; j < 14; j++) {
    const n = { x: i * CELL, y: YMIN + j * CELL, near: [] }; if (free(n.x, n.y)) { nodes.push(n); at.set(i + ',' + j, n); n.i = i; n.j = j; }
  }
  for (const n of nodes) for (let a = -1; a < 2; a++) for (let b = -1; b < 2; b++) { const m = at.get((n.i + a) + ',' + (n.j + b)); if (m && m !== n) n.near.push(m); }
  for (const p of pts) { p.seen = -1e9; p.old = false; }
  t = 0; resetAt = -1e9; wake = []; boat = { x: -XL * .15, y: -1.2, yaw: 0 }; plan();
  for (let i = 0; i < WARM * 10; i++) step(.1);
};
const step = dt => {
  t += dt;
  if (!goal) {                                          // 다 봤으면 잠시 멈췄다가 지도를 지우고 다시
    if (t - planned > 3) { for (const p of pts) { p.old = p.seen > 0; p.seen = -1e9; } resetAt = t; plan(); }
    return;
  }
  while (path.length > 1 && Math.hypot(path[0].x - boat.x, path[0].y - boat.y) < .55) path.shift();
  const q = path[0], left = Math.hypot(goal.x - boat.x, goal.y - boat.y);
  let e = Math.atan2(q.y - boat.y, q.x - boat.x) - boat.yaw; e = Math.atan2(Math.sin(e), Math.cos(e));
  boat.yaw += Math.max(-2.4 * dt, Math.min(2.4 * dt, e * 4 * dt));
  const v = SPEED * (Math.abs(e) > .6 ? .35 : 1), c = Math.cos(boat.yaw), s = Math.sin(boat.yaw);
  boat.x += v * c * dt; boat.y += v * s * dt;
  wake.push([boat.x, boat.y, t]); while (wake.length && t - wake[0][2] > 5) wake.shift();
  for (const p of pts) {
    const dx = p.x - boat.x, dy = p.y - boat.y, r = dx * dx + dy * dy; if (r > LIDAR * LIDAR) continue;
    const f = dx * c + dy * s, l = dy * c - dx * s;
    if (p.z < 0 ? Math.abs(f) < .22 && Math.abs(l) < SWATH : Math.abs(Math.atan2(l, f)) < FOV / 2) p.seen = t;
  }
  if (left < .7 || t - planned > 14 || (t - planned > 1.5 && Math.round(t * 20) % 20 === 0 && gain(goal.x, goal.y) < goalGain * .2)) plan();
};

// ---------- 그리기 ----------
const line = (list, close) => { g.beginPath(); list.forEach((q, i) => i ? g.lineTo(q[0], q[1]) : g.moveTo(q[0], q[1])); if (close) g.closePath(); };
const hull = p => {                                     // 볼록 껍질
  p = p.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const half = q => { const o = []; for (const c of q) { while (o.length > 1 && (o.at(-1)[0] - o.at(-2)[0]) * (c[1] - o.at(-2)[1]) - (o.at(-1)[1] - o.at(-2)[1]) * (c[0] - o.at(-2)[0]) <= 0) o.pop(); o.push(c); } o.pop(); return o; };
  return half(p).concat(half(p.reverse()));
};
const drawBoat = () => {
  const c = Math.cos(boat.yaw), s = Math.sin(boat.yaw), z0 = .03 * Math.sin(t * 2.1), tilt = .025 * Math.sin(t * 1.7);
  const at = (f, l, h) => project(boat.x + f * c - l * s, boat.y + f * s + l * c, h + z0 + f * tilt);
  const block = (shape, lo, hi, side, top) => {
    const a = shape.map(q => at(q[0], q[1], lo)), b = shape.map(q => at(q[0], q[1], hi));
    line(hull(a.concat(b)), 1); g.fillStyle = side; g.fill(); line(b, 1); g.fillStyle = top; g.fill();
  };
  const pontoon = l => [[-.62, l - .11], [.4, l - .11], [.74, l], [.4, l + .11], [-.62, l + .11]];
  g.globalAlpha = .45; line(hull([-.34, .34].flatMap(l => pontoon(l).map(q => at(q[0] - .05, q[1], -.06)))), 1); g.fillStyle = '#2c0615'; g.fill(); g.globalAlpha = 1;
  for (const l of (c > 0 ? [.34, -.34] : [-.34, .34])) block(pontoon(l), 0, .2, '#cf9f8f', '#fff1df');
  block([[-.42, -.42], [.3, -.42], [.3, .42], [-.42, .42]], .24, .32, '#b98577', '#fbdcc4');
  block([[-.36, -.17], [0, -.17], [0, .17], [-.36, .17]], .32, .52, '#cf9f8f', '#fff1df');
  const m = at(.12, 0, .32), k = at(.12, 0, .86), u = S / k[2];
  g.strokeStyle = '#fff1df'; g.lineWidth = Math.max(2, u * .05); g.lineCap = 'round'; line([m, k]); g.stroke();
  g.fillStyle = '#f08a3c'; g.beginPath(); g.arc(k[0], k[1], Math.max(3.5, u * .1), 0, 7); g.fill();
};
const rnd = i => { const v = Math.sin(i * 127.1 + 3.7) * 43758.5453; return v - Math.floor(v); };
const glints = Array.from({ length: 80 }, (_, i) => ({ x: -17 + 34 * rnd(i), y: YA + 9 * rnd(i + 500), k: i }));
const root = (f, a, b) => { for (let i = 0; i < 22; i++) { const m = (a + b) / 2; if (f(m) > 0) b = m; else a = m; } return (a + b) / 2; };
const coast = [], islet = [];                           // 수면과 땅이 만나는 선
for (let x = -40; x <= 40; x += .2) coast.push([x, root(y => height(x, y), shore(x) - 1.6, shore(x) + 1.6)]);
for (let a = 0; a < 6.28; a += .2) { const at = q => height(3 + q * Math.cos(a), .7 + q * Math.sin(a)); const q = root(v => -at(v), 0, 1.3); islet.push([3 + q * Math.cos(a), .7 + q * Math.sin(a)]); }
const draw = () => {
  g.clearRect(0, 0, W, H);
  const fade = Math.max(0, 1 - (t - resetAt) / 2.5);
  const shoreline = coast.map(q => project(q[0], q[1], 0)), ring = islet.map(q => project(q[0], q[1], 0));
  g.beginPath(); shoreline.forEach((q, i) => i ? g.lineTo(q[0], q[1]) : g.moveTo(q[0], q[1])); g.lineTo(W + 900, H); g.lineTo(-900, H); g.closePath();
  ring.forEach((q, i) => i ? g.lineTo(q[0], q[1]) : g.moveTo(q[0], q[1])); g.closePath();
  g.fillStyle = '#3b1440'; g.fill('evenodd');           // 바다
  g.strokeStyle = 'rgba(255,241,223,.3)'; g.lineWidth = 1.3; line(shoreline); g.stroke(); line(ring, 1); g.stroke();
  for (const p of pts) {
    const [x, y, d] = p.s; if (x < -3 || x > W + 3 || y > H + 3) continue;
    const age = t - p.seen, on = age < 1e6, a = on ? .8 + .2 * Math.exp(-age / 1.2) : p.old ? .16 + .64 * fade : .16;
    g.fillStyle = `rgba(${on || (p.old && fade) ? p.rgb : '222,140,160'},${a})`;
    const s = Math.min(3.2, (on ? 34 : 25) / d) * (age < .25 ? 1.3 : 1); g.fillRect(x, y, s, s);
  }
  g.lineCap = 'round'; g.lineWidth = 1.2;                // 물결
  for (const q of glints) {
    const x = q.x + .25 * Math.sin(t * .5 + q.k), a = .12 + .14 * Math.sin(t * .9 + q.k * 2.4); if (a < .03 || height(x, q.y) > -.15) continue;
    const p = project(x, q.y, 0), w = 170 / p[2]; g.strokeStyle = `rgba(255,241,223,${a})`; line([[p[0] - w, p[1]], [p[0] + w, p[1]]]); g.stroke();
  }
  const c = Math.cos(boat.yaw), s = Math.sin(boat.yaw), ground = (f, l) => { const x = boat.x + f * c - l * s, y = boat.y + f * s + l * c; return project(x, y, height(x, y)); };
  const fan = [project(boat.x, boat.y, 0)]; for (let i = -10; i <= 10; i++) fan.push(ground(0, SWATH * i / 10));   // 소나
  line(fan, 1); g.fillStyle = 'rgba(222,120,160,.34)'; g.fill(); line(fan.slice(1)); g.strokeStyle = 'rgba(255,190,205,.9)'; g.lineWidth = 1.6; g.stroke();
  const top = project(boat.x + .12 * c, boat.y + .12 * s, .86), beam = [top];                                        // LiDAR
  for (let i = 0; i <= 26; i++) {
    const a = boat.yaw - FOV / 2 + FOV * i / 26; let r = .4, x, y;
    for (; r < LIDAR; r += .12) { x = boat.x + r * Math.cos(a); y = boat.y + r * Math.sin(a); if (height(x, y) > .45) break; }
    beam.push(project(x, y, Math.max(0, height(x, y))));
  }
  line(beam, 1); g.fillStyle = 'rgba(240,138,60,.13)'; g.fill(); g.strokeStyle = 'rgba(240,138,60,.55)'; g.lineWidth = 1; g.stroke();
  if (goal) {                                           // 다음에 갈 곳
    g.strokeStyle = 'rgba(255,241,223,.95)'; g.lineWidth = 2; g.setLineDash([2, 6]);
    line([project(boat.x + .8 * c, boat.y + .8 * s, 0)].concat(path.map(n => project(n.x, n.y, 0)))); g.stroke(); g.setLineDash([]);
    const q = project(goal.x, goal.y, 0), r = 230 / q[2] * (1 + .12 * Math.sin(t * 4));
    g.beginPath(); g.ellipse(q[0], q[1], r, r * .42, 0, 0, 7); g.stroke();
    g.fillStyle = '#fff1df'; g.beginPath(); g.ellipse(q[0], q[1], 3.2, 2.2, 0, 0, 7); g.fill();
  }
  for (const side of [-1, 1]) for (let i = 1; i < wake.length; i += 2) {                                             // 항적
    const [x, y, w] = wake[i], b = wake[i - 1], age = t - w; if (age < .35) continue;
    const a = Math.atan2(y - b[1], x - b[0]), o = side * (.3 + age * .13), p = project(x - o * Math.sin(a), y + o * Math.cos(a), 0);
    g.fillStyle = `rgba(255,241,223,${.5 * (1 - age / 5)})`; g.fillRect(p[0], p[1], 2, 1.4);
  }
  drawBoat();
  if (boat.y > .7 && Math.abs(boat.x - 3) < 2.5) {      // 섬 뒤를 지날 때는 섬이 보트를 가림
    const rim = islet.concat([]).map(q => project(q[0], q[1], 0)).concat([project(3, .7, height(3, .7))]);
    line(hull(rim), 1); g.fillStyle = '#5e1430'; g.fill();
    for (const p of pts) if (p.z > 0 && Math.hypot(p.x - 3, p.y - .7) < 1.2) { g.fillStyle = `rgba(${p.seen > 0 ? p.rgb : '222,140,160'},${p.seen > 0 ? .85 : .2})`; g.fillRect(p.s[0], p.s[1], 2.4, 2.4); }
  }
};

let last = 0, visible = true, frame = 0;
const loop = now => {
  frame = 0; if (!visible || still.matches) return;
  if (now - last > 30) { step(Math.min(.1, (now - last) / 1000)); last = now; draw(); }
  frame = requestAnimationFrame(loop);
};
const start = () => { if (!frame && visible && !still.matches) { last = performance.now(); frame = requestAnimationFrame(loop); } };
const ro = new ResizeObserver(() => { resize(); draw(); }); ro.observe(cv);
const io = new IntersectionObserver(e => { visible = e[0].isIntersecting; start(); }); io.observe(cv);
still.addEventListener('change', start);
}
