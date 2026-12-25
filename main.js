{
// 스팸 수집을 줄이려고 이메일 주소를 스크립트로 조립합니다.
const mail = document.getElementById('email');
mail.href = 'mailto:' + ['rounlee', 'vt.edu'].join('@');

// ---------- 첫 화면: 시야각이 좁은 LiDAR로 지형을 매핑하는 로봇 ----------
const cv = document.getElementById('terrain'), g = cv.getContext('2d');
const still = matchMedia('(prefers-reduced-motion: reduce)');
const FOV = 70 * Math.PI / 180, RANGE = 4.6, LAP = 34;       // 시야각, 거리, 한 바퀴(초)
const RX = 5.4, RY = 2.1;                                     // 로봇이 도는 타원
const NX = 240, NY = 60, X0 = 21, Y0 = 6;                     // 지형 격자와 크기

const height = (x, y) =>
  .55 * Math.sin(x * .62 + .8) * Math.cos(y * .55) + .34 * Math.sin(x * 1.25 - y * .9)
  + .16 * Math.sin(x * 2.7 + y * 1.9) + 1.5 * Math.exp(-((x - 1) ** 2 / 5 + (y - 5.2) ** 2 / 3))
  + 1.1 * Math.exp(-((x + 7.5) ** 2 / 7 + (y - 4) ** 2 / 4)) + 1.3 * Math.exp(-((x - 9) ** 2 / 6 + (y - 3.6) ** 2 / 4));

const pts = [];
for (let j = NY; j--;) for (let i = 0; i < NX; i++) {
  const x = -X0 + 2 * X0 * (i + (j % 2) / 2) / NX, y = -Y0 + 2 * Y0 * j / NY;
  pts.push({ x, y, z: height(x, y), seen: -1e9 });
}
const ramp = [[214, 98, 122], [240, 138, 60], [255, 241, 223]];
const colour = z => {
  const t = Math.min(1.999, Math.max(0, (z + .8) / 1.25)), k = t | 0, f = t - k;
  return ramp[k].map((c, i) => Math.round(c + (ramp[k + 1][i] - c) * f)).join();
};
for (const p of pts) p.rgb = colour(p.z);

let W = 0, H = 0, S = 1, cx = 0, cy = 0;
const project = (x, y, z) => {                                // 앞쪽 위에서 내려다보는 원근 투영
  const dy = y + 13, dz = z - 5.6, c = .94, s = .342;
  const depth = dy * c - dz * s, up = dy * s + dz * c;
  return [cx + S * x / depth, cy - S * up / depth, depth];
};
const resize = () => {
  const r = cv.getBoundingClientRect(), d = Math.min(devicePixelRatio || 1, 2);
  W = r.width; H = r.height; cv.width = W * d; cv.height = H * d; g.setTransform(d, 0, 0, d, 0, 0);
  S = Math.min(Math.max(W * .62, 400), 820); cx = W / 2;
  cy = 0; cy = H - 26 - project(0, -RY - .9, height(0, -RY - .9))[1];      // 경로 앞쪽까지 화면에 들어오게
  for (const p of pts) p.s = project(p.x, p.y, p.z);
};

const pose = t => {
  const a = -Math.PI / 2 + 2 * Math.PI * t / LAP;
  const x = RX * Math.cos(a), y = RY * Math.sin(a);
  return { x, y, z: height(x, y), yaw: Math.atan2(RY * Math.cos(a), -RX * Math.sin(a)) };
};
const scan = (t, r) => {
  for (const p of pts) {
    const dx = p.x - r.x, dy = p.y - r.y;
    if (dx * dx + dy * dy > RANGE * RANGE) continue;
    let d = Math.atan2(dy, dx) - r.yaw; d = Math.atan2(Math.sin(d), Math.cos(d));
    if (Math.abs(d) < FOV / 2) p.seen = t;
  }
};
const line = (list, close) => {
  g.beginPath(); list.forEach((q, i) => i ? g.lineTo(q[0], q[1]) : g.moveTo(q[0], q[1])); if (close) g.closePath();
};
const robot = (r, t) => {
  const [px, py, d] = project(r.x, r.y, r.z), u = S / d;
  const at = (f, l, h) => project(r.x + f * Math.cos(r.yaw) - l * Math.sin(r.yaw), r.y + f * Math.sin(r.yaw) + l * Math.cos(r.yaw), r.z + h);
  g.fillStyle = 'rgba(40,6,20,.55)'; g.beginPath(); g.ellipse(px, py, u * .5, u * .16, 0, 0, 7); g.fill();
  g.lineCap = g.lineJoin = 'round'; g.strokeStyle = '#fff1df'; g.lineWidth = Math.max(2, u * .07);
  [[.4, .2, 0], [.4, -.2, 1], [-.4, .2, 1], [-.4, -.2, 0]].forEach(([f, l, ph]) => {   // 네 다리
    const w = t * 7 + ph * Math.PI, st = .13 * Math.cos(w), up = Math.max(0, Math.sin(w)) * .1;
    line([at(f, l, .52), at(f - .1, l, .27), at(f + st, l, up)]); g.stroke();
  });
  g.fillStyle = '#fff1df';
  for (const h of [.46, .66]) { line([at(.52, .2, h), at(.52, -.2, h), at(-.52, -.2, h), at(-.52, .2, h)], 1); g.fill(); g.lineWidth = 1; g.stroke(); }
  line([at(.52, .2, .46), at(.52, -.2, .46), at(-.52, -.2, .46), at(-.52, .2, .46), at(-.52, .2, .66), at(-.52, -.2, .66), at(.52, -.2, .66), at(.52, .2, .66)], 1); g.fill();
  const e = at(.4, 0, .82); g.fillStyle = '#f08a3c'; g.beginPath(); g.arc(e[0], e[1], u * .1, 0, 7); g.fill();
};
const draw = t => {
  const r = pose(t), lap = t % LAP;
  g.clearRect(0, 0, W, H);
  for (const p of pts) {
    const [x, y, d] = p.s; if (x < -3 || x > W + 3) continue;
    const age = t - p.seen, a = age < LAP ? .5 + .5 * Math.exp(-age / 1.6) : Math.max(.2, .5 - (age - LAP) * .1);
    g.fillStyle = `rgba(${age < 1e6 ? p.rgb : '214,120,140'},${a})`;
    const s = Math.min(3.4, 26 / d) * (age < .3 ? 1.25 : 1); g.fillRect(x, y, s, s);
  }
  const wedge = [project(r.x, r.y, r.z + .8)];
  for (let i = 0; i <= 14; i++) {
    const a = r.yaw - FOV / 2 + FOV * i / 14, x = r.x + RANGE * Math.cos(a), y = r.y + RANGE * Math.sin(a);
    wedge.push(project(x, y, height(x, y)));
  }
  line(wedge, 1); g.fillStyle = 'rgba(240,138,60,.17)'; g.fill(); g.strokeStyle = 'rgba(240,138,60,.75)'; g.lineWidth = 1.2; g.stroke();
  const path = []; for (let s = 0; s <= lap; s += .25) { const q = pose(s); path.push(project(q.x, q.y, q.z + .06)); }
  g.strokeStyle = 'rgba(255,241,223,.9)'; g.lineWidth = 2; g.setLineDash([2, 6]); line(path); g.stroke(); g.setLineDash([]);
  if (t > LAP && lap < 2.5) {                                  // 한 바퀴를 돌아 같은 장소를 알아본 순간
    const q = pose(0), c = project(q.x, q.y, q.z), k = lap / 2.5;
    g.strokeStyle = `rgba(255,241,223,${1 - k})`; g.lineWidth = 3;
    g.beginPath(); g.ellipse(c[0], c[1], 20 + 110 * k, 7 + 38 * k, 0, 0, 7); g.stroke();
  }
  robot(r, t);
};

let t = LAP * .62, last = 0, visible = true, frame = 0;
for (let s = 0; s < t; s += .4) scan(s, pose(s));              // 첫 화면부터 지도가 일부 그려져 있도록
scan(t, pose(t));
const loop = now => {
  frame = 0; if (!visible || still.matches) return;
  if (now - last > 30) { t += Math.min(.1, (now - last) / 1000); last = now; scan(t, pose(t)); draw(t); }
  frame = requestAnimationFrame(loop);
};
const start = () => { if (!frame && visible && !still.matches) { last = performance.now(); frame = requestAnimationFrame(loop); } };
const ro = new ResizeObserver(() => { resize(); draw(t); }); ro.observe(cv);
const io = new IntersectionObserver(e => { visible = e[0].isIntersecting; start(); }); io.observe(cv);
still.addEventListener('change', start);
}
