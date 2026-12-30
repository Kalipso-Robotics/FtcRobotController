// The numbers come from zones.json (robot "math"), which ZoneDump.java gets from the real robot code.
import { readFileSync } from 'node:fs';
const z = JSON.parse(readFileSync(new URL('./zones.json', import.meta.url)));
const S = 0.5, R = Math.round;
const arc = (cx, cy, r, a0, a1, n = 24) => Array.from({ length: n + 1 }, (_, i) => { const a = (a0 + (a1 - a0) * i / n) * Math.PI / 180; return [cx + r * Math.cos(a), cy + r * Math.sin(a)]; });
export default d => {
  const c = d.setup({ message: 'Rotate the robot corners, find where each side crosses the circle, and the overlap along X drives the PID.' });
  const { blue, red, green, violet } = d.pen;
  d.title('How the robot knows it is in a zone');
  const m = z.robots.math, C = z.field / 2, O = [C - z.offX, C - z.offY], r = z.radius;
  const P = m.corners[3], N = m.corners[0]; // the side from P to N crosses the circle
  const th = Math.atan2(N[1] - P[1], N[0] - P[0]), deg = R(th * 180 / Math.PI), L = Math.hypot(N[0] - P[0], N[1] - P[1]);
  const u = [Math.cos(th), Math.sin(th)], f = L / 2, s = z.robotWidth / 2;
  const along = (O[0] - P[0]) * u[0] + (O[1] - P[1]) * u[1], Q = [P[0] + along * u[0], P[1] + along * u[1]];
  const dist = Math.hypot(O[0] - Q[0], O[1] - Q[1]), h = Math.sqrt(r * r - dist * dist), X = [Q[0] + h * u[0], Q[1] + h * u[1]];
  const dot = (p, col) => d.circle(p[0], p[1], 5, { fill: col, stroke: col });
  const MX = 790;

  // 1. rotate
  d.text(40, 110, '1. Turn the robot by its heading', { size: 24 });
  const o1 = [230, 330], a1 = (x, y) => [o1[0] + S * x, o1[1] + S * y];
  d.poly([a1(f, s), a1(f, -s), a1(-f, -s), a1(-f, s)], { fill: 'transparent', stroke: c.mute, strokeStyle: 'dashed' });
  d.poly(m.corners.map(p => a1(p[0] - m.x, p[1] - m.y)), { fill: 'transparent', stroke: blue[0] });
  d.freeArrow([o1, a1(1.0 * f, 0)], { strokeColor: c.mute }); d.freeArrow([o1, a1(1.0 * f * u[0], 1.0 * f * u[1])], { strokeColor: blue[0] });
  d.line(arc(...o1, 44, 0, deg), { strokeColor: violet[0] }); d.math(o1[0] + 66, o1[1] + 34, '\\class{violet}{\\theta}', { size: 24 });
  dot(o1, c.ink); dot(a1(-f, s), c.mute); dot(a1(P[0] - m.x, P[1] - m.y), blue[0]);
  d.text(a1(P[0] - m.x, 0)[0] - 14, a1(0, P[1] - m.y)[1] - 12, 'P', { color: blue[0], align: 'right' });
  d.text(a1(-f, 0)[0] - 10, a1(0, s)[1] + 6, '(f, s)', { size: 18, color: c.mute, align: 'right' });
  d.math(MX, 190, 'P_x = c_x + f\\cos\\class{violet}{\\theta} - s\\sin\\class{violet}{\\theta}', { size: 24 });
  d.math(MX, 240, 'P_y = c_y + f\\sin\\class{violet}{\\theta} + s\\cos\\class{violet}{\\theta}', { size: 24 });
  d.text(560, 300, `f = forward, s = sideways from the center.\nCorner (${R(-f)}, ${s}) turned ${deg}° around\n(${R(m.x)}, ${R(m.y)}) lands at P = (${R(P[0])}, ${R(P[1])}).\nDo this for all 4 corners, join them: 4 sides.`, { size: 18, color: c.mute });

  // 2. line and circle
  d.text(40, 540, '2. Where does a side cross the circle?', { size: 24 });
  const o2 = [200, 750], a2 = p => [o2[0] + S * (p[0] - O[0]), o2[1] + S * (p[1] - O[1])];
  d.line(arc(...o2, S * r, 90, 270), { strokeColor: red[0], strokeStyle: 'dashed' });
  d.poly(arc(...o2, S * r, -90, 90), { fill: red[1], stroke: red[0], hatch: true });
  d.line([a2(P), a2(N)], { strokeColor: blue[0], strokeWidth: 3 });
  d.line([a2(Q), a2([P[0] - (h - along) * u[0], P[1] - (h - along) * u[1]])], { strokeColor: c.mute, strokeStyle: 'dashed' });
  d.line([o2, a2(Q)], { strokeColor: green[0], strokeWidth: 3 }); d.line([o2, a2(X)], { strokeColor: red[0], strokeWidth: 3 });
  dot(o2, red[0]); dot(a2(P), blue[0]); dot(a2(Q), green[0]); dot(a2(X), violet[0]);
  const T = (p, dx, dy, w, col) => d.text(a2(p)[0] + dx, a2(p)[1] + dy, w, { color: col });
  d.text(o2[0] - 14, o2[1] - 12, `O (${R(O[0])}, ${R(O[1])})`, { size: 18, color: red[0], align: 'right' });
  T(P, -30, -14, 'P', blue[0]); T(N, 12, -10, 'N', blue[0]); T(Q, 12, -16, 'Q', green[0]); T(X, 14, -20, 'X', violet[0]);
  T([(O[0] + Q[0]) / 2, (O[1] + Q[1]) / 2], -18, -34, 'd', green[0]); T([(O[0] + X[0]) / 2, (O[1] + X[1]) / 2], 0, 12, 'r', red[0]);
  d.math(MX, 610, '\\class{green}{Q} = P + \\left[(O - P)\\cdot\\hat u\\right]\\hat u', { size: 24 });
  d.math(MX, 662, '\\class{green}{d} = |O - \\class{green}{Q}| \\qquad h = \\sqrt{\\class{red}{r}^2 - \\class{green}{d}^2}', { size: 24 });
  d.math(MX, 714, '\\class{violet}{X} = \\class{green}{Q} \\pm h\\,\\hat u', { size: 24 });
  d.text(560, 766, `û = direction of the side, from P to N.\nHere d = ${R(dist)}, r = ${R(r)}, so h = ${R(h)} mm.\nIf d > r, the side misses the circle.\nThe other hit is past P, off the robot. P is\ninside the circle, so P is used instead.\nOnly the part past the flat side counts.`, { size: 18, color: c.mute });

  // 3. overlap
  d.text(40, 970, '3. How far to move along X?', { size: 24 });
  const o3 = [120, 1220], a3 = p => [o3[0] + S * (p[0] - O[0]), o3[1] + S * (p[1] - O[1])];
  const dy = P[1] - O[1], half = Math.sqrt(r * r - dy * dy), edge = [O[0] + half, P[1]];
  d.poly(arc(...o3, S * r, -90, 90), { fill: red[1], stroke: red[0], hatch: true });
  d.poly(m.corners.map(a3), { fill: 'transparent', stroke: blue[0] });
  d.line([a3(P), a3([P[0], P[1] - 150])], { strokeColor: violet[0], strokeWidth: 1 }); d.line([a3(edge), a3([edge[0], P[1] - 150])], { strokeColor: violet[0], strokeWidth: 1 });
  dot(a3(P), blue[0]); dot(o3, red[0]);
  d.text((a3(P)[0] + a3(edge)[0]) / 2, a3(P)[1] - 104, 'e', { color: violet[0], align: 'center' });
  d.freeArrow([[a3([m.x, 0])[0], a3([0, m.y])[1]], [a3([m.x, 0])[0] + 90, a3([0, m.y])[1]]], { strokeColor: blue[0] });
  d.math(MX, 1050, '\\class{violet}{e} = \\sqrt{\\class{red}{r}^2 - (P_y - O_y)^2} - (P_x - O_x)', { size: 24 });
  d.math(MX, 1122, '\\text{power} = K_P\\,\\class{violet}{e} + K_D\\,\\dot{\\class{violet}{e}}', { size: 24 });
  d.text(560, 1176, `The deepest point wins. Here e = ${R(m.now)} mm, so\nKP / 100 x e gives ${(m.now * z.kp).toFixed(2)} power toward +x.\nOutside the leg it pushes away from the flat\nside instead. Limit: full power.`.replace('KP / 100 x e', `KP x e = ${z.kp} x ${R(m.now)}`).replace('gives', '='), { size: 18, color: c.mute });
  if (Math.abs(half - (P[0] - O[0]) - m.now) > 1) throw new Error('drawing math and robot code disagree');
};
