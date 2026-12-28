// One full match: 30 s AUTO, 8 s transition, 120 s TELEOP, 4 robots. Every robot uses the SAME driver logic; only its design differs.
import { createMatchWorld, SIZE, MID, BOXES, FLOWERS, HIVE_X, MM, MOUTH_HALF_MM } from './matchworld.mjs';

export function rng(seed) { let a = seed >>> 0; return () => { a = a + 0x6D2B79F5 | 0; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }
export const gauss = (R) => Math.sqrt(-2 * Math.log(1 - R())) * Math.cos(2 * Math.PI * R());
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a)), hyp = Math.hypot;
export const AUTO = 30, TRANS = 8, TELE = 120, END = AUTO + TRANS + TELE;
// [side, forward] mm; the robot stands at Hive centre +- (610 + forward). check.mjs prints the hit rate at each
export const shotSpots = [[0, 750], [0, 930], [-350, 750], [350, 750], [-600, 850], [600, 850], [-350, 930], [350, 930], [-850, 750], [850, 750]];

export const DEFAULTS = {
  vFraction: 0.8,            // of the sim's 1800 mm/s: drivers do not run flat out
  aimSdDeg: 1.6,             // turret +-1.5 deg and heading +-0.5 deg (docs/turret-aim-points-f360-handoff.md) combined
  speedSd: 0.015,            // flywheel RPS tolerance 0.6 of ~50 (1.2%) plus feed variation
  nectarSpeedBias: -0.008,   // same flywheel, heavier ball: impulse model from the team's "Pollen shooter sim" (see README)
  nectarSpeedSd: 0.015,      // same scatter as pollen (generous to the nectar robot; swept in run.mjs)
  nectarJam: 0,              // chance a picked-up nectar jams the transfer for jamS seconds
  jamS: 3,
  shotEveryS: 0.25, shotPrepS: 0.5,   // stopper open + align + pre-feed; 4 balls in ~1.4 s (IntakeConfig.shootTimeMS 1400)
  thinkS: 0.15,
};

// ---- navigation: one Dijkstra field on a 75 mm grid ----
const CELL = 75, N = Math.ceil(SIZE / CELL), INFL = 265;
const freeC = new Uint8Array(N * N);
for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) {
  const x = (i + .5) * CELL, y = (j + .5) * CELL;
  freeC[j * N + i] = x > 200 && y > 200 && x < SIZE - 200 && y < SIZE - 200 && !BOXES.some(([a, b, c, d]) => hyp(x - Math.min(Math.max(x, a), c), y - Math.min(Math.max(y, b), d)) < INFL);
}
const idx = (x, y) => Math.min(N - 1, Math.max(0, Math.floor(y / CELL))) * N + Math.min(N - 1, Math.max(0, Math.floor(x / CELL)));
function nearestFree(k) { if (freeC[k]) return k; const i0 = k % N, j0 = k / N | 0; let best = k, bd = 1e9; for (let r = 1; r < 9 && bd > 1e8; r++) for (let j = Math.max(0, j0 - r); j <= Math.min(N - 1, j0 + r); j++) for (let i = Math.max(0, i0 - r); i <= Math.min(N - 1, i0 + r); i++) if (freeC[j * N + i]) { const d = hyp(i - i0, j - j0); if (d < bd) { bd = d; best = j * N + i; } } return best; }
/** Distance (mm) from every cell to (x, y), going round obstacles; cells near other robots cost more; own half only when half is set. */
function field(x, y, avoid = [], half = 0) {
  const dist = new Float64Array(N * N).fill(1e9), heap = [], src = nearestFree(idx(x, y)); dist[src] = 0;
  const push = (v, k) => { let i = heap.length; heap.push([v, k]); while (i) { const p = i - 1 >> 1; if (heap[p][0] <= v) break; heap[i] = heap[p]; i = p; } heap[i] = [v, k]; };
  const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { let i = 0; for (;;) { let c = 2 * i + 1; if (c >= heap.length) break; if (c + 1 < heap.length && heap[c + 1][0] < heap[c][0]) c++; if (heap[c][0] >= last[0]) break; heap[i] = heap[c]; i = c; } heap[i] = last; } return top; };
  push(0, src);
  while (heap.length) {
    const [d, k] = pop(); if (d > dist[k]) continue; const i = k % N, j = k / N | 0;
    for (let b = -1; b <= 1; b++) for (let a = -1; a <= 1; a++) {
      if (!a && !b) continue; const ii = i + a, jj = j + b; if (ii < 0 || jj < 0 || ii >= N || jj >= N) continue; const n = jj * N + ii; if (!freeC[n]) continue;
      const px = (ii + .5) * CELL, py = (jj + .5) * CELL; let c = CELL * hyp(a, b); if (half && (px - MID) * half > -170) c *= 15;   // AUTO: stay on our half (G402), but a robot that drifted near the line can still plan its way back
      for (const o of avoid) if (hyp(px - o.x, py - o.y) < 520) c *= 4;
      if (d + c < dist[n]) { dist[n] = d + c; push(d + c, n); }
    }
  }
  return dist;
}
/** The footprint at a pose is inside the field and off every obstacle (separating axis test). */
function poseOk(x, y, th, r, m = 4) {
  const c = Math.cos(th), s = Math.sin(th), hw = r.width / 2 + m, f = r.front + m, b = r.back + m, cx = x + (f - b) / 2 * c, cy = y + (f - b) / 2 * s, hl = (f + b) / 2;
  const ex = hl * Math.abs(c) + hw * Math.abs(s), ey = hl * Math.abs(s) + hw * Math.abs(c);
  if (cx - ex < 0 || cy - ey < 0 || cx + ex > SIZE || cy + ey > SIZE) return false;
  for (const [a, bb, cc, d] of BOXES) {
    const bx = (a + cc) / 2, by = (bb + d) / 2, hx = (cc - a) / 2, hy = (d - bb) / 2, dx = bx - cx, dy = by - cy;
    if (Math.abs(dx) > ex + hx || Math.abs(dy) > ey + hy) continue;
    if (Math.abs(dx * c + dy * s) > hl + hx * Math.abs(c) + hy * Math.abs(s) || Math.abs(-dx * s + dy * c) > hw + hx * Math.abs(s) + hy * Math.abs(c)) continue;
    return false;
  }
  return true;
}

/** A design: { ends, nectar }. Same body for all (the CAD's 504 x 337 mm). */
export const DESIGNS = {
  'single+nectar': { ends: ['front'], nectar: true },
  'dual+pollen': { ends: ['front', 'back'], nectar: false },
  'single+pollen': { ends: ['front'], nectar: false },
  'dual+nectar': { ends: ['front', 'back'], nectar: true },
};

export function layout(seed, mode) {
  const R = rng(seed * 7919 + 13);
  if (mode === 'official') {
    const floor = []; for (let i = 0; i < 4; i++) { const j = () => (R() - .5) * 20; floor.push([36 + 71.5 * i + 10 * R(), SIZE - 36 - 5 * R()]); floor.push([SIZE - 36 - 71.5 * i - 10 * R(), 36 + 5 * R()]); j(); }
    return { flowers: [4, 4, 4, 4], floor };
  }
  // random: each Flower holds 0-4 pollen, every other pollen lies anywhere on the floor. Mirrored 180 degrees so both alliances get the same field.
  const a = Math.floor(R() * 5), b = Math.floor(R() * 5), floor = [], n = 12 - a - b;
  while (floor.length < 2 * n) {
    const x = 45 + R() * (SIZE - 90), y = 45 + R() * (SIZE - 90);
    if (hyp(x - MID, y - MID) < 60 || BOXES.some(([p, q, r, s]) => x > p - 45 && x < r + 45 && y > q - 45 && y < s + 45)) continue;
    if ([[787, 3426], [784, 181], [SIZE - 787, SIZE - 3426], [SIZE - 784, SIZE - 181]].some(([p, q]) => Math.abs(x - p) < 300 && Math.abs(y - q) < 220)) continue;
    if (floor.some(([p, q]) => hyp(p - x, q - y) < 75 || hyp(SIZE - p - x, SIZE - q - y) < 75)) continue;
    floor.push([x, y], [SIZE - x, SIZE - y]);
  }
  return { flowers: [a, b, a, b], floor };
}

export async function playMatch({ seed, design, mode = 'random', opts = {}, dt = 0.0025, trace = null, solo = false }) {
  const O = { ...DEFAULTS, ...opts }, F = rng(seed * 104729 + 5);
  // The field robots (partner + 2 opponents): random design and speed, the same draw for every design under test
  const names = Object.keys(DESIGNS), other = () => ({ ...DESIGNS[names[Math.floor(F() * 4)]], v: 0.6 + 0.3 * F() });
  const side = F() < 0.5, starts = [[787, SIZE - 181, 0], [784, 181, 0]];
  const me = { ...DESIGNS[design], v: 1, ...opts.body }, pa = other(), o1 = other(), o2 = other();
  const mk = (d, alliance, s) => ({ front: 252, back: d.back ?? 252, width: 337, ends: d.ends, nectar: d.nectar, alliance, vmax: 1800 * O.vFraction * d.v, pose: alliance ? [SIZE - s[0], SIZE - s[1], Math.PI] : s });
  const specs = [mk(me, 0, starts[side ? 0 : 1]), mk(pa, 0, starts[side ? 1 : 0]), mk(o1, 1, starts[0]), mk(o2, 1, starts[1])];
  if (solo) specs.length = 1;
  const w = await createMatchWorld({ robots: specs, pollen: layout(seed, mode), dt, params: opts.physics });
  const st = w.robots.map((r) => ({ R: rng(seed * 31 + r.i * 1000003 + 1), mode: 'shoot', next: 0, black: new Map(), spot: null, stuck: 0, idle: 0, foul: 0, jam: 0, jamUntil: 0, travel: 0, lx: r.x, ly: r.y }));
  const score = [0, 1].map(() => ({ leave: 0, autoPark: 0, autoTips: 0 }));
  const stock = [5, 5], hp = [[], []]; const tipSeen = [0, 0]; let released = false;
  const zone = (al, x, y) => al ? [SIZE - x, SIZE - y] : [x, y];
  const parkPt = (r) => { const slot = r.i % 2; const [x, y] = zone(r.alliance, slot ? 190 : 270, slot ? 720 : 190); return { x, y, th: slot ? Math.PI / 2 : (r.alliance ? Math.PI : 0) }; };
  const inZone = (r) => { for (const u of [-1, -.5, 0, .5, 1]) for (const v of [-1, 0, 1]) { const lx = u > 0 ? u * r.front : u * r.back, ly = v * r.width / 2; let x = r.x + lx * Math.cos(r.th) - ly * Math.sin(r.th), y = r.y + lx * Math.sin(r.th) + ly * Math.cos(r.th); if (r.alliance) { x = SIZE - x; y = SIZE - y; } if (x < 280 && y < 584) return true; } return false; };
  const onWall = (r) => !poseOk(r.x, r.y, r.th, r, 1) && (() => { const c = Math.abs(Math.cos(r.th)), s = Math.abs(Math.sin(r.th)); const ex = 252 * c + 168.5 * s, ey = 252 * s + 168.5 * c; return r.x - ex < 1 || r.y - ey < 1 || r.x + ex > SIZE - 1 || r.y + ey > SIZE - 1; })();
  const pos = (b) => { const q = b.body.translation(); return [q.x / MM, q.y / MM, q.z / MM]; };
  const flowerN = FLOWERS.map(() => 0);

  function chooseBall(r, s, now, tEnd, half) {
    const v = r.vmax * 0.85, others = w.robots.filter((o) => o !== r), dist = field(r.x, r.y, others, half);
    const cand = [], opp = [];
    for (const b of w.balls) {
      if (!b.body) continue; const [x, y, z] = pos(b); if (z > b.r / MM + 30) continue;
      if (FLOWERS.some(([fx, fy]) => hyp(x - fx, y - fy) < 45)) continue;
      if (half && (x - MID) * half > -40) continue;
      if (b.type !== 0 && b.type - 1 !== r.alliance) { opp.push([x, y]); continue; }
      if (b.type !== 0 && !r.nectar) continue;
      const q = b.body.linvel(); if (hyp(q.x, q.y) > 0.6) continue;
      cand.push({ b, x, y, val: b.type ? w.P.nectarMassKg / w.P.pollenMassKg : 1 });
    }
    let best = null;
    for (const c of cand) {
      if ((s.black.get(c.b.id) ?? 0) > now) continue;
      if (st.some((q, i) => i !== r.i && w.robots[i].alliance === r.alliance && q.target === c.b)) continue;
      if (others.some((o) => hyp(o.x - c.x, o.y - c.y) < 230)) continue;
      let near = 0; for (const d of cand) if (d !== c && hyp(d.x - c.x, d.y - c.y) < 350) near += d.val;
      const room = 4 - r.held.length, val = c.val + 0.5 * Math.min(near, (room - 1) * 1.2);
      const foul = r.nectar && opp.some(([x, y]) => hyp(x - c.x, y - c.y) < 150);
      for (const end of r.ends) for (let k = 0; k < 16; k++) for (const off of [0, -70, 70, -130, 130]) {
        const th = k * Math.PI / 8, tip = (end === 'front' ? r.front : r.back) + c.b.r / MM, dir = end === 'front' ? 1 : -1, C = Math.cos(th), S = Math.sin(th);
        const x = c.x - dir * tip * C + off * S, y = c.y - dir * tip * S - off * C;
        if (!poseOk(x, y, th, r) || (half && (x - MID) * half > -175)) continue;
        const sx = x - dir * 140 * C, sy = y - dir * 140 * S, dg = dist[nearestFree(idx(sx, sy))]; if (dg > 1e8) continue;
        const direct = hyp(sx - r.x, sy - r.y), tt = Math.max(Math.max(dg * 0.95, direct) / v, Math.abs(wrap(th - r.th)) / 4.5) + 0.35 + 140 / v + Math.abs(off) / 2000 + (foul ? 1.5 : 0);
        const rate = val / tt; if (!best || rate > best.rate) best = { rate, tt, val: c.val, b: c.b, end, x, y, th, sx, sy, off };
      }
    }
    const fend = r.ends[r.ends.length - 1];                                 // the flower arm: on the back intake (CAD), or on the only intake
    FLOWERS.forEach(([fx, fy], k) => {
      const n = Math.min(flowerN[k], 4 - r.held.length); if (!n || (s.black.get('f' + k) ?? 0) > now || (half && (fx - MID) * half > 0)) return;
      if (w.robots.some((o) => o !== r && hyp(o.x - fx, o.y - fy) < 600)) return;
      const wall = [Math.PI / 2 * 3, Math.PI, Math.PI / 2, 0][k], dir = fend === 'front' ? 1 : -1, th = dir > 0 ? wall : wall + Math.PI, reach = 63.5 + 6 + (dir > 0 ? r.front : r.back);
      const x = fx - Math.cos(wall) * reach, y = fy - Math.sin(wall) * reach, sx = x - Math.cos(wall) * 150, sy = y - Math.sin(wall) * 150, dg = dist[nearestFree(idx(sx, sy))]; if (dg > 1e8) return;
      const tt = Math.max(dg / v, Math.abs(wrap(th - r.th)) / 4.5) + 0.9 + n * 0.4, rate = n / tt;
      if (!best || rate > best.rate) best = { rate, tt, val: n, flower: k, end: fend, x, y, th, sx, sy, off: 0 };
    });
    return best;
  }
  function chooseSpot(r, half) {
    const dist = field(r.x, r.y, w.robots.filter((o) => o !== r), half), up = w.hives[r.alliance].state; let best = null;
    for (const [sd, fw] of shotSpots) {
      const x = HIVE_X[r.alliance] + sd, y = MID + up * (610 + fw); if (half && (x - MID) * half > -180) continue;
      if ((st[r.i].black.get('s' + sd + fw) ?? 0) > w.t || !freeC[idx(x, y)]) continue;
      if (w.robots.some((o) => o !== r && hyp(o.x - x, o.y - y) < 470)) continue;
      const d = dist[nearestFree(idx(x, y))]; if (d < 1e8 && (!best || d < best.d)) best = { d, x, y, up, key: 's' + sd + fw };
    }
    return best && { ...best, tt: best.d / (r.vmax * 0.85) + O.shotPrepS + r.held.length * O.shotEveryS + 0.3 };
  }
  /** Drives toward a pose: round obstacles while far, straight when close. */
  function goTo(r, s, x, y, th, now, half, slow = 0) {
    const d = hyp(x - r.x, y - r.y); let gx = x, gy = y;
    if (d > 260) {
      if (!s.nav || s.navKey !== `${x | 0},${y | 0}` || now > s.navAt) { s.nav = field(x, y, w.robots.filter((o) => o !== r && hyp(o.x - x, o.y - y) > 520), half); s.navKey = `${x | 0},${y | 0}`; s.navAt = now + 0.5; }
      let k = nearestFree(idx(r.x, r.y));
      for (let i = 0; i < 4; i++) { let b = k; const a = k % N, c = k / N | 0; for (let v = -1; v <= 1; v++) for (let u = -1; u <= 1; u++) { const p = a + u, q = c + v; if (p < 0 || q < 0 || p >= N || q >= N) continue; if (s.nav[q * N + p] < s.nav[b]) b = q * N + p; } k = b; }
      if (s.nav[k] > 180 && s.nav[k] < 1e8) { gx = (k % N + .5) * CELL; gy = ((k / N | 0) + .5) * CELL; }
    }
    const dx = gx - r.x, dy = gy - r.y, l = hyp(dx, dy) || 1, sp = Math.max(slow, Math.min(r.vmax, 4.5 * d, Math.sqrt(2 * 3000 * d))), c = Math.cos(r.th), q = Math.sin(r.th);
    const vx = dx / l * sp, vy = dy / l * sp; r.cmd = [vx * c + vy * q, -vx * q + vy * c, Math.max(-5, Math.min(5, 6 * wrap(th - r.th)))];
    return d;
  }

  function drive(r, s, now, phaseEnd, half) {
    s.travel += hyp(r.x - s.lx, r.y - s.ly); s.lx = r.x; s.ly = r.y; r.cmd = [0, 0, 0]; r.intake = null;
    if (now < s.next) return;
    // opponent nectar inside (G408): the driver spits it out
    const bad = r.held.findIndex((b) => b.type !== 0 && b.type - 1 !== r.alliance);
    if (bad >= 0) {
      const b = r.held.splice(bad, 1)[0], dir = s.end === 'back' ? -1 : 1, off = (dir > 0 ? r.front : r.back) + 75, c = Math.cos(r.th), q = Math.sin(r.th);
      const x = Math.min(SIZE - 50, Math.max(50, r.x + dir * off * c)), y = Math.min(SIZE - 50, Math.max(50, r.y + dir * off * q));
      w.dropAt(b, x, y, 60, dir * 900 * c, dir * 900 * q); s.foul++; s.next = now + 0.8; r.intakeReadyAt = now + 1.0; s.target = null; s.mode = 'pick'; return;
    }
    const left = phaseEnd - now, p = parkPt(r), parkT = hyp(p.x - r.x, p.y - r.y) * 1.25 / (r.vmax * 0.85) + 0.8;
    if (s.mode !== 'park' && left < parkT && !(s.mode === 'fire' && r.held.length && left > 1)) { s.mode = 'park'; s.target = null; }
    if (s.mode === 'park') { goTo(r, s, p.x, p.y, p.th, now, half); return; }
    // stuck against another robot or a wall: give up on this target for a while
    if (s.mode !== 'fire' && (s.target || s.spot)) { if (hyp(r.x - (s.sx ?? 0), r.y - (s.sy ?? 0)) > 60) { s.sx = r.x; s.sy = r.y; s.stuckAt = now; } else if (now - s.stuckAt > 1.3 && !s.gather) { if (s.plan) s.black.set(s.plan.flower !== undefined ? 'f' + s.plan.flower : s.plan.b.id, now + 4); if (s.spot) s.black.set(s.spot.key, now + 4); s.target = null; s.plan = null; s.spot = null; s.mode = s.mode === 'shoot' ? 'shoot' : 'pick'; s.stuckAt = now; } }

    if (s.mode === 'fire') {
      if (!r.held.length || !s.spot) { s.mode = 'pick'; s.spot = null; s.next = now + O.thinkS; return; }
      if (w.hives[r.alliance].state !== s.spot.up) { s.mode = 'shoot'; s.spot = null; s.next = now + O.thinkS; return; }   // it tipped: the other Cell is up now
      if (now >= s.fireAt && w.hiveReady(r.alliance)) {
        const n = r.held[0].type !== 0, R = s.R, Q = r.i === 0 ? O : { ...DEFAULTS, nectarSpeedSd: O.fieldNectarSd ?? DEFAULTS.nectarSpeedSd };   // nectar quality settings describe the robot under test only
        const ak = r.i === 0 ? O.myAimScale ?? 1 : 1; w.shoot(r, (n ? Q.nectarSpeedBias : 0) + (n ? Q.nectarSpeedSd : O.speedSd) * ak * gauss(R), O.aimSdDeg * ak * Math.PI / 180 * gauss(R)); s.fireAt = now + (r.i === 0 ? O.myShotEveryS ?? O.shotEveryS : O.shotEveryS);
      }
      return;
    }
    if (s.mode === 'pick') {
      s.spot = null;
      if (r.held.length >= 4) { s.mode = 'shoot'; s.plan = s.target = null; }
      else {
        const gone = !s.plan || (s.plan.flower === undefined ? !s.plan.b.body || hyp(...pos(s.plan.b).slice(0, 2).map((v, i) => v - s.plan.at[i])) > 70 : !flowerN[s.plan.flower]);
        if (gone && !s.gather) {
          s.plan = chooseBall(r, s, now, phaseEnd, half); const sp = r.held.length ? chooseSpot(r, half) : null, held = r.held.reduce((a, b) => a + (b.type ? 1.66 : 1), 0);
          // collect one more only if that beats going to shoot now (balls per second), and only if there is time left to shoot it
          if (r.held.length && (!s.plan || s.plan.val / s.plan.tt < held / ((sp?.tt ?? 3) + 1) || left < s.plan.tt + (sp?.tt ?? 3) + parkT * 0.6)) { s.mode = 'shoot'; s.plan = null; }
          else if (!s.plan) { if (globalThis.IDLE) globalThis.IDLE(r, now, w, s, 'noball'); s.idle += 0.3; s.next = now + 0.3; return; }
          else { s.end = s.plan.end; s.stage = 0; if (r.i === 0) w.events.push({ t: now, e: 'plan', robot: 0, end: s.plan.end, turn: Math.abs(wrap(s.plan.th - r.th)), flower: s.plan.flower !== undefined }); s.target = s.plan.b ?? null; s.planAt = now; if (s.plan.b) s.plan.at = pos(s.plan.b).slice(0, 2); }
        }
        if (s.plan) {
          const q = s.plan, dir = q.end === 'front' ? 1 : -1;
          if (now - s.planAt > 7) { s.black.set(q.flower !== undefined ? 'f' + q.flower : q.b.id, now + 4); s.plan = s.target = s.gather = null; return; }
          if (!s.stage) { const d = goTo(r, s, q.sx, q.sy, q.th, now, half, 250); if (d < 450) r.intake = q.end; if (d < 55 && Math.abs(wrap(q.th - r.th)) < 0.15) s.stage = 1; }
          else {
            r.intake = q.end;
            const d = goTo(r, s, q.x + (q.flower === undefined ? dir * 45 * Math.cos(q.th) : 0), q.y + (q.flower === undefined ? dir * 45 * Math.sin(q.th) : 0), q.th, now, half, q.flower === undefined ? 350 : 0);
            if (q.flower !== undefined && (d < 25 || s.gather)) {             // arm knocks the stack out of the Flower, one ball every 0.4 s
              s.gather ??= now + 0.9; s.stuckAt = now; r.cmd = [0, 0, 0];
              if (now >= s.gather) { const [fx, fy] = FLOWERS[q.flower], b = w.balls.filter((b) => b.body && hyp(pos(b)[0] - fx, pos(b)[1] - fy) < 45).sort((a, b) => pos(a)[2] - pos(b)[2])[0]; if (b && r.held.length < 4 && b.type === 0) { w.giveTo(r, b); s.gather = now + 0.4; } if (!b || r.held.length >= 4) { s.plan = s.gather = null; } }
            } else if (q.flower === undefined && d < 12) { s.black.set(q.b.id, now + 3); s.plan = s.target = null; }
          }
        }
        if (s.mode === 'pick') return;
      }
    }
    // go to a shooting spot
    if (!r.held.length) { s.mode = 'pick'; return; }
    if (!s.spot || s.spot.up !== w.hives[r.alliance].state) { s.spot = chooseSpot(r, half); if (!s.spot) { if (globalThis.IDLE) globalThis.IDLE(r, now, w, s, 'nospot'); s.idle += 0.02; goTo(r, s, r.alliance ? SIZE - 700 : 700, MID + w.hives[r.alliance].state * 1150, r.th, now, half); return; } }
    const d = goTo(r, s, s.spot.x, s.spot.y, r.th, now, half);
    if (d < 70 && hyp(r.wheels[0], r.wheels[1]) < 260) { s.mode = 'fire'; s.fireAt = now + (r.i === 0 ? O.myShotPrepS ?? O.shotPrepS : O.shotPrepS) + (r.i === 0 ? O.myExtraCycleS ?? 0 : 0); w.events.push({ t: now, e: 'arrive', robot: r.i }); }
  }

  const every = Math.round(0.02 / dt), total = Math.round((END + 4) / dt);
  let seen = 0;
  for (let k = 0; k < total; k++) {
    const now = k * dt;
    if (k % every === 0) {
      flowerN.fill(0); for (const b of w.balls) if (b.body) { const [x, y] = pos(b); FLOWERS.forEach(([fx, fy], i) => { if (hyp(x - fx, y - fy) < 45) flowerN[i]++; }); }
      for (const r of w.robots) {
        const s = st[r.i]; r.vmax = specs[r.i].vmax * (now < AUTO ? O.autoV ?? 1 : 1);   // autoV: autos drive slower than drivers do
        if (now < AUTO) drive(r, s, now, AUTO, r.alliance ? -1 : 1);
        else if (now < AUTO + TRANS || now >= END) { r.cmd = [0, 0, 0]; r.intake = null; s.mode = r.held.length ? 'shoot' : 'pick'; s.plan = s.target = s.spot = s.gather = null; s.next = AUTO + TRANS + 0.2; }
        else drive(r, s, now, END, 0);
      }
      if (O.nectarJam) for (; seen < w.events.length; seen++) { const e = w.events[seen]; if (e.e === 'pickup' && e.type && e.robot === 0) { const s = st[e.robot]; if (s.R() < O.nectarJam) { s.next = now + O.jamS; s.jam++; } } }
      if (Math.abs(now - AUTO) < 0.009) for (const r of w.robots) { if (!onWall(r)) score[r.alliance].leave += 3; if (inZone(r)) score[r.alliance].autoPark += 5; }
      if (Math.abs(now - AUTO - TRANS) < 0.009) w.hives.forEach((v, a) => score[a].autoTips = v.tips);
      // human player: one nectar per tip after 1 s, all the rest with 60 s left (G426), into the Loading Zone (G427)
      for (let a = 0; a < 2; a++) { while (tipSeen[a] < w.hives[a].tips) { tipSeen[a]++; if (stock[a] > 0) { stock[a]--; hp[a].push(now + 1); } } }
      if (!released && now >= END - 60) { released = true; for (let a = 0; a < 2; a++) while (stock[a] > 0) { hp[a].push(now + 1 + 0.7 * (5 - stock[a])); stock[a]--; } }
      for (let a = 0; a < 2; a++) if (hp[a].length && now >= hp[a][0] && now < END) {
        const [x, y] = zone(a, 60 + 200 * F(), 60 + 460 * F());
        if (!w.robots.some((r) => hyp(r.x - x, r.y - y) < 370) && !w.balls.some((b) => b.body && hyp(pos(b)[0] - x, pos(b)[1] - y) < 95)) { w.addBall(a + 1, x, y); hp[a].shift(); }
      }
      if (trace && k % (every * 5) === 0) trace.push([+now.toFixed(1), w.robots.map((r) => [r.x | 0, r.y | 0, +r.th.toFixed(2), r.held.length, st[r.i].mode]), w.balls.filter((b) => b.body).map((b) => { const p = pos(b); return [b.type, p[0] | 0, p[1] | 0, p[2] | 0]; }), w.hives.map((v) => v.state)]);
    }
    w.step();
  }
  const out = { seed, design, mode, score: [0, 1].map((a) => {
    const v = w.hives[a], s = score[a], park = w.robots.filter((r) => r.alliance === a && inZone(r)).length * 5, cell = w.inUpCell(a).length * 2;
    const garden = w.balls.filter((b) => { if (!b.body) return false; let [x, y, z] = pos(b); if (a) { x = SIZE - x; y = SIZE - y; } return z < 120 && x < 584 && y > SIZE - 51 - b.r / MM; }).length;
    return { tips: v.tips, autoTips: s.autoTips, leave: s.leave, park: s.autoPark + park, cell, garden, total: v.tips * 20 + s.leave + s.autoPark + park + cell + garden };
  }) };
  const ev = w.events; out.balls = w.balls.length;
  out.robots = w.robots.map((r) => { const E = ev.filter((e) => e.robot === r.i), n = (k, t) => E.filter((e) => e.e === k && (t === undefined || (t ? e.type > 0 : !e.type)) ).length; return { shots: n('shot'), nectarShots: n('shot', 1), made: n('scored'), nectarMade: n('scored', 1), pickups: n('pickup'), foul: st[r.i].foul, jam: st[r.i].jam, idle: +st[r.i].idle.toFixed(1), travelM: +(st[r.i].travel / 1000).toFixed(1), ends: r.ends.length, nectar: r.nectar, held: r.held.length }; });
  out.lost = w.balls.filter((b) => b.body && (pos(b)[0] < -10 || pos(b)[1] < -10 || pos(b)[0] > SIZE + 10 || pos(b)[1] > SIZE + 10)).length;
  // cycle = end of one volley to the end of the next. collect: to the last pickup; carry: to parked at the spot; shoot: aim + fire
  const mine = ev.filter((e) => e.robot === 0), cyc = []; let start = null, picks = [], arrive = null, shots = [];
  const close = () => { if (!shots.length) return; const e = shots[shots.length - 1].t; if (start !== null && picks.length && arrive > picks[picks.length - 1]) cyc.push({ t: e, auto: e < AUTO, total: e - start, collect: picks[picks.length - 1] - start, carry: arrive - picks[picks.length - 1], shoot: e - arrive, balls: shots.length, nectar: shots.filter((x) => x.type).length }); start = e; picks = []; shots = []; arrive = null; };
  for (const e of mine) { if (e.e === 'pickup') { close(); picks.push(e.t); } else if (e.e === 'arrive') { arrive ??= e.t; } else if (e.e === 'shot') shots.push(e); if (e.t > AUTO && start !== null && start < AUTO && e.e === 'pickup' && picks.length === 1) start = AUTO + TRANS; }
  close(); out.cycles = cyc;
  const pl = mine.filter((e) => e.e === 'plan'); out.plans = { n: pl.length, back: pl.filter((e) => e.end === 'back').length, flower: pl.filter((e) => e.flower).length, turnDeg: pl.length ? pl.reduce((a, e) => a + e.turn, 0) / pl.length * 57.3 : 0 };
  w.free(); return out;
}
