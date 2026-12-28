// N robots, the BIOBUZZ field and all 56 balls in Rapier 3D. Pure physics; the "drivers" are in match.mjs.
// The Hive, Flower, ball and wheel-lag models are copied from ../physics/world.mjs (that file handles one robot, no teleop and
// no nectar entry), and the numbers come from ../physics/ball-defaults.json. Frame: red alliance frame, mm at the edges.
//
// What differs from world.mjs, and why:
//  - intake reach: a ball is taken when it touches the intake end (ball radius + CONTACT_MM). world.mjs guesses 140 mm past the tip,
//    but the robot CAD puts the intake roller contact point right at the tip. Mouth half width 144 mm = the CAD's 288 mm rollers.
//  - each robot has a list of intake ends and of ball types it can take. A ball it cannot take is just pushed around.
import RAPIER from '@dimforge/rapier3d-compat';
import D from '../physics/ball-defaults.json' with { type: 'json' };

export const MM = 0.001, G = 9.81;
export const SIZE = 142 * 25.4, MID = SIZE / 2;                       // FieldConfig.FIELD_MM
const LEG = 151, HX = 49.46 * 25.4 / 2, HY = 38.95 * 25.4 / 2;          // FieldConfig Hive legs (2 in tube + 100 mm lean)
export const FLOWERS = [[1200.15, 63.5], [63.5, 2400.3], [SIZE - 1200.15, SIZE - 63.5], [SIZE - 63.5, SIZE - 2400.3]];
export const HIVE_X = [1456.92, SIZE - 1456.92];                        // red, blue
export const BOXES = [
  [MID - HX, MID - HY, MID - HX + LEG, MID + HY], [MID + HX - LEG, MID - HY, MID + HX, MID + HY],
  ...FLOWERS.map(([x, y]) => [x - 63.5, y - 63.5, x + 63.5, y + 63.5]),
];
export const MOUTH_HALF_MM = 144, CONTACT_MM = 8, ROBOT_H = 0.457;
const K_OMEGA = 180.7, LAG_S = 0.08;                                    // KinematicWorld
const g = (m, f) => (m << 16) | f;
const STATIC = 1, ROBOT = 2, BALL = 4, RONLY = 8, BONLY = 16;
const GR = { floor: g(STATIC, 0xffff), robot: g(ROBOT, STATIC | BALL | RONLY | ROBOT), ball: g(BALL, STATIC | ROBOT | BALL | BONLY), ronly: g(RONLY, ROBOT), bonly: g(BONLY, BALL) };
const aboutX = (q) => 2 * Math.atan2(q.x, q.w), aboutZ = (q) => 2 * Math.atan2(q.z, q.w);

let ready = false;
/** robots: [{ pose:[x,y,th], front, back, width, ends:['front','back'], nectar:bool, alliance:0|1, vmax }], pollen: { flowers:[n,n,n,n], floor:[[x,y]..] } */
export async function createMatchWorld({ robots: specs, pollen, dt = 0.0025, params = {}, hiveNectar = 3 }) {
  if (!ready) { await RAPIER.init(); ready = true; }
  const P = { ...D, ...params };
  const world = new RAPIER.World({ x: 0, y: 0, z: -G });
  world.integrationParameters.contact_natural_frequency = 300;
  world.integrationParameters.numSolverIterations = 8;
  world.timestep = dt;
  const S = SIZE * MM, h = S / 2;
  world.createCollider(RAPIER.ColliderDesc.cuboid(h + 1, h + 1, 0.5).setTranslation(h, h, -0.5).setFriction(0.6).setRestitution(0.3).setCollisionGroups(GR.floor));
  for (const [x, y, hw, hh] of [[h, -1, h + 1, 1], [h, S + 1, h + 1, 1], [-1, h, 1, h + 1], [S + 1, h, 1, h + 1]])
    world.createCollider(RAPIER.ColliderDesc.cuboid(hw, hh, 1.5).setTranslation(x, y, 1.5).setFriction(0.3).setRestitution(0.3).setCollisionGroups(GR.floor));
  for (const [a, b, c, d] of BOXES)
    world.createCollider(RAPIER.ColliderDesc.cuboid((c - a) / 2 * MM, (d - b) / 2 * MM, 0.3).setTranslation((a + c) / 2 * MM, (b + d) / 2 * MM, 0.3).setFriction(0.3).setCollisionGroups(GR.ronly));

  const balls = [], hives = [], events = [];
  let t = 0;
  function giveBody(b, x, y, z, vx = 0, vy = 0, vz = 0) {
    const m = b.type === 0 ? P.pollenMassKg : P.nectarMassKg;
    b.body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z).setLinvel(vx, vy, vz).setCcdEnabled(true).setLinearDamping(0.02).setAngularDamping(P.ballRollingDamping));
    world.createCollider(RAPIER.ColliderDesc.ball(b.r).setDensity(m / (4 / 3 * Math.PI * b.r ** 3)).setFriction(P.ballFriction).setRestitution(P.ballBounce).setCollisionGroups(GR.ball), b.body);
    b.held = -1;
  }
  function addBall(type, x, y, z, heldBy = -1) {
    const b = { id: balls.length, type, r: (type === 0 ? P.pollenRadiusMm : P.nectarRadiusMm) * MM, body: null, held: heldBy, shotBy: -1, scored: false };
    balls.push(b);
    if (heldBy < 0) giveBody(b, x, y, z);
    return b;
  }
  const pr = P.pollenRadiusMm * MM;
  FLOWERS.forEach(([fx, fy], k) => {
    const cx = fx * MM, cy = fy * MM;
    for (let i = 0; i < 12; i++) {
      const a = i / 12 * 2 * Math.PI, mid = 0.04873;
      world.createCollider(RAPIER.ColliderDesc.cuboid(0.01328, 0.015, 0.0055).setTranslation(cx + mid * Math.cos(a), cy + mid * Math.sin(a), 0.0055)
        .setRotation({ x: 0, y: 0, z: Math.sin(a / 2), w: Math.cos(a / 2) }).setFriction(0.4).setCollisionGroups(GR.bonly));
    }
    for (let i = 0; i < 4; i++) {
      const a = Math.PI / 4 + i * Math.PI / 2;
      world.createCollider(RAPIER.ColliderDesc.cylinder(0.2225, 0.008).setRotation({ x: Math.SQRT1_2, y: 0, z: 0, w: Math.SQRT1_2 })
        .setTranslation(cx + 0.0575 * Math.cos(a), cy + 0.0575 * Math.sin(a), 0.3235).setFriction(0.3).setCollisionGroups(GR.bonly));
    }
    for (let i = 0; i < pollen.flowers[k]; i++) addBall(0, cx, cy, pr + i * 2 * pr + 0.0005);
  });
  for (const [x, y] of pollen.floor) addBall(0, x * MM, y * MM, pr);

  for (let al = 0; al < 2; al++) {                                     // Hives: red (+y Cell up), blue (-y Cell up)
    const state = al === 0 ? 1 : -1, tilt = P.hiveTiltDeg * Math.PI / 180;
    const pv = { x: HIVE_X[al] * MM, y: h, z: P.hivePivotZMm * MM };
    const fixed = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(pv.x, pv.y, pv.z));
    const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(pv.x, pv.y, pv.z)
      .setRotation({ x: Math.sin(state * tilt / 2), y: 0, z: 0, w: Math.cos(state * tilt / 2) }).setCanSleep(false).setAngularDamping(P.hiveDamping)
      .setAdditionalMassProperties(3, { x: 0, y: 0, z: 0 }, { x: 0.3, y: 0.3, z: 0.3 }, { x: 0, y: 0, z: 0, w: 1 }));
    const w = 0.003, hw = P.hiveCellWidthMm * MM / 2, hz = P.hiveCellHeightMm * MM / 2, inner = P.hiveCellInnerMm * MM, depth = P.hiveCellDepthMm * MM;
    const zMid = P.hiveCellBottomMm * MM + hz;
    for (const side of [1, -1]) {
      const ym = side * (inner + depth / 2);
      const panel = (a, b, c, x, y, z) => world.createCollider(RAPIER.ColliderDesc.cuboid(a, b, c).setTranslation(x, y, z).setDensity(0).setFriction(0.35).setRestitution(0.3).setCollisionGroups(GR.bonly), body);
      panel(hw, w, hz, 0, side * (inner + w), zMid);
      panel(hw, depth / 2, w, 0, ym, zMid - hz + w); panel(hw, depth / 2, w, 0, ym, zMid + hz - w);
      panel(w, depth / 2, hz, -hw + w, ym, zMid); panel(w, depth / 2, hz, hw - w, ym, zMid);
    }
    world.createImpulseJoint(RAPIER.JointData.revolute({ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }), fixed, body, true).setLimits(-tilt, tilt);
    const arm = (inner + pr) * Math.cos(tilt);
    hives.push({ body, state, tilt, tips: 0, tipTimes: [], over: (P.hiveTipBalls - 0.5) * P.pollenMassKg * G * arm / tilt });
    const xs = al === 0 ? -1 : 1, a = state * tilt;
    for (let i = 0; i < hiveNectar; i++) {
      const lx = xs * (-hw + 0.0517 + i * 0.0914), ly = state * (inner + 0.0497), lz = P.hiveCellBottomMm * MM + 0.0517;
      addBall(al + 1, pv.x + lx, pv.y + ly * Math.cos(a) - lz * Math.sin(a), pv.z + ly * Math.sin(a) + lz * Math.cos(a));
    }
  }

  const robots = specs.map((r, i) => {
    const [x, y, th] = r.pose, L = (r.front + r.back) * MM, W = r.width * MM, off = (r.front - r.back) / 2 * MM, m = 12;
    const I = m * (L * L + W * W) / 12 + m * off * off;
    const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(x * MM, y * MM, ROBOT_H / 2).setRotation({ x: 0, y: 0, z: Math.sin(th / 2), w: Math.cos(th / 2) })
      .enabledTranslations(true, true, false).enabledRotations(false, false, true).setCanSleep(false).setCcdEnabled(true)
      .setAdditionalMassProperties(m, { x: 0, y: 0, z: 0 }, { x: I, y: I, z: I }, { x: 0, y: 0, z: 0, w: 1 }));
    world.createCollider(RAPIER.ColliderDesc.cuboid(L / 2, W / 2, ROBOT_H / 2).setTranslation(off, 0, 0).setDensity(0).setFriction(0.3).setRestitution(0.1).setCollisionGroups(GR.robot), body);
    const rb = { i, ...r, body, wheels: [0, 0, 0, 0], cmd: [0, 0, 0], held: [], intake: null, intakeReadyAt: 0, x, y, th };
    for (let k = 0; k < 4; k++) rb.held.push(addBall(0, 0, 0, 0, i));     // G304: exactly 4 pollen preloaded
    return rb;
  });
  const sync = (r) => { const p = r.body.translation(); r.x = p.x / MM; r.y = p.y / MM; r.th = aboutZ(r.body.rotation()); };

  function drive(r) {
    let [vx, vy, w] = r.cmd; const k = w * K_OMEGA;
    const want = [vx + vy + k, vx - vy - k, vx - vy + k, vx + vy - k];      // FL FR BL BR, the code's own wheel mix
    const s = Math.min(1, r.vmax / Math.max(1, ...want.map(Math.abs)));
    for (let i = 0; i < 4; i++) r.wheels[i] += (want[i] * s - r.wheels[i]) * (1 - Math.exp(-dt / LAG_S));
    const [fl, fr, bl, br] = r.wheels, c = Math.cos(r.th), q = Math.sin(r.th);
    vx = (fl + fr + bl + br) / 4; vy = (fl - fr - bl + br) / 4;
    r.body.setLinvel({ x: (vx * c - vy * q) * MM, y: (vx * q + vy * c) * MM, z: 0 }, true);
    r.body.setAngvel({ x: 0, y: 0, z: (fl + bl - fr - br) / 4 / K_OMEGA }, true);
  }
  function intakeStep(r) {
    if (!r.intake || r.held.length >= 4 || t < r.intakeReadyAt) return;
    const c = Math.cos(r.th), s = Math.sin(r.th), dir = r.intake === 'front' ? 1 : -1, tip = dir > 0 ? r.front : r.back;
    for (const b of balls) {
      if (b.held >= 0 || !b.body || (b.type !== 0 && !r.nectar)) continue;
      const q = b.body.translation();
      if (q.z > b.r + 0.03) continue;
      const dx = q.x / MM - r.x, dy = q.y / MM - r.y, lx = (dx * c + dy * s) * dir, ly = -dx * s + dy * c;
      if (Math.abs(ly) > MOUTH_HALF_MM || lx < tip - 60 || lx > tip + b.r / MM + (P.contactMm ?? CONTACT_MM)) continue;
      world.removeRigidBody(b.body); b.body = null; b.held = r.i; b.shotBy = -1; b.scored = false; r.held.push(b);
      r.intakeReadyAt = t + 0.15;
      events.push({ t, e: 'pickup', robot: r.i, type: b.type });
      return;
    }
  }
  /** In a Hive's own frame: which Cell (+1 / -1) the ball is inside, 0 = none. */
  function cellOf(hive, q) {
    const o = hive.body.translation(), phi = aboutX(hive.body.rotation()), dy = q.y - o.y, dz = q.z - o.z;
    const ly = dy * Math.cos(phi) + dz * Math.sin(phi), lz = -dy * Math.sin(phi) + dz * Math.cos(phi);
    return Math.abs(q.x - o.x) < P.hiveCellWidthMm * MM / 2 && Math.abs(ly) > P.hiveCellInnerMm * MM && Math.abs(ly) < (P.hiveCellInnerMm + P.hiveCellDepthMm) * MM
      && lz > P.hiveCellBottomMm * MM && lz < (P.hiveCellBottomMm + P.hiveCellHeightMm) * MM ? Math.sign(ly) : 0;
  }
  function physics() {
    for (const v of hives) { v.body.resetTorques(true); v.body.addTorque({ x: v.over * aboutX(v.body.rotation()), y: 0, z: 0 }, true); }
    world.step();
    hives.forEach((v, al) => { if (v.state * aboutX(v.body.rotation()) < -0.2) { v.state = -v.state; v.tips++; v.tipTimes.push(t); events.push({ t, e: 'tip', alliance: al }); } });
  }
  for (let i = 0; i < Math.round(2.5 / dt); i++) physics();                // settle before the match, as world.mjs does
  for (const v of hives) { v.tips = 0; v.tipTimes = []; } events.length = 0;
  for (const r of robots) {
    r.body.setTranslation({ x: r.pose[0] * MM, y: r.pose[1] * MM, z: ROBOT_H / 2 }, true); r.body.setLinvel({ x: 0, y: 0, z: 0 }, true); sync(r);
  }

  const api = {
    balls, robots, hives, events, P, get t() { return t; },
    step() {
      for (const r of robots) drive(r);
      physics(); t += dt;
      for (const r of robots) { sync(r); intakeStep(r); }
      for (const b of balls) if (b.shotBy >= 0 && !b.scored && b.body) {
        const q = b.body.translation(); if (q.z < 0.5) continue;
        hives.forEach((v, al) => { if (cellOf(v, q) === v.state) { b.scored = true; events.push({ t, e: 'scored', robot: b.shotBy, type: b.type, hive: al }); } });
      }
    },
    addBall: (type, x, y) => addBall(type, x * MM, y * MM, (type ? P.nectarRadiusMm : P.pollenRadiusMm) * MM + 0.002),
    dropAt(b, x, y, z, vx = 0, vy = 0) { giveBody(b, x * MM, y * MM, z * MM, vx * MM, vy * MM, 0); },
    giveTo(r, b) { if (b.body) { world.removeRigidBody(b.body); b.body = null; } b.held = r.i; b.shotBy = -1; b.scored = false; r.held.push(b); events.push({ t, e: 'pickup', robot: r.i, type: b.type, flower: true }); },
    hiveReady: (al) => Math.abs(aboutX(hives[al].body.rotation())) > hives[al].tilt * 0.9,
    /** Centre of an alliance's up-Cell opening, metres. */
    opening(al) {
      const v = hives[al], phi = aboutX(v.body.rotation()), o = v.body.translation(), reach = v.state * (P.hiveCellInnerMm + P.hiveCellDepthMm) * MM, s = (P.hiveCellBottomMm + P.hiveCellHeightMm / 2) * MM;
      return { x: o.x, y: o.y + reach * Math.cos(phi) - s * Math.sin(phi), z: o.z + reach * Math.sin(phi) + s * Math.cos(phi) };
    },
    /** Shoots r's next ball at its own up Cell; speedErr is a fraction, aimErr radians. */
    shoot(r, speedErr, aimErr) {
      const b = r.held.shift(), to = api.opening(r.alliance), from = { x: r.x * MM, y: r.y * MM, z: P.exitHeightMm * MM };
      const dx = to.x - from.x, dy = to.y - from.y, d = Math.hypot(dx, dy), dz = to.z - from.z;
      let a = P.autoAimAngleDeg * Math.PI / 180;
      while (d * Math.tan(a) - dz < 0.15 && a < 1.45) a += 0.03;
      const v = Math.sqrt(G * d * d / (2 * Math.cos(a) ** 2 * (d * Math.tan(a) - dz))) * (1 + speedErr), az = Math.atan2(dy, dx) + aimErr;
      giveBody(b, from.x, from.y, from.z, v * Math.cos(a) * Math.cos(az), v * Math.cos(a) * Math.sin(az), v * Math.sin(a));
      b.shotBy = r.i; b.scored = false; events.push({ t, e: 'shot', robot: r.i, type: b.type }); return b;
    },
    inUpCell(al) { return balls.filter((b) => b.body && cellOf(hives[al], b.body.translation()) === hives[al].state); },
    free() { world.free(); },
  };
  return api;
}
