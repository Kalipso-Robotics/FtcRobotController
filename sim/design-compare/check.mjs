// Checks the match physics against the team's own Hive tests, the manual's ball counts, and maps the hit rate of standing shots.
import { createMatchWorld, SIZE, HIVE_X, MM } from './matchworld.mjs';
import { rng, gauss, shotSpots } from './match.mjs';
const mk = (pose = [784, 181, 0], extra = {}) => createMatchWorld({ robots: [{ pose, front: 252, back: 252, width: 337, ends: ['front'], nectar: true, alliance: 0, vmax: 1800 }], pollen: { flowers: [4, 4, 4, 4], floor: [] }, ...extra });
const part = process.argv[2];
if (part === 'tip') {
  for (const [label, n, type, hiveNectar] of [['3 nectar + N pollen (team: 4)', 10, 0, 3], ['N pollen, empty Cell (team: 8)', 12, 0, 0], ['N nectar, empty Cell', 10, 1, 0]]) for (const dt of [0.001, 0.0025]) {
    const w = await mk(undefined, { hiveNectar, dt }); let k = 0;
    while (!w.hives[0].tips && k < n) {
      const b = w.addBall(type, 100, 100); k++; const a = Math.PI / 6, ly = 300, lz = 40;
      b.body.setTranslation({ x: HIVE_X[0] * MM + (-0.15 + 0.1 * (k % 4)), y: SIZE / 2 * MM + (ly * Math.cos(a) - lz * Math.sin(a)) * MM, z: 1.116 + (ly * Math.sin(a) + lz * Math.cos(a)) * MM }, true);
      for (let i = 0; i < 1.5 / dt; i++) w.step();
    }
    console.log(label, `dt ${dt * 1000} ms: tipped at N =`, w.hives[0].tips ? k : 'never');
    const s0 = performance.now(); for (let i = 0; i < 1000; i++) w.step(); console.log('   ms per step', ((performance.now() - s0) / 1000).toFixed(3)); w.free();
  }
}
if (part === 'shots') {
  for (const type of [0, 1]) for (const [side, fwd] of shotSpots) {
    const R = rng(7); let made = 0; const N = 24;
    const w = await mk([HIVE_X[0] + side, SIZE / 2 + 610 + fwd, 0], { hiveNectar: 0 }); const r = w.robots[0]; r.held.splice(0).forEach((b) => b.held = 99);
    for (let i = 0; i < N; i++) {
      const b = w.addBall(type, 100, 100); w.giveTo(r, b); w.shoot(r, 0.015 * gauss(R), 1.6 * Math.PI / 180 * gauss(R));
      for (let k = 0; k < 560; k++) w.step();
      made += b.scored; w.giveTo(r, b); r.held.length = 0;
    }
    console.log(type ? 'nectar' : 'pollen', `side ${side} fwd ${fwd}`, `${made}/${N}`); w.free();
  }
}
