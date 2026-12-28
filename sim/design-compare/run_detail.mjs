// Runs a batch on all but a few cores:  node run.mjs main | official | sens   -> out/<name>.json
import { Worker, isMainThread, parentPort } from 'node:worker_threads'; import fs from 'node:fs'; import os from 'node:os';
import { playMatch } from './match_detail.mjs';
if (!isMainThread) parentPort.on('message', async (j) => { const r = await playMatch(j); parentPort.postMessage({ ...r, tag: j.tag }); });
else {
  const range = (n) => Array.from({ length: n }, (_, i) => i + 1), A = 'single+nectar', B = 'dual+pollen';
  const jobs = [], add = (tag, designs, n, extra = {}) => { for (const seed of range(n)) for (const design of designs) jobs.push({ tag, seed, design, ...extra }); };
  const what = process.argv[2];
  if (what === 'detail') add('random', [A, B], 50);
  if (what === 'detail4') add('random', [A, B, 'single+pollen', 'dual+nectar'], 100);
  if (what === 'calib') for (const v of [0.4, 0.5, 0.65, 0.8]) for (const k of [3, 5, 7]) for (const av of [0.3, 0.6]) add(`v${v} aim x${k} autoV${av}`, [B], 9, { opts: { vFraction: v, aimSdDeg: 1.6 * k, speedSd: 0.015 * k, nectarSpeedSd: 0.015 * k, fieldNectarSd: 0.015 * k, autoV: av } });
  // levels matched to the team's own matches: first qual = 170-200 pts with 1-tip autos; strong = 250+
  const lvl = (v, k, av, nk = 1, x = 0) => ({ opts: { vFraction: v, aimSdDeg: 1.6 * k, speedSd: 0.015 * k, nectarSpeedSd: 0.015 * k * nk, fieldNectarSd: 0.015 * k, autoV: av, myExtraCycleS: x } });
  const level = (name, v, k, av) => { add(name, [A, B], 100, lvl(v, k, av)); add(`${name} | nectar 1.5x less consistent`, [A], 50, lvl(v, k, av, 1.5)); add(`${name} | nectar cycle +1 s`, [A], 50, lvl(v, k, av, 1, 1)); };
  if (what === 'qual') { level('qual', 0.8, 4, 0.2); add('qual (slower, 80% accurate)', [A, B], 50, lvl(0.5, 3, 0.3)); }
  if (what === 'strong') level('strong', 0.8, 2, 0.6);
  // what would the pollen-only robot need to win? upgrades to it alone, compared with the unchanged single+nectar runs
  const up = (name, v, k, av) => { const L = lvl(v, k, av).opts, fast = { myShotEveryS: 0.11, myShotPrepS: 0.2 }; for (const [n, o] of [['shoots 4 balls in ~0.5 s', fast], ['drives 20% faster', { body: { v: 1.2 } }], ['aim scatter -30%', { myAimScale: 0.7 }], ['all three', { ...fast, body: { v: 1.2 }, myAimScale: 0.7 }]]) add(`${name} | pollen bot ${n}`, [B], 50, { opts: { ...L, ...o } }); };
  if (what === 'upqual') up('qual', 0.8, 4, 0.2);
  if (what === 'upstrong') up('strong', 0.8, 2, 0.6);
  if (what === 'handling') for (const x of [0.5, 1, 2, 3]) add(`+${x}`, [A], 50, { opts: { myExtraCycleS: x } });
  const total = jobs.length, out = [], n = +(process.argv[3] ?? 9); let live = n; const t0 = Date.now();
  for (let i = 0; i < n; i++) { const w = new Worker(new URL(import.meta.url)); const next = () => { const j = jobs.shift(); if (j) w.postMessage(j); else { w.terminate(); if (!--live) { fs.mkdirSync('out', { recursive: true }); fs.writeFileSync(`out/${what}.json`, JSON.stringify(out)); console.log('done', total, 'matches in', ((Date.now() - t0) / 1000).toFixed(0), 's'); } } };
    w.on('message', (r) => { out.push(r); if (out.length % 50 === 0) console.log(out.length, '/', total, ((Date.now() - t0) / 1000).toFixed(0) + ' s'); next(); }); w.on('error', (e) => { console.error(e); process.exit(1); }); next(); }
}
