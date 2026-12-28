// Runs a batch on all but a few cores:  node run.mjs main | official | sens   -> out/<name>.json
import { Worker, isMainThread, parentPort } from 'node:worker_threads'; import fs from 'node:fs'; import os from 'node:os';
import { playMatch } from './match.mjs';
if (!isMainThread) parentPort.on('message', async (j) => { const r = await playMatch(j); parentPort.postMessage({ ...r, tag: j.tag }); });
else {
  const range = (n) => Array.from({ length: n }, (_, i) => i + 1), A = 'single+nectar', B = 'dual+pollen';
  const jobs = [], add = (tag, designs, n, extra = {}) => { for (const seed of range(n)) for (const design of designs) jobs.push({ tag, seed, design, ...extra }); };
  const what = process.argv[2];
  if (what === 'main') add('random', [A, B, 'single+pollen', 'dual+nectar'], 100);
  if (what === 'official') add('official', [A, B], 100, { mode: 'official' });
  if (what === 'sens') {
    for (const sd of [0.05, 0.10, 0.15]) add(`nectar speed scatter ${sd * 100}%`, [A], 50, { opts: { nectarSpeedSd: sd } });
    for (const p of [0.1, 0.25]) add(`nectar jams ${p * 100}% (3 s)`, [A], 50, { opts: { nectarJam: p } });
    add('nectar never usable in shooter (all miss)', [A], 50, { opts: { nectarSpeedBias: -0.35 } });
    add('slow drivers (50% speed)', [A, B], 50, { opts: { vFraction: 0.5 } });
    add('intake reaches 100 mm further', [A, B], 50, { opts: { physics: { contactMm: 108 } } });
    add('Cell tips 1 pollen earlier', [A, B], 50, { opts: { physics: { hiveTipBalls: 6.5 } } });
    add('sloppy aim (3x scatter)', [A, B], 50, { opts: { aimSdDeg: 4.8, speedSd: 0.045, nectarSpeedSd: 0.045 } });
    add('no other robots', [A, B], 50, { solo: true });
  }
  const total = jobs.length, out = [], n = Math.min(9, os.cpus().length - 3); let live = n; const t0 = Date.now();
  for (let i = 0; i < n; i++) { const w = new Worker(new URL(import.meta.url)); const next = () => { const j = jobs.shift(); if (j) w.postMessage(j); else { w.terminate(); if (!--live) { fs.mkdirSync('out', { recursive: true }); fs.writeFileSync(`out/${what}.json`, JSON.stringify(out)); console.log('done', total, 'matches in', ((Date.now() - t0) / 1000).toFixed(0), 's'); } } };
    w.on('message', (r) => { out.push(r); if (out.length % 50 === 0) console.log(out.length, '/', total, ((Date.now() - t0) / 1000).toFixed(0) + ' s'); next(); }); w.on('error', (e) => { console.error(e); process.exit(1); }); next(); }
}
