// Paired statistics from out/*.json. Same seed = same balls, partner, opponents. CI = 95% bootstrap of the paired mean difference.
import fs from 'node:fs'; import { rng } from './match.mjs';
const load = (n) => fs.existsSync(`out/${n}.json`) ? JSON.parse(fs.readFileSync(`out/${n}.json`)) : [];
const mean = (a) => a.reduce((x, y) => x + y, 0) / a.length, sd = (a) => { const m = mean(a); return Math.sqrt(a.reduce((x, y) => x + (y - m) ** 2, 0) / (a.length - 1)); };
export function ci(d) { const R = rng(1), b = Array.from({ length: 4000 }, () => { let s = 0; for (let i = 0; i < d.length; i++) s += d[Math.floor(R() * d.length)]; return s / d.length; }).sort((x, y) => x - y); return [b[100], b[3899]]; }
const pts = (r) => r.score[0].total, A = 'single+nectar', B = 'dual+pollen', f = (x, k = 1) => x.toFixed(k);
const by = (rows, tag, d) => rows.filter((r) => r.tag === tag && r.design === d).sort((x, y) => x.seed - y.seed);
const cols = { alliancePts: pts, opponentPts: (r) => r.score[1].total, tips: (r) => r.score[0].tips, autoTips: (r) => r.score[0].autoTips, cell: (r) => r.score[0].cell, garden: (r) => r.score[0].garden, park: (r) => r.score[0].park, myShots: (r) => r.robots[0].shots, myMade: (r) => r.robots[0].made, myNectar: (r) => r.robots[0].nectarMade,
  myPollenEq: (r) => r.robots[0].made - r.robots[0].nectarMade + 1.66 * r.robots[0].nectarMade, travelM: (r) => r.robots[0].travelM, idleS: (r) => r.robots[0].idle, oppNectarTouched: (r) => r.robots[0].foul, 'win%': (r) => 100 * (pts(r) > r.score[1].total), 'RP4tips%': (r) => 100 * (r.score[0].tips >= 4), 'RP7tips%': (r) => 100 * (r.score[0].tips >= 7) };
for (const [file, tag] of [['main', 'random'], ['official', 'official']]) {
  const rows = load(file); if (!rows.length) continue; const ds = [...new Set(rows.map((r) => r.design))];
  console.log(`\n== ${tag} balls ==`); console.log('metric'.padEnd(18), ds.map((d) => d.padEnd(16)).join(''));
  for (const [k, g] of Object.entries(cols)) console.log(k.padEnd(18), ds.map((d) => { const v = by(rows, tag, d).map(g); return `${f(mean(v))} (${f(sd(v))})`.padEnd(16); }).join(''));
  const cmp = (x, y) => { const X = by(rows, tag, x), Y = by(rows, tag, y); if (!X.length || !Y.length || X.length !== Y.length) return; const d = X.map((r, i) => pts(r) - pts(Y[i])), c = ci(d); console.log(`${x} minus ${y}: ${f(mean(d))} pts, 95% CI [${f(c[0])}, ${f(c[1])}], n=${d.length}, better in ${d.filter((v) => v > 0).length}, tied ${d.filter((v) => !v).length}, worse ${d.filter((v) => v < 0).length}`); };
  cmp(A, B); cmp(A, 'single+pollen'); cmp('dual+nectar', B); cmp('dual+nectar', A); cmp(B, 'single+pollen');
}
const S = load('sens'), M = load('main'), base = by(M, 'random', B).slice(0, 50);
if (S.length) { console.log('\n== sensitivity: single+nectar minus dual+pollen, 50 matches each =='); const q = (X, Y, n) => { const d = X.map((r, i) => pts(r) - pts(Y[i])), c = ci(d), nm = X.reduce((s, r) => s + r.robots[0].nectarMade, 0), ns = X.reduce((s, r) => s + r.robots[0].nectarShots, 0); console.log(n.padEnd(42), `${f(mean(d))}`.padStart(6), `[${f(c[0])}, ${f(c[1])}]`.padEnd(16), `A ${f(mean(X.map(pts)))} B ${f(mean(Y.map(pts)))}  nectar hit ${f(100 * nm / ns, 0)}%`); };
  q(by(M, 'random', A).slice(0, 50), base, 'baseline'); for (const t of [...new Set(S.map((r) => r.tag))]) { const X = by(S, t, A), Y = by(S, t, B); q(X, Y.length ? Y : base, t); } }
