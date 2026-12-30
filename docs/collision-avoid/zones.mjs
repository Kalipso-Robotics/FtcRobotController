// All positions come from zones.json, which ZoneDump.java gets by running the real CollisionAvoid.
import { readFileSync } from 'node:fs';
const z = JSON.parse(readFileSync(new URL('./zones.json', import.meta.url)));
const S = 0.26, at = (x, y) => [40 + S * x, 110 + S * y];
export default d => {
  const c = d.setup({ message: 'Only the four half circles push the robot; the way through the middle is free.' });
  const { blue, red, green } = d.pen, C = z.field / 2;
  d.title('Hive avoid: four half circles on the legs push the robot along X');
  const box = ([x0, y0, x1, y1]) => [at(x0, y0), at(x1, y0), at(x1, y1), at(x0, y1)];
  box([0, 0, z.field, z.field]).forEach((p, i, w) => d.line([p, w[(i + 1) % 4]])); // four walls
  for (const l of z.legs) d.poly(box(l), { fill: c.soft, stroke: c.mute });
  for (const top of [true, false]) for (const left of [true, false]) {
    const rows = z.rows.filter(r => (r[0] < C) === top && ((r[1] + r[2]) / 2 < C) === left).filter((_, i, a) => i % 2 === 0 || i === a.length - 1);
    d.poly([...rows.map(r => at(r[1], r[0])), ...rows.map(r => at(r[2], r[0])).reverse()], { fill: red[1], stroke: red[0], hatch: true });
  }
  const robot = (r, pen, o = {}) => d.poly(r.corners.map(p => at(p[0], p[1] + (o.dy || 0))), { fill: 'transparent', stroke: pen[0], ...o.style });
  const { between, touching, ahead } = z.robots, mm = v => Math.abs(Math.round(v));
  const push = r => { const [x, y] = at(r.x, r.y), k = Math.sign(r.error); d.freeArrow([[x + 52 * k, y], [x + 125 * k, y]], { strokeColor: blue[0] }); };
  robot(between, green); robot(touching, blue); push(touching);
  robot(ahead, blue); robot(ahead, blue, { dy: ahead.aheadMm, style: { strokeStyle: 'dashed' } }); push(ahead);
  // Zone centers: middle of each flat side
  for (const sx of [-1, 1]) for (const sy of [-1, 1]) {
    const [x, y] = [C + sx * z.offX, C + sy * z.offY], [px, py] = at(x, y);
    d.circle(px, py, 5, { fill: red[0], stroke: red[0] });
    d.text(px + sx * 16, py - 12, `(${mm(x)}, ${mm(y)})`, { size: 20, color: red[0], align: sx < 0 ? 'right' : 'left' });
  }
  const gap = 2 * (z.offX - z.radius);
  d.dim(at(C - gap / 2, C + z.offY), at(C + gap / 2, C + z.offY), `${mm(gap)} mm`, 95);
  d.callout(`No push: ${mm((gap - z.robotWidth) / 2)} mm\nspare per side`, [440, 260], at(between.x, between.corners[2][1]), { color: green[0] });
  d.callout(`${mm(touching.now)} mm of overlap:\npushes ${touching.error > 0 ? '+' : '-'}x`, [760, 260], at(touching.corners[2][0], touching.corners[2][1]), { color: blue[0] });
  d.callout(`Clear now, but at ${mm(ahead.aheadMm / z.lookaheadMs * 1000)} mm/s\nit is in the zone within\n${z.lookaheadMs} ms: pushes +x early`, [345, 960], at(ahead.x, ahead.corners[2][1]), { color: blue[0] });
  d.text(640, 930, `Red = zone, radius ${mm(z.radius)} mm,\ndot = its center (x, y) in mm\nGray = Hive leg (FieldConfig)`, { size: 18, color: c.mute });
  d.text(55, 122, '(0, 0)', { size: 18, color: c.mute });
  d.freeArrow([[125, 134], [205, 134]], { strokeColor: c.mute }); d.text(212, 122, 'x', { size: 18, color: c.mute });
  d.freeArrow([[75, 155], [75, 225]], { strokeColor: c.mute }); d.text(70, 230, 'y', { size: 18, color: c.mute });
};
