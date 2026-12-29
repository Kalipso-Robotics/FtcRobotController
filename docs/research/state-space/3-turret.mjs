import { notes } from './notes.mjs';
export default d => {
  const c = d.setup({ message: 'A model on top of the servo aims for where the robot will point when the servo catches up.' });
  d.title('3. Turret: aim for where the robot will point');
  d.math(550, 105, '\\theta_{cmd} = \\theta_{aim} - (\\theta_{robot} + \\omega\\,t_{delay}) \\qquad \\text{state: turret angle, } \\theta_{robot},\\; \\omega', { size: 24 });
  const y = 200, B = (id, x, w, s, o) => d.box(id, x, y, w, 100, s, o);
  B('odo', 30, 175, 'Odometry:\nheading and\nturn rate ω', { size: 18 });
  B('pred', 265, 180, 'Predict heading\nafter the delay', { fill: d.pen.violet[1], hatch: true });
  B('aim', 510, 140, 'Aim at\nthe goal');
  B('servo', 720, 150, 'Servo with its\nown inner loop');
  B('tur', 935, 125, 'Turret', { fill: d.pen.blue[1], hatch: true });
  for (const [p, q] of [['odo', 'pred'], ['pred', 'aim'], ['aim', 'servo'], ['servo', 'tur']]) d.arrow(p, q, { sides: ['right', 'left'] });
  d.text(685, 164, 'angle', { size: 18, align: 'center' });
  d.text(902, 164, 'gears', { size: 18, align: 'center' });
  d.arrow('servo', 'pred', { sides: ['bottom', 'bottom'], via: [[795, 370], [355, 370]], strokeStyle: 'dashed', strokeColor: d.pen.blue[0] });
  d.text(575, 380, 'optional feedback wire: servo angle, not turret angle', { size: 18, color: d.pen.blue[0], align: 'center' });
  notes(d, c, 445,
    ["Removes lag: 90°/s × 50 ms = 4.5° (example)", "That is over twice the 2° turret tolerance"],
    ["Aims past the goal briefly if a turn stops suddenly", "A noisy turn rate now shakes the aim", "One new number to measure: the delay"],
    "Verdict: worth it for shooting while turning. Parked shots gain nothing.");
};
