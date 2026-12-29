import { notes } from './notes.mjs';
export default d => {
  const c = d.setup({ message: 'LQR picks the drive gains from a model, but on mecanum it lands close to the gains we already have.' });
  d.title('5. Drivetrain: LQR picks the gains');
  d.math(550, 105, 'u = u_{ff} + K\\,(x^{*} - x) \\qquad \\text{state: position and velocity}', { size: 24 });
  d.text(40, 212, 'path\ntarget x*', { size: 19 });
  d.ellipse('sum', 200, 203, 64, 64, 'Σ', { size: 26, fill: c.bg });
  d.box('k', 350, 195, 190, 80, 'LQR gain K\nplus feedforward', { fill: d.pen.violet[1], hatch: true });
  d.box('mix', 630, 195, 160, 80, 'Split into\n4 wheels');
  d.box('bot', 880, 195, 160, 80, 'Robot', { fill: d.pen.blue[1], hatch: true });
  d.freeArrow([[132, 235], [192, 235]]);
  const r = { sides: ['right', 'left'] };
  d.arrow('sum', 'k', r); d.arrow('k', 'mix', r); d.arrow('mix', 'bot', r);
  d.text(306, 200, 'error', { size: 18, align: 'center' });
  d.text(585, 200, 'volts u', { size: 18, align: 'center' });
  d.arrow('bot', 'sum', { sides: ['bottom', 'bottom'], via: [[960, 355], [232, 355]], strokeColor: d.pen.blue[0] });
  d.text(596, 364, 'measured position and velocity x', { size: 18, color: d.pen.blue[0], align: 'center' });
  d.text(176, 202, '+', { size: 22 }); d.text(246, 278, '−', { size: 22 });
  notes(d, c, 435,
    ["Gains come from a model, not trial and error", "You choose: tighter tracking or gentler power"],
    ["A wrong drive model now gives wrong gains too", "Every auto must be tested again"],
    "Verdict: skip for now. It likely ends up close to the gains we have.");
};
