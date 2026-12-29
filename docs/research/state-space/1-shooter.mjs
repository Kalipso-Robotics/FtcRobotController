import { notes } from './notes.mjs';
export default d => {
  const c = d.setup({ message: 'A flywheel model estimates speed and drag, then opens the stopper early and fires all four balls with no pause.' });
  const b = d.pen.blue[0];
  d.title('1. Shooter: open early, then fire all 4');
  d.math(550, 92, '\\dot{\\omega} = \\frac{u - k_s - k_V\\,\\omega - d}{k_A} \\qquad \\text{state: } \\omega \\text{ (speed), } d \\text{ (extra drag)}', { size: 22 });
  d.text(40, 192, 'target\nRPS', { size: 19 });
  d.box('ctrl', 180, 175, 160, 80, 'Speed\ncontroller');
  d.box('wheel', 640, 175, 160, 80, 'Flywheel', { fill: d.pen.blue[1], hatch: true });
  d.box('est', 400, 325, 180, 80, 'Estimator\n(Kalman filter)', { fill: d.pen.violet[1], hatch: true });
  d.box('pred', 400, 465, 180, 80, 'Predict speed at\nfirst ball arrival', { fill: d.pen.violet[1], hatch: true });
  d.box('stop', 860, 465, 160, 80, 'Stopper opens\nonce, early');
  d.freeArrow([[112, 215], [172, 215]]);
  d.arrow('ctrl', 'wheel', { sides: ['right', 'left'] });
  d.text(400, 183, 'motor power u', { size: 18 });
  d.freeArrow([[490, 215], [490, 317]]);
  d.arrow('wheel', 'est', { sides: ['bottom', 'right'], via: [[720, 365]], strokeColor: b });
  d.text(600, 375, 'encoder speed', { size: 18, color: b });
  d.arrow('est', 'ctrl', { sides: ['left', 'bottom'], via: [[260, 365]] });
  d.text(232, 375, 'speed and drag', { size: 18 });
  d.arrow('est', 'pred', { sides: ['bottom', 'top'] });
  d.arrow('pred', 'stop', { sides: ['right', 'left'] });
  d.arrow('stop', 'wheel', { sides: ['top', 'right'], via: [[940, 215]] });
  d.text(956, 300, 'all 4 balls,\nno pause', { size: 18 });
  notes(d, c, 590,
    ["Skips the 120 ms settle wait while spinning up", "Opens the stopper (100 ms) during spin-up", "Corrects drag, about 0.5 RPS at 55 RPS (estimate)"],
    ["A wrong prediction sends ball 1 at the wrong speed", "Ball travel time and filter settings need tuning"],
    "Verdict: best one to build, but it saves no time if the wheel is already at speed.");
};
