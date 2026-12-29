import { notes } from './notes.mjs';
export default d => {
  const c = d.setup({ message: 'Compare a late camera frame with the pose at photo time, then blend it by how noisy it is.' });
  const b = d.pen.blue[0];
  d.title('4. Pose: correct the past, then catch up');
  d.math(550, 100, '\\hat{x} = \\hat{x}_{odo} + K\\,(z_{tag} - \\hat{x}_{photo}) \\qquad \\text{state: } x,\\; y,\\; \\theta', { size: 24 });
  d.box('odo', 40, 170, 170, 80, 'Dead wheels\nand IMU');
  d.box('pred', 310, 170, 180, 80, 'Add up motion\n(predict)');
  d.box('pose', 630, 170, 170, 80, 'Best pose now', { fill: d.pen.violet[1], hatch: true });
  d.box('use', 920, 170, 140, 80, 'Aiming and\ndriving');
  d.box('cam', 40, 340, 170, 80, 'Camera sees\nan AprilTag', { fill: d.pen.blue[1], hatch: true });
  d.box('cmp', 310, 340, 180, 80, 'Compare with\npose back then');
  d.box('blend', 630, 340, 170, 80, 'Weigh by\nnoise (K)', { fill: d.pen.violet[1], hatch: true });
  const r = { sides: ['right', 'left'] };
  d.arrow('odo', 'pred', r); d.arrow('pred', 'pose', r); d.arrow('pose', 'use', r);
  d.arrow('cam', 'cmp', { ...r, strokeColor: b }); d.arrow('cmp', 'blend', r);
  d.text(260, 425, '115 ms late', { size: 18, color: b, align: 'center' });
  d.arrow('pred', 'cmp', { sides: ['bottom', 'top'] });
  d.text(412, 283, 'saved poses', { size: 18 });
  d.text(560, 350, 'error', { size: 18, align: 'center' });
  d.arrow('blend', 'pose', { sides: ['top', 'bottom'] });
  d.text(728, 283, 'correction', { size: 18 });
  notes(d, c, 480,
    ["At 1 m/s, 115 ms late is a 115 mm error to remove", "Smaller jumps than today's overwrite", "Good frames count more than bad ones"],
    ["Big errors take several frames to fix, not one", "Tag noise must be measured at each distance", "A wrong noise setting trusts bad frames too much"],
    "Verdict: may help accuracy most, but it is not the most innovative.");
};
