export default d => {
  const c = d.setup({ message: 'State space control is like catching a ball: look, guess where it is going, move, look again.' });
  const b = d.pen.blue, v = d.pen.violet, W = { strokeWidth: 2 };
  d.title('6. State space control is like catching a ball');
  // kid
  const kid = (x, y) => { d.circle(x, y, 26); d.circle(x - 9, y - 4, 2); d.circle(x + 5, y - 4, 2);
    d.line([[x - 10, y + 9], [x - 2, y + 14], [x + 8, y + 9]]);
    d.line([[x, y + 27], [x, y + 95]]); d.line([[x, y + 95], [x - 24, y + 145]]); d.line([[x, y + 95], [x + 24, y + 145]]);
    d.line([[x, y + 50], [x - 48, y + 22]]); d.line([[x, y + 58], [x - 52, y + 40]]); };
  d.line([[60, 372], [1040, 372]], { strokeColor: d.pen.gray[0] });
  kid(850, 226);
  const p = t => [180 + 600 * t, 290 - 560 * t * (1 - t) - 32 * t];
  const pts = (a, z) => Array.from({ length: 13 }, (_, i) => p(a + (z - a) * i / 12));
  const now = p(0.4);
  d.line(pts(0, 0.35), { strokeColor: b[0] });
  d.freeArrow(pts(0.45, 0.97), { smooth: true, strokeStyle: 'dashed', strokeColor: v[0] });
  d.circle(now[0], now[1], 20, { fill: b[1], hatch: true });
  d.text(130, 118, 'where it is now, and\nhow fast it is going', { size: 20, color: b[0] });
  d.text(655, 118, 'my guess of where it will be', { size: 20, color: v[0] });
  const y = 420, w = 200, s = [['a', '1. Look\nWhere is the ball?', b[1]], ['g', '2. Guess\nWhere will it be?', v[1]], ['m', '3. Move\nHands go there', null], ['f', '4. Look again\nFix my guess', b[1]]];
  s.forEach(([id, t, f], i) => d.box(id, 40 + i * 265, y, w, 90, t, f ? { fill: f, hatch: true } : {}));
  for (const [p1, q] of [['a', 'g'], ['g', 'm'], ['m', 'f']]) d.arrow(p1, q, { sides: ['right', 'left'] });
  d.arrow('f', 'g', { sides: ['bottom', 'bottom'], via: [[935, 550], [405, 550]] });
  d.text(670, 558, 'again and again, very fast', { size: 18, align: 'center' });
  d.text(40, 600, '"State" just means the few numbers that matter right now, like where and how fast.', { size: 20 });
  d.text(40, 636, 'Our shooter would do the same: look at the wheel speed, guess the speed when the ball\ngets there, open the stopper at the right time, then look again.', { size: 20 });
};
