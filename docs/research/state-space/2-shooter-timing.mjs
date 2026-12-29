export default d => {
  const c = d.setup({ message: 'Opening early saves up to 220 ms. Pausing between balls would cost far more than that.' });
  const X = ms => 300 + ms * 0.53, g = d.pen.green, r = d.pen.red, y3 = [190, 330, 470];
  d.title('2. Shooter timing: why we should not pause');
  const bar = (y, a, b, fill) => d.poly([[X(a), y], [X(b), y], [X(b), y + 46], [X(a), y + 46]], { fill, hatch: true });
  const ball = (y, a) => d.circle(X(a + 62), y + 23, 21, { fill: d.pen.blue[1], hatch: true });
  d.line([[X(0), 140], [X(0), 540]], { strokeStyle: 'dashed', strokeColor: d.pen.gray[0] });
  d.text(X(0), 108, 'wheel reaches speed', { size: 18, align: 'center' });
  ['Today', 'New: open early,\nno pause', 'New: with a pause\nafter each ball'].forEach((s, i) => d.text(40, y3[i] + (i ? 0 : 12), s, { size: 20 }));
  bar(y3[0], 0, 120, r[1]); bar(y3[0], 120, 220, d.pen.yellow[1]);
  d.text(X(8), y3[0] + 54, 'settle 120, open 100', { size: 18 });
  for (let i = 0; i < 4; i++) ball(y3[0], 220 + i * 125);
  d.text(X(740), y3[0] + 10, 'done at 720 ms', { size: 20 });
  bar(y3[1], -100, 0, d.pen.yellow[1]);
  for (let i = 0; i < 4; i++) ball(y3[1], i * 125);
  d.text(X(520), y3[1] + 10, 'done at 500 ms', { size: 20, color: g[0] });
  bar(y3[2], -100, 0, d.pen.yellow[1]);
  for (let i = 0; i < 4; i++) { ball(y3[2], i * 425); if (i < 3) bar(y3[2], i * 425 + 125, i * 425 + 425, r[1]); }
  d.text(X(125), y3[2] + 56, 'each pause: about 300 ms (220 to 370) to recover and reopen', { size: 18, color: r[0] });
  d.text(X(1130), y3[2] - 34, 'done at 1400 ms', { size: 20, color: r[0] });
  d.text(40, 580, 'Opening early saves up to 220 ms per volley, and nothing if the wheel is already at speed.\nPausing adds about 0.7 to 1.1 s. On our weakest run the wheel topped out near 53 RPS,\nso it would never get back to 55.', { size: 20 });
  d.text(40, 685, 'Estimate at 55 RPS, not a robot test. Four balls in 500 ms is an example. Ball travel time is left out.', { size: 18, color: d.pen.gray[0] });
};
