export default d => {
  const c = d.setup({ message: 'The robot predicts where all four balls will land before it shoots, and fires only if they all go in.' });
  const b = d.pen.blue, v = d.pen.violet, g = d.pen.green, r = d.pen.red, y = d.pen.yellow;
  d.title('Our robot predicts its own miss before it shoots');
  // Top view. Aim at (goal - lead); the robot's own speed carries the ball sideways by the same lead.
  const lead = 110, R = [440, 470], G = [650, 190], V = [G[0] - lead, G[1]], N = [170, 470];
  const robot = (x, yy, ghost) => {
    const o = ghost ? { strokeStyle: 'dashed', strokeColor: v[0] } : {};
    d.poly([[x - 45, yy - 45], [x + 45, yy - 45], [x + 45, yy + 45], [x - 45, yy + 45]], { ...o, fill: ghost ? v[1] : b[1], hatch: true });
    d.circle(x, yy, 20, { ...o, fill: c.bg });
  };
  const toward = (p, q, s) => { const L = Math.hypot(q[0] - p[0], q[1] - p[1]); return [p[0] + (q[0] - p[0]) * s / L, p[1] + (q[1] - p[1]) * s / L]; };
  d.circle(G[0], G[1], 42, { fill: y[1], hatch: true });
  robot(...N, false); robot(...R, true);
  d.freeArrow([[N[0] + 55, 470], [R[0] - 55, 470]], { strokeColor: b[0] });
  d.freeArrow([toward(R, V, 26), toward(V, R, 8)], { strokeStyle: 'dashed', strokeColor: v[0] });
  d.freeArrow([toward(R, G, 26), toward(G, R, 48)], { strokeColor: g[0] });
  d.text(G[0], 118, 'goal', { size: 20, align: 'center', color: y[0] });
  d.text(V[0] - 14, 150, 'turret aims here,\nto cancel our speed', { size: 19, align: 'right', color: v[0] });
  d.text(575, 345, 'ball really\ngoes here', { size: 19, color: g[0] });
  d.text(N[0], 528, 'where we are now', { size: 19, align: 'center', color: b[0] });
  d.text(R[0], 528, 'where we will be\nwhen the ball leaves', { size: 19, align: 'center', color: v[0] });
  d.text(305, 438, 'driving', { size: 19, align: 'center', color: b[0] });
  // Predicted landing spots for the 4 balls
  const target = (yy, pts) => { d.circle(850, yy, 58, { fill: y[1], hatch: true }); pts.forEach(([px, py]) => d.circle(850 + px, yy + py, 9, { fill: v[1] })); };
  d.text(785, 112, '4 predicted landings', { size: 20, color: v[0] });
  target(215, [[-16, -12], [14, -18], [-6, 16], [22, 12]]);
  d.text(935, 188, 'all 4 in:\nFIRE', { size: 24, color: g[0] });
  target(395, [[-10, -8], [28, 6], [74, 20], [104, 34]]);
  d.text(975, 345, 'any out:\nHOLD', { size: 24, color: r[0] });
  d.text(785, 480, 'for example, when\ndriving too fast', { size: 19 });
  d.text(40, 620, 'The driver just drives and collects. The robot picks the moment to shoot.', { size: 24 });
  d.text(40, 664, 'Concept in development. Top view, not to scale.', { size: 18, color: d.pen.gray[0] });
};
