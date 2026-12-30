export default d => {
  const c = d.setup({ message: 'Nobody cuts in line. With its own thread, the turret waits for one shooter command at a time instead of all of them.' });
  d.title('The turret waits for one shooter command, not all of them');
  const T = d.pen.blue, S = d.pen.yellow, w = 52, x0 = 150;
  const row = (id, y, seq) => [...seq].forEach((k, i) => {
    const o = k === 'T' ? { fill: T[1], strokeColor: T[0] } : k === 'S' ? { fill: S[1], strokeColor: S[0] } : { strokeColor: c.mute };
    d.box(id + i, x0 + i * w, y, w - 17, 48, k === 'o' ? '' : k, { size: 20, ...o });
  });
  d.text(40, 92, 'T = turret command', { size: 20, color: T[0] });
  d.text(280, 92, 'S = shooter command', { size: 20, color: S[0] });
  d.text(530, 92, 'empty = drive, odometry, balls', { size: 20, color: c.mute });

  d.text(40, 150, 'Now: turret and shooter share one thread', { size: 22 });
  d.text(40, 254, 'hub does', { size: 20 });
  row('n', 242, 'ToToSoSoSoSoSoooTo');
  d.dim([x0, 236], [x0 + 16 * w, 236], 'next turret angle: about 69 ms', -24);
  d.text(x0 + 4 * w, 300, 'turret waits for all of the shooter\'s commands', { size: 18, color: S[0] });

  d.text(40, 372, 'Split: turret and shooter each have a thread', { size: 22 });
  d.text(40, 476, 'hub does', { size: 20 });
  row('s', 464, 'TSoTSooSoTSoTSooSo');
  d.dim([x0, 458], [x0 + 9 * w, 458], 'about 36 ms (estimate)', -24);
  d.text(x0, 522, 'they take turns, so only one S sits between the two T\'s', { size: 18, color: T[0] });

  d.text(40, 590, 'The hub still does one command at a time. It gets no faster.', { size: 20 });
  d.text(40, 622, 'The cost: drive and odometry now have one more thread ahead of them in line.', { size: 20, color: c.bad });
  d.text(40, 662, 'Order simplified as an example, not from a log.', { size: 18, color: c.mute });
};
