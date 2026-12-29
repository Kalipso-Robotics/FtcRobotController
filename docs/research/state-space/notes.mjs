// Shared bottom half: predicted benefit on the left, tradeoffs on the right.
export const notes = (d, c, y, good, bad, verdict) => {
  d.text(40, y, 'Predicted benefit', { size: 24, color: d.pen.green[0] });
  d.text(40, y + 42, good.map(s => '+ ' + s).join('\n'), { size: 19 });
  d.text(580, y, 'New tradeoffs (not in today\'s code)', { size: 24, color: d.pen.red[0] });
  d.text(580, y + 42, bad.map(s => '− ' + s).join('\n'), { size: 19 });
  d.text(40, y + 145, verdict, { size: 21 });
};
