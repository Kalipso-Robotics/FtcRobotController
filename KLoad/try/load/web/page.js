const $ = id => document.getElementById(id), lab = document.querySelector('meta[name=lab]').content;
const post = (path, body = '') => fetch(path, { method: 'POST', body, headers: { 'X-Lab': lab } }).then(poll);
let first = '', next = 0, now = null, ops = '';

const samples = {
  'Say something new': s => s.replace('hello from the full install', 'hello from K Load').replace('target = 40', 'target = 55'),
  'Add a second OpMode': s => s + `
@TeleOp(name = "Intake")
class Intake extends OpMode {
    @Override public void init() {}
    @Override public void loop() { telemetry.addData("intake", "spinning"); }
}
`,
  'Crash the whole app when it loads': s => s.replace('static double target = 40;', 'static double target = 40;\n    static { System.exit(1); }'),
  'Crash a moment after Start': s => s.replace('telemetry.addData("seconds"', 'if (getRuntime() > 2) throw new RuntimeException("motor not found");\n        telemetry.addData("seconds"'),
  'Forget a semicolon': s => s.replace('"target", target);', '"target", target)'),
  'The code from the full install': s => s,
};
for (const n in samples) $('pick').add(new Option(n));
$('pick').onchange = () => { $('src').value = samples[$('pick').value](first); };

$('send').onclick = () => post('/send', $('src').value);
$('install').onclick = () => post('/install', $('src').value);
$('power').onclick = () => post('/power', now.power ? 'off' : 'on');
$('wifi').onclick = () => post('/wifi', now.wifi ? 'off' : 'on');
$('go').onclick = () => now.app && now.app.active ? post('/stop') : post('/start', $('op').value);
$('src').onkeydown = e => { if (e.key === 'Enter' && (e.metaKey || e.ctrlKey) && !$('send').disabled) { e.preventDefault(); $('send').click(); } };

const set = (id, t) => { if ($(id).textContent !== t) $(id).textContent = t; };
const phases = { trial: 'Being watched for 4 seconds before it counts as good', confirmed: 'Good. It survives a restart', stopped: 'The last push failed. Send working code' };

function draw(s) {
  now = s;
  const a = s.app;
  set('version', !s.power ? 'No power' : !s.up ? 'The app is down' : a ? a.version : 'Starting');
  set('phase', !a ? '' : a.error || (a.hot ? phases[a.phase] || a.phase : 'The code that came with the app'));
  $('phase').className = a && a.error ? 'bad' : 'soft';
  const rows = a ? a.shown : [], dl = $('shown');
  while (dl.children.length > rows.length * 2) dl.lastChild.remove();
  rows.forEach(([k, v], i) => {
    if (!dl.children[i * 2]) dl.append(document.createElement('dt'), document.createElement('dd'));
    dl.children[i * 2].textContent = k; dl.children[i * 2 + 1].textContent = v;
  });
  const list = a ? a.opModes.join('\n') : ops;
  if (list !== ops) { const was = $('op').value; ops = list; $('op').replaceChildren(...a.opModes.map(n => new Option(n))); if (a.opModes.includes(was)) $('op').value = was; }
  set('go', a && a.active ? 'Stop' : 'Start');
  $('go').disabled = !a || !a.opModes.length; $('op').disabled = !a || !!a.active;
  $('send').disabled = $('install').disabled = !!s.sending; $('install').disabled ||= !s.power;
  set('power', s.power ? 'Pull the power' : 'Turn the power on'); set('wifi', s.wifi ? 'Cut the Wi-Fi' : 'Turn the Wi-Fi on');
  set('said', s.sending ? s.sending[0].toUpperCase() + s.sending.slice(1) : s.result); $('said').className = s.sending ? 'soft' : s.kind;
  if (s.log.length) {
    const box = $('log'), stay = box.scrollHeight - box.scrollTop - box.clientHeight < 40;
    for (const l of s.log) {
      const [t, who, text] = l.split('\t'), d = document.createElement('div');
      d.className = who === 'you' ? 'you' : who === 'driver station' || /crash/.test(text) ? 'loud' : '';
      for (const x of [t, who, text]) { const e = document.createElement('span'); e.textContent = x; d.append(e); }
      box.append(d);
    }
    while (box.children.length > 1000) box.firstChild.remove();
    if (stay) box.scrollTop = box.scrollHeight;
  }
}

let busy = false;
async function poll() {
  if (busy) return;
  busy = true;
  try {
    const r = await fetch('/state?' + next, { headers: { 'X-Lab': lab } });
    if (r.status === 403) { location.reload(); return; }
    const s = await r.json(); next = s.next; draw(s);
  } catch { set('said', 'The test page was closed. Start it again and this page comes back.'); $('said').className = 'bad'; } finally { busy = false; }
}
fetch('first.java.txt').then(r => r.text()).then(t => { first = t; $('pick').onchange(); poll(); setInterval(poll, 250); });
