// Clicks through K Load's test page. Start the page first: "./Try K Load.command" quiet
const { chromium } = require('playwright'), shots = process.argv[2];
(async () => {
  const b = await chromium.launch(), p = await b.newPage({ viewport: { width: 1360, height: 860 }, deviceScaleFactor: 2 }), errors = [];
  p.on('pageerror', e => errors.push(e.message));
  let bad = 0;
  const ok = (n, x) => { console.log(x ? 'ok ' : 'NOT OK', n); if (!x) bad++; };
  const text = id => p.textContent('#' + id), version = () => text('version');
  const until = async (f, s = 25) => { for (const end = Date.now() + s * 1e3; Date.now() < end; await p.waitForTimeout(80)) if (await f().catch(() => false)) return true; return false; };
  const shot = n => shots && p.screenshot({ path: `${shots}/load-${n}.png` });
  const idle = () => until(async () => !(await p.isDisabled('#send')));
  const send = async n => { await idle(); await p.selectOption('#pick', n); await p.click('#send'); await p.waitForTimeout(400); };
  const said = r => until(async () => r.test(await text('said')) && !(await p.isDisabled('#send')));
  await p.goto('http://localhost:8004');
  await idle();
  await p.selectOption('#pick', 'The code from the full install'); await p.click('#install');
  ok('full install', await said(/Full install finished/) && await until(async () => /full install/i.test(await version())));

  await p.click('#go'); ok('the installed code runs', await until(async () => /hello from the full install/.test(await text('shown')))); await p.click('#go'); await p.waitForTimeout(500);
  await send('Say something new'); await shot('sending');
  ok('a send runs and is confirmed', await said(/running on the robot/));
  const good = await version();
  await p.click('#go'); ok('the new code is what runs', await until(async () => /hello from K Load/.test(await text('shown')))); await shot('running');

  await send('Add a second OpMode'); ok('refused while an OpMode runs', await said(/OpMode is running/));
  await p.click('#go'); await p.waitForTimeout(3000); ok('and it does not start later', await version() === good);
  await send('Add a second OpMode'); ok('a send after Stop runs', await said(/running on the robot/) && await version() !== good && /Intake/.test(await text('op'))); const two = await version();

  await send('Forget a semicolon'); ok('a compile error is named, nothing sent', await said(/doesn't compile. Line \d+/) && await version() === two);
  await send('Crash the whole app when it loads'); ok('after a crash on load no team code runs', await until(async () => await version() === 'No team code' && /not stay up/.test(await text('log')))); ok('and the command says so', await said(/PUSH FAILED/)); await shot('crash');
  await send('Add a second OpMode'); ok('a repair works', await said(/running on the robot/)); const three = await version();

  await send('Say something new'); await until(async () => /sending/i.test(await text('said'))); await p.waitForTimeout(500); await p.click('#power'); await shot('power');
  ok('power cut is reported', await said(/robot|upload/i)); ok('no power shown', /No power/.test(await version()));
  await p.click('#power'); ok('old code after a power cut', await until(async () => await version() === three));
  await send('Say something new'); await until(async () => /sending/i.test(await text('said'))); await p.waitForTimeout(500); await p.click('#wifi');
  ok('a Wi-Fi cut is reported', await said(/upload failed|contact|not say|No robot/i)); await p.click('#wifi'); ok('old code after a Wi-Fi cut', await version() === three);

  await send('Crash a moment after Start'); await said(/running on the robot/); await p.click('#go'); ok('an OpMode error is shown', await until(async () => /motor not found/.test(await text('phase'))));
  await p.click('#power'); await p.waitForTimeout(600); await p.click('#power'); ok('good code survives a restart', await until(async () => /^Send/.test(await version())));
  await p.setViewportSize({ width: 390, height: 844 }); ok('fits a phone', await p.evaluate(() => document.documentElement.scrollWidth <= innerWidth)); await shot('phone');
  ok('no page errors', !errors.length); if (errors.length) console.log(errors);
  await b.close(); console.log(bad ? bad + ' FAILED' : 'ALL PASSED'); process.exit(bad ? 1 : 0);
})();
