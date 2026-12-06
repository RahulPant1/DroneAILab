// 🎮 Play in a real browser: the world map at three sizes, licences, a 🧩 code level built with the blocks,
// a 🔧 fix level, a hand-flown race with its 💡 why card, and the key help. Run by scripts/ui_check.sh, which
// starts a server with the saves in a scratch folder. Exit code 1 if any check fails or the page throws.
const { chromium } = require('playwright');

const URL = process.env.UI_URL || 'http://127.0.0.1:5179/';
const SHOTS = process.env.UI_SHOTS || '.';
const SIZES = [[1366, 768], [1536, 864], [1920, 1080]];
const fails = [];
const check = (ok, what) => { console.log(`${ok ? '  ✔' : '  ✘'} ${what}`); if (!ok) fails.push(what); };

async function open(browser, W, H, init = {}) {
  const page = await browser.newPage({ viewport: { width: W, height: H } });
  page.errors = [];
  page.on('pageerror', (e) => page.errors.push(e.message)); // per-frame errors show nowhere else
  await page.addInitScript((init) => {
    localStorage.setItem('dronelab.mode', 'play');
    for (const [k, v] of Object.entries(init)) localStorage.setItem(k, v);
    const Orig = window.WebSocket; // keep the app's socket so the checks can send commands on it
    window.WebSocket = function (...a) { const ws = new Orig(...a); window.__ws = ws; return ws; };
    window.WebSocket.prototype = Orig.prototype; Object.assign(window.WebSocket, Orig);
    window.__send = (o) => window.__ws.send(JSON.stringify(o));
  }, init);
  await page.goto(URL);
  await page.waitForSelector('.wmap-world', { timeout: 30000 });
  await page.waitForTimeout(1500);
  page.send = (o) => page.evaluate((o) => window.__send(o), o);
  page.text = async (sel) => ((await page.locator(sel).count()) ? (await page.locator(sel).first().innerText()).replace(/\s+/g, ' ') : '');
  return page;
}

async function until(page, fn, s) {
  for (let i = 0; i < s * 4; i++) { if (await fn()) return true; await page.waitForTimeout(250); }
  return false;
}

(async () => {
  const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });

  console.log('🗺 World map at three sizes');
  for (const [W, H] of SIZES) {
    const page = await open(browser, W, H);
    const worlds = await page.$$eval('.wmap-world', (els) => els.length);
    const box = await page.locator('.play-picker').boundingBox();
    const scrollX = await page.$eval('.play-picker', (e) => e.scrollWidth > e.clientWidth + 1);
    check(worlds === 7, `${W}×${H}: 7 worlds on the map (${worlds})`);
    check(box && box.x >= 0 && box.x + box.width <= W && !scrollX, `${W}×${H}: the picker fits across`);
    check((await page.text('.play-picker-grid')).indexOf('CMAC') < 0, `${W}×${H}: free play has no engineering places`);
    check((await page.locator('.play-keys').count()) === 1, `${W}×${H}: key help shows for a new player`);
    await page.screenshot({ path: `${SHOTS}/map-${W}.png` });
    check(page.errors.length === 0, `${W}×${H}: no page errors ${page.errors.slice(0, 2).join(' | ')}`);
    await page.close();
  }

  const page = await open(browser, 1536, 864);
  console.log('🪪 Licences');
  await page.locator('.lic-chip').first().click();
  check(await until(page, async () => (await page.locator('.lic-card').count()) === 4, 5), 'four licence cards');
  await page.screenshot({ path: `${SHOTS}/licences.png` });
  await page.keyboard.press('Escape');
  await page.mouse.click(5, 850);
  if (await page.locator('.lic-modal').count()) await page.locator('.lic-modal button').first().click().catch(() => {});

  console.log('🧩 Code the drone: the square, built with the blocks');
  await page.send({ cmd: 'code', action: 'start', level: 'square' });
  await page.waitForSelector('.code-panel', { timeout: 10000 });
  if (await page.locator('.play-picker').count()) await page.locator('.play-scenes-btn').click();
  check((await page.text('.race-hud')).includes('Build a program'), 'the race HUD says "build a program"');
  check(await until(page, async () => (await page.locator('.ring, canvas').count()) > 0, 3), 'the 3D view is there');
  const pal = (name) => page.locator('.code-palette button', { hasText: name }).click();
  await pal('Take off'); await pal('Repeat'); // a new repeat is selected: the next blocks go inside it
  await page.locator('.code-line .code-name', { hasText: 'Repeat' }).click(); // clicking its name keeps it selected
  await pal('Forward'); await pal('Turn left');
  await page.locator('.code-body .code-line').first().locator('button', { hasText: '+' }).click(); // forward 3 -> 4
  await page.locator('.code-drop button.link').click();
  await pal('Land');
  check((await page.text('.code-foot')).startsWith('5 blocks'), `program has 5 blocks (${await page.text('.code-foot')})`);
  const lesson = await page.$eval('.lesson-left', (e) => e.scrollWidth <= e.clientWidth + 1);
  check(lesson, 'the lesson panel is not clipped sideways');
  await page.locator('.code-panel button.primary', { hasText: 'Run' }).click();
  check(await until(page, async () => (await page.locator('.code-panel .lesson-result').count()) > 0, 90), 'the program finished');
  check((await page.text('.code-panel .lesson-result')).includes('★★★'), `★★★ (${await page.text('.code-panel .lesson-result')})`);
  check(await until(page, async () => (await page.locator('.why-card').count()) > 0, 5), 'a 💡 why card');
  const short = await page.text('.why-card p');
  await page.locator('.why-card button', { hasText: 'Why?' }).click();
  const long = await page.text('.why-card p');
  check(long.length > short.length && (await page.locator('.why-try').count()) === 1, 'Why? opens the whole story');
  await page.screenshot({ path: `${SHOTS}/code-square.png` });
  await page.locator('.why-card button.primary').click();

  console.log('🔧 Fix the drone: the lazy one');
  await page.send({ cmd: 'fix', action: 'start', level: 'lazy' });
  await page.waitForSelector('.fix-panel', { timeout: 10000 });
  await page.waitForTimeout(500);
  await page.locator('.fix-panel button.primary').click();
  check(await until(page, async () => (await page.locator('.fix-panel .lesson-result').count()) > 0, 30), 'the broken drone flew its test');
  check((await page.text('.fix-panel .lesson-result')).includes('BIGGER'), 'it says: try a bigger number');
  await page.locator('.fix-slider input').focus();
  for (let i = 0; i < 17; i++) await page.keyboard.press('ArrowRight'); // 0.15 -> 1.0 in 0.05 steps
  check((await page.text('.fix-value')) === '1', `slider at 1 (${await page.text('.fix-value')})`);
  await page.locator('.fix-panel button.primary').click();
  await page.waitForTimeout(1500);
  check(await until(page, async () => (await page.locator('.fix-panel .lesson-result').count()) > 0, 30), 'the fixed drone flew its test');
  check((await page.text('.fix-panel .lesson-result')).includes('✅'), `fixed (${await page.text('.fix-panel .lesson-result')})`);
  check((await page.locator('.fix-chart').count()) === 1, 'the test-flight graph');
  await page.screenshot({ path: `${SHOTS}/fix-lazy.png` });

  console.log('🏁 A hand-flown race and its why card');
  await page.send({ cmd: 'race', track: 'first_flight' });
  await page.waitForTimeout(1500);
  await page.send({ cmd: 'takeoff', alt_m: 2 });
  await page.waitForTimeout(3000);
  for (const x of [4, 8, 12, 15]) { await page.send({ cmd: 'target', x_m: x, y_m: 0, alt_m: 2 }); await page.waitForTimeout(2500); }
  check(await until(page, async () => (await page.text('.race-hud')).includes('Finished'), 10), 'the race finished');
  check(await until(page, async () => (await page.locator('.why-card').count()) > 0, 5), `a why card (${await page.text('.why-card b')})`);
  await page.screenshot({ path: `${SHOTS}/race-why.png` });
  check(page.errors.length === 0, `no page errors ${page.errors.slice(0, 2).join(' | ')}`);
  await page.close();

  console.log('⌨ Key help after a few flights');
  const old = await open(browser, 1366, 768, { 'dronelab.play.flights': '5' });
  check((await old.locator('.play-keys').count()) === 0, 'hidden for a player who has flown before');
  await old.close();

  await browser.close();
  console.log(fails.length ? `\n✘ ${fails.length} check(s) failed` : '\n✔ all checks passed');
  process.exit(fails.length ? 1 : 0);
})().catch((e) => { console.error(e); process.exit(1); });
