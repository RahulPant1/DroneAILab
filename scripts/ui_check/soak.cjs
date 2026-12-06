// 🕰 A long Play session: fly-me-there round the open world for N minutes, sampling the page's frame rate, its
// JS heap and the server's memory every 30 s. What matters is the TREND (a leak = numbers that keep climbing or a
// frame rate that keeps falling); headless Chromium draws in software, so its frame rate is far below a real GPU's.
const { execSync } = require('child_process');
const { chromium } = require('playwright');

const URL = process.env.UI_URL || 'http://127.0.0.1:5179/';
const PID = process.env.UI_SERVER_PID;
const MINUTES = Number(process.argv[2] || 15);
const SAMPLE_S = Number(process.env.SOAK_SAMPLE_S || 30);
const SPOTS = [[250, 0], [250, 250], [0, 250], [-250, 120], [-120, -250], [0, 0]]; // a tour of the open world

const rssMb = () => {
  try { return Math.round(Number(execSync(`ps -o rss= -p ${PID}`).toString().trim()) / 1024); } catch { return NaN; }
};

(async () => {
  const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--enable-precise-memory-info'] });
  const page = await browser.newPage({ viewport: { width: 1366, height: 768 } });
  const errors = [];
  page.on('pageerror', (e) => errors.push(e.message));
  await page.addInitScript(() => {
    localStorage.setItem('dronelab.mode', 'play');
    const Orig = window.WebSocket;
    window.WebSocket = function (...a) { const ws = new Orig(...a); window.__ws = ws; return ws; };
    window.WebSocket.prototype = Orig.prototype; Object.assign(window.WebSocket, Orig);
    window.__send = (o) => window.__ws.send(JSON.stringify(o));
    window.__frames = 0; // frames drawn, counted by the page itself
    const tick = () => { window.__frames++; requestAnimationFrame(tick); };
    requestAnimationFrame(tick);
  });
  await page.goto(URL);
  await page.waitForSelector('.wmap-world', { timeout: 30000 });
  const send = (o) => page.evaluate((o) => window.__send(o), o);
  await send({ cmd: 'openworld', on: true });
  await page.locator('.play-scenes-btn').click().catch(() => {});
  await page.waitForTimeout(3000);
  await send({ cmd: 'cruise', speed_m_s: 8 });

  console.log(' min | fps | heap MB | server MB | where');
  const rows = [];
  let spot = 0, nextTravel = 0;
  const t0 = Date.now();
  let f0 = await page.evaluate(() => window.__frames), w0 = Date.now();
  while (Date.now() - t0 < MINUTES * 60e3) {
    if (Date.now() >= nextTravel) { // a new destination every minute (fly-me-there takes off by itself)
      const [x, y] = SPOTS[spot++ % SPOTS.length];
      await send({ cmd: 'travel', x_m: x, y_m: y, label: `soak ${spot}` });
      nextTravel = Date.now() + 60e3;
    }
    await page.waitForTimeout(SAMPLE_S * 1000);
    const f1 = await page.evaluate(() => window.__frames), w1 = Date.now();
    const heap = await page.evaluate(() => (performance.memory ? performance.memory.usedJSHeapSize / 1048576 : NaN));
    const row = { min: (w1 - t0) / 60e3, fps: (f1 - f0) / ((w1 - w0) / 1000), heap, server: rssMb() };
    f0 = f1; w0 = w1;
    rows.push(row);
    const where = (await page.locator('.play-status').first().innerText().catch(() => '')).replace(/\s+/g, ' ').slice(0, 40);
    console.log(`${row.min.toFixed(1).padStart(4)} | ${row.fps.toFixed(1).padStart(4)} | ${row.heap.toFixed(0).padStart(7)} | ${String(row.server).padStart(9)} | ${where}`);
  }
  await browser.close();
  // Compare the first third with the last third (the start includes loading, so skip the first sample).
  const k = Math.max(1, Math.floor(rows.length / 3));
  const avg = (rs, key) => rs.reduce((a, r) => a + r[key], 0) / rs.length;
  const early = rows.slice(1, 1 + k), late = rows.slice(-k);
  if (early.length && late.length) {
    console.log(`\nfps ${avg(early, 'fps').toFixed(1)} -> ${avg(late, 'fps').toFixed(1)} · heap ${avg(early, 'heap').toFixed(0)} -> ${avg(late, 'heap').toFixed(0)} MB · server ${avg(early, 'server').toFixed(0)} -> ${avg(late, 'server').toFixed(0)} MB`);
  }
  console.log(`page errors: ${errors.length}${errors.length ? ' ' + errors.slice(0, 3).join(' | ') : ''}`);
  process.exit(errors.length ? 1 : 0);
})().catch((e) => { console.error(e); process.exit(1); });
