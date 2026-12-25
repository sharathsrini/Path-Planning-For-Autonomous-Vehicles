// Records assets/tow_train.gif and playground/preview.png from the real page.
//   node ci/make_media.cjs        (needs Playwright and ffmpeg)
// The page runs on a fake clock, so every recording is the same
// apart from the planner's own milliseconds.
const { execFileSync, spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { chromium } = require('playwright');

const ROOT = path.resolve(__dirname, '..');
const LINE = [[1.45, 6], [1.45, 11.2], [2.4, 12.05], [16.4, 12.05], [17.5, 11.0], [17.5, 0.2]];
const STEP = 40;      // milliseconds of page time per tick
const TICKS = 5;      // ticks per GIF frame: 0.2 s of page time ...
const FPS = 12;       // ... shown for 1/12 s, so the GIF runs 2.4 times faster

async function start(browser, width, height) {
  const page = await browser.newPage({ viewport: { width, height } });
  await page.addInitScript(() => {
    let now = 0;
    let next = null;
    performance.now = () => now;
    window.requestAnimationFrame = (f) => { next = f; return 1; };
    window.tickClock = (ms) => { now += ms; const f = next; next = null; if (f) f(now); };
  });
  await page.goto('http://127.0.0.1:8766/');
  await page.evaluate(() => document.fonts.ready);
  await page.waitForFunction(() => window.towTrain && window.towTrain.drive.peek().planner);
  return page;
}

const ticks = (page, n) => page.evaluate(([k, ms]) => { for (let i = 0; i < k; i++) window.tickClock(ms); }, [n, STEP]);

/** Points the truck at a spot a little further along the line, as a finger would. */
const steer = (page) => page.evaluate((line) => {
  const { state } = window.towTrain.drive.peek();
  const fine = window.fine || (window.fine = line.slice(1).flatMap((b, i) => {
    const a = line[i];
    const d = Math.hypot(b[0] - a[0], b[1] - a[1]);
    return Array.from({ length: Math.ceil(d / 0.1) }, (_, j) => [a[0] + (b[0] - a[0]) * j * 0.1 / d, a[1] + (b[1] - a[1]) * j * 0.1 / d]);
  }));
  const far = (p) => Math.hypot(p[0] - state[0], p[1] - state[1]);
  let k = window.at || 0;
  for (let i = k; i < Math.min(k + 40, fine.length); i++) if (far(fine[i]) < far(fine[k])) k = i;
  window.at = k;
  while (k < fine.length - 1 && far(fine[k]) < 3.2) k++;
  if (window.held) window.towTrain.drive.move(...fine[k]);
  else { window.held = true; window.towTrain.drive.press(...fine[k]); }
}, LINE);

async function main() {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'tow-train-'));
  const server = spawn('python3', ['-m', 'http.server', '8766', '--bind', '127.0.0.1', '-d', path.join(ROOT, 'playground')], { stdio: 'ignore' });
  await new Promise((r) => setTimeout(r, 800));
  const browser = await chromium.launch();
  try {
    const page = await start(browser, 1180, 640);
    let n = 0;
    const shoot = async (times = 1) => {
      const buf = await page.screenshot();
      for (let i = 0; i < times; i++) fs.writeFileSync(path.join(dir, `${String(n++).padStart(4, '0')}.png`), buf);
    };
    for (let i = 0; i < 6; i++) { await ticks(page, TICKS); await shoot(); }
    for (let i = 0; i < 150; i++) {
      for (let j = 0; j < TICKS; j++) { await steer(page); await ticks(page, 1); }
      await shoot();
      if ((await page.evaluate(() => window.towTrain.drive.peek())).parked) break;
    }
    await shoot(12);
    await page.click('#planner');
    for (let i = 0; i < 150; i++) {
      await ticks(page, TICKS);
      await shoot();
      if ((await page.evaluate(() => window.towTrain.drive.peek())).over) break;
    }
    await shoot(24);
    fs.mkdirSync(path.join(ROOT, 'assets'), { recursive: true });
    execFileSync('ffmpeg', ['-y', '-loglevel', 'error', '-framerate', String(FPS), '-i', path.join(dir, '%04d.png'),
      '-vf', 'scale=880:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=64:stats_mode=diff[p];[b][p]paletteuse=dither=none:diff_mode=rectangle',
      path.join(ROOT, 'assets', 'tow_train.gif')]);

    const still = await start(browser, 1280, 640);
    for (let i = 0; i < 700; i++) {
      await steer(still);
      await ticks(still, 1);
      if ((await still.evaluate(() => window.towTrain.drive.peek())).parked) break;
    }
    await still.click('#planner');
    await ticks(still, 175);
    await still.screenshot({ path: path.join(ROOT, 'playground', 'preview.png') });
    console.log(`${n} frames, GIF ${(fs.statSync(path.join(ROOT, 'assets', 'tow_train.gif')).size / 1e6).toFixed(2)} MB`);
  } finally {
    await browser.close();
    server.kill();
  }
}

main().catch((e) => { console.error(e); process.exit(1); });
