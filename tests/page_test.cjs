// Opens the page in Chrome at two sizes, presses every control and checks what happens.
//   node tests/page_test.cjs [folder for screenshots]
// Needs Playwright: npm install --no-save playwright && npx playwright install chromium
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { spawn } = require('node:child_process');
const { chromium } = require('playwright');

const ROOT = path.resolve(__dirname, '..');
const OUT = path.resolve(process.argv[2] || path.join(ROOT, 'page-screenshots'));
const PORT = 8765;
const URL = `http://127.0.0.1:${PORT}/`;
const FONTS = ['fonts.googleapis.com', 'fonts.gstatic.com'];
// A route that looks sensible and ignores the trailers: it should scrape the racks.
const NAIVE = [[1.45, 6], [1.45, 11.2], [2.4, 12.05], [16.4, 12.05], [17.5, 11.0], [17.5, 0.2]];

const peek = (page) => page.evaluate(() => window.towTrain.drive.peek());
const said = (page) => page.textContent('#say');
const wait = (ms) => new Promise((r) => setTimeout(r, ms));

function onCanvas(page, x, y) {
  return page.evaluate(([wx, wy]) => {
    const c = document.getElementById('view');
    const r = c.getBoundingClientRect();
    const pad = Math.min(14, c.clientWidth * 0.02);
    const s = Math.min((r.width - 2 * pad) / 19, (r.height - 2 * pad) / 13.5);
    return [r.left + (r.width - 19 * s) / 2 + wx * s, r.top + (r.height + 13.5 * s) / 2 - wy * s];
  }, [x, y]);
}

/** Leads the truck along a line with the mouse, a little ahead of it, as a person would. */
async function lead(page, line, seconds, look = 3.2) {
  const fine = [];
  for (let i = 0; i + 1 < line.length; i++) {
    const [a, b] = [line[i], line[i + 1]];
    const d = Math.hypot(b[0] - a[0], b[1] - a[1]);
    for (let t = 0; t < d; t += 0.1) fine.push([a[0] + (b[0] - a[0]) * t / d, a[1] + (b[1] - a[1]) * t / d]);
  }
  let k = 0;
  let down = false;
  const end = Date.now() + seconds * 1000;
  while (Date.now() < end) {
    const s = await peek(page);
    if (s.parked) break;
    const [x, y] = s.state;
    let best = Infinity;
    for (let i = k; i < Math.min(k + 40, fine.length); i++) {
      const d = Math.hypot(fine[i][0] - x, fine[i][1] - y);
      if (d < best) { best = d; k = i; }
    }
    let j = k;
    while (j < fine.length - 1 && Math.hypot(fine[j][0] - x, fine[j][1] - y) < look) j++;
    await page.mouse.move(...await onCanvas(page, ...fine[j]));
    if (!down) { await page.mouse.down(); down = true; }
    await wait(40);
  }
  await page.mouse.up();
  return peek(page);
}

async function layout(page, where) {
  const r = await page.evaluate(() => ({
    over: document.documentElement.scrollWidth - window.innerWidth,
    small: [...document.querySelectorAll('button, input, a')].filter((e) => e.offsetParent)
      .map((e) => [e.id || e.textContent.trim(), e.getBoundingClientRect().height]).filter(([, h]) => h < 44),
  }));
  assert.ok(r.over <= 0, `${where}: page scrolls sideways by ${r.over}px`);
  assert.deepEqual(r.small, [], `${where}: controls under 44px high`);
}

async function open(browser, options, log) {
  const context = await browser.newContext(options);
  const page = await context.newPage();
  page.on('console', (m) => { if (m.type() !== 'log' && m.type() !== 'debug') log.push(`${m.type()}: ${m.text()}`); });
  page.on('pageerror', (e) => log.push(`error: ${e.message}`));
  page.on('request', (r) => {
    const { hostname, protocol } = new globalThis.URL(r.url());
    if (protocol.startsWith('http') && hostname !== '127.0.0.1' && !FONTS.includes(hostname)) log.push(`request to ${hostname}`);
  });
  await page.goto(URL);
  await page.waitForFunction(() => window.towTrain && window.towTrain.drive.peek().planner);
  return page;
}

async function driveTab(page, name, shot) {
  // Something moves before anyone touches the page.
  const look = () => page.evaluate(() => document.getElementById('view').toDataURL());
  const first = await look();
  await wait(250);
  assert.notEqual(await look(), first, 'nothing moves when the page opens');
  await layout(page, `${name} drive`);
  await shot('1-open');

  // Keyboard: up drives, left steers left, down backs up.
  await page.keyboard.down('ArrowUp');
  await wait(900);
  await page.keyboard.down('ArrowLeft');
  await wait(400);
  await page.keyboard.up('ArrowLeft');
  await page.keyboard.up('ArrowUp');
  let s = await peek(page);
  assert.ok(s.started && s.dist > 0.8, 'the up key did not drive');
  assert.ok(s.state[2] > Math.PI / 2, 'the left key did not turn left');
  const y = s.state[1];
  await page.keyboard.press('ArrowDown');
  assert.match(await said(page), /Backing up/);
  await wait(1800);
  s = await peek(page);
  assert.ok(s.state[1] < y - 0.5, 'the down key did not back up');

  // Buttons: back up at the start line, then start again.
  await page.click('#reset');
  s = await peek(page);
  assert.ok(!s.started && s.dist === 0, 'Start again did not reset');
  assert.match(await said(page), /Back at the start/);
  await page.click('#back');
  assert.match(await said(page), /nowhere to back up/);

  // Ram a rack: the truck stops, backs up and waits, even with the button held.
  await page.mouse.move(...await onCanvas(page, 6, 8.2));
  await page.mouse.down();
  await page.waitForFunction(() => window.towTrain.drive.peek().hits > 0, null, { timeout: 12000 });
  await wait(1500);
  const held = await peek(page);
  await wait(500);
  assert.equal((await peek(page)).hits, held.hits, 'a held finger keeps ramming the rack');
  assert.match(await said(page), /The truck hit something/);
  await page.mouse.up();
  await page.click('#reset');

  // The sensible-looking route scrapes; the planner's does not.
  s = await lead(page, NAIVE, 60);
  assert.ok(s.parked, 'the scripted drive did not reach the bay');
  assert.ok(s.hits >= 1, 'the naive drive should clip a rack');
  assert.match(await said(page), /Parked in/);
  await shot('2-parked');
  await page.click('#planner');
  assert.match(await said(page), /The planner tried/);
  await wait(7000);
  await shot('3-planner');
  await page.waitForFunction(() => window.towTrain.drive.peek().over, null, { timeout: 40000 });
  s = await peek(page);
  assert.equal(s.planner.hits, 0);
  assert.ok(s.planner.gap > 0.035);
  assert.match(await said(page), /The planner took .* You took/);
  assert.equal(await page.textContent('#p-hits'), '0');
  assert.notEqual(await page.textContent('#u-hits'), '0');
  await shot('4-compared');
}

async function fitTab(page, name, shot) {
  await page.click('#tab-fit');
  await page.waitForFunction(() => window.towTrain.fit.peek().known === 5, null, { timeout: 90000 });
  await layout(page, `${name} fit`);
  assert.match(await page.textContent('#answer'), /Up to [234] trailers fit a 2\.80 m aisle/);
  assert.match(await page.textContent('#pane-fit'), /A planning aid, not a safety check/);
  assert.match(await said(page), /there is a route/);
  await shot('5-fit');

  for (const n of [1, 2, 4, 5, 3]) {
    await page.click(`.counts button[data-count="${n}"]`);
    await page.waitForFunction((k) => document.getElementById('say').textContent.startsWith(`${k} trailer`), n, { timeout: 30000 });
    assert.equal(await page.getAttribute(`.counts button[data-count="${n}"]`, 'aria-pressed'), 'true');
  }
  await page.fill('#width', '1.8');
  await page.waitForFunction(() => /1\.80 m aisle: no route/.test(document.getElementById('say').textContent), null, { timeout: 30000 });
  await shot('6-no-route');
  assert.match(await page.textContent('#answer'), /No trailers fit a 1\.80 m aisle/);

  // The page must stay smooth while the worker is busy with a new shape of trailer.
  await page.fill('#width', '3.2');
  const worst = page.evaluate(() => new Promise((done) => {
    let last = performance.now();
    let most = 0;
    const end = last + 2500;
    const tick = (t) => { most = Math.max(most, t - last); last = t; if (t < end) requestAnimationFrame(tick); else done(most); };
    requestAnimationFrame(tick);
  }));
  await page.focus('#trailer');
  await page.keyboard.press('ArrowRight');
  await page.focus('#hitch');
  await page.keyboard.press('ArrowRight');
  assert.equal(await page.textContent('#trailer-out'), '1.6 m');
  assert.equal(await page.textContent('#hitch-out'), '0.5 m');
  const ms = await worst;
  assert.ok(ms < 400, `the page froze for ${Math.round(ms)} ms`);
  await page.waitForFunction(() => window.towTrain.fit.peek().known >= 3, null, { timeout: 60000 });
  await page.click('#tab-drive');
  assert.ok(await page.isVisible('#planner'));
}

async function phoneTouch(page) {
  // A finger on the floor drives the truck and does not scroll the page.
  await page.click('#reset');
  await page.evaluate(() => window.scrollTo(0, 0));
  const cdp = await page.context().newCDPSession(page);
  const drag = async (x, y) => {
    await cdp.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: [{ x, y }] });
    for (let i = 1; i <= 12; i++) {
      await cdp.send('Input.dispatchTouchEvent', { type: 'touchMove', touchPoints: [{ x, y: y - 15 * i }] });
      await wait(60);
    }
    await cdp.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] });
    await wait(400);
  };
  const scrolled = () => page.evaluate(() => window.scrollY);
  await drag(...await onCanvas(page, 1.45, 5));
  assert.ok((await peek(page)).dist > 0.5, 'touch did not drive the truck');
  assert.equal(await scrolled(), 0, 'dragging on the floor scrolled the page');
  await drag(200, 780);
  assert.ok(await scrolled() > 50, 'dragging on the panel should scroll the page');
  // The drawing stays in view while the controls scroll.
  await page.evaluate(() => window.scrollTo(0, 400));
  assert.equal(await page.evaluate(() => Math.round(document.querySelector('.stage').getBoundingClientRect().top)), 0);
}

async function main() {
  fs.mkdirSync(OUT, { recursive: true });
  const server = spawn('python3', ['-m', 'http.server', String(PORT), '--bind', '127.0.0.1', '-d', path.join(ROOT, 'playground')], { stdio: 'ignore' });
  const log = [];
  let browser;
  try {
    await wait(800);
    browser = await chromium.launch();
    const sizes = [['desktop', { viewport: { width: 1360, height: 820 } }],
      ['phone', { viewport: { width: 390, height: 844 }, hasTouch: true, isMobile: true }]];
    await Promise.all(sizes.map(async ([name, options]) => {
      const page = await open(browser, options, log);
      const shot = (n) => page.screenshot({ path: path.join(OUT, `${name}-${n}.png`) });
      await driveTab(page, name, shot);
      await fitTab(page, name, shot);
      if (name === 'phone') await phoneTouch(page);
      console.log(`${name}: ok`);
    }));

    const calm = await open(browser, { viewport: { width: 1360, height: 820 }, reducedMotion: 'reduce' }, log);
    const look = () => calm.evaluate(() => document.getElementById('view').toDataURL());
    await wait(300);
    const still = await look();
    await wait(400);
    assert.equal(await look(), still, 'reduced motion: the page still animates');
    await calm.click('#planner');
    assert.ok((await peek(calm)).over, 'reduced motion: the replay should jump to the end');
    console.log('reduced motion: ok');

    const html = fs.readFileSync(path.join(ROOT, 'playground', 'index.html'), 'utf8');
    assert.match(html, /property="og:image" content="https:\/\/sharathsrini\.github\.io\/tow-train\/preview\.png"/);
    assert.match(html, /property="og:url" content="https:\/\/sharathsrini\.github\.io\/tow-train\/"/);
    const png = fs.readFileSync(path.join(ROOT, 'playground', 'preview.png'));
    assert.deepEqual([png.readUInt32BE(16), png.readUInt32BE(20)], [1280, 640]);
    assert.deepEqual(log, [], 'console errors or outside requests');
    console.log('no console errors, no requests except fonts');
  } finally {
    if (browser) await browser.close();
    server.kill();
  }
}

main().catch((e) => { console.error(e); process.exit(1); });
