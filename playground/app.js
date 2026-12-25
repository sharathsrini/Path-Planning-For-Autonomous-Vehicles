// Wires the page together: tabs, input, and one animation loop.
import { View } from './draw.js';
import { makeDrive } from './drive.js';
import { makeFit } from './fit.js';

const $ = (id) => document.getElementById(id);
const canvas = $('view');
const view = new View(canvas);
const motion = window.matchMedia('(prefers-reduced-motion: reduce)');
const newWorker = () => new Worker(new URL('worker.js', import.meta.url), { type: 'module' });

let running = false;
let last = 0;
let tab = 'drive';
const shared = {
  view,
  calm: () => motion.matches,
  say: (text) => { $('say').textContent = text; },
  wake,
  newWorker,
};
const tabs = {};
tabs.drive = makeDrive(shared);
tabs.fit = makeFit(shared);

function wake() {
  if (running) return;
  running = true;
  last = performance.now();
  requestAnimationFrame(frame);
}

function frame(now) {
  // A hidden tab stops the clock, so a long gap never becomes one giant step.
  const dt = Math.min(0.05, Math.max(0, (now - last) / 1000));
  last = now;
  const more = tabs[tab].tick(dt);
  tabs[tab].draw();
  running = more;
  if (more) requestAnimationFrame(frame);
}

function open(name) {
  tab = name;
  tabs.drive.stop();
  for (const t of ['drive', 'fit']) {
    $(`tab-${t}`).setAttribute('aria-pressed', String(t === name));
    $(`pane-${t}`).hidden = t !== name;
  }
  canvas.setAttribute('aria-label', name === 'drive'
    ? 'Warehouse floor seen from above. Arrow keys drive the truck.'
    : 'A corner between two aisles, with the floor the train needs shaded in blue.');
  tabs[name].greet();
  if (name === 'fit') tabs.fit.open();
  wake();
}

$('tab-drive').addEventListener('click', () => open('drive'));
$('tab-fit').addEventListener('click', () => open('fit'));
$('planner').addEventListener('click', () => tabs.drive.startPlanner());
$('back').addEventListener('click', () => tabs.drive.backUp());
$('reset').addEventListener('click', () => tabs.drive.restart());

canvas.addEventListener('pointerdown', (e) => {
  if (tab !== 'drive' || e.button > 0) return;
  e.preventDefault();
  canvas.setPointerCapture(e.pointerId);
  tabs.drive.press(...view.toWorld(e.clientX, e.clientY));
});
canvas.addEventListener('pointermove', (e) => tabs.drive.move(...view.toWorld(e.clientX, e.clientY)));
for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
  canvas.addEventListener(type, () => tabs.drive.release());
}
canvas.addEventListener('contextmenu', (e) => e.preventDefault());

const ARROWS = new Set(['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight']);
window.addEventListener('keydown', (e) => {
  if (tab !== 'drive' || !ARROWS.has(e.key) || e.ctrlKey || e.metaKey || e.altKey) return;
  e.preventDefault();
  if (!e.repeat) tabs.drive.key(e.key, true);
});
window.addEventListener('keyup', (e) => { if (ARROWS.has(e.key)) tabs.drive.key(e.key, false); });
window.addEventListener('blur', () => tabs.drive.stop());
new ResizeObserver(wake).observe(canvas);
motion.addEventListener('change', wake);

const first = newWorker();
first.onmessage = ({ data }) => { tabs.drive.onPlan(data); first.terminate(); };
first.onerror = () => shared.say('The planner could not start in this browser. You can still drive.');
first.postMessage({ job: 'dock' });
window.towTrain = tabs; // for the browser test
open('drive');
