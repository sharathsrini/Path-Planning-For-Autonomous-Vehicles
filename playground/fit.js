// Tab 2: how many trailers fit an aisle of this width?
import { closestGap, cornerWorld, routeLength, trace, uniformTrain } from './towtrain.js';
import { C, floor, paste, rack, sweep, train as drawTrain } from './draw.js';

const SPEED = 1.6;
const COUNTS = [1, 2, 3, 4, 5];

export function makeFit({ view, say, calm, wake, newWorker }) {
  const el = (id) => document.getElementById(id);
  const sliders = { width: el('width'), trailer: el('trailer'), hitch: el('hitch') };
  const buttons = [...document.querySelectorAll('.counts button')];
  const narrow = new Map(); // "trailer/hitch/count" -> metres, or null for none up to 6 m
  let count = 3;
  let result = null;        // the route at the chosen width
  let worker = null;
  let timer = 0;
  let clock = 0;
  let asked = false;

  const read = () => ({ width: +sliders.width.value, trailer: +sliders.trailer.value, hitch: +sliders.hitch.value });
  const key = (n) => `${sliders.trailer.value}/${sliders.hitch.value}/${n}`;
  const trailers = (n) => `${n} trailer${n === 1 ? '' : 's'}`;

  function labels() {
    const v = read();
    el('width-out').textContent = `${v.width.toFixed(2)} m`;
    el('trailer-out').textContent = `${v.trailer.toFixed(1)} m`;
    el('hitch-out').textContent = `${v.hitch.toFixed(1)} m`;
    buttons.forEach((b) => b.setAttribute('aria-pressed', String(+b.dataset.count === count)));
  }

  function bars() {
    const { width } = read();
    el('bars').innerHTML = COUNTS.map((n) => {
      const known = narrow.has(key(n));
      const w = narrow.get(key(n));
      const share = known ? (w === null ? 100 : (w / 6) * 100) : 0;
      const fits = known && w !== null && w <= width + 1e-9;
      const text = !known ? '…' : `${w === null ? '> 6 m' : `${w.toFixed(2)} m`} <b class="${fits ? 'yes' : 'no'}">${fits ? '✓' : '✕'}</b>`;
      const spoken = !known ? 'measuring' : fits ? 'fits' : 'does not fit';
      return `<li><span>${trailers(n)}</span><span class="bar"><i style="width:${share}%"></i><u style="left:${(width / 6) * 100}%"></u></span><span>${text}<span class="hidden"> ${spoken}</span></span></li>`;
    }).join('');
    // More trailers never need less room, so the answer is settled as soon as one
    // count fits and the next does not.
    const fits = (n) => (n === 0 ? true : n === 6 ? false : !narrow.has(key(n)) ? null
      : narrow.get(key(n)) !== null && narrow.get(key(n)) <= width + 1e-9);
    const best = [0, ...COUNTS].find((n) => fits(n) === true && fits(n + 1) === false);
    el('answer').textContent = best === undefined ? 'Measuring how many trailers fit…'
      : best === 0 ? `No trailers fit a ${width.toFixed(2)} m aisle.`
        : best === 5 ? `At least 5 trailers fit a ${width.toFixed(2)} m aisle.`
          : `Up to ${trailers(best)} fit${best === 1 ? 's' : ''} a ${width.toFixed(2)} m aisle.`;
  }

  function ask() {
    asked = true;
    labels();
    bars();
    clearTimeout(timer);
    timer = setTimeout(() => {
      if (worker) worker.terminate();
      worker = newWorker();
      worker.onmessage = ({ data }) => onMessage(data);
      const v = read();
      const todo = COUNTS.filter((n) => !narrow.has(key(n)));
      worker.postMessage({ job: 'fit', count, ...v, todo });
    }, 140);
  }

  function onMessage(data) {
    const v = read();
    if (data.job === 'narrowest') {
      narrow.set(key(data.count), data.width);
      bars();
      if (data.count === count && result && result.status === 'found' && result.width < data.width - 1e-9) {
        say(`There is a route at ${result.width.toFixed(2)} m, but the planner fails at a width just above it. The list only counts widths from which nothing wider fails.`);
      }
    } else if (data.job === 'route') {
      const tr = uniformTrain(count, v.trailer, v.hitch);
      const world = cornerWorld(tr, v.width);
      result = { tr, world, width: v.width, status: data.status, sweep: null, start: clock };
      if (data.status === 'found') {
        result.states = trace(world.start, data.route, tr, 0.02);
        result.time = routeLength(data.route) / SPEED;
        const gap = Math.min(...result.states.map((st) => closestGap(st, tr, world.boxes)));
        say(`${trailers(count)} in a ${v.width.toFixed(2)} m aisle: there is a route. The shaded area is all the floor it needs. Closest gap ${(100 * gap).toFixed(0)} cm.`);
      } else if (data.status === 'gave up') {
        say(`${trailers(count)} in a ${v.width.toFixed(2)} m aisle: no route found before the planner hit its step limit. Treat that as a no.`);
      } else if (data.status === 'bad start') {
        say(`${trailers(count)} in a ${v.width.toFixed(2)} m aisle: the train does not even fit in a straight line.`);
      } else {
        say(`${trailers(count)} in a ${v.width.toFixed(2)} m aisle: no route. The planner tried all ${data.expanded.toLocaleString('en')} moves it had, and a body hit the racks every time.`);
      }
      wake();
    }
  }

  buttons.forEach((b) => b.addEventListener('click', () => { count = +b.dataset.count; ask(); }));
  Object.values(sliders).forEach((s) => s.addEventListener('input', ask));

  function draw() {
    if (!result) {
      view.fit([0, 0, 10, 10]);
      return;
    }
    const { tr, world, width, status } = result;
    const reach = Math.max(6.5, tr.length * 0.8);
    const { down } = world;
    const x1 = Math.min(world.bounds[2], width + reach);
    view.fit([-0.6, down - reach, x1, down + width + 0.6], 0);
    const { g, s } = view;
    const y0 = down - reach - 40;
    rack(view, [-9, y0, 60, down + width + 9]);
    floor(view, 0, y0, width, down + width);
    floor(view, 0, down, 60, down + width);
    // Re-draw the solid parts so that the shelves line up with the aisles.
    rack(view, [width, y0, 60, down]);
    g.strokeStyle = status === 'found' ? C.edge : C.red;
    g.lineWidth = 2 / s;
    g.beginPath();
    g.moveTo(0, y0); g.lineTo(0, down + width); g.lineTo(60, down + width);
    g.moveTo(width, y0); g.lineTo(width, down); g.lineTo(60, down);
    g.stroke();
    if (status !== 'found') {
      drawTrain(view, world.start, tr, C.red);
      view.text('no route', width / 2, down + width / 2, C.red, 16);
      return;
    }
    const size = `${view.canvas.width}x${view.canvas.height}`;
    if (!result.sweep || result.size !== size) {
      result.sweep = sweep(view, result.states, tr, C.blue);
      result.size = size;
    }
    paste(view, result.sweep, 0.24);
    const last = result.states.length - 1;
    const loop = result.time + 1.2;
    const t = calm() ? result.time * 0.55 : (clock - result.start) % loop;
    drawTrain(view, result.states[Math.min(last, Math.round((t / result.time) * last))], tr, C.blue);
    // Aisle width, measured across the entry aisle.
    const y = down - reach * 0.86;
    g.strokeStyle = C.amber;
    g.lineWidth = 1.5 / s;
    g.beginPath();
    g.moveTo(0.05, y); g.lineTo(width - 0.05, y);
    g.stroke();
    view.text(`${width.toFixed(2)} m`, width + 0.25, y, C.amber, 14, 'left');
  }

  return {
    draw,
    open: () => { if (!asked) ask(); else wake(); },
    greet: () => say('Move the sliders to match your aisle and trailers. Blue shows the floor the train needs.'),
    tick(dt) { clock += dt; return Boolean(result && result.status === 'found' && !calm()); },
    peek: () => ({ status: result && result.status, answer: el('answer').textContent, known: COUNTS.filter((n) => narrow.has(key(n))).length }),
  };
}
