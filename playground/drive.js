// Tab 1: drive the train to the dock, then watch the planner do it.
import {
  DOCK, advance, axles, closestGap, contacts, dockWorld, firstHit, folded, parked,
  routeLength, standardTrain, trace, TRUCK_FRONT,
} from './towtrain.js';
import { C, bay, floor, line, rack, sweep, paste, train as drawTrain } from './draw.js';

export const SPEED = 1.6; // metres per second, for the visitor and the planner alike
const STEER_RATE = 1.8;   // radians per second
const REWIND = 2;

const fmt = {
  time: (t) => `${t.toFixed(1)} s`,
  dist: (d) => `${d.toFixed(1)} m`,
  gap: (g) => (g === 0 ? 'touched' : g < 1 ? `${(100 * g).toFixed(0)} cm` : `${g.toFixed(1)} m`),
  hits: (n) => String(n),
};

export function makeDrive({ view, say, calm, wake }) {
  const tr = standardTrain(3);
  const world = dockWorld(tr);
  const cell = (id) => document.getElementById(id);
  const keys = new Set();
  let pointer = null;     // where the finger is, in world metres
  let you;
  let plan = null;        // what the worker sent back
  let replay = null;      // { t, end } while both trains run
  let waiting = false;    // the button was pressed before the plan was ready
  let clock = 0;

  function reset() {
    you = {
      st: Float64Array.from(world.start), steer: 0, time: 0, dist: 0, gap: closestGap(world.start, tr, world.boxes),
      hits: 0, touching: new Set(), started: false, parked: false, rewind: 0, warned: false,
      log: [{ t: 0, st: Float64Array.from(world.start), steer: 0 }],
    };
    replay = null;
    show();
    wake();
  }

  function show() {
    const seen = you.started;
    const past = replay && !replay.over ? replay.t : Infinity;
    cell('u-time').textContent = seen ? fmt.time(Math.min(you.time, past)) : '–';
    cell('u-dist').textContent = seen ? fmt.dist(you.dist) : '–';
    cell('u-gap').textContent = seen ? fmt.gap(you.gap) : '–';
    cell('u-hits').textContent = seen ? fmt.hits(you.hits) : '–';
    cell('u-gap').className = seen && you.gap === 0 ? 'bad' : '';
    cell('u-hits').className = seen && you.hits ? 'bad' : '';
    const p = replay && plan;
    cell('p-time').textContent = p ? fmt.time(Math.min(plan.time, past)) : '–';
    cell('p-dist').textContent = p ? fmt.dist(Math.min(plan.length, past * SPEED)) : '–';
    cell('p-gap').textContent = p ? fmt.gap(plan.gap) : '–';
    cell('p-hits').textContent = p ? fmt.hits(plan.hits) : '–';
  }

  function onPlan(msg) {
    if (msg.status !== 'found') {
      plan = { failed: msg.status };
      if (waiting) say(`The planner found no route (${msg.status}).`);
      return;
    }
    const states = trace(world.start, msg.route, tr, 0.02);
    const length = routeLength(msg.route);
    plan = {
      ...msg, states, length, time: length / SPEED,
      gap: Math.min(...states.map((st) => closestGap(st, tr, world.boxes))),
      hits: states.filter((st) => contacts(st, tr, world.boxes).length).length,
    };
    if (waiting) startPlanner();
  }

  function startPlanner() {
    if (!plan) {
      waiting = true;
      say('The planner is still thinking.');
      return;
    }
    waiting = false;
    if (plan.failed) {
      say(`The planner found no route (${plan.failed}).`);
      return;
    }
    replay = { t: 0, end: Math.max(plan.time, you.started ? you.time : 0) };
    plan.sweep = null;
    say(`The planner tried ${plan.expanded.toLocaleString('en')} moves in ${Math.max(1, Math.round(plan.ms))} ms. Blue is its route. Watch it swing wide before each corner.`);
    if (calm()) finishReplay();
    show();
    wake();
  }

  function finishReplay() {
    replay.t = replay.end;
    replay.over = true;
    const theirs = `The planner took ${fmt.time(plan.time)} with ${plan.hits || 'no'} touches and passed ${fmt.gap(plan.gap)} from the nearest rack.`;
    if (!you.started) say(`${theirs} Your turn: press Start again.`);
    else if (!you.parked) say(`${theirs} You had not reached the bay yet. Press Start again for another go.`);
    else say(`${theirs} You took ${fmt.time(you.time)} with ${you.hits || 'no'} touch${you.hits === 1 ? '' : 'es'}.`);
    show();
  }

  function remember() {
    const last = you.log[you.log.length - 1];
    if (you.time - last.t > 0.04) you.log.push({ t: you.time, st: Float64Array.from(you.st), steer: you.steer });
  }

  // Rewinding retraces the track, because reversing a train like this is its own puzzle.
  const track = { list: [], reset() { this.list = [Float64Array.from(world.start)]; } };

  function backUp(metres = REWIND) {
    if (replay) return;
    if (track.list.length < 2) {
      say('You are at the start, so there is nowhere to back up to.');
      return;
    }
    you.rewind = metres;
    say(`Backing up ${metres} m along your own track. The clock keeps running.`);
    wake();
  }

  const names = (o) => (o === 0 ? 'The truck' : o === tr.n ? 'The last trailer' : `Trailer ${o}`);

  function step(dt) {
    if (you.parked) return;
    if (you.rewind > 0) {
      let left = SPEED * dt;
      you.time += dt;
      while (left > 0 && you.rewind > 0 && track.list.length > 1) {
        track.list.pop();
        you.st.set(track.list[track.list.length - 1]);
        left -= 0.02;
        you.rewind -= 0.02;
        you.dist += 0.02;
      }
      if (track.list.length < 2) you.rewind = 0;
      you.steer = 0;
      you.touching = new Set(contacts(you.st, tr, world.boxes).map((c) => c.join()));
      remember();
      return;
    }
    let go = 0;
    let want = 0;
    if (keys.has('ArrowLeft')) want += tr.steerMax;
    if (keys.has('ArrowRight')) want -= tr.steerMax;
    if (keys.has('ArrowUp')) go = 1;
    if (pointer && !go) {
      // Aim the arc from the rear axle through the finger.
      const dx = pointer[0] - you.st[0];
      const dy = pointer[1] - you.st[1];
      const far = Math.hypot(dx, dy);
      const ang = Math.atan2(dy, dx) - you.st[2];
      const side = Math.sin(ang);
      want = Math.cos(ang) < 0 ? Math.sign(side) * tr.steerMax
        : Math.atan(2 * side / Math.max(far, 0.5) * tr.wheelbase);
      want = Math.max(-tr.steerMax, Math.min(tr.steerMax, want));
      go = Math.max(0, Math.min(1, (far - TRUCK_FRONT) / 1.2));
    }
    const turn = STEER_RATE * dt;
    you.steer += Math.max(-turn, Math.min(turn, want - you.steer));
    if (you.started) you.time += dt;
    if (go <= 0) { remember(); return; }
    if (!you.started) {
      you.started = true;
      say('The trailers turn tighter than you do. Swing wide before the corner.');
    }
    let left = go * SPEED * dt;
    while (left > 1e-6) {
      const h = Math.min(0.02, left);
      left -= h;
      advance(you.st, tr, Math.tan(you.steer) / tr.wheelbase, h);
      you.dist += h;
      if (Math.hypot(you.st[0] - track.list[track.list.length - 1][0],
        you.st[1] - track.list[track.list.length - 1][1]) >= 0.02) track.list.push(Float64Array.from(you.st));
      const now = contacts(you.st, tr, world.boxes);
      const fresh = now.filter((c) => !you.touching.has(c.join()));
      const unique = [...new Set(fresh.map((c) => c.join()))];
      you.hits += unique.length;
      you.touching = new Set(now.map((c) => c.join()));
      const truck = now.some(([o]) => o === 0);
      if (truck || folded(you.st, tr) || firstHit(you.st, tr, [], 0) >= 0) {
        say(truck ? 'The truck hit something, so it backs up 1 m. That counts as a touch. Press again to go on.'
          : 'Jackknife: a hitch folded too far, so the truck backs up 1 m. Press again to go on.');
        you.gap = truck ? 0 : you.gap;
        you.rewind = 1;
        // Wait for a fresh press, or a held finger would ram the same rack again.
        pointer = null;
        keys.clear();
        break;
      }
      if (unique.length) {
        say(`${names(fresh[0][0])} clipped a ${fresh[0][1] < 4 ? 'wall' : 'rack'}. It cut the corner tighter than the truck did.`);
      }
    }
    you.gap = Math.min(you.gap, closestGap(you.st, tr, world.boxes));
    if (you.hits) you.gap = 0;
    else if (you.gap < 0.12 && !you.warned) {
      you.warned = true;
      say(`Close: ${fmt.gap(you.gap)} from a rack.`);
    }
    remember();
    if (parked(you.st, tr)) {
      you.parked = true;
      pointer = null;
      you.log.push({ t: you.time, st: Float64Array.from(you.st), steer: 0 });
      say(`Parked in ${fmt.time(you.time)} with ${you.hits || 'no'} touch${you.hits === 1 ? '' : 'es'}. Now press “Let the planner drive” to compare.`);
    }
  }

  /** Advances the scene. Returns true while something is still moving. */
  function tick(dt) {
    clock += dt;
    if (replay) {
      if (replay.over) return false;
      replay.t += dt;
      if (replay.t >= replay.end) finishReplay();
      show();
      return true;
    }
    step(dt);
    if (you.started) show();
    if (you.parked) return false;
    return !you.started ? !calm() || pointer !== null || keys.size > 0 : true;
  }

  const HINT = [[1.45, 9.2], [1.45, 11.4], [2.2, 12.05], [16.7, 12.05], [17.5, 11.3], [17.5, 9.4]];

  function atTime(log, t) {
    let i = log.length - 1;
    if (t < log[i].t) {
      i = 0;
      while (i + 1 < log.length && log[i + 1].t <= t) i++;
    }
    return log[i];
  }

  function draw() {
    const [w, h] = DOCK.size;
    view.fit([0, 0, w, h], Math.min(14, view.canvas.clientWidth * 0.02));
    floor(view, 0, 0, w, h);
    const done = you.parked || (replay && replay.over);
    bay(view, DOCK.bay, done);
    const hot = new Set();
    const hotBodies = new Set();
    let me = { st: you.st, steer: you.steer };
    if (replay) me = atTime(you.log, replay.t);
    const touching = replay ? contacts(me.st, tr, world.boxes) : [...you.touching].map((c) => c.split(',').map(Number));
    touching.forEach(([o, b]) => { hot.add(b); hotBodies.add(o); });
    world.boxes.forEach((b, i) => { if (i >= 4) rack(view, b, hot.has(i)); });
    // Outer walls light up as an edge.
    const { g, s } = view;
    g.strokeStyle = [0, 1, 2, 3].some((i) => hot.has(i)) ? C.red : C.edge;
    g.lineWidth = 2 / s;
    g.strokeRect(0, 0, w, h);
    const small = view.canvas.clientWidth < 600;
    view.text('DOCK', (DOCK.bay[0] + DOCK.bay[2]) / 2, 0.75, C.green, small ? 11 : 14);

    if (!you.started && !replay) {
      line(view, HINT, C.green, { width: small ? 2 : 3, dash: [10, 10], alpha: 0.7, offset: calm() ? 0 : -clock * 40 });
      // A pulsing spot: the first place to press.
      const r = calm() ? 0.45 : 0.4 + 0.12 * Math.sin(clock * 4);
      g.strokeStyle = C.green;
      g.lineWidth = 3 / s;
      g.beginPath();
      g.arc(1.45, 9.2, r, 0, 2 * Math.PI);
      g.stroke();
      view.text('hold here', small ? 3.1 : 2.95, 9.2, C.head, small ? 12 : 15, 'left');
    }
    if (you.started) {
      const upTo = replay ? replay.t : Infinity;
      const past = you.log.filter((p) => p.t <= upTo);
      line(view, past.map((p) => [p.st[0], p.st[1]]), C.white, { width: 1.5, alpha: 0.55 });
      line(view, past.map((p) => { const a = axles(p.st, tr); return [a[2 * tr.n], a[2 * tr.n + 1]]; }),
        C.white, { width: 1.5, alpha: 0.55, dash: [3, 4] });
    }
    drawTrain(view, me.st, tr, C.white, { hot: hotBodies, steer: me.steer, alpha: replay && !you.started ? 0.25 : 1 });
    if (replay) {
      if (replay.over) {
        const size = `${view.canvas.width}x${view.canvas.height}`;
        if (!plan.sweep || plan.size !== size) {
          plan.sweep = sweep(view, plan.states, tr, C.blue);
          plan.size = size;
        }
        paste(view, plan.sweep, 0.22);
      }
      line(view, plan.states.map((st) => [st[0], st[1]]), C.blue, { width: 2, dash: [7, 5], alpha: 0.9 });
      const i = Math.min(plan.states.length - 1, Math.round(replay.t / plan.time * (plan.states.length - 1)));
      drawTrain(view, plan.states[i], tr, C.blue);
    }
    if (pointer && !replay) {
      line(view, [[you.st[0] + TRUCK_FRONT * Math.cos(you.st[2]), you.st[1] + TRUCK_FRONT * Math.sin(you.st[2])], pointer],
        C.quiet, { width: 1.5, dash: [4, 4] });
    }
  }

  function takeWheel() {
    if (replay || you.parked) restart();
  }
  function restart() {
    track.reset();
    reset();
    say('Back at the start. Hold on the floor and swing wide this time.');
  }
  track.reset();
  reset();

  return {
    onPlan, startPlanner, backUp, restart, tick, draw,
    greet: () => say('Hold on the green circle and lead the truck to the dock. The trailers will cut the corners.'),
    press: (x, y) => { takeWheel(); pointer = [x, y]; wake(); },
    move: (x, y) => { if (pointer) pointer = [x, y]; },
    release: () => { pointer = null; },
    key(name, down) {
      if (name === 'ArrowDown') { if (down) backUp(); return; }
      if (!down) { keys.delete(name); return; }
      if (name === 'ArrowUp') takeWheel();
      keys.add(name);
      wake();
    },
    stop() { keys.clear(); pointer = null; },
    // For the browser test.
    peek: () => ({ hits: you.hits, dist: you.dist, time: you.time, gap: you.gap, started: you.started,
      parked: you.parked, replaying: Boolean(replay), over: Boolean(replay && replay.over),
      state: Array.from(you.st), planner: plan && { time: plan.time, gap: plan.gap, hits: plan.hits, status: plan.status } }),
    scene: { train: tr, world },
  };
}
