// Answers questions from tests/test_browser_module.py using the page's own code.
import * as T from '../playground/towtrain.js';

let text = '';
for await (const chunk of process.stdin) text += chunk;
const ask = JSON.parse(text);
const out = {};
out.trains = ask.counts.map((n) => {
  const t = T.standardTrain(n);
  return { a: t.a, L: t.L, rects: t.rects, length: t.length };
});
out.dock = T.dockWorld(T.standardTrain(3));
out.dock.start = Array.from(out.dock.start);
out.bay = T.DOCK.bay;
out.drives = ask.drives.map(({ n, start, route }) =>
  Array.from(T.trace(start, route, T.standardTrain(n), 0.05).at(-1)));
out.gaps = ask.gaps.map(({ n, state, boxes }) => {
  const t = T.standardTrain(n);
  return [T.closestGap(state, t, boxes), T.firstHit(state, t, boxes, 0), T.contacts(state, t, boxes).length];
});
out.dubins = ask.dubins.map((p) => {
  const w = new Float64Array(6);
  return [T.dubins(...p, 1.43, w), ...w];
});
out.steady = T.steadyRadii(4, [0.6, 0.4, 0.4], [1.5, 1.6, 1.4]);
out.plans = ask.plans.map(({ n, world }) => {
  const r = T.plan(T.standardTrain(n), { ...world, start: Float64Array.from(world.start) });
  return { status: r.status, expanded: r.expanded, route: r.route };
});
out.corners = ask.corners.map(([n, w]) => {
  const c = T.cornerWorld(T.standardTrain(n), w);
  return { boxes: c.boxes, start: Array.from(c.start), goal: c.goal, bounds: c.bounds };
});
out.narrow = ask.narrow.map(([n, trailer, hitch]) => T.narrowestCorner(T.uniformTrain(n, trailer, hitch)));
process.stdout.write(JSON.stringify(out));
