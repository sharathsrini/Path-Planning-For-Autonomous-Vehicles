// The algorithm behind the page. No drawing code lives here, so Node can test it.
//
// Everything down to search() is a line-by-line port of
// Sharath/tow_train/core.py. Change the two together:
// tests/test_browser_module.py compares them.
//
// A state is [x, y, th0, th1, ..., thN]: the truck's rear axle, the truck's
// heading, then one heading per trailer. Metres and radians. A rect is
// [owner, back, front, halfWidth] on axle `owner`. A box is [x0, y0, x1, y1].

const { PI, sin, cos, tan, atan2, acos, sqrt, abs, floor, ceil, min, max } = Math;
const TWO_PI = 2 * PI;
const rad = (d) => d * PI / 180;

const STEER_NOTCH = rad(10);
const FAN = 2;
const SUB = 0.05;
const STEER_COST = 0.1;
const CHANGE_COST = 0.1;
const GUIDE = 2.5;
const SWING = 1.4;
const SWING_COST = 4.0;
const H_CELL = 0.25;
export const NORMAL = [0.8, 0.35, 72, rad(15)];
export const SECOND = [0.5, 0.25, 72, rad(15)];
export const MARGIN = 0.04;
export const MAX_EXPAND = 20000;

export const wrap = (a) => a - TWO_PI * ceil((a - PI) / TWO_PI);
const mod2pi = (a) => a - TWO_PI * floor(a / TWO_PI);

// ------------------------------------------------------------------- the train

export const HITCHES = [0.6, 0.4, 0.4, 0.4, 0.4];
export const TRAILERS = [1.5, 1.6, 1.4, 1.5, 1.5];
export const TRUCK_FRONT = 1.4;
const TRUCK_BACK = 0.4;
const TRAILER_BACK = 0.3;
const DRAWBAR = 0.5;
const DRAWBAR_WIDTH = 0.1;

export function makeTrain(hitches, trailers) {
  const n = hitches.length;
  const width = 0.8;
  const rects = [[0, -TRUCK_BACK, TRUCK_FRONT, width / 2]];
  trailers.forEach((length, i) => {
    rects.push([i + 1, -TRAILER_BACK, length - DRAWBAR, width / 2]);
    rects.push([i + 1, length - DRAWBAR, length, DRAWBAR_WIDTH / 2]);
  });
  const sum = (v) => v.reduce((s, x) => s + x, 0);
  return {
    n, a: hitches, L: trailers, rects, width,
    wheelbase: 1.2, steerMax: rad(40), jointMax: rad(75),
    length: TRUCK_FRONT + sum(hitches) + sum(trailers) + (n ? TRAILER_BACK : TRUCK_BACK),
  };
}
export const standardTrain = (n) => makeTrain(HITCHES.slice(0, n), TRAILERS.slice(0, n));
export const uniformTrain = (n, trailer, hitch) =>
  makeTrain(new Array(n).fill(hitch), new Array(n).fill(trailer));

export const straight = (train, x, y, heading) =>
  Float64Array.from([x, y, ...new Array(train.n + 1).fill(heading)]);

export function steadyRadii(radius, a, L) {
  const out = [radius];
  a.forEach((ai, i) => {
    const r = out[i];
    const sq = r === null ? -1 : r * r + ai * ai - L[i] * L[i];
    out.push(sq > 0 ? sqrt(sq) : null);
  });
  return out;
}

// ---------------------------------------------------------------------- motion

function jointRates(th, train, curv, out) {
  const { n, a, L } = train;
  let v = 1;
  let w = curv;
  out[0] = w;
  for (let i = 0; i < n; i++) {
    const d = th[i] - th[i + 1];
    const s = sin(d);
    const c = cos(d);
    const w2 = (v * s - a[i] * w * c) / L[i];
    const v2 = v * c + a[i] * w * s;
    out[i + 1] = w2;
    v = v2;
    w = w2;
  }
}

const K = Array.from({ length: 5 }, () => new Float64Array(16));

/** Drive h metres at constant curvature, in place. */
export function advance(st, train, curv, h) {
  const m = train.n + 1;
  const [k0, k1, k2, k3, th] = K;
  for (let i = 0; i < m; i++) th[i] = st[2 + i];
  jointRates(th, train, curv, k0);
  for (let i = 0; i < m; i++) th[i] = st[2 + i] + 0.5 * h * k0[i];
  jointRates(th, train, curv, k1);
  for (let i = 0; i < m; i++) th[i] = st[2 + i] + 0.5 * h * k1[i];
  jointRates(th, train, curv, k2);
  for (let i = 0; i < m; i++) th[i] = st[2 + i] + h * k2[i];
  jointRates(th, train, curv, k3);
  const half = 0.5 * h * curv;
  const chord = abs(half) < 1e-9 ? h : h * sin(half) / half;
  const mid = st[2] + half;
  st[0] += chord * cos(mid);
  st[1] += chord * sin(mid);
  for (let i = 0; i < m; i++) st[2 + i] += h * (k0[i] + 2 * k1[i] + 2 * k2[i] + k3[i]) / 6;
}

/** Axle positions as a flat [x0, y0, x1, y1, ...]. */
export function axles(st, train, out = new Float64Array(2 * train.n + 2)) {
  const { n, a, L } = train;
  let x = st[0];
  let y = st[1];
  out[0] = x;
  out[1] = y;
  for (let i = 0; i < n; i++) {
    x -= a[i] * cos(st[2 + i]) + L[i] * cos(st[3 + i]);
    y -= a[i] * sin(st[2 + i]) + L[i] * sin(st[3 + i]);
    out[2 * i + 2] = x;
    out[2 * i + 3] = y;
  }
  return out;
}

export function folded(st, train) {
  for (let i = 0; i < train.n; i++) {
    if (abs(st[2 + i] - st[3 + i]) > train.jointMax) return true;
  }
  return false;
}

// ------------------------------------------------------------------- collision

function rectHitsBox(cx, cy, c, s, hl, hw, box) {
  const ox = 0.5 * (box[0] + box[2]);
  const oy = 0.5 * (box[1] + box[3]);
  const ex = 0.5 * (box[2] - box[0]);
  const ey = 0.5 * (box[3] - box[1]);
  const dx = ox - cx;
  const dy = oy - cy;
  const ac = abs(c);
  const as = abs(s);
  if (abs(dx) >= ex + hl * ac + hw * as) return false;
  if (abs(dy) >= ey + hl * as + hw * ac) return false;
  if (abs(dx * c + dy * s) >= hl + ex * ac + ey * as) return false;
  if (abs(dy * c - dx * s) >= hw + ex * as + ey * ac) return false;
  return true;
}

function rectsOverlap(ax, ay, ac, as, al, aw, bx, by, bc, bs, bl, bw) {
  const dx = bx - ax;
  const dy = by - ay;
  const c = abs(ac * bc + as * bs);
  const s = abs(ac * bs - as * bc);
  if (abs(dx * ac + dy * as) >= al + bl * c + bw * s) return false;
  if (abs(dy * ac - dx * as) >= aw + bl * s + bw * c) return false;
  if (abs(dx * bc + dy * bs) >= bl + al * c + aw * s) return false;
  if (abs(dy * bc - dx * bs) >= bw + al * s + aw * c) return false;
  return true;
}

const AX = new Float64Array(32);
const WS = Array.from({ length: 24 }, () => new Float64Array(6));

function place(st, train, margin) {
  axles(st, train, AX);
  train.rects.forEach((rect, r) => {
    const o = rect[0];
    const c = cos(st[2 + o]);
    const s = sin(st[2 + o]);
    const m = 0.5 * (rect[1] + rect[2]);
    const w = WS[r];
    w[0] = AX[2 * o] + m * c;
    w[1] = AX[2 * o + 1] + m * s;
    w[2] = c;
    w[3] = s;
    w[4] = 0.5 * (rect[2] - rect[1]) + margin;
    w[5] = rect[3] + margin;
  });
}

function selfHit(train, margin) {
  const { rects } = train;
  for (let r = 0; r < rects.length; r++) {
    for (let q = r + 1; q < rects.length; q++) {
      if (rects[q][0] - rects[r][0] < 2) continue;
      const a = WS[r];
      const b = WS[q];
      if (rectsOverlap(a[0], a[1], a[2], a[3], a[4], a[5],
        b[0], b[1], b[2], b[3], b[4] - margin, b[5] - margin)) return rects[q][0];
    }
  }
  return -1;
}

/** Which body touches something: -1 for none, else its number (0 = truck). */
export function firstHit(st, train, boxes, margin) {
  const { n, rects } = train;
  place(st, train, margin);
  let x0 = 1e18;
  let y0 = 1e18;
  let x1 = -1e18;
  let y1 = -1e18;
  for (let r = 0; r < rects.length; r++) {
    const w = WS[r];
    const reach = w[4] + w[5];
    x0 = min(x0, w[0] - reach);
    x1 = max(x1, w[0] + reach);
    y0 = min(y0, w[1] - reach);
    y1 = max(y1, w[1] + reach);
  }
  for (const box of boxes) {
    if (box[0] > x1 || box[2] < x0 || box[1] > y1 || box[3] < y0) continue;
    for (let r = 0; r < rects.length; r++) {
      const w = WS[r];
      if (rectHitsBox(w[0], w[1], w[2], w[3], w[4], w[5], box)) return rects[r][0];
    }
  }
  if (n >= 2) {
    let lo = st[2];
    let hi = st[2];
    for (let i = 1; i <= n; i++) {
      lo = min(lo, st[2 + i]);
      hi = max(hi, st[2 + i]);
    }
    if (hi - lo > 1.5) return selfHit(train, margin);
  }
  return -1;
}

/** Every [body, box index] pair in contact. The page uses it to count touches. */
export function contacts(st, train, boxes) {
  place(st, train, 0);
  const out = [];
  train.rects.forEach((rect, r) => {
    const w = WS[r];
    boxes.forEach((box, b) => {
      if (rectHitsBox(w[0], w[1], w[2], w[3], w[4], w[5], box)) out.push([rect[0], b]);
    });
  });
  return out;
}

/** Smallest distance from any body to any box. Zero when they touch. */
export function closestGap(st, train, boxes) {
  place(st, train, 0);
  let best = 1e18;
  for (let r = 0; r < train.rects.length; r++) {
    const [cx, cy, c, s, hl, hw] = WS[r];
    for (const box of boxes) {
      if (rectHitsBox(cx, cy, c, s, hl, hw, box)) return 0;
      for (let i = 0; i < 4; i++) {
        const sx = i < 2 ? hl : -hl;
        const sy = i % 2 === 0 ? hw : -hw;
        const px = cx + sx * c - sy * s;
        const py = cy + sx * s + sy * c;
        let dx = max(box[0] - px, 0, px - box[2]);
        let dy = max(box[1] - py, 0, py - box[3]);
        best = min(best, dx * dx + dy * dy);
        const qx = i < 2 ? box[0] : box[2];
        const qy = i % 2 === 0 ? box[1] : box[3];
        const u = (qx - cx) * c + (qy - cy) * s;
        const w = (qy - cy) * c - (qx - cx) * s;
        dx = max(abs(u) - hl, 0);
        dy = max(abs(w) - hw, 0);
        best = min(best, dx * dx + dy * dy);
      }
    }
  }
  return sqrt(best);
}

/** Corner points of every body, for drawing and for the bay test. */
export function outlines(st, train) {
  const p = axles(st, train);
  return train.rects.map(([o, back, front, half]) => {
    const c = cos(st[2 + o]);
    const s = sin(st[2 + o]);
    const at = (u, v) => [p[2 * o] + u * c - v * s, p[2 * o + 1] + u * s + v * c];
    return { owner: o, points: [at(front, half), at(front, -half), at(back, -half), at(back, half)] };
  });
}

// ---------------------------------------------------------------------- Dubins

/** Shortest forward path. out = [turn, length] three times. Returns its length. */
export function dubins(x0, y0, t0, x1, y1, t1, radius, out) {
  const dx = x1 - x0;
  const dy = y1 - y0;
  const d = sqrt(dx * dx + dy * dy) / radius;
  const phi = d > 0 ? atan2(dy, dx) : 0;
  const al = mod2pi(t0 - phi);
  const be = mod2pi(t1 - phi);
  const sa = sin(al);
  const sb = sin(be);
  const ca = cos(al);
  const cb = cos(be);
  const cab = cos(al - be);
  let best = 1e18;
  for (let word = 0; word < 6; word++) {
    let ok = false;
    let t = 0;
    let p = 0;
    let q = 0;
    let k1 = 0;
    let k2 = 0;
    let k3 = 0;
    if (word === 0) {
      const pp = 2 + d * d - 2 * cab + 2 * d * (sa - sb);
      if (pp >= 0) {
        const m = atan2(cb - ca, d + sa - sb);
        t = mod2pi(m - al); p = sqrt(pp); q = mod2pi(be - m);
        k1 = 1; k3 = 1; ok = true;
      }
    } else if (word === 1) {
      const pp = 2 + d * d - 2 * cab + 2 * d * (sb - sa);
      if (pp >= 0) {
        const m = atan2(ca - cb, d - sa + sb);
        t = mod2pi(al - m); p = sqrt(pp); q = mod2pi(m - be);
        k1 = -1; k3 = -1; ok = true;
      }
    } else if (word === 2) {
      const pp = -2 + d * d + 2 * cab + 2 * d * (sa + sb);
      if (pp >= 0) {
        p = sqrt(pp);
        const m = atan2(-ca - cb, d + sa + sb) - atan2(-2, p);
        t = mod2pi(m - al); q = mod2pi(m - be);
        k1 = 1; k3 = -1; ok = true;
      }
    } else if (word === 3) {
      const pp = -2 + d * d + 2 * cab - 2 * d * (sa + sb);
      if (pp >= 0) {
        p = sqrt(pp);
        const m = atan2(ca + cb, d - sa - sb) - atan2(2, p);
        t = mod2pi(al - m); q = mod2pi(be - m);
        k1 = -1; k3 = 1; ok = true;
      }
    } else if (word === 4) {
      const z = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8;
      if (abs(z) <= 1) {
        p = mod2pi(TWO_PI - acos(z));
        t = mod2pi(al - atan2(ca - cb, d - sa + sb) + 0.5 * p);
        q = mod2pi(al - be - t + p);
        k1 = -1; k2 = 1; k3 = -1; ok = true;
      }
    } else {
      const z = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8;
      if (abs(z) <= 1) {
        p = mod2pi(TWO_PI - acos(z));
        t = mod2pi(-al - atan2(ca - cb, d + sa - sb) + 0.5 * p);
        q = mod2pi(be - al - t + p);
        k1 = 1; k2 = -1; k3 = 1; ok = true;
      }
    }
    if (ok && t + p + q < best) {
      best = t + p + q;
      out[0] = k1; out[1] = t * radius;
      out[2] = k2; out[3] = p * radius;
      out[4] = k3; out[5] = q * radius;
    }
  }
  return best * radius;
}

// ------------------------------------------------------------------ the search

/** Binary heap ordered by (f, index), so ties break as they do in Python. */
class Heap {
  constructor(cap) {
    this.f = new Float64Array(cap);
    this.i = new Int32Array(cap);
    this.size = 0;
  }

  push(f, idx) {
    const { f: hf, i: hi } = this;
    let i = this.size++;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (hf[p] < f || (hf[p] === f && hi[p] < idx)) break;
      hf[i] = hf[p];
      hi[i] = hi[p];
      i = p;
    }
    hf[i] = f;
    hi[i] = idx;
  }

  pop() {
    const { f: hf, i: hi } = this;
    const top = hi[0];
    const size = --this.size;
    const f = hf[size];
    const idx = hi[size];
    let i = 0;
    for (;;) {
      let c = 2 * i + 1;
      if (c >= size) break;
      if (c + 1 < size && (hf[c + 1] < hf[c] || (hf[c + 1] === hf[c] && hi[c + 1] < hi[c]))) c++;
      if (f < hf[c] || (f === hf[c] && idx < hi[c])) break;
      hf[i] = hf[c];
      hi[i] = hi[c];
      i = c;
    }
    hf[i] = f;
    hi[i] = idx;
    return top;
  }
}

function distanceField(boxes, bounds, gx, gy, clear, nx, ny) {
  const dist = new Float64Array(nx * ny).fill(1e18);
  const toll = new Float64Array(nx * ny).fill(1);
  const r = max(clear - 0.71 * H_CELL, 0);
  for (let j = 0; j < ny; j++) {
    for (let i = 0; i < nx; i++) {
      const x = bounds[0] + (i + 0.5) * H_CELL;
      const y = bounds[1] + (j + 0.5) * H_CELL;
      let near = 1e18;
      for (const b of boxes) {
        const dx = max(b[0] - x, 0, x - b[2]);
        const dy = max(b[1] - y, 0, y - b[3]);
        near = min(near, dx * dx + dy * dy);
      }
      near = sqrt(near);
      if (near < r || near === 0) toll[j * nx + i] = -1;
      else if (near < SWING) toll[j * nx + i] = 1 + SWING_COST * (1 - near / SWING);
    }
  }
  const heap = new Heap(8 * nx * ny + 8);
  const gi = min(max(floor((gx - bounds[0]) / H_CELL), 0), nx - 1);
  const gj = min(max(floor((gy - bounds[1]) / H_CELL), 0), ny - 1);
  dist[gj * nx + gi] = 0;
  heap.push(0, gj * nx + gi);
  while (heap.size > 0) {
    const f = heap.f[0];
    const c = heap.pop();
    if (f > dist[c]) continue;
    const ci = c % nx;
    const cj = floor(c / nx);
    for (let dj = -1; dj <= 1; dj++) {
      for (let di = -1; di <= 1; di++) {
        const i = ci + di;
        const j = cj + dj;
        if ((di === 0 && dj === 0) || i < 0 || j < 0 || i >= nx || j >= ny) continue;
        const e = j * nx + i;
        if (toll[e] < 0) continue;
        const g = f + H_CELL * (di !== 0 && dj !== 0 ? 1.4142135623730951 : 1) * toll[e];
        if (g < dist[e] - 1e-12) {
          dist[e] = g;
          heap.push(g, e);
        }
      }
    }
  }
  return dist;
}

function closedKey(st, n, steer, bounds, res) {
  let k = floor((st[0] - bounds[0]) / res[1]);
  k = k * 1024 + floor((st[1] - bounds[1]) / res[1]);
  k = k * res[2] + floor(mod2pi(st[2]) / TWO_PI * res[2]) % res[2];
  k = k * 3 + (steer > 1 ? 1 : steer < -1 ? -1 : 0) + 1;
  for (let i = 0; i < min(n, 2); i++) {
    k = k * 15 + floor((st[2 + i] - st[3 + i]) / res[3] + 0.5) + 7;
  }
  return k;
}

function atGoal(st, n, goal, tol) {
  const c = cos(goal[2]);
  const s = sin(goal[2]);
  const dx = st[0] - goal[0];
  const dy = st[1] - goal[1];
  if (abs(dx * c + dy * s) > tol[0] || abs(dy * c - dx * s) > tol[1]) return false;
  if (abs(wrap(st[2] - goal[2])) > tol[2]) return false;
  for (let i = 0; i < n; i++) if (abs(wrap(st[3 + i] - goal[2])) > tol[3]) return false;
  return true;
}

function drive(st, train, curv, length, boxes, margin) {
  const m = ceil(length / SUB - 1e-9);
  for (let j = 0; j < m; j++) {
    advance(st, train, curv, length / m);
    if (folded(st, train)) return false;
    if (firstHit(st, train, boxes, margin) >= 0) return false;
  }
  return true;
}

/**
 * Hybrid A* over (truck pose, steering, every trailer angle), forwards only.
 * Returns {status, route, expanded}, with status "found", "no route" (ran out of
 * states), "gave up" (hit maxExpand) or "bad start". It always returns. The
 * finer second pass runs only when the first finds nothing.
 */
export function plan(train, world, { maxExpand = MAX_EXPAND, margin = MARGIN,
  passes = [NORMAL, SECOND] } = {}) {
  let expanded = 0;
  let status = 'no route';
  for (const res of passes) {
    const r = search(train, world, maxExpand, margin, res);
    expanded += r.expanded;
    if (r.status === 'found' || r.status === 'bad start') return { ...r, expanded };
    if (r.status === 'gave up') status = r.status;
  }
  return { status, route: [], expanded };
}

function search(train, world, maxExpand, margin, res) {
  const { boxes, bounds, start, goal, tolerance: tol } = world;
  const { n, wheelbase, steerMax } = train;
  const m = n + 3;
  const step = res[0];
  const fail = (status, expanded = 0) => ({ status, route: [], expanded });
  if (firstHit(start, train, boxes, margin) >= 0 || folded(start, train)) return fail('bad start');

  const notches = floor(steerMax / STEER_NOTCH + 1e-9);
  const cap = maxExpand * (2 * FAN + 1) + 2;
  const S = new Float64Array(cap * m);
  const G = new Float64Array(cap);
  const parent = new Int32Array(cap);
  const steer = new Int8Array(cap);
  const heap = new Heap(cap + 1);
  const st = new Float64Array(m);
  const word = new Float64Array(6);
  const nx = ceil((bounds[2] - bounds[0]) / H_CELL);
  const ny = ceil((bounds[3] - bounds[1]) / H_CELL);
  const field = distanceField(boxes, bounds, goal[0], goal[1], train.width / 2, nx, ny);
  const rMin = wheelbase / tan(steerMax);
  const rSoft = wheelbase / tan(0.6 * steerMax);

  S.set(start, 0);
  parent[0] = -1;
  let count = 1;
  heap.push(0, 0);
  const closed = new Set();
  let expanded = 0;
  while (heap.size > 0) {
    if (expanded >= maxExpand) return fail('gave up', expanded);
    const cur = heap.pop();
    const here = S.subarray(cur * m, cur * m + m);
    const key = closedKey(here, n, steer[cur], bounds, res);
    if (closed.has(key)) continue;
    closed.add(key);
    expanded++;

    let tail = -1;
    if (atGoal(here, n, goal, tol)) {
      tail = 0;
    } else {
      const far = dubins(here[0], here[1], here[2], goal[0], goal[1], goal[2], rMin, word);
      if (expanded % (1 + floor(far / 2)) === 0) {
        for (const r of [rSoft, rMin]) {
          dubins(here[0], here[1], here[2], goal[0], goal[1], goal[2], r, word);
          st.set(here);
          let good = true;
          for (let leg = 0; leg < 3 && good; leg++) {
            if (word[2 * leg + 1] > 1e-9) {
              good = drive(st, train, word[2 * leg] / r, word[2 * leg + 1], boxes, margin);
            }
          }
          if (good && atGoal(st, n, goal, tol)) {
            tail = r;
            break;
          }
        }
      }
    }
    if (tail >= 0) {
      const route = [];
      for (let i = cur; parent[i] >= 0; i = parent[i]) {
        route.push([tan(steer[i] * STEER_NOTCH) / wheelbase, step]);
      }
      route.reverse();
      if (tail > 0) {
        for (let leg = 0; leg < 3; leg++) route.push([word[2 * leg] / tail, word[2 * leg + 1]]);
      }
      return { status: 'found', route, expanded };
    }

    for (let off = -FAN; off <= FAN; off++) {
      const notch = steer[cur] + off;
      if (abs(notch) > notches) continue;
      st.set(here);
      const angle = notch * STEER_NOTCH;
      if (!drive(st, train, tan(angle) / wheelbase, step, boxes, margin)) continue;
      if (st[0] < bounds[0] || st[1] < bounds[1] || st[0] >= bounds[2] || st[1] >= bounds[3]) continue;
      if (closed.has(closedKey(st, n, notch, bounds, res))) continue;
      const i = min(floor((st[0] - bounds[0]) / H_CELL), nx - 1);
      const j = min(floor((st[1] - bounds[1]) / H_CELL), ny - 1);
      let h = field[j * nx + i];
      if (h > 1e17) continue;
      h = max(h, dubins(st[0], st[1], st[2], goal[0], goal[1], goal[2], rMin, word));
      S.set(st, count * m);
      G[count] = G[cur] + step + STEER_COST * abs(angle) + CHANGE_COST * abs(off) * STEER_NOTCH;
      parent[count] = cur;
      steer[count] = notch;
      heap.push(G[count] + GUIDE * h, count);
      count++;
    }
  }
  return fail('no route', expanded);
}

/** Every state along a route, at most ds metres apart, the start first. */
export function trace(start, route, train, ds) {
  const st = Float64Array.from(start);
  const out = [st.slice()];
  for (const [curv, length] of route) {
    if (length <= 1e-9) continue;
    const m = ceil(length / ds - 1e-9);
    for (let j = 0; j < m; j++) {
      advance(st, train, curv, length / m);
      out.push(st.slice());
    }
  }
  return out;
}

export const routeLength = (route) => route.reduce((s, r) => s + r[1], 0);

// ------------------------------------------------------------------ the floors

const TOLERANCE = [0.3, 0.15, rad(5), rad(8)];
const WALL = 1;
const walls = (x0, y0, x1, y1) => [
  [x0 - WALL, y0 - WALL, x0, y1 + WALL], [x1, y0 - WALL, x1 + WALL, y1 + WALL],
  [x0, y0 - WALL, x1, y0], [x0, y1, x1, y1 + WALL]];

export const DOCK = {
  size: [19, 13.5],
  racks: [[2.9, 0, 8.2, 4.7], [2.9, 4.7, 8.2, 10.6],
    [10.8, 0, 16.1, 4.7], [10.8, 4.7, 16.1, 10.6], [8.6, 13.1, 10.4, 13.5]],
  bay: [16.5, 0.2, 18.5, 8.9],
};

export function dockWorld(train) {
  const [w, h] = DOCK.size;
  return {
    boxes: [...walls(0, 0, w, h), ...DOCK.racks],
    bounds: [0, 0, w, h],
    start: straight(train, 1.45, 0.3 + train.length - TRUCK_FRONT, PI / 2),
    goal: [17.5, 0.5 + TRUCK_FRONT, -PI / 2],
    tolerance: TOLERANCE,
  };
}

/** True when every part of every body is inside the painted bay. */
export function parked(st, train, bay = DOCK.bay) {
  return outlines(st, train).every(({ points }) => points.every(([x, y]) =>
    x >= bay[0] && x <= bay[2] && y >= bay[1] && y <= bay[3]));
}

/** One right turn between two aisles of the same width, solid on the outside. */
export function cornerWorld(train, width, runIn = 4, runOut = 7) {
  const down = runIn + train.length + 0.3;
  const across = runOut + train.length;
  const x1 = width + across;
  const y1 = down + width;
  return {
    boxes: [...walls(0, 0, x1, y1), [width, 0, x1, down]],
    bounds: [0, 0, x1, y1],
    start: straight(train, width / 2, down - runIn - TRUCK_FRONT, PI / 2),
    goal: [x1 - TRUCK_FRONT - 0.3, down + width / 2, 0],
    tolerance: TOLERANCE,
    down,
  };
}

/**
 * Width of the corner from which the planner gets through, on a 5 cm grid. null
 * when even 6 m is not enough. The search works on a grid, so now and then it
 * fails just above a width that works; the answer then moves above the failure.
 */
export function narrowestCorner(train, low = 1, high = 6, step = 0.05) {
  const works = (c) => train.width < c * step
    && plan(train, cornerWorld(train, c * step)).status === 'found';
  let lo = Math.round(low / step);
  let hi = Math.round(high / step);
  if (!works(hi)) return null;
  while (hi - lo > 1) {
    const mid = floor((lo + hi) / 2);
    if (works(mid)) hi = mid;
    else lo = mid;
  }
  for (let c = hi + 1; c <= min(hi + 4, Math.round(high / step)); c++) {
    if (!works(c)) hi = c + 1;
  }
  return Math.round(hi * step * 100) / 100;
}
