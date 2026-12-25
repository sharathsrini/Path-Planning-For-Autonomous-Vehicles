// Canvas drawing. Nothing here decides anything.
import { axles, outlines } from './towtrain.js';

export const C = {
  bg: '#0b0e13', floor: '#0f141c', rack: '#1c2431', shelf: '#2c374a', edge: '#3a475e',
  quiet: '#8b94a5', head: '#f1f3f7', blue: '#6ea0ff', amber: '#ffb400', green: '#1fd17f',
  red: '#ff6a5e', white: '#ffffff',
};

/** Fits a world rectangle into a canvas, y pointing up, sharp on any screen. */
export class View {
  constructor(canvas) {
    this.canvas = canvas;
    this.g = canvas.getContext('2d');
    this.world = [0, 0, 1, 1];
  }

  fit(world, pad = 12) {
    this.world = world;
    const { canvas, g } = this;
    const dpr = window.devicePixelRatio || 1;
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    const W = Math.round(w * dpr);
    const H = Math.round(h * dpr);
    if (canvas.width !== W || canvas.height !== H) {
      canvas.width = W;
      canvas.height = H;
    }
    const s = Math.min((w - 2 * pad) / (world[2] - world[0]), (h - 2 * pad) / (world[3] - world[1]));
    this.s = s;
    this.ox = (w - s * (world[2] - world[0])) / 2 - s * world[0];
    this.oy = (h + s * (world[3] - world[1])) / 2 + s * world[1];
    this.dpr = dpr;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.fillStyle = C.bg;
    g.fillRect(0, 0, w, h);
    this.enter(g);
  }

  /** World units from here on. */
  enter(g) {
    const { s, dpr, ox, oy } = this;
    g.setTransform(s * dpr, 0, 0, -s * dpr, ox * dpr, oy * dpr);
  }

  toWorld(clientX, clientY) {
    const r = this.canvas.getBoundingClientRect();
    return [(clientX - r.left - this.ox) / this.s, (this.oy - (clientY - r.top)) / this.s];
  }

  text(str, x, y, colour, size = 13, align = 'center') {
    const { g, s, ox, oy, dpr } = this;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.fillStyle = colour;
    g.font = `600 ${size}px "Nunito Sans", system-ui, sans-serif`;
    g.textAlign = align;
    g.textBaseline = 'middle';
    g.fillText(str, ox + s * x, oy - s * y);
    this.enter(g);
  }
}

export function floor(view, x0, y0, x1, y1) {
  view.g.fillStyle = C.floor;
  view.g.fillRect(x0, y0, x1 - x0, y1 - y0);
}

export function rack(view, [x0, y0, x1, y1], hot = false) {
  const { g, s } = view;
  g.fillStyle = hot ? 'rgba(255, 106, 94, 0.28)' : C.rack;
  g.fillRect(x0, y0, x1 - x0, y1 - y0);
  // Shelf bays, so that a rack reads as a rack.
  g.strokeStyle = hot ? C.red : C.shelf;
  g.lineWidth = 1 / s;
  g.beginPath();
  const tall = y1 - y0 > x1 - x0;
  const long = tall ? y1 - y0 : x1 - x0;
  const n = Math.max(1, Math.round(long / 1.2));
  for (let i = 1; i < n; i++) {
    const t = (i / n) * long;
    if (tall) { g.moveTo(x0, y0 + t); g.lineTo(x1, y0 + t); } else { g.moveTo(x0 + t, y0); g.lineTo(x0 + t, y1); }
  }
  g.stroke();
  g.strokeStyle = hot ? C.red : C.edge;
  g.lineWidth = (hot ? 2 : 1.2) / s;
  g.strokeRect(x0, y0, x1 - x0, y1 - y0);
}

export function bay(view, [x0, y0, x1, y1], done) {
  const { g, s } = view;
  g.fillStyle = done ? 'rgba(31, 209, 127, 0.25)' : 'rgba(31, 209, 127, 0.10)';
  g.fillRect(x0, y0, x1 - x0, y1 - y0);
  g.strokeStyle = C.green;
  g.lineWidth = 2 / s;
  g.setLineDash([8 / s, 6 / s]);
  g.strokeRect(x0, y0, x1 - x0, y1 - y0);
  g.setLineDash([]);
}

function poly(g, points) {
  g.beginPath();
  points.forEach(([x, y], i) => (i ? g.lineTo(x, y) : g.moveTo(x, y)));
  g.closePath();
}

export function train(view, st, tr, colour, { alpha = 1, hot = new Set(), steer = 0 } = {}) {
  const { g, s } = view;
  g.save();
  g.globalAlpha = alpha;
  g.lineJoin = 'round';
  const p = axles(st, tr);
  // Hitch arms: from each axle back to its hitch.
  g.strokeStyle = colour;
  g.lineWidth = 0.07;
  for (let i = 0; i < tr.n; i++) {
    g.beginPath();
    g.moveTo(p[2 * i], p[2 * i + 1]);
    g.lineTo(p[2 * i] - tr.a[i] * Math.cos(st[2 + i]), p[2 * i + 1] - tr.a[i] * Math.sin(st[2 + i]));
    g.stroke();
  }
  for (const { owner, points } of outlines(st, tr)) {
    const touched = hot.has(owner);
    poly(g, points);
    if (owner === 0) {
      g.fillStyle = touched ? C.red : colour;
      g.fill();
    } else {
      g.fillStyle = C.bg;
      g.fill();
      g.globalAlpha = alpha * (touched ? 0.75 : 0.28);
      g.fillStyle = touched ? C.red : colour;
      g.fill();
      g.globalAlpha = alpha;
      g.strokeStyle = touched ? C.red : colour;
      g.lineWidth = Math.max(0.05, 1.6 / s);
      g.stroke();
    }
  }
  // Windscreen and front wheels show which way the truck points.
  const at = (u, v) => [st[0] + u * Math.cos(st[2]) - v * Math.sin(st[2]),
    st[1] + u * Math.sin(st[2]) + v * Math.cos(st[2])];
  g.fillStyle = C.bg;
  poly(g, [at(1.12, 0.3), at(1.12, -0.3), at(0.82, -0.34), at(0.82, 0.34)]);
  g.fill();
  g.lineWidth = 0.11;
  g.strokeStyle = C.bg;
  for (const side of [0.27, -0.27]) {
    const [x, y] = at(0.55, side);
    const h = st[2] + steer;
    g.beginPath();
    g.moveTo(x - 0.15 * Math.cos(h), y - 0.15 * Math.sin(h));
    g.lineTo(x + 0.15 * Math.cos(h), y + 0.15 * Math.sin(h));
    g.stroke();
  }
  g.restore();
}

export function line(view, points, colour, { width = 2, dash = [], alpha = 1, offset = 0 } = {}) {
  if (points.length < 2) return;
  const { g, s } = view;
  g.save();
  g.globalAlpha = alpha;
  g.strokeStyle = colour;
  g.lineWidth = width / s;
  g.lineJoin = 'round';
  g.setLineDash(dash.map((d) => d / s));
  g.lineDashOffset = -offset / s;
  g.beginPath();
  points.forEach(([x, y], i) => (i ? g.lineTo(x, y) : g.moveTo(x, y)));
  g.stroke();
  g.restore();
}

/** The ground every body passes over, as one flat shape on its own canvas. */
export function sweep(view, states, tr, colour) {
  const off = document.createElement('canvas');
  off.width = view.canvas.width;
  off.height = view.canvas.height;
  const g = off.getContext('2d');
  view.enter(g);
  g.fillStyle = colour;
  for (const st of states) {
    for (const { points } of outlines(st, tr)) {
      poly(g, points);
      g.fill();
    }
  }
  return off;
}

export function paste(view, off, alpha) {
  const { g } = view;
  g.save();
  g.setTransform(1, 0, 0, 1, 0, 0);
  g.globalAlpha = alpha;
  g.drawImage(off, 0, 0);
  g.restore();
}
