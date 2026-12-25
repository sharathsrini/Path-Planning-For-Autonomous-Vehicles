"""The numeric core: motion, collision and search.

playground/towtrain.js is a line-by-line port of this file, and
tests/test_browser_module.py compares the two. Change them together.

Conventions
-----------
A state is a flat array [x, y, th0, th1, ..., thN]: the truck's rear axle, the
truck's heading, then one absolute heading per trailer. Distances are metres,
angles are radians. Everything is per metre driven by the truck's rear axle, so
speed drops out and "turn rate" means curvature.

A rect is [owner, back, front, half_width] in the frame of axle `owner`.
A box is [x_min, y_min, x_max, y_max] and is always solid.
"""
import math

import numpy as np

from ._jit import jit

TWO_PI = 2.0 * math.pi

# Search settings. The steering fan follows delta_t() in local_planner.py: each
# step may change the steering by up to 20 degrees, here in 10 degree notches.
STEER_NOTCH = math.radians(10.0)
FAN = 2            # notches either side of the current steering angle
SUB = 0.05         # metres between collision checks inside the planner
STEER_COST = 0.1   # local_planner.py charges 0.1 per radian of steering ...
CHANGE_COST = 0.1  # ... and 0.1 per radian of steering change
GUIDE = 2.5        # weight on the distance-to-go estimate: above 1 trades length for time
SWING = 1.4        # metres from a rack inside which the guide charges extra ...
SWING_COST = 4.0   # ... up to this many times more, because long trains cut corners
H_CELL = 0.25      # metres, grid used by the distance-to-go estimate

# Resolution: [metres per search step, closed-set cell in metres, closed-set
# headings, closed-set joint angle in radians]. NORMAL runs first; its 0.8 m step
# is the one local_planner.py takes (SPEED * dt). When it finds nothing, SECOND
# tries again. FINE is slow and only measures how much the answer depends on these.
NORMAL = (0.8, 0.35, 72.0, math.radians(15.0))
SECOND = (0.5, 0.25, 72.0, math.radians(15.0))
FINE = (0.3, 0.125, 120.0, math.radians(12.0))

FOUND, NO_ROUTE, GAVE_UP, BAD_START = 0, 1, 2, 3


@jit
def wrap(a):
    """Angle in (-pi, pi]."""
    return a - TWO_PI * math.ceil((a - math.pi) / TWO_PI)


# --------------------------------------------------------------------- motion

@jit
def joint_rates(th, n, curv, a, L, slip, out):
    """Turn rate of every body for a truck at unit speed.

    With d = th[i-1] - th[i]:
        w[i] = (v[i-1] sin d - a[i-1] w[i-1] cos d - u[i] + u[i-1] cos d) / L[i]
        v[i] =  v[i-1] cos d + a[i-1] w[i-1] sin d - u[i-1] sin d
    u is the sideways speed of an axle. It is zero when wheels do not slip, and
    otherwise points out of the turn: u = -slip * v * (curvature * 1 metre).
    """
    v = 1.0
    w = curv
    u = -slip[0] * curv
    out[0] = w
    for i in range(n):
        d = th[i] - th[i + 1]
        s = math.sin(d)
        c = math.cos(d)
        side = v * s - a[i] * w * c + u * c
        v2 = v * c + a[i] * w * s - u * s
        if slip[i + 1] == 0.0:
            w2 = side / L[i]
            u2 = 0.0
        else:
            # u2 = -slip * v2 * (w2 / v2) = -slip * w2, and w2 = (side - u2) / L.
            w2 = side / (L[i] - slip[i + 1])
            u2 = -slip[i + 1] * w2
        out[i + 1] = w2
        v, w, u = v2, w2, u2


@jit
def advance(st, n, curv, h, a, L, slip, k):
    """Drive h metres at constant curvature, in place. RK4 on the headings."""
    m = n + 1
    th = k[4]
    for i in range(m):
        th[i] = st[2 + i]
    joint_rates(th, n, curv, a, L, slip, k[0])
    for i in range(m):
        th[i] = st[2 + i] + 0.5 * h * k[0, i]
    joint_rates(th, n, curv, a, L, slip, k[1])
    for i in range(m):
        th[i] = st[2 + i] + 0.5 * h * k[1, i]
    joint_rates(th, n, curv, a, L, slip, k[2])
    for i in range(m):
        th[i] = st[2 + i] + h * k[2, i]
    joint_rates(th, n, curv, a, L, slip, k[3])
    # The truck's own motion is an exact arc.
    half = 0.5 * h * curv
    chord = h if abs(half) < 1e-9 else h * math.sin(half) / half
    mid = st[2] + half
    u = -slip[0] * curv
    st[0] += chord * (math.cos(mid) - u * math.sin(mid))
    st[1] += chord * (math.sin(mid) + u * math.cos(mid))
    for i in range(m):
        st[2 + i] += h * (k[0, i] + 2.0 * k[1, i] + 2.0 * k[2, i] + k[3, i]) / 6.0


@jit
def axles(st, n, a, L, out):
    """Axle positions: every trailer hangs off the hitch of the body in front."""
    x = st[0]
    y = st[1]
    out[0, 0] = x
    out[0, 1] = y
    for i in range(n):
        x -= a[i] * math.cos(st[2 + i]) + L[i] * math.cos(st[3 + i])
        y -= a[i] * math.sin(st[2 + i]) + L[i] * math.sin(st[3 + i])
        out[i + 1, 0] = x
        out[i + 1, 1] = y


@jit
def folded(st, n, joint_max):
    """True when any hitch is bent further than its limit."""
    for i in range(n):
        if abs(st[2 + i] - st[3 + i]) > joint_max:
            return True
    return False


# ------------------------------------------------------------------ collision

@jit
def rect_hits_box(cx, cy, c, s, hl, hw, box):
    """Separating-axis test between a turned rectangle and an upright box."""
    ox = 0.5 * (box[0] + box[2])
    oy = 0.5 * (box[1] + box[3])
    ex = 0.5 * (box[2] - box[0])
    ey = 0.5 * (box[3] - box[1])
    dx = ox - cx
    dy = oy - cy
    ac = abs(c)
    asn = abs(s)
    if abs(dx) >= ex + hl * ac + hw * asn:
        return False
    if abs(dy) >= ey + hl * asn + hw * ac:
        return False
    if abs(dx * c + dy * s) >= hl + ex * ac + ey * asn:
        return False
    if abs(dy * c - dx * s) >= hw + ex * asn + ey * ac:
        return False
    return True


@jit
def rects_overlap(ax, ay, ac, as_, al, aw, bx, by, bc, bs, bl, bw):
    """Separating-axis test between two turned rectangles."""
    dx = bx - ax
    dy = by - ay
    c = abs(ac * bc + as_ * bs)
    s = abs(ac * bs - as_ * bc)
    if abs(dx * ac + dy * as_) >= al + bl * c + bw * s:
        return False
    if abs(dy * ac - dx * as_) >= aw + bl * s + bw * c:
        return False
    if abs(dx * bc + dy * bs) >= bl + al * c + aw * s:
        return False
    if abs(dy * bc - dx * bs) >= bw + al * s + aw * c:
        return False
    return True


@jit
def first_hit(st, n, a, L, rects, boxes, margin, ax, ws):
    """Which body touches something: -1 for none, else its owner.

    `margin` grows every rect on all sides. Bodies are also checked against each
    other once the train has curled round far enough for that to be possible.
    """
    axles(st, n, a, L, ax)
    rows = rects.shape[0]
    x0 = y0 = 1e18
    x1 = y1 = -1e18
    for r in range(rows):
        o = int(rects[r, 0])
        c = math.cos(st[2 + o])
        s = math.sin(st[2 + o])
        m = 0.5 * (rects[r, 1] + rects[r, 2])
        hl = 0.5 * (rects[r, 2] - rects[r, 1]) + margin
        hw = rects[r, 3] + margin
        w = ws[r]
        w[0] = cx = ax[o, 0] + m * c
        w[1] = cy = ax[o, 1] + m * s
        w[2] = c
        w[3] = s
        w[4] = hl
        w[5] = hw
        reach = hl + hw
        x0 = min(x0, cx - reach)
        x1 = max(x1, cx + reach)
        y0 = min(y0, cy - reach)
        y1 = max(y1, cy + reach)
    for b in range(boxes.shape[0]):
        # Most racks are nowhere near the train, so rule those out first.
        if boxes[b, 0] > x1 or boxes[b, 2] < x0 or boxes[b, 1] > y1 or boxes[b, 3] < y0:
            continue
        for r in range(rows):
            w = ws[r]
            if rect_hits_box(w[0], w[1], w[2], w[3], w[4], w[5], boxes[b]):
                return int(rects[r, 0])
    if n >= 2:
        lo = st[2]
        hi = st[2]
        for i in range(1, n + 1):
            lo = min(lo, st[2 + i])
            hi = max(hi, st[2 + i])
        if hi - lo > 1.5:
            return self_hit(st, n, rects, margin, ax)
    return -1


@jit
def self_hit(st, n, rects, margin, ax):
    """Overlap between bodies that are not neighbours, e.g. truck and tail."""
    for r in range(rects.shape[0]):
        o = int(rects[r, 0])
        c = math.cos(st[2 + o])
        s = math.sin(st[2 + o])
        m = 0.5 * (rects[r, 1] + rects[r, 2])
        for q in range(r + 1, rects.shape[0]):
            p = int(rects[q, 0])
            if p - o < 2:
                continue
            c2 = math.cos(st[2 + p])
            s2 = math.sin(st[2 + p])
            m2 = 0.5 * (rects[q, 1] + rects[q, 2])
            if rects_overlap(ax[o, 0] + m * c, ax[o, 1] + m * s, c, s,
                             0.5 * (rects[r, 2] - rects[r, 1]) + margin, rects[r, 3] + margin,
                             ax[p, 0] + m2 * c2, ax[p, 1] + m2 * s2, c2, s2,
                             0.5 * (rects[q, 2] - rects[q, 1]), rects[q, 3]):
                return p
    return -1


@jit
def closest_gap(st, n, a, L, rects, boxes, ax):
    """Smallest distance from any body to any box. Zero when they touch."""
    axles(st, n, a, L, ax)
    best = 1e18
    for r in range(rects.shape[0]):
        o = int(rects[r, 0])
        c = math.cos(st[2 + o])
        s = math.sin(st[2 + o])
        m = 0.5 * (rects[r, 1] + rects[r, 2])
        cx = ax[o, 0] + m * c
        cy = ax[o, 1] + m * s
        hl = 0.5 * (rects[r, 2] - rects[r, 1])
        hw = rects[r, 3]
        for b in range(boxes.shape[0]):
            if rect_hits_box(cx, cy, c, s, hl, hw, boxes[b]):
                return 0.0
            # Two convex shapes are closest at a corner of one of them.
            for i in range(4):
                sx = hl if i < 2 else -hl
                sy = hw if i % 2 == 0 else -hw
                px = cx + sx * c - sy * s
                py = cy + sx * s + sy * c
                dx = max(boxes[b, 0] - px, 0.0, px - boxes[b, 2])
                dy = max(boxes[b, 1] - py, 0.0, py - boxes[b, 3])
                best = min(best, dx * dx + dy * dy)
                qx = boxes[b, 0] if i < 2 else boxes[b, 2]
                qy = boxes[b, 1] if i % 2 == 0 else boxes[b, 3]
                u = (qx - cx) * c + (qy - cy) * s
                w = (qy - cy) * c - (qx - cx) * s
                dx = max(abs(u) - hl, 0.0)
                dy = max(abs(w) - hw, 0.0)
                best = min(best, dx * dx + dy * dy)
    return math.sqrt(best)


# --------------------------------------------------------------------- Dubins

@jit
def mod2pi(a):
    return a - TWO_PI * math.floor(a / TWO_PI)


@jit
def dubins(x0, y0, t0, x1, y1, t1, radius, out):
    """Shortest forward path with a turning radius. Returns its length.

    out = [turn1, len1, turn2, len2, turn3, len3], turn in {+1 left, 0, -1 right}
    and lengths in metres. Same six words as src/pathplanning/dubins.py.
    """
    dx = x1 - x0
    dy = y1 - y0
    d = math.sqrt(dx * dx + dy * dy) / radius
    phi = math.atan2(dy, dx) if d > 0.0 else 0.0
    al = mod2pi(t0 - phi)
    be = mod2pi(t1 - phi)
    sa = math.sin(al)
    sb = math.sin(be)
    ca = math.cos(al)
    cb = math.cos(be)
    cab = math.cos(al - be)
    best = 1e18
    for word in range(6):
        ok = False
        t = p = q = 0.0
        k1 = k2 = k3 = 0.0
        if word == 0:    # left, straight, left
            pp = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sa - sb)
            if pp >= 0.0:
                m = math.atan2(cb - ca, d + sa - sb)
                t, p, q = mod2pi(m - al), math.sqrt(pp), mod2pi(be - m)
                k1, k2, k3, ok = 1.0, 0.0, 1.0, True
        elif word == 1:  # right, straight, right
            pp = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sb - sa)
            if pp >= 0.0:
                m = math.atan2(ca - cb, d - sa + sb)
                t, p, q = mod2pi(al - m), math.sqrt(pp), mod2pi(m - be)
                k1, k2, k3, ok = -1.0, 0.0, -1.0, True
        elif word == 2:  # left, straight, right
            pp = -2.0 + d * d + 2.0 * cab + 2.0 * d * (sa + sb)
            if pp >= 0.0:
                p = math.sqrt(pp)
                m = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
                t, q = mod2pi(m - al), mod2pi(m - be)
                k1, k2, k3, ok = 1.0, 0.0, -1.0, True
        elif word == 3:  # right, straight, left
            pp = -2.0 + d * d + 2.0 * cab - 2.0 * d * (sa + sb)
            if pp >= 0.0:
                p = math.sqrt(pp)
                m = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
                t, q = mod2pi(al - m), mod2pi(be - m)
                k1, k2, k3, ok = -1.0, 0.0, 1.0, True
        elif word == 4:  # right, left, right
            z = (6.0 - d * d + 2.0 * cab + 2.0 * d * (sa - sb)) / 8.0
            if abs(z) <= 1.0:
                p = mod2pi(TWO_PI - math.acos(z))
                t = mod2pi(al - math.atan2(ca - cb, d - sa + sb) + 0.5 * p)
                q = mod2pi(al - be - t + p)
                k1, k2, k3, ok = -1.0, 1.0, -1.0, True
        else:            # left, right, left
            z = (6.0 - d * d + 2.0 * cab + 2.0 * d * (sb - sa)) / 8.0
            if abs(z) <= 1.0:
                p = mod2pi(TWO_PI - math.acos(z))
                t = mod2pi(-al - math.atan2(ca - cb, d + sa - sb) + 0.5 * p)
                q = mod2pi(be - al - t + p)
                k1, k2, k3, ok = 1.0, -1.0, 1.0, True
        if ok and t + p + q < best:
            best = t + p + q
            out[0], out[1] = k1, t * radius
            out[2], out[3] = k2, p * radius
            out[4], out[5] = k3, q * radius
    return best * radius


# ----------------------------------------------------------------- the search

@jit
def heap_push(hf, hi, size, f, idx):
    """Binary heap ordered by (f, idx), so ties break the same way everywhere."""
    i = size
    while i > 0:
        p = (i - 1) >> 1
        if hf[p] < f or (hf[p] == f and hi[p] < idx):
            break
        hf[i] = hf[p]
        hi[i] = hi[p]
        i = p
    hf[i] = f
    hi[i] = idx
    return size + 1


@jit
def heap_pop(hf, hi, size):
    """Removes the top. Read hi[0] before calling."""
    size -= 1
    f = hf[size]
    idx = hi[size]
    i = 0
    while True:
        c = 2 * i + 1
        if c >= size:
            break
        if c + 1 < size and (hf[c + 1] < hf[c] or (hf[c + 1] == hf[c] and hi[c + 1] < hi[c])):
            c += 1
        if f < hf[c] or (f == hf[c] and idx < hi[c]):
            break
        hf[i] = hf[c]
        hi[i] = hi[c]
        i = c
    hf[i] = f
    hi[i] = idx
    return size


@jit
def distance_field(boxes, bounds, gx, gy, clear, nx, ny):
    """Cost to go for a disc the width of the truck, over free grid cells.

    It leads the search round racks, where the straight line misleads. Cells near
    a rack cost more, so it also prefers the wide line that long trains need.
    """
    dist = np.full(nx * ny, 1e18)
    toll = np.ones(nx * ny)
    # Half a cell of slack: a cell counts as free if the disc might fit in it.
    r = max(clear - 0.71 * H_CELL, 0.0)
    for j in range(ny):
        for i in range(nx):
            x = bounds[0] + (i + 0.5) * H_CELL
            y = bounds[1] + (j + 0.5) * H_CELL
            near = 1e18
            for b in range(boxes.shape[0]):
                dx = max(boxes[b, 0] - x, 0.0, x - boxes[b, 2])
                dy = max(boxes[b, 1] - y, 0.0, y - boxes[b, 3])
                near = min(near, dx * dx + dy * dy)
            near = math.sqrt(near)
            if near < r or near == 0.0:
                toll[j * nx + i] = -1.0
            elif near < SWING:
                toll[j * nx + i] = 1.0 + SWING_COST * (1.0 - near / SWING)
    hf = np.empty(8 * nx * ny + 8)
    hi = np.empty(8 * nx * ny + 8, dtype=np.int64)
    gi = min(max(int(math.floor((gx - bounds[0]) / H_CELL)), 0), nx - 1)
    gj = min(max(int(math.floor((gy - bounds[1]) / H_CELL)), 0), ny - 1)
    dist[gj * nx + gi] = 0.0
    size = heap_push(hf, hi, 0, 0.0, gj * nx + gi)
    while size > 0:
        f = hf[0]
        c = hi[0]
        size = heap_pop(hf, hi, size)
        if f > dist[c]:
            continue
        ci = c % nx
        cj = c // nx
        for dj in range(-1, 2):
            for di in range(-1, 2):
                i = ci + di
                j = cj + dj
                if (di == 0 and dj == 0) or i < 0 or j < 0 or i >= nx or j >= ny:
                    continue
                e = j * nx + i
                if toll[e] < 0.0:
                    continue
                g = f + H_CELL * (1.4142135623730951 if di != 0 and dj != 0 else 1.0) * toll[e]
                if g < dist[e] - 1e-12:
                    dist[e] = g
                    size = heap_push(hf, hi, size, g, e)
    return dist


@jit
def closed_key(st, n, steer, bounds, res):
    """One integer for the cell a state falls in: x, y, heading, steering, joints.

    Only the first two joints count towards the cell. The rest follow where those
    two have been, so splitting cells by them as well costs time and finds no more.
    Every angle is still carried exactly and every body is still checked.
    """
    k = int(math.floor((st[0] - bounds[0]) / res[1]))
    k = k * 1024 + int(math.floor((st[1] - bounds[1]) / res[1]))
    headings = int(res[2])
    k = k * headings + int(math.floor(mod2pi(st[2]) / TWO_PI * headings)) % headings
    k = k * 3 + (1 if steer > 1 else (-1 if steer < -1 else 0)) + 1
    for i in range(min(n, 2)):
        k = k * 15 + int(math.floor((st[2 + i] - st[3 + i]) / res[3] + 0.5)) + 7
    return k


@jit
def at_goal(st, n, goal, tol):
    """tol = [along, across, truck heading, trailer heading]"""
    c = math.cos(goal[2])
    s = math.sin(goal[2])
    dx = st[0] - goal[0]
    dy = st[1] - goal[1]
    if abs(dx * c + dy * s) > tol[0] or abs(dy * c - dx * s) > tol[1]:
        return False
    if abs(wrap(st[2] - goal[2])) > tol[2]:
        return False
    for i in range(n):
        if abs(wrap(st[3 + i] - goal[2])) > tol[3]:
            return False
    return True


@jit
def drive(st, n, curv, length, a, L, slip, rects, boxes, margin, joint_max, k, ax, ws):
    """Drive one arc in place, checking every SUB metres. False on a touch."""
    m = int(math.ceil(length / SUB - 1e-9))
    for _ in range(m):
        advance(st, n, curv, length / m, a, L, slip, k)
        if folded(st, n, joint_max):
            return False
        if first_hit(st, n, a, L, rects, boxes, margin, ax, ws) >= 0:
            return False
    return True


@jit
def search(start, goal, tol, a, L, rects, boxes, bounds, wheelbase, steer_max,
           joint_max, margin, clear, max_expand, res):
    """Hybrid A* over (truck pose, steering, every trailer angle), forwards only.

    Returns (status, route, expanded, stored). A route is rows of
    [curvature, length]. NO_ROUTE means the search ran out of states: nothing at
    this resolution works. GAVE_UP means it reached max_expand first.
    """
    n = a.shape[0]
    m = n + 3
    step = res[0]
    notches = int(math.floor(steer_max / STEER_NOTCH + 1e-9))
    cap = max_expand * (2 * FAN + 1) + 2
    S = np.empty((cap, m))
    G = np.empty(cap)
    parent = np.empty(cap, dtype=np.int64)
    steer = np.empty(cap, dtype=np.int64)
    hf = np.empty(cap + 1)
    hi = np.empty(cap + 1, dtype=np.int64)
    k = np.zeros((5, n + 1))
    ax = np.zeros((n + 1, 2))
    ws = np.zeros((rects.shape[0], 6))
    slip = np.zeros(n + 1)
    st = np.empty(m)
    word = np.zeros(6)
    none = np.zeros((0, 2))
    if first_hit(start, n, a, L, rects, boxes, margin, ax, ws) >= 0 or folded(start, n, joint_max):
        return BAD_START, none, 0, 0
    nx = int(math.ceil((bounds[2] - bounds[0]) / H_CELL))
    ny = int(math.ceil((bounds[3] - bounds[1]) / H_CELL))
    field = distance_field(boxes, bounds, goal[0], goal[1], clear, nx, ny)
    r_min = wheelbase / math.tan(steer_max)
    r_soft = wheelbase / math.tan(0.6 * steer_max)

    S[0] = start
    G[0] = 0.0
    parent[0] = -1
    steer[0] = 0
    count = 1
    size = heap_push(hf, hi, 0, 0.0, 0)
    closed = {-1: True}
    expanded = 0
    while size > 0:
        if expanded >= max_expand:
            return GAVE_UP, none, expanded, count
        cur = hi[0]
        size = heap_pop(hf, hi, size)
        key = closed_key(S[cur], n, steer[cur], bounds, res)
        if key in closed:
            continue
        closed[key] = True
        expanded += 1

        tail = -1.0
        if at_goal(S[cur], n, goal, tol):
            tail = 0.0
        else:
            # Try to finish in one go with a Dubins path, often when near.
            far = dubins(S[cur, 0], S[cur, 1], S[cur, 2], goal[0], goal[1], goal[2], r_min, word)
            if expanded % (1 + int(far / 2.0)) == 0:
                for attempt in range(2):
                    r = r_min
                    if attempt == 0:
                        r = r_soft
                    dubins(S[cur, 0], S[cur, 1], S[cur, 2], goal[0], goal[1], goal[2], r, word)
                    for i in range(m):
                        st[i] = S[cur, i]
                    good = True
                    for leg in range(3):
                        if word[2 * leg + 1] > 1e-9 and not drive(
                                st, n, word[2 * leg] / r, word[2 * leg + 1], a, L, slip,
                                rects, boxes, margin, joint_max, k, ax, ws):
                            good = False
                            break
                    if good and at_goal(st, n, goal, tol):
                        tail = r
                        break
        if tail >= 0.0:
            depth = 0
            i = cur
            while parent[i] >= 0:
                depth += 1
                i = parent[i]
            route = np.zeros((depth + (3 if tail > 0.0 else 0), 2))
            i = cur
            for j in range(depth - 1, -1, -1):
                route[j, 0] = math.tan(steer[i] * STEER_NOTCH) / wheelbase
                route[j, 1] = step
                i = parent[i]
            if tail > 0.0:
                for leg in range(3):
                    route[depth + leg, 0] = word[2 * leg] / tail
                    route[depth + leg, 1] = word[2 * leg + 1]
            return FOUND, route, expanded, count

        for off in range(-FAN, FAN + 1):
            notch = steer[cur] + off
            if abs(notch) > notches:
                continue
            for i in range(m):
                st[i] = S[cur, i]
            angle = notch * STEER_NOTCH
            if not drive(st, n, math.tan(angle) / wheelbase, step, a, L, slip,
                         rects, boxes, margin, joint_max, k, ax, ws):
                continue
            if st[0] < bounds[0] or st[1] < bounds[1] or st[0] >= bounds[2] or st[1] >= bounds[3]:
                continue
            if closed_key(st, n, notch, bounds, res) in closed:
                continue
            i = min(int((st[0] - bounds[0]) / H_CELL), nx - 1)
            j = min(int((st[1] - bounds[1]) / H_CELL), ny - 1)
            h = field[j * nx + i]
            if h > 1e17:
                continue
            h = max(h, dubins(st[0], st[1], st[2], goal[0], goal[1], goal[2], r_min, word))
            for i in range(m):
                S[count, i] = st[i]
            G[count] = G[cur] + step + STEER_COST * abs(angle) + CHANGE_COST * abs(off) * STEER_NOTCH
            parent[count] = cur
            steer[count] = notch
            size = heap_push(hf, hi, size, G[count] + GUIDE * h, count)
            count += 1
    return NO_ROUTE, none, expanded, count


@jit
def trace(start, route, a, L, slip, ds):
    """Every state along a route, at most ds apart. The first row is the start."""
    n = a.shape[0]
    total = 1
    for r in range(route.shape[0]):
        if route[r, 1] > 1e-9:
            total += int(math.ceil(route[r, 1] / ds - 1e-9))
    out = np.empty((total, n + 3))
    out[0] = start
    st = start.copy()
    k = np.zeros((5, n + 1))
    j = 1
    for r in range(route.shape[0]):
        if route[r, 1] > 1e-9:
            m = int(math.ceil(route[r, 1] / ds - 1e-9))
            for _ in range(m):
                advance(st, n, route[r, 0], route[r, 1] / m, a, L, slip, k)
                out[j] = st
                j += 1
    return out
