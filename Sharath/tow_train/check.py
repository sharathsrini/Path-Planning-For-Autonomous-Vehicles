"""A second opinion on a route. Shares no motion or collision code with core.py.

Motion: each axle is dragged along like a point on a rope. Move the hitch a
millimetre, then slide the axle straight along its drawbar until the length is
right again. That is the no-side-slip rule with no angles or formulas in it.
Collision: shapely polygons.
"""
import math

import numpy as np
from shapely import STRtree
from shapely.geometry import Polygon, box
from shapely.ops import unary_union


def drag(train, start, route, ds=0.001):
    """Yields (metres driven, axle positions, unit headings) every ds metres.

    The two lists are reused between steps, so copy them to keep them.
    """
    n = train.count
    th = float(start[2])
    units = [(math.cos(v), math.sin(v)) for v in start[2:]]
    pts = [(float(start[0]), float(start[1]))]
    for i in range(n):
        a, rope = train.hitches[i], train.trailers[i]
        pts.append((pts[i][0] - a * units[i][0] - rope * units[i + 1][0],
                    pts[i][1] - a * units[i][1] - rope * units[i + 1][1]))
    done = 0.0
    yield done, pts, units
    for curvature, length in route:
        if length <= 1e-9:
            continue
        m = math.ceil(length / ds)
        h = length / m
        for _ in range(m):
            mid = th + 0.5 * h * curvature
            pts[0] = (pts[0][0] + h * math.cos(mid), pts[0][1] + h * math.sin(mid))
            th += h * curvature
            units[0] = (math.cos(th), math.sin(th))
            for i in range(n):
                a, rope = train.hitches[i], train.trailers[i]
                hx = pts[i][0] - a * units[i][0]
                hy = pts[i][1] - a * units[i][1]
                dx, dy = hx - pts[i + 1][0], hy - pts[i + 1][1]
                d = math.hypot(dx, dy)
                units[i + 1] = (dx / d, dy / d)
                pts[i + 1] = (hx - rope * dx / d, hy - rope * dy / d)
            done += h
            yield done, pts, units


def bodies(train, pts, units):
    """Every body as a shapely polygon, boxes and drawbars alike."""
    out = []
    for owner, back, front, half in train.rects:
        (x, y), (c, s) = pts[int(owner)], units[int(owner)]
        out.append((int(owner), Polygon([(x + u * c - v * s, y + u * s + v * c) for u, v in
                                         ((front, half), (front, -half), (back, -half), (back, half))])))
    return out


def audit(train, world, route, every=0.01, ds=0.001):
    """Smallest gap to a rack, smallest gap between far-apart bodies, end pose."""
    racks = [box(*b) for b in world.boxes]
    tree = STRtree(racks)
    gap = self_gap = math.inf
    step = max(1, round(every / ds))
    last = None
    for i, (_, pts, units) in enumerate(drag(train, world.start, route, ds)):
        last = (np.array(pts), np.array(units))
        if i % step:
            continue
        shapes = bodies(train, pts, units)
        for _, shape in shapes:
            gap = min(gap, shape.distance(racks[tree.nearest(shape)]))
        for a, p in shapes:
            for b, q in shapes:
                if b - a >= 2:
                    self_gap = min(self_gap, p.distance(q))
    return {"gap": gap, "self_gap": self_gap, "axles": last[0],
            "headings": np.arctan2(last[1][:, 1], last[1][:, 0])}


def one_arc_corner(train, radii=(1.44, 1.8, 2.2, 2.6, 3.0, 3.5, 4.0, 4.5)):
    """Corner width for the simplest drive: straight, one 90 degree arc, straight.

    No search at all. It sweeps the outline of the train and slides the inner
    corner of the rack to the best place. The train may enter and leave off
    centre, and there is no margin.
    """
    best = math.inf
    for radius in radii:
        route = [[0.0, 1.0], [-1 / radius, radius * math.pi / 2], [0.0, train.length + 6]]
        shapes = []
        start = train.straight(0, 0, math.pi / 2)
        for i, (_, pts, units) in enumerate(drag(train, start, route, 0.005)):
            if i % 8 == 0:
                shapes += [p for _, p in bodies(train, pts, units)]
        swept = unary_union(shapes)
        left, _, _, top = swept.bounds
        for x in np.arange(0.4, 3.0, 0.02):
            beyond = swept.intersection(box(x, -50, 50, 50))
            best = min(best, max(x - left, top - beyond.bounds[1]))
    return best
