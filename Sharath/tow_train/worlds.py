"""Simulated floors: racks are upright boxes, walls are boxes too."""
import math
import random
from dataclasses import dataclass

import numpy as np

from .train import TRUCK_FRONT, Train

WALL = 1.0  # wall thickness, metres


@dataclass(frozen=True)
class World:
    boxes: np.ndarray    # [x_min, y_min, x_max, y_max] per row
    bounds: tuple        # x_min, y_min, x_max, y_max
    start: np.ndarray    # full train state
    goal: tuple          # truck x, y, heading
    tolerance: tuple = (0.3, 0.15, math.radians(5), math.radians(8))


def walls(x0, y0, x1, y1):
    return [[x0 - WALL, y0 - WALL, x0, y1 + WALL], [x1, y0 - WALL, x1 + WALL, y1 + WALL],
            [x0, y0 - WALL, x1, y0], [x0, y1, x1, y1 + WALL]]


def corner(train: Train, width, run_in=4.0, run_out=7.0):
    """One right turn between two aisles of the same width, solid on the outside.

    The train starts straight and centred, nose run_in metres before the
    corner, and must end straight and centred with its tail run_out past it.
    """
    down = run_in + train.length + 0.3
    across = run_out + train.length
    x1, y1 = width + across, down + width
    boxes = walls(0.0, 0.0, x1, y1) + [[width, 0.0, x1, down]]
    start = train.straight(width / 2, down - run_in - TRUCK_FRONT, math.pi / 2)
    goal = (x1 - TRUCK_FRONT - 0.3, down + width / 2, 0.0)
    return World(np.array(boxes), (0.0, 0.0, x1, y1), start, goal)


def random_floor(seed, width, train: Train):
    """Two by two racks, aisles `width` wide, with stock sticking out.

    The seed fixes the rack sizes, the stock and the job, whatever the width or
    the trailer count, so a column of results always compares like with like.
    """
    rng = random.Random(seed)
    cols = [rng.uniform(3.0, 6.0) for _ in range(2)]
    rows = [rng.uniform(2.0, 4.0) for _ in range(2)]
    stock = [[rng.uniform(0.0, 0.15) if rng.random() < 0.5 else 0.0 for _ in range(4)]
             for _ in range(4)]
    along = [[rng.random() for _ in range(4)] for _ in range(4)]
    first_aisle = rng.randrange(0, 3)
    last_row = rng.randrange(0, 3)
    go_right = rng.random() < 0.5
    offset = rng.uniform(-0.1, 0.1)
    # The start aisle runs south past the racks, so any train fits before it turns.
    lead = train.length + 1.3
    x_edges = [width]
    for c in cols:
        x_edges.append(x_edges[-1] + c + width)
    y_edges = [width]
    for r in rows:
        y_edges.append(y_edges[-1] + r + width)
    # Room past the last turn for the trailers to line up again, as in corner().
    apron = train.length + 7.3
    x0, x1 = -apron, x_edges[2] + apron
    y0, y1 = -lead, y_edges[2]
    boxes = walls(x0, y0, x1, y1)
    for j in range(2):
        for i in range(2):
            bx0, by0 = x_edges[i], y_edges[j]
            bx1, by1 = bx0 + cols[i], by0 + rows[j]
            boxes.append([bx0, by0, bx1, by1])
            for side in range(4):
                out = stock[2 * j + i][side]
                if out == 0.0:
                    continue
                t = along[2 * j + i][side]
                if side == 0:
                    p = bx0 + t * (cols[i] - 1.0)
                    boxes.append([p, by0 - out, p + 1.0, by0])
                elif side == 1:
                    p = bx0 + t * (cols[i] - 1.0)
                    boxes.append([p, by1, p + 1.0, by1 + out])
                elif side == 2:
                    p = by0 + t * (rows[j] - 1.0)
                    boxes.append([bx0 - out, p, bx0, p + 1.0])
                else:
                    p = by0 + t * (rows[j] - 1.0)
                    boxes.append([bx1, p, bx1 + out, p + 1.0])
    # Solid blocks either side of the lead-in and of the aisle mouths, so the
    # only ways through are the aisles.
    sx0 = x_edges[first_aisle] - width
    boxes.append([x0, y0, sx0, 0.0])
    boxes.append([sx0 + width, y0, x1, 0.0])
    for side in (0, 1):
        ex0, ex1 = (x0, 0.0) if side == 0 else (x_edges[2], x1)
        prev = 0.0
        for j in range(3):
            lo = y_edges[j] - width
            if lo > prev:
                boxes.append([ex0, prev, ex1, lo])
            prev = lo + width
    start = train.straight(sx0 + width / 2 + offset, -1.0 - TRUCK_FRONT, math.pi / 2)
    gy = y_edges[last_row] - width / 2
    goal = ((x1 - TRUCK_FRONT - 0.3, gy, 0.0) if go_right
            else (x0 + TRUCK_FRONT + 0.3, gy, math.pi))
    return World(np.array(boxes), (x0, y0, x1, y1), start, goal)


# The warehouse on the page: 19 by 13.5 m with 2.9 m aisles. The page holds the
# same numbers in playground/towtrain.js, and a test compares them.
DOCK_SIZE = (19.0, 13.5)
DOCK_RACKS = ((2.9, 0.0, 8.2, 4.7), (2.9, 4.7, 8.2, 10.6),
              (10.8, 0.0, 16.1, 4.7), (10.8, 4.7, 16.1, 10.6),
              (8.6, 13.1, 10.4, 13.5))
DOCK_BAY = (16.5, 0.2, 18.5, 8.9)


def dock(train: Train):
    """Up the left aisle, across the top, down into the bay on the right."""
    w, h = DOCK_SIZE
    boxes = walls(0.0, 0.0, w, h) + [list(b) for b in DOCK_RACKS]
    start = train.straight(1.45, 0.3 + train.length - TRUCK_FRONT, math.pi / 2)
    goal = (17.5, 0.5 + TRUCK_FRONT, -math.pi / 2)
    return World(np.array(boxes), (0.0, 0.0, w, h), start, goal)


def narrowest_corner(train: Train, plan, low=1.0, high=6.0, step=0.05):
    """Width of corner() from which the planner gets through, on a 5 cm grid.

    Halves the range, then tries the next four widths up. The search works on a
    grid, so now and then it fails just above a width that works. When that
    happens the answer moves above the failure. examples/limits.py tries every
    width instead of halving.
    """
    def works(c):
        return train.width < c * step and plan(train, corner(train, c * step)).found

    lo, hi = round(low / step), round(high / step)
    if not works(hi):
        return None
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if works(mid):
            hi = mid
        else:
            lo = mid
    c = hi + 1
    while c <= min(hi + 4, round(high / step)):
        if not works(c):
            hi = c + 1
        c += 1
    return round(hi * step, 2)
