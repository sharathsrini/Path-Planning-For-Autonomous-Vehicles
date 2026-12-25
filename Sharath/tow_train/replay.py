"""Drive a planned route with things the planner did not know about."""
import math
import random

import numpy as np

from . import core
from ._jit import jit
from .train import Train

GAIN_SIDE = 1.0     # steering feedback on sideways error, 1/m^2
GAIN_HEADING = 2.0  # steering feedback on heading error, 1/m


@jit
def _follow(start, route, a, L, slip, rects, boxes, curv_max, joint_max, ds, gy, gt):
    """Follow a route with steering feedback. Returns (gap, worst drift, folded)."""
    n = a.shape[0]
    st = start.copy()
    ref = start[:3].copy()
    k = np.zeros((5, n + 1))
    ax = np.zeros((n + 1, 2))
    gap = core.closest_gap(st, n, a, L, rects, boxes, ax)
    drift = 0.0
    bent = False
    for r in range(route.shape[0]):
        if route[r, 1] <= 1e-9:
            continue
        m = int(math.ceil(route[r, 1] / ds))
        h = route[r, 1] / m
        curv = route[r, 0]
        for j in range(m):
            dx = st[0] - ref[0]
            dy = st[1] - ref[1]
            side = dy * math.cos(ref[2]) - dx * math.sin(ref[2])
            cmd = curv - gy * side - gt * core.wrap(st[2] - ref[2])
            cmd = min(max(cmd, -curv_max), curv_max)
            core.advance(st, n, cmd, h, a, L, slip, k)
            half = 0.5 * h * curv
            chord = h if abs(half) < 1e-9 else h * math.sin(half) / half
            ref[0] += chord * math.cos(ref[2] + half)
            ref[1] += chord * math.sin(ref[2] + half)
            ref[2] += h * curv
            drift = max(drift, abs(side))
            if j % 2 == 0 or j == m - 1:
                gap = min(gap, core.closest_gap(st, n, a, L, rects, boxes, ax))
                bent = bent or core.folded(st, n, joint_max)
    return gap, drift, bent


def follow(train: Train, start, route, boxes, slip=None, ds=0.01):
    """Closest gap, largest sideways drift of the truck, and whether it jackknifed."""
    slip = np.zeros(train.count + 1) if slip is None else np.asarray(slip, dtype=float)
    return _follow(np.asarray(start, dtype=float), np.asarray(route, dtype=float), train.a,
                   train.L, slip, train.rects, boxes, train.curvature_max, train.joint_max,
                   ds, GAIN_SIDE, GAIN_HEADING)


def random_slip(train: Train, seed, most):
    """One slip factor per axle, between zero and `most`.

    `most` is sideways speed over forward speed at the tightest steering, so 0.05
    means up to 5 percent. In a gentler bend the slip shrinks with the curvature.
    """
    rng = random.Random(seed)
    return np.array([rng.uniform(0.0, most) / train.curvature_max
                     for _ in range(train.count + 1)])


def longer_trailer(train: Train, index, factor=1.1):
    """The same train with one trailer longer than the planner was told.

    The truck starts in the same place, so everything behind the long trailer
    starts further back.
    """
    return train.with_longer_trailer(index, factor)
