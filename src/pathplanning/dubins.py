"""The shortest forward path between two poses for a car that cannot turn tighter than a radius.

Dubins (1957) showed that it is always a turn, then a straight or a second turn, then a
turn. That leaves six kinds. Here each is found from the circles the car could turn on:

- The first and last turns lie on circles beside the start and the goal.
- A straight in between is a line touching both circles.
- A turn in between is a third circle touching both.

Everything takes arrays, because a sampling planner asks for thousands at once.
"""
from __future__ import annotations

import numpy as np

from .vehicle import Route

FULL = 2 * np.pi
LEFT, RIGHT = 1.0, -1.0


def _swing(side, before, after):
    """How far to turn towards `side` to change heading, from 0 up to a full circle."""
    turn = np.mod(side * (after - before), FULL)
    return np.where(turn > FULL - 1e-9, 0.0, turn)


def _candidates(start, goal, radius):
    """Yields (sides, three lengths) for every kind. Lengths are inf where a kind is impossible."""
    a, b = start[..., 2], goal[..., 2]

    def centre(pose, side):
        across = pose[..., 2] + side * np.pi / 2
        return pose[..., 0] + radius * np.cos(across), pose[..., 1] + radius * np.sin(across)

    for first in (LEFT, RIGHT):
        x0, y0 = centre(start, first)
        for last in (LEFT, RIGHT):
            x1, y1 = centre(goal, last)
            apart, bearing = np.hypot(x1 - x0, y1 - y0), np.arctan2(y1 - y0, x1 - x0)

            # Turn, straight, turn. Crossing from one side to the other tilts the line.
            if first == last:
                heading, straight = bearing, apart
            else:
                with np.errstate(invalid="ignore", divide="ignore"):
                    tilt = np.arcsin(np.where(apart >= 2 * radius, 2 * radius / apart, np.nan))
                heading = bearing + first * tilt
                straight = np.sqrt(np.maximum(apart**2 - 4 * radius**2, 0))
            legs = (radius * _swing(first, a, heading), straight, radius * _swing(last, heading, b))
            yield (first, 0.0, last), legs

            # Turn, opposite turn, turn. The middle circle can sit on either side of the line.
            if first == last:
                with np.errstate(invalid="ignore"):
                    corner = np.arccos(np.where(apart <= 4 * radius, apart / (4 * radius), np.nan))
                for flip in (1, -1):
                    out = bearing + flip * corner
                    back = bearing - flip * corner
                    leave = out + first * np.pi / 2
                    join = back - first * np.pi / 2
                    yield (first, -first, last), (
                        radius * _swing(first, a, leave),
                        radius * _swing(-first, leave, join),
                        radius * _swing(last, join, b),
                    )


def _solve(start, goal, radius):
    start, goal = np.broadcast_arrays(np.asarray(start, float), np.asarray(goal, float))
    kinds = list(_candidates(start, goal, radius))
    totals = np.stack([sum(legs) for _, legs in kinds])
    return kinds, np.where(np.isnan(totals), np.inf, totals)


def dubins_lengths(start, goal, radius):
    """Lengths of the shortest paths. Either argument may hold many poses."""
    return _solve(start, goal, radius)[1].min(axis=0)


def dubins(start, goal, radius):
    """The shortest path itself, as a Route."""
    kinds, totals = _solve(start, goal, radius)
    sides, legs = kinds[int(np.argmin(totals))]
    arcs = [(side / radius, float(leg)) for side, leg in zip(sides, legs) if leg > 1e-9]
    return Route(tuple(np.asarray(start, float)), arcs)
