"""Changing lanes: try many smooth manoeuvres beside a road and take the best that works.

After Werling, Ziegler, Kammel and Thrun, "Optimal trajectory generation for dynamic
street scenarios in a Frenet frame" (2010). The road is a curve. The car is described by
how far along it is, `s`, and how far to the left, `d`. Both are planned as polynomials
in time, the smoothest ones between the given ends, and then turned back into a path.
"""
from __future__ import annotations

import itertools
from dataclasses import dataclass

import numpy as np

from .spline import Spline
from .vehicle import Car, World


def smoothest(start, end, duration):
    """Coefficients, lowest first, of the least jerky move between two states.

    `start` is position, speed and acceleration. `end` is the same, or only speed and
    acceleration when the final position does not matter.
    """
    t = duration
    p, v, a = start
    known = np.array([p, v, a / 2])
    drift = np.array([p + v * t + a * t * t / 2, v + a * t, a])
    if len(end) == 3:
        rows = [[t**3, t**4, t**5], [3 * t**2, 4 * t**3, 5 * t**4], [6 * t, 12 * t**2, 20 * t**3]]
        rest = np.linalg.solve(rows, np.asarray(end, float) - drift)
    else:
        rows = [[3 * t**2, 4 * t**3], [6 * t, 12 * t**2]]
        rest = np.append(np.linalg.solve(rows, np.asarray(end, float) - drift[1:]), 0.0)
    return np.concatenate([known, rest])


def _derivatives(coefficients, duration, t):
    """Position to jerk at times t. After `duration` the final speed is simply held."""
    curve = np.polynomial.Polynomial(coefficients)
    during = np.minimum(t, duration)
    parts = [curve.deriv(k)(during) if k else curve(during) for k in range(4)]
    parts[0] = parts[0] + parts[1] * (t - during)
    parts[3] = np.where(t > duration, 0.0, parts[3])
    return parts


@dataclass
class LaneState:
    s: float = 0.0
    speed: float = 8.0
    acceleration: float = 0.0
    d: float = 0.0
    d_speed: float = 0.0
    d_acceleration: float = 0.0


@dataclass
class LanePath:
    t: np.ndarray
    poses: np.ndarray
    speed: np.ndarray
    acceleration: np.ndarray
    curvature: np.ndarray
    d: np.ndarray
    offset: float
    duration: float
    cost: float


def road_to_world(road: Spline, s, d):
    """(s, d), each with their first and second derivatives in time, as poses and motion."""
    (s0, s1, s2), (d0, d1, d2) = s, d
    bearing, bend = road.heading(s0), road.curvature(s0)
    eps = 1e-4
    ds = np.clip(s0, eps, road.length - eps)
    bend_rate = (road.curvature(ds + eps) - road.curvature(ds - eps)) / (2 * eps)
    # `s` counts metres between waypoints, and the curve itself is slightly longer.
    stretch = np.hypot(*np.moveaxis(road.velocity(s0), -1, 0))
    v, w = road.velocity(s0), road.bend(s0)
    stretch_rate = (v * w).sum(-1) / stretch
    along, along_rate = stretch * s1, stretch * s2 + stretch_rate * s1**2

    # Velocity and acceleration in the turning frame of the road.
    turn = bend * along
    turn_rate = bend_rate * s1 * along + bend * along_rate
    forward, left = along - d0 * turn, d1
    a_forward = along_rate - 2 * d1 * turn - d0 * turn_rate
    a_left = d2 + along * turn - d0 * turn**2

    speed = np.hypot(forward, left)
    x, y = np.moveaxis(road(s0), -1, 0)
    poses = np.stack([
        x - d0 * np.sin(bearing), y + d0 * np.cos(bearing), bearing + np.arctan2(left, forward)
    ], axis=-1)
    acceleration = (forward * a_forward + left * a_left) / speed
    curvature = (forward * a_left - left * a_forward) / speed**3
    return poses, speed, acceleration, curvature


def candidates(road, now: LaneState, offsets, durations, speeds, every=0.05):
    """Every combination, cheapest first. Nothing has been checked yet.

    All of them look equally far ahead. Otherwise a short manoeuvre would win by ending
    before it reaches the obstacle.
    """
    wanted, horizon = (offsets[0], speeds[0]), max(durations)
    out = []
    for offset, duration, speed in itertools.product(offsets, durations, speeds):
        t = np.linspace(0, horizon, max(2, round(horizon / every) + 1))
        d = _derivatives(smoothest((now.d, now.d_speed, now.d_acceleration), (offset, 0, 0), duration), duration, t)
        s = _derivatives(smoothest((now.s, now.speed, now.acceleration), (speed, 0), duration), duration, t)
        if s[0].min() < 0 or s[0].max() > road.length or s[1].min() <= 0.1:
            continue
        cost = 0.1 * np.trapezoid(d[3] ** 2 + s[3] ** 2, t) + 0.1 * duration
        cost += (offset - wanted[0]) ** 2 + (speed - wanted[1]) ** 2
        poses, v, a, k = road_to_world(road, s[:3], d[:3])
        out.append(LanePath(t, poses, v, a, k, d[0], offset, duration, float(cost)))
    return sorted(out, key=lambda path: path.cost)


def acceptable(path: LanePath, car: Car, world: World, hardest=4.0):
    """Can the car drive it, with tyres that hold `hardest` m/s2 in total, without touching?"""
    if abs(path.curvature).max() > 1 / car.tightest:
        return False
    if np.hypot(path.acceleration, path.speed**2 * path.curvature).max() > hardest:
        return False
    # Between two poses no corner strays further from both than half the way it travels.
    corners = np.array([car.corners(p) for p in path.poses])
    stray = np.linalg.norm(np.diff(corners, axis=0), axis=-1).max() / 2
    return bool(world.free(car, path.poses, stray).all())


def plan_lane_change(road, car, world, now, offsets, durations=(2, 3, 4, 5), speeds=(8.0,), hardest=4.0):
    """The cheapest acceptable path, or None. The first offset and speed are the wanted ones."""
    for path in candidates(road, now, offsets, durations, speeds):
        if acceptable(path, car, world, hardest):
            return path
    return None
