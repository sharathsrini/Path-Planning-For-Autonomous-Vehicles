"""The car, the obstacles, and routes made of arcs.

A pose is (x, y, heading) of the middle of the rear axle, in metres and radians.
A route is a start pose and rows of [curvature, length]. Curvature is positive to
the left, and a negative length means driving backwards. Every planner here returns
one, so a route can be checked or drawn without knowing which planner made it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


def turn_to(angle):
    """The same angle, between -pi and pi."""
    return np.arctan2(np.sin(angle), np.cos(angle))


def move(pose, curvature, length):
    """Where a car ends up after driving `length` along a circle. Works on arrays."""
    pose = np.asarray(pose, float)
    turned = np.asarray(curvature) * np.asarray(length)
    # The chord of an arc points halfway between the first and the last heading.
    chord = np.asarray(length) * np.sinc(turned / (2 * np.pi))
    toward = pose[..., 2] + turned / 2
    return np.stack(
        np.broadcast_arrays(
            pose[..., 0] + chord * np.cos(toward),
            pose[..., 1] + chord * np.sin(toward),
            pose[..., 2] + turned,
        ),
        axis=-1,
    )


@dataclass(frozen=True)
class Car:
    wheelbase: float = 2.7
    width: float = 1.8
    ahead: float = 3.6  # rear axle to front bumper
    behind: float = 0.9  # rear axle to rear bumper
    steer_limit: float = math.radians(35)

    @property
    def tightest(self):
        """Radius of the tightest circle, at the rear axle."""
        return self.wheelbase / math.tan(self.steer_limit)

    def corners(self, pose):
        x, y, heading = pose
        c, s = math.cos(heading), math.sin(heading)
        half = self.width / 2
        shape = [(self.ahead, half), (-self.behind, half), (-self.behind, -half), (self.ahead, -half)]
        return np.array([(x + c * u - s * v, y + s * u + c * v) for u, v in shape])


@dataclass
class World:
    """Solid boxes [left, bottom, right, top] inside a fenced rectangle of the same form."""

    fence: tuple
    boxes: np.ndarray = field(default_factory=lambda: np.empty((0, 4)))

    def __post_init__(self):
        self.boxes = np.asarray(self.boxes, float).reshape(-1, 4)
        self._middle = (self.boxes[:, :2] + self.boxes[:, 2:]) / 2
        self._half = (self.boxes[:, 2:] - self.boxes[:, :2]) / 2

    def free(self, car: Car, poses, margin=0.0):
        """For each pose: is the whole car clear of every box and inside the fence?

        `margin` grows the car on all sides, by one length or by one per pose.

        Two rectangles are apart when some side of one of them separates them, so four
        directions settle it: the two of the box and the two of the car.
        """
        poses = np.atleast_2d(poses)
        c, s = np.cos(poses[:, 2]), np.sin(poses[:, 2])
        long, wide = (car.ahead + car.behind) / 2 + margin, car.width / 2 + margin
        shift = (car.ahead - car.behind) / 2
        x, y = poses[:, 0] + shift * c, poses[:, 1] + shift * s
        reach_x = long * abs(c) + wide * abs(s)
        reach_y = long * abs(s) + wide * abs(c)
        left, bottom, right, top = self.fence
        ok = (x - reach_x >= left) & (x + reach_x <= right)
        ok &= (y - reach_y >= bottom) & (y + reach_y <= top)
        if len(self.boxes):
            dx, dy = x[:, None] - self._middle[:, 0], y[:, None] - self._middle[:, 1]
            hx, hy = self._half.T
            c, s = c[:, None], s[:, None]
            apart = abs(dx) > hx + reach_x[:, None]
            apart |= abs(dy) > hy + reach_y[:, None]
            long, wide = np.reshape(long, (-1, 1)), np.reshape(wide, (-1, 1))
            apart |= abs(dx * c + dy * s) > long + hx * abs(c) + hy * abs(s)
            apart |= abs(dy * c - dx * s) > wide + hx * abs(s) + hy * abs(c)
            ok &= apart.all(axis=1)
        return ok

    def free_arcs(self, car: Car, starts, curvatures, lengths, finest=0.02):
        """For each arc: does the whole car stay clear all the way, not only at some poses?

        Cut an arc into pieces and stand the car in the middle of one. No part of it moves
        further than some distance m before the piece ends. If the car grown by m is clear,
        so is the piece. If the car itself is not, the arc is blocked. In between, halve
        the piece and look again. Pieces shorter than `finest` count as blocked, so the
        answer can be too careful by about a centimetre but never too bold.
        """
        lengths = np.asarray(lengths, float)
        starts = np.broadcast_to(np.asarray(starts, float), (*lengths.shape, 3))
        curvatures = np.broadcast_to(np.asarray(curvatures, float), lengths.shape)
        ok = np.ones(lengths.shape, bool)
        pieces = np.maximum(1, np.ceil(abs(lengths) / 0.8)).astype(int)
        arc = np.repeat(np.arange(len(lengths)), pieces)
        size = (lengths / pieces)[arc]
        first = np.concatenate([np.arange(n) for n in pieces]) if len(pieces) else np.empty(0)
        middle = (first + 0.5) * size
        while len(arc):
            bend = curvatures[arc]
            poses = move(starts[arc], bend, middle)
            fastest = np.hypot(1 + abs(bend) * car.width / 2, abs(bend) * max(car.ahead, car.behind))
            sure = self.free(car, poses, abs(size) / 2 * fastest)
            arc, size, middle, poses = arc[~sure], size[~sure], middle[~sure], poses[~sure]
            if not len(arc):
                break
            ok[arc[~self.free(car, poses) | (abs(size) < finest)]] = False
            open_ = ok[arc]
            arc, size, middle = np.repeat(arc[open_], 2), np.repeat(size[open_] / 2, 2), np.repeat(middle[open_], 2)
            middle = middle + size / 2 * np.tile([-1, 1], len(arc) // 2)
        return ok

    def free_route(self, car: Car, route):
        if not len(route.arcs):
            return bool(self.free(car, [route.start])[0])
        return bool(self.free_arcs(car, route.corners()[:-1], *route.arcs.T).all())


@dataclass
class Route:
    start: tuple
    arcs: np.ndarray

    def __post_init__(self):
        self.arcs = np.asarray(self.arcs, float).reshape(-1, 2)

    @property
    def length(self):
        return float(abs(self.arcs[:, 1]).sum())

    @property
    def reversals(self):
        ways = np.sign(self.arcs[self.arcs[:, 1] != 0, 1])
        return int((ways[1:] != ways[:-1]).sum())

    def corners(self):
        """The poses where one arc ends and the next begins, with the start and the end."""
        out = [np.asarray(self.start, float)]
        for curvature, length in self.arcs:
            out.append(move(out[-1], curvature, length))
        return np.array(out)

    def poses(self, every=0.1):
        """Poses along the route, no more than `every` metres apart, ends of arcs included."""
        here, out = np.asarray(self.start, float), [np.asarray(self.start, float)[None]]
        for curvature, length in self.arcs:
            n = max(1, math.ceil(abs(length) / every - 1e-9))
            out.append(move(here, curvature, length * np.arange(1, n + 1) / n))
            here = out[-1][-1]
        return np.concatenate(out)
