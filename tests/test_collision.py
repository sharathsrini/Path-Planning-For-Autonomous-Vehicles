"""Collision and distance formulas against shapely."""
import math
import random

import numpy as np
import pytest
from shapely.geometry import Polygon, box

from Sharath.tow_train import Train, check, core

COUNTS = range(1, 6)


def polygon(cx, cy, angle, hl, hw):
    c, s = math.cos(angle), math.sin(angle)
    return Polygon([(cx + u * c - v * s, cy + u * s + v * c)
                    for u, v in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))])


def random_box(rng, reach):
    x, y = rng.uniform(-reach, reach), rng.uniform(-reach, reach)
    return [x, y, x + rng.uniform(0.1, 3), y + rng.uniform(0.1, 3)]


def test_rect_against_box():
    rng = random.Random(1)
    seen = set()
    for _ in range(4000):
        r = (rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-4, 4),
             rng.uniform(0.05, 2), rng.uniform(0.05, 1))
        b = random_box(rng, 3)
        want = polygon(*r).intersection(box(*b)).area
        if 0 < want < 1e-9:
            continue
        got = core.rect_hits_box(r[0], r[1], math.cos(r[2]), math.sin(r[2]), r[3], r[4],
                                 np.array(b))
        assert got == (want > 0)
        seen.add(got)
    assert seen == {True, False}


def test_rect_against_rect():
    rng = random.Random(2)
    seen = set()
    for _ in range(4000):
        a, b = [(rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-4, 4),
                 rng.uniform(0.05, 2), rng.uniform(0.05, 1)) for _ in range(2)]
        want = polygon(*a).intersection(polygon(*b)).area
        if 0 < want < 1e-9:
            continue
        flat = [v for r in (a, b) for v in (r[0], r[1], math.cos(r[2]), math.sin(r[2]), r[3], r[4])]
        got = core.rects_overlap(*flat)
        assert got == (want > 0)
        seen.add(got)
    assert seen == {True, False}


def curled(train, rng, bend):
    heads = [rng.uniform(-3, 3)]
    for _ in range(train.count):
        heads.append(heads[-1] + rng.uniform(-bend, bend))
    return np.array([rng.uniform(-2, 2), rng.uniform(-2, 2)] + heads)


def shapes(train, state):
    units = [np.array([math.cos(t), math.sin(t)]) for t in state[2:]]
    return check.bodies(train, list(train.axles(state)), units)


@pytest.mark.parametrize("count", COUNTS)
def test_whole_train_hit_and_gap(count):
    """first_hit() and closest_gap() against polygons, racks near and far."""
    rng = random.Random(10 + count)
    train = Train.standard(count)
    ax, ws = np.zeros((count + 1, 2)), np.zeros((len(train.rects), 6))
    hits = 0
    for _ in range(400):
        state = curled(train, rng, 0.4)
        racks = [random_box(rng, 12) for _ in range(6)]
        solid = [box(*b) for b in racks]
        bodies = shapes(train, state)
        want = min(p.distance(q) for _, p in bodies for q in solid)
        gap = core.closest_gap(state, count, train.a, train.L, train.rects, np.array(racks), ax)
        assert gap == pytest.approx(want, abs=1e-9)
        hit = core.first_hit(state, count, train.a, train.L, train.rects, np.array(racks), 0.0, ax, ws)
        assert (hit >= 0) == (want == 0)
        if hit >= 0:
            hits += 1
            assert any(o == hit and p.intersects(q) for o, p in bodies for q in solid)
    assert 20 < hits < 380


@pytest.mark.parametrize("count", COUNTS)
def test_every_body_is_checked(count):
    """A 1 cm post in the middle of each body in turn, drawbars included.

    Random racks are big and a drawbar is thin, so the test above can miss one.
    """
    rng = random.Random(30 + count)
    train = Train.standard(count)
    ax, ws = np.zeros((count + 1, 2)), np.zeros((len(train.rects), 6))
    for _ in range(50):
        state = curled(train, rng, 0.4)
        for k, (owner, body) in enumerate(shapes(train, state)):
            x, y = body.centroid.coords[0]
            post = np.array([[x - 0.005, y - 0.005, x + 0.005, y + 0.005]])
            assert core.first_hit(state, count, train.a, train.L, train.rects, post, 0.0, ax, ws) >= 0, k
            assert core.closest_gap(state, count, train.a, train.L, train.rects, post, ax) == 0.0
            assert body.intersects(box(*post[0])) and owner <= count


@pytest.mark.parametrize("count", range(2, 6))
def test_a_train_that_runs_into_itself(count):
    rng = random.Random(20 + count)
    train = Train.standard(count)
    ax, ws = np.zeros((count + 1, 2)), np.zeros((len(train.rects), 6))
    far = np.array([[90.0, 90.0, 91.0, 91.0]])
    hits = 0
    for _ in range(3000):
        state = train.straight(0, 0, rng.uniform(-3, 3))
        sign = rng.choice((-1, 1))
        for i in range(count):
            state[3 + i] = state[2 + i] + sign * rng.uniform(0.6, train.joint_max)
        bodies = shapes(train, state)
        want = max(p.intersection(q).area for a, p in bodies for b, q in bodies if b - a >= 2)
        if 0 < want < 1e-9:
            continue
        got = core.first_hit(state, count, train.a, train.L, train.rects, far, 0.0, ax, ws) >= 0
        assert got == (want > 0)
        hits += got
    # With three or fewer trailers the hitches lock before the tail reaches the truck.
    assert (hits > 0) == (count > 3)


@pytest.mark.parametrize("hitch", [0.3, 0.4, 0.6, 0.8, 1.0, 1.2])
@pytest.mark.parametrize("trailer", [1.0, 1.5, 2.5])
def test_neighbours_never_touch_inside_the_joint_limit(hitch, trailer):
    """The planner skips neighbours, so the joint limit has to keep them apart."""
    train = Train.uniform(2, trailer, hitch)
    boxes = [(int(r[0]), i) for i, r in enumerate(train.rects) if r[3] > 0.1]
    for bend in np.linspace(-train.joint_max, train.joint_max, 61):
        state = np.array([0, 0, 0, bend, bend + bend], dtype=float)
        bodies = shapes(train, state)
        for (o, i), (p, j) in zip(boxes, boxes[1:]):
            assert p == o + 1
            assert bodies[i][1].distance(bodies[j][1]) > 0
