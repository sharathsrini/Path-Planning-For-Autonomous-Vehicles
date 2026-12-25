"""The search: its parts, its routes, and how it says no."""
import heapq
import math
import random
import time

import numpy as np
import pytest

from shapely.geometry import Point, box
from shapely.ops import unary_union
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from Sharath.tow_train import Train, World, check, core, plan, route_states
from Sharath.tow_train.worlds import (DOCK_BAY, corner, dock, narrowest_corner, random_floor, walls)

COUNTS = range(1, 6)
WIDE = {1: 2.2, 2: 2.6, 3: 2.8, 4: 3.2, 5: 3.4}  # corner widths with a little room


def test_heap_pops_in_order():
    rng = random.Random(1)
    hf, hi, size, ref = np.zeros(500), np.zeros(500, dtype=np.int64), 0, []
    for i in range(3000):
        if ref and (rng.random() < 0.45 or size > 480):
            f, idx = heapq.heappop(ref)
            assert (hf[0], hi[0]) == (f, idx)
            size = core.heap_pop(hf, hi, size)
        else:
            f = rng.randrange(20) / 4  # many ties, on purpose
            heapq.heappush(ref, (f, i))
            size = core.heap_push(hf, hi, size, f, i)


def test_distance_field_matches_scipy():
    rng = random.Random(2)
    for _ in range(5):
        boxes = walls(0, 0, 8, 6) + [[x, y, x + rng.uniform(0.5, 2), y + rng.uniform(0.5, 2)]
                                     for x, y in [(rng.uniform(0, 7), rng.uniform(1.5, 5)) for _ in range(4)]]
        nx, ny = 32, 24
        got = core.distance_field(np.array(boxes), np.array([0.0, 0, 8, 6]), 4.0, 0.7, 0.4, nx, ny)
        solid = unary_union([box(*b) for b in boxes])
        toll = np.full(nx * ny, -1.0)
        for j in range(ny):
            for i in range(nx):
                d = solid.distance(Point((i + .5) * .25, (j + .5) * .25))
                if d > 0 and d >= 0.4 - 0.71 * 0.25:
                    toll[j * nx + i] = 1 + core.SWING_COST * max(0.0, 1 - d / core.SWING)
        rows, cols, cost = [], [], []
        goal = 2 * nx + 16
        for e in range(nx * ny):
            for dj in (-1, 0, 1):
                for di in (-1, 0, 1):
                    i, j = e % nx + di, e // nx + dj
                    if (di or dj) and 0 <= i < nx and 0 <= j < ny and toll[j * nx + i] > 0:
                        rows.append(e)
                        cols.append(j * nx + i)
                        cost.append(0.25 * math.hypot(di, dj) * toll[j * nx + i])
        want = dijkstra(csr_matrix((cost, (rows, cols)), shape=(nx * ny,) * 2), indices=goal)
        got = np.where(got > 1e17, np.inf, got)
        assert got == pytest.approx(want, abs=1e-9)


def verify(train, world, p):
    """A found route, judged by code the planner does not use."""
    second = check.audit(train, world, p.route, every=0.004, ds=0.002)
    assert second["gap"] > 0.035      # planned for 4 cm; the rope model is out by up to 2 mm
    assert second["self_gap"] > 0.035
    goal = np.array(world.goal)
    along, across, truck, rest = world.tolerance
    d = second["axles"][0] - goal[:2]
    c, s = math.cos(goal[2]), math.sin(goal[2])
    assert abs(d @ [c, s]) < along + 0.01 and abs(d @ [-s, c]) < across + 0.01
    off = np.abs(np.angle(np.exp(1j * (second["headings"] - goal[2]))))
    assert off[0] < truck + 0.01 and (off[1:] < rest + 0.01).all()
    # Forwards only, and never tighter than the steering allows.
    assert (p.route[:, 1] >= 0).all()
    assert np.abs(p.route[:, 0]).max() <= train.curvature_max + 1e-12


@pytest.mark.parametrize("count", COUNTS)
def test_corner_route_passes_the_second_checker(count):
    train = Train.standard(count)
    world = corner(train, WIDE[count])
    p = plan(train, world)
    assert p.found
    verify(train, world, p)


@pytest.mark.parametrize("count", COUNTS)
def test_random_floor_routes_pass_the_second_checker(count):
    train = Train.standard(count)
    solved = 0
    for seed in range(1000, 1004):
        world = random_floor(seed, WIDE[count], train)
        p = plan(train, world)
        if p.found:
            solved += 1
            verify(train, world, p)
    assert solved >= 3


@pytest.mark.parametrize("count", (1, 2, 3))
def test_dock_route_ends_inside_the_bay(count):
    train = Train.standard(count)
    world = dock(train)
    p = plan(train, world)
    assert p.found
    verify(train, world, p)
    end = route_states(train, world.start, p.route)[-1]
    units = [np.array([math.cos(t), math.sin(t)]) for t in end[2:]]
    for _, body in check.bodies(train, list(train.axles(end)), units):
        assert box(*DOCK_BAY).contains(body)


def test_steering_changes_by_at_most_20_degrees_a_step():
    train = Train.standard(3)
    p = plan(train, corner(train, 2.6))
    steps = [r for r in p.route if abs(r[1] - core.NORMAL[0]) < 1e-9]
    angles = np.degrees(np.arctan(np.array(steps)[:, 0] * train.wheelbase))
    assert len(steps) > 5
    assert np.abs(np.diff(np.concatenate([[0], angles]))).max() <= 20 + 1e-6


@pytest.mark.parametrize("count", COUNTS)
def test_a_blocked_aisle_says_no_route_quickly(count):
    train = Train.standard(count)
    world = corner(train, 3.0)
    x = world.bounds[2] - 4.0
    blocked = World(np.vstack([world.boxes, [x, world.bounds[3] - 3.0, x + 0.2, world.bounds[3]]]),
                    world.bounds, world.start, world.goal)
    t = time.perf_counter()
    p = plan(train, blocked)
    assert p.status == "no route" and len(p.route) == 0
    assert time.perf_counter() - t < 5


@pytest.mark.parametrize("count", COUNTS)
def test_step_limit_says_gave_up(count):
    train = Train.standard(count)
    p = plan(train, corner(train, 1.9 if count < 3 else 2.2), max_expand=40)
    assert p.status == "gave up"
    assert p.expanded <= 80  # two passes


def test_starting_in_a_rack_says_so():
    train = Train.standard(2)
    world = corner(train, 0.85)
    assert plan(train, world).status == "bad start"


@pytest.mark.parametrize("count", COUNTS)
def test_narrowest_corner_against_plain_geometry(count):
    """One arc between two straights needs no search. The planner keeps 4 cm on each
    side and works on a grid, so it needs more room than that, but not much more."""
    train = Train.standard(count)
    arc = check.one_arc_corner(train, (1.8, 2.2))
    ours = narrowest_corner(train, plan)
    assert arc < ours < arc + 2 * 0.04 + 0.30


@pytest.mark.parametrize("count", (1, 2, 3))
def test_narrowest_corner_agrees_with_trying_every_width(count):
    train = Train.standard(count)
    got = narrowest_corner(train, plan)
    works = {c: plan(train, corner(train, c * 0.05)).found for c in range(36, 66)}
    assert got == round(0.05 * min(c for c in works if all(works[d] for d in works if d >= c)), 2)


@pytest.mark.parametrize("count", COUNTS)
def test_same_floor_for_every_train(count):
    """A seed fixes the racks and the job, whatever is being pulled."""
    a = random_floor(7, 3.0, Train.standard(count))
    b = random_floor(7, 3.0, Train.standard(1))
    assert np.allclose(a.boxes[4:8], b.boxes[4:8])  # the four racks
    assert a.goal[1:] == b.goal[1:]
    assert a.start[:3] == pytest.approx(b.start[:3])
