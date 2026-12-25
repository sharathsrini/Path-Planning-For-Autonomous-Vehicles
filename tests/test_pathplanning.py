"""Every planner against an answer worked out some other way."""
import math

import numpy as np
import pytest
from scipy.integrate import solve_ivp
from scipy.interpolate import CubicSpline
from shapely import box
from shapely.geometry import Polygon

from pathplanning import (
    Car, HybridAStar, LaneState, PurePursuit, Route, RRTStar, Spline, World, dubins, dubins_lengths, follow,
    plan_lane_change,
)
from pathplanning.lanes import acceptable, candidates, road_to_world, smoothest
from pathplanning.vehicle import move, turn_to

CAR = Car()


def touches(car, world, poses):
    """Collision check that shares nothing with World.free: polygons from shapely."""
    left, bottom, right, top = world.fence
    solid = [box(*b) for b in world.boxes]
    for pose in poses:
        body = Polygon(car.corners(pose))
        if not box(left, bottom, right, top).buffer(1e-9).contains(body):
            return True
        if any(body.intersection(b).area > 1e-9 for b in solid):
            return True
    return False


def clutter(seed, n=12):
    rng = np.random.default_rng(seed)
    at, size = rng.uniform(4, 36, (n, 2)), rng.uniform(1, 5, (n, 2))
    boxes = np.hstack([at - size / 2, at + size / 2])
    keep = [b for b in boxes if not (b[0] < 9 and b[1] < 8) and not (b[2] > 30 and b[3] > 30)]
    return World((0, 0, 40, 40), keep)


# ------------------------------------------------------------------ vehicle

def test_move_matches_the_equations_of_motion():
    rng = np.random.default_rng(1)
    for _ in range(50):
        pose, k, d = rng.uniform(-3, 3, 3), rng.uniform(-0.4, 0.4), rng.uniform(-9, 9)
        run = solve_ivp(lambda _, p: [math.cos(p[2]), math.sin(p[2]), k], (0, d), pose, rtol=1e-10, atol=1e-10)
        np.testing.assert_allclose(move(pose, k, d), run.y[:, -1], atol=1e-7)


def test_collision_check_matches_polygons():
    rng = np.random.default_rng(2)
    agree = 0
    for seed in range(20):
        world = clutter(seed)
        poses = np.column_stack([rng.uniform(-2, 42, (100, 2)), rng.uniform(-9, 9, 100)])
        for pose, free in zip(poses, world.free(CAR, poses)):
            assert free != touches(CAR, world, [pose]), (seed, pose)
            agree += free
    assert 200 < agree < 1800  # both answers were tested


def test_swept_check_misses_nothing_between_poses():
    """Post corners placed so that the car only clips them between two of its poses."""
    rng = np.random.default_rng(7)
    seen = {True: 0, False: 0}
    for _ in range(400):
        route = Route((0, 0, 0), [(rng.uniform(-0.25, 0.25), rng.choice([-1, 1]) * rng.uniform(1, 5))])
        body = np.array([CAR.corners(p) for p in route.poses(0.005)])
        x, y = body[rng.integers(len(body)), rng.integers(4)] + rng.normal(0, 0.05, 2)
        world = World((-20, -20, 20, 20), [(x, y, x + 0.01, y + 0.01)])
        free = world.free_route(CAR, route)
        hit = touches(CAR, world, route.poses(0.005))
        assert not (free and hit)
        if not free and not hit:  # too careful, but only by a hair
            near = min(Polygon(c).distance(box(*world.boxes[0])) for c in body)
            assert near < 0.03
        seen[free] += 1
    assert min(seen.values()) > 50


# ------------------------------------------------------------------- dubins

def brute_dubins(start, goal, r):
    """Tries every first turn in small steps and keeps the ones that line up with the goal."""
    best = math.inf
    turns = np.linspace(0, 2 * np.pi, 2001)

    def refine(gap):
        """Every turn at which the gap changes sign, by halving all the brackets at once."""
        sign = np.sign(gap(turns))
        i = np.flatnonzero(sign[1:] != sign[:-1])
        a, b = turns[i], turns[i + 1]
        for _ in range(45):
            m = (a + b) / 2
            same = np.sign(gap(m)) == sign[i]
            a, b = np.where(same, m, a), np.where(same, b, m)
        return (a + b) / 2

    for first in (1, -1):
        for last in (1, -1):
            def after(turn, first=first):
                return move(np.asarray(start, float), first / r, r * np.asarray(turn))

            def rest(turn, last=last):
                """What is left between the end of the first turn and the start of the last."""
                p = after(turn)
                end = np.mod(last * (goal[2] - p[..., 2]), 2 * np.pi)
                q = move(np.asarray(goal, float), last / r, -r * end)
                return p, q, end

            def sideways(turn):
                p, q, _ = rest(turn)
                return -(q[..., 0] - p[..., 0]) * np.sin(p[..., 2]) + (q[..., 1] - p[..., 1]) * np.cos(p[..., 2])

            def third(turn):
                """Distance between the middle and last circles, less two radii."""
                p = after(turn)
                mid = p[..., :2] - first * r * np.stack([-np.sin(p[..., 2]), np.cos(p[..., 2])], -1)
                end = np.asarray(goal[:2]) + last * r * np.array([-math.sin(goal[2]), math.cos(goal[2])])
                return np.hypot(*np.moveaxis(mid - end, -1, 0)) - 2 * r

            for turn in refine(sideways):
                p, q, end = rest(turn)
                straight = (q[0] - p[0]) * math.cos(p[2]) + (q[1] - p[1]) * math.sin(p[2])
                if straight > -1e-9 and abs(sideways(turn)) < 1e-6:
                    best = min(best, r * (turn + end) + straight)
            if first == last:
                for turn in refine(third):
                    p = after(turn)
                    mid = p[:2] - first * r * np.array([-math.sin(p[2]), math.cos(p[2])])
                    end = np.asarray(goal[:2]) + last * r * np.array([-math.sin(goal[2]), math.cos(goal[2])])
                    touch = math.atan2(*(end - mid)[::-1])
                    heading = touch - first * math.pi / 2
                    middle = (-first * (heading - p[2])) % (2 * math.pi)
                    final = (last * (goal[2] - heading)) % (2 * math.pi)
                    best = min(best, r * (turn + middle + final))
    return best


def test_dubins_is_the_shortest_of_all_six_kinds():
    rng = np.random.default_rng(3)
    kinds = set()
    for _ in range(1000):
        size = rng.choice([3, 10, 30])
        start, goal = (np.append(rng.uniform(-size, size, 2), rng.uniform(-np.pi, np.pi)) for _ in range(2))
        route = dubins(start, goal, 4.0)
        end = route.poses()[-1]
        np.testing.assert_allclose(end[:2], goal[:2], atol=1e-6)
        assert abs(turn_to(end[2] - goal[2])) < 1e-6
        assert abs(route.arcs[:, 0]).max() <= 0.25 + 1e-12
        assert (route.arcs[:, 1] > 0).all()
        assert route.length == pytest.approx(brute_dubins(start, goal, 4.0), abs=2e-4)
        kinds.add(tuple(np.sign(route.arcs[:, 0])))
    assert len({k for k in kinds if len(k) == 3}) == 6


def test_dubins_lengths_takes_many_poses():
    rng = np.random.default_rng(4)
    many = np.column_stack([rng.uniform(-20, 20, (50, 2)), rng.uniform(-3, 3, 50)])
    np.testing.assert_allclose(dubins_lengths(many, many[0], 3.0), [dubins(p, many[0], 3.0).length for p in many])
    np.testing.assert_allclose(dubins_lengths(many[0], many, 3.0), [dubins(many[0], p, 3.0).length for p in many])
    assert dubins((1, 2, 0.5), (1, 2, 0.5), 3.0).length == 0


# ----------------------------------------------------------------- planners

def drives_there(route, car, world, start, goal):
    poses = route.poses(0.02)
    np.testing.assert_allclose(poses[0], start)
    np.testing.assert_allclose(poses[-1][:2], goal[:2], atol=1e-6)
    assert abs(turn_to(poses[-1][2] - goal[2])) < 1e-6
    assert abs(route.arcs[:, 0]).max() <= 1 / car.tightest + 1e-9
    assert not touches(car, world, poses)


@pytest.mark.parametrize("seed", range(12))
def test_hybrid_astar_on_cluttered_maps(seed):
    world, start, goal = clutter(seed), (3, 3, 0.7), (35, 35, 0.7)
    route = HybridAStar().plan(CAR, world, start, goal)
    drives_there(route, CAR, world, start, goal)


def test_hybrid_astar_backs_into_a_bay():
    # A bay 2.6 m wide between two parked cars, entered in reverse from a 6 m lane.
    world = World((0, 0, 24, 11.5), [(0, 6, 10.7, 11.5), (13.3, 6, 24, 11.5)])
    start, goal = (4, 3, 0), (12, 10.4, -math.pi / 2)
    planner = HybridAStar()
    route = planner.plan(CAR, world, start, goal)
    assert planner.outcome == "found"
    drives_there(route, CAR, world, start, goal)
    assert route.arcs[-1, 1] < 0 and route.reversals >= 1


def test_hybrid_astar_says_no():
    wall = World((0, 0, 30, 20), [(14, 0, 16, 20)])
    planner = HybridAStar()
    assert planner.plan(CAR, wall, (5, 10, 0), (25, 10, 0)) is None and planner.outcome == "no route"
    narrow = World((0, 0, 30, 20), [(14, 0, 16, 9.2), (14, 10.8, 16, 20)])  # 1.6 m gap, 1.8 m car
    assert planner.plan(CAR, narrow, (5, 10, 0), (25, 10, 0)) is None
    assert planner.plan(CAR, wall, (15, 10, 0), (25, 10, 0)) is None and planner.outcome == "blocked"


def test_hybrid_astar_in_the_open_is_nearly_shortest():
    rng = np.random.default_rng(5)
    for _ in range(20):
        start, goal = (np.append(rng.uniform(8, 32, 2), rng.uniform(-3, 3)) for _ in range(2))
        route = HybridAStar().plan(CAR, World((-20, -20, 60, 60)), start, goal)
        assert route.length <= dubins(start, goal, CAR.tightest).length + 1e-6


@pytest.mark.parametrize("seed", range(4))
def test_rrt_star_drives_there_and_improves(seed):
    world, start, goal = clutter(seed), (3, 3, 0.7), (35, 35, 0.7)
    few = RRTStar(samples=250).plan(CAR, world, start, goal, seed)
    many = RRTStar(samples=900).plan(CAR, world, start, goal, seed)
    drives_there(many, CAR, world, start, goal)
    assert (many.arcs[:, 1] > 0).all()
    assert few is None or many.length <= few.length + 1e-9  # the first 250 samples are the same


def test_rrt_star_keeps_its_costs_straight():
    """The length it promises must be the length of the route it returns, after all rewiring."""
    planner = RRTStar(samples=600)
    seen = {}
    carry = RRTStar._carry
    planner._carry = lambda j, change, cost, children: (seen.update(n=seen.get("n", 0) + 1), carry(j, change, cost, children))
    route = planner.plan(CAR, World((0, 0, 40, 40)), (3, 3, 0.7), (35, 35, 0.7), 0)
    assert seen["n"] > 5
    assert route.length <= 1.15 * dubins((3, 3, 0.7), (35, 35, 0.7), CAR.tightest).length


# ------------------------------------------------------------------- spline

def test_spline_matches_scipy():
    rng = np.random.default_rng(6)
    for n in (2, 3, 9):
        points = np.cumsum(rng.uniform(0.5, 4, (n, 2)), axis=0)
        ours = Spline(points)
        theirs = CubicSpline(ours.knots, points, bc_type="natural")
        s = np.linspace(0, ours.length, 200)
        np.testing.assert_allclose(ours(s), theirs(s), atol=1e-9)
        np.testing.assert_allclose(ours.velocity(s), theirs(s, 1), atol=1e-9)
        np.testing.assert_allclose(ours.bend(s), theirs(s, 2), atol=1e-9)


def test_spline_curvature_on_a_circle():
    angle = np.linspace(0, np.pi, 40)
    curve = Spline(20 * np.column_stack([np.cos(angle), np.sin(angle)]))
    middle = np.linspace(0.2, 0.8, 50) * curve.length
    np.testing.assert_allclose(curve.curvature(middle), 1 / 20, rtol=0.01)


# -------------------------------------------------------------------- lanes

ROAD = Spline([(0, 0), (20, 3), (45, 2), (70, 12), (95, 25)])


def test_smoothest_move_hits_its_ends_and_nothing_is_smoother():
    start, end, T = (1.0, 2.0, -0.5), (4.0, 0.3, 0.2), 3.0
    curve = np.polynomial.Polynomial(smoothest(start, end, T))
    np.testing.assert_allclose([curve.deriv(k)(0) if k else curve(0) for k in range(3)], start, atol=1e-9)
    np.testing.assert_allclose([curve.deriv(k)(T) if k else curve(T) for k in range(3)], end, atol=1e-9)
    t = np.linspace(0, T, 4001)

    def jerk(c):
        return np.trapezoid(c.deriv(3)(t) ** 2, t)

    # t^3 (T-t)^3 changes nothing at the ends, so adding any of it must cost more.
    bump = np.polynomial.Polynomial([0, 0, 0, 1]) * np.polynomial.Polynomial([T, -1]) ** 3
    for size in (-0.1, -0.01, 0.01, 0.1):
        assert jerk(curve + size * bump) > jerk(curve)


def test_road_to_world_matches_numerical_derivatives():
    t = np.linspace(0, 4, 40_001)
    s = np.polynomial.Polynomial([5, 9, 0.6, -0.1])
    d = np.polynomial.Polynomial([-1, 0.4, 0.5, -0.12])
    parts = [[p.deriv(k)(t) if k else p(t) for k in range(3)] for p in (s, d)]
    poses, speed, acceleration, curvature = road_to_world(ROAD, *parts)
    v = np.gradient(poses[:, :2], t, axis=0)
    # The road's curvature has a corner at each waypoint, so its slope jumps there.
    inner = abs(parts[0][0][:, None] - ROAD.knots).min(axis=1) > 0.01
    np.testing.assert_allclose(speed[inner], np.hypot(*v.T)[inner], rtol=1e-5)
    np.testing.assert_allclose(turn_to(poses[:, 2] - np.arctan2(v[:, 1], v[:, 0]))[inner], 0, atol=1e-5)
    np.testing.assert_allclose(acceleration[inner], np.gradient(speed, t)[inner], atol=1e-3)
    np.testing.assert_allclose(curvature[inner], (np.gradient(np.unwrap(poses[:, 2]), t) / speed)[inner], atol=1e-4)


def test_lane_change_goes_round_and_picks_the_cheapest_that_works():
    world = World((-5, -20, 110, 50), [(38, 1, 42, 3)])
    now, offsets = LaneState(s=5, speed=8), (0, 3.5, -3.5)
    path = plan_lane_change(ROAD, CAR, world, now, offsets)
    assert path is not None and path.offset != 0
    assert not touches(CAR, world, path.poses)
    works = [p for p in candidates(ROAD, now, offsets, (2, 3, 4, 5), (8.0,)) if acceptable(p, CAR, world)]
    assert path.cost == min(p.cost for p in works)
    assert plan_lane_change(ROAD, CAR, World(world.fence), now, offsets).offset == 0
    # A two-second manoeuvre must still see what lies three seconds beyond its end.
    assert plan_lane_change(ROAD, CAR, world, now, (0,)) is None


# ------------------------------------------------------------------- follow

def test_pursuit_settles_on_a_circle_at_the_exact_angle():
    turn = np.linspace(0, 6 * np.pi, 6000)
    path = np.column_stack([15 * np.sin(turn), 15 - 15 * np.cos(turn), turn])
    poses, off = follow(CAR, path, 4.0, PurePursuit(4.0, 0.0), lag=0, limit=60)
    assert off[len(off) // 2 :].max() < 0.01
    wheel, _ = PurePursuit(4.0, 0.0).steer(CAR, path[0], 4.0, path, 0)
    assert wheel == pytest.approx(math.atan(CAR.wheelbase / 15), abs=2e-3)


def test_pursuit_comes_back_to_the_path():
    path = np.column_stack([np.arange(0, 80, 0.1), np.zeros(800), np.zeros(800)])
    _, off = follow(CAR, path, 5.0, start=(0, 2, 0))
    assert off[0] == pytest.approx(2) and off[-1] < 0.02


def test_route_counts_reversals():
    route = Route((0, 0, 0), [(0, 2), (0.1, 3), (0, -1), (0, 4)])
    assert route.reversals == 2 and route.length == 10
