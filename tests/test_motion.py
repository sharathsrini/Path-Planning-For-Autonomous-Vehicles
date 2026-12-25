"""Motion formulas against closed forms, a general ODE solver and a rope model."""
import math
import random

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from Sharath.tow_train import Train, check, core, route_states
from Sharath.tow_train.train import HITCHES, TRAILERS, steady_radii, tightest_steady_radius

COUNTS = range(1, 6)


def random_state(train, rng):
    heads = [rng.uniform(-3, 3)]
    for _ in range(train.count):
        heads.append(heads[-1] + rng.uniform(-1.2, 1.2))
    return np.array([rng.uniform(-5, 5), rng.uniform(-5, 5)] + heads)


def rates(train, state, curvature, slip=None):
    out = np.zeros(train.count + 1)
    slip = np.zeros(train.count + 1) if slip is None else slip
    core.joint_rates(np.array(state[2:]), train.count, curvature, train.a, train.L, slip, out)
    return out


def axle_velocity(train, state, curvature, slip, h=1e-5):
    """Velocity of every axle, by differencing positions either side of `state`."""
    k = np.zeros((5, train.count + 1))
    ahead, behind = state.copy(), state.copy()
    core.advance(ahead, train.count, curvature, h, train.a, train.L, slip, k)
    core.advance(behind, train.count, curvature, -h, train.a, train.L, slip, k)
    return (train.axles(ahead) - train.axles(behind)) / (2 * h)


def test_steady_circle_radii_from_the_brief():
    got = steady_radii(4.0, (0.6, 0.4, 0.4), (1.5, 1.6, 1.4))
    assert got == pytest.approx([4.0, 3.756, 3.422, 3.148], abs=5e-4)


@pytest.mark.parametrize("count", COUNTS)
def test_train_settles_on_the_closed_form_circle(count):
    train = Train.standard(count)
    states = route_states(train, train.straight(0, 0, 0), [[1 / 4.0, 120.0]])
    centre = np.array([0.0, 4.0])
    radii = np.linalg.norm(train.axles(states[-1]) - centre, axis=1)
    assert radii == pytest.approx(steady_radii(4.0, HITCHES[:count], TRAILERS[:count]), abs=1e-6)


@pytest.mark.parametrize("count", COUNTS)
def test_tightest_steady_radius_is_the_edge(count):
    r = tightest_steady_radius(HITCHES[:count], TRAILERS[:count])
    assert None not in steady_radii(r + 1e-6, HITCHES[:count], TRAILERS[:count])
    assert None in steady_radii(r - 1e-6, HITCHES[:count], TRAILERS[:count])
    # A slightly wider circle settles; a slightly tighter one keeps folding.
    train = Train.standard(count)
    for radius, settles in ((r * 1.05, True), (r * 0.95, False)):
        end = route_states(train, train.straight(0, 0, 0), [[1 / radius, 150.0]])[-1]
        turn = rates(train, end, 1 / radius)
        assert bool(np.allclose(turn, 1 / radius, atol=1e-4)) == settles


@pytest.mark.parametrize("count", COUNTS)
def test_no_axle_slides_sideways_on_random_drives(count):
    rng = random.Random(count)
    train = Train.standard(count)
    zero = np.zeros(count + 1)
    worst = 0.0
    for _ in range(40):
        state = random_state(train, rng)
        for _ in range(10):
            curvature = rng.uniform(-train.curvature_max, train.curvature_max)
            v = axle_velocity(train, state, curvature, zero)
            side = -np.sin(state[2:]) * v[:, 0] + np.cos(state[2:]) * v[:, 1]
            worst = max(worst, float(np.abs(side).max()))
            state = route_states(train, state, [[curvature, rng.uniform(0.1, 1.0)]])[-1]
    assert worst < 1e-6  # m/s at 1 m/s


@pytest.mark.parametrize("count", COUNTS)
def test_slip_moves_each_axle_out_of_the_turn_by_the_stated_amount(count):
    rng = random.Random(100 + count)
    train = Train.standard(count)
    for _ in range(50):
        state = random_state(train, rng)
        slip = np.array([rng.uniform(-0.15, 0.15) for _ in range(count + 1)])
        curvature = rng.uniform(-train.curvature_max, train.curvature_max)
        v = axle_velocity(train, state, curvature, slip)
        side = -np.sin(state[2:]) * v[:, 0] + np.cos(state[2:]) * v[:, 1]
        assert side == pytest.approx(-slip * rates(train, state, curvature, slip), abs=1e-6)


@pytest.mark.parametrize("count", COUNTS)
def test_drive_matches_a_general_ode_solver(count):
    rng = random.Random(200 + count)
    train = Train.standard(count)
    start = random_state(train, rng)
    route = [[rng.uniform(-0.6, 0.6), rng.uniform(0.5, 2.0)] for _ in range(6)]
    state = start
    for curvature, length in route:
        def f(_, y, c=curvature):
            return np.concatenate([[math.cos(y[2]), math.sin(y[2])], rates(train, y, c)])
        state = solve_ivp(f, (0, length), state, rtol=1e-11, atol=1e-12).y[:, -1]
    assert route_states(train, start, route)[-1] == pytest.approx(state, abs=2e-5)


@pytest.mark.parametrize("count", COUNTS)
def test_drive_matches_a_train_pulled_by_ropes(count):
    """check.drag() has no turn-rate formula in it at all."""
    train = Train.standard(count)
    start = train.straight(1.0, 2.0, 0.4)
    route = [[0.6, 2.0], [-0.5, 3.0], [0.0, 2.0], [0.69, 1.5]]
    ours = train.axles(route_states(train, start, route)[-1])
    errors = []
    for ds in (0.004, 0.002):
        for _, points, _ in check.drag(train, start, route, ds):
            pass
        errors.append(np.abs(np.array(points) - ours).max())
    assert errors[1] < 2e-3
    assert errors[1] < 0.6 * errors[0]  # and it closes in as the steps shrink
