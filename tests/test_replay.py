"""Replaying a route with surprises."""
import numpy as np
import pytest

from Sharath.tow_train import Train, check, plan, route_states
from Sharath.tow_train.replay import follow, longer_trailer, random_slip
from Sharath.tow_train.worlds import corner

COUNTS = range(1, 6)
WIDE = {1: 2.2, 2: 2.6, 3: 2.8, 4: 3.2, 5: 3.4}


@pytest.fixture(scope="module", params=COUNTS)
def solved(request):
    train = Train.standard(request.param)
    world = corner(train, WIDE[request.param])
    return train, world, plan(train, world)


def test_no_surprise_means_no_drift(solved):
    train, world, p = solved
    gap, drift, bent = follow(train, world.start, p.route, world.boxes)
    assert drift < 1e-9 and not bent
    assert gap == pytest.approx(check.audit(train, world, p.route, every=0.002, ds=0.001)["gap"], abs=2e-3)


def test_steering_feedback_limits_the_drift(solved):
    train, world, p = solved
    slip = random_slip(train, 5, 0.10)
    slip[0] = 0.10 / train.curvature_max
    _, drift, _ = follow(train, world.start, p.route, world.boxes, slip)
    loose = np.linalg.norm(route_states(train, world.start, p.route, 0.02, slip)[-1][:2]
                           - route_states(train, world.start, p.route, 0.02)[-1][:2])
    assert 0 < drift < 0.2
    assert drift < loose


def test_slip_is_between_zero_and_the_stated_share():
    train = Train.standard(4)
    draws = np.array([random_slip(train, s, 0.05) for s in range(500)]) * train.curvature_max
    assert draws.min() >= 0 and draws.max() <= 0.05
    assert draws.mean() == pytest.approx(0.025, abs=0.002)


def test_longer_trailer_changes_only_that_trailer():
    train = Train.standard(3)
    other = longer_trailer(train, 1, 1.1)
    assert other.trailers == pytest.approx((1.5, 1.76, 1.4))
    assert other.hitches == train.hitches
    assert other.rects[3][2] == pytest.approx(1.76 - 0.5)  # the box grows with it
