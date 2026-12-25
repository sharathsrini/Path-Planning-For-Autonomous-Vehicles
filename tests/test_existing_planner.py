"""The tow-train planner is the one in local_planner.py with trailers added.

These tests load that script and check the parts both share.
"""
import contextlib
import io
import math
import runpy
import sys
from pathlib import Path

import matplotlib
import numpy as np
import pytest

from Sharath.tow_train import Train, core, route_states

matplotlib.use("Agg")


@pytest.fixture(scope="module")
def old():
    """Loads the 2018 script on current NumPy, the way ci/run_planner.py does."""
    had = "int" in np.__dict__
    real = np.set_printoptions
    np.int = int
    np.set_printoptions = lambda *a, **k: None
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            return runpy.run_path(str(Path(__file__).resolve().parents[1] / "Sharath" / "local_planner.py"))
    finally:
        np.set_printoptions = real
        if not had:
            del np.int


def test_same_step_length(old):
    assert core.NORMAL[0] == pytest.approx(old["SPEED"] * 0.1)  # search() steps 0.1 s


def test_steering_fan_is_a_subset_with_the_same_reach(old):
    for notch in range(-4, 5):
        now = notch * core.STEER_NOTCH
        theirs = old["delta_t"](now, 4, 0.0872665)
        ours = [(notch + o) * core.STEER_NOTCH for o in range(-core.FAN, core.FAN + 1)
                if abs(notch + o) <= 4]
        for angle in ours:
            assert min(abs(angle - t) for t in theirs) < 1e-5
        assert max(abs(t - now) for t in theirs) == pytest.approx(core.FAN * core.STEER_NOTCH, abs=1e-5)


def test_same_steering_charges(old):
    """Both add 0.1 per radian of steering and 0.1 per radian of change.

    The old script lets a change to the right lower the cost. Here a change costs
    the same either way.
    """
    s = old["state"](0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.1)
    left = old["transition"](s, 0.3, 0.1, old["Goal"])
    straight = old["transition"](s, 0.1, 0.1, old["Goal"])
    extra = (left.f - left.g - left.h) - (straight.f - straight.g - straight.h)
    assert extra == pytest.approx((core.STEER_COST + core.CHANGE_COST) * 0.2, abs=1e-9)


@pytest.mark.parametrize("steer", [-0.6, -0.2, 0.0, 0.3, 0.7])
def test_same_motion_without_trailers(old, steer):
    """Small steps of the old transition() close in on our exact arc."""
    truck = Train((), (), wheelbase=float(old["LENGTH"]))
    metres = 0.8
    ours = route_states(truck, np.array([0.0, 0.0, 1.0]), [[math.tan(steer) / truck.wheelbase, metres]])[-1]
    errors = []
    for parts in (200, 400):
        s = old["state"](0.0, 0.0, 1.0, 0.0, 0.0, 0.0, steer)
        for _ in range(parts):
            s = old["transition"](s, steer, metres / old["SPEED"] / parts, old["Goal"])
        errors.append(max(abs(s.x - ours[0]), abs(s.y - ours[1]), abs(s.theta - ours[2])))
        assert s.g == pytest.approx(metres)
    assert errors[1] < 1e-3
    assert errors[1] <= 0.6 * errors[0] + 1e-12


def test_old_script_is_untouched_by_the_new_module():
    assert "local_planner" not in sys.modules
