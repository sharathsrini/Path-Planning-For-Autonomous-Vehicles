"""Dubins paths against the repo's older module, brute force and their own endpoint."""
import importlib.util
import math
import random
import warnings
from pathlib import Path

import numpy as np
import pytest

from Sharath.tow_train import Train, core, route_states

with warnings.catch_warnings():
    warnings.simplefilter("ignore", SyntaxWarning)  # it compares strings with "is"
    spec = importlib.util.spec_from_file_location(
        "old_dubins", Path(__file__).resolve().parents[1] / "Sharath" / "dubins_path.py")
    old = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(old)

RADIUS = 1.43


def problems(n, seed):
    rng = random.Random(seed)
    return [[rng.uniform(-6, 6), rng.uniform(-6, 6), rng.uniform(-3, 3),
             rng.uniform(-6, 6), rng.uniform(-6, 6), rng.uniform(-3, 3)] for _ in range(n)]


def test_ends_where_it_should():
    truck = Train.standard(0)
    word = np.zeros(6)
    for p in problems(500, 1):
        core.dubins(*p, RADIUS, word)
        route = [[word[2 * i] / RADIUS, word[2 * i + 1]] for i in range(3)]
        end = route_states(truck, np.array(p[:3]), route)[-1]
        assert end[:2] == pytest.approx(p[3:5], abs=1e-6)
        assert core.wrap(end[2] - p[5]) == pytest.approx(0, abs=1e-6)


def test_same_length_as_the_existing_module():
    word = np.zeros(6)
    for x0, y0, t0, x1, y1, t1 in problems(500, 2):
        ex, ey = x1 - x0, y1 - y0
        *_, cost = old.dubins_path_planning_from_origin(
            math.cos(t0) * ex + math.sin(t0) * ey, -math.sin(t0) * ex + math.cos(t0) * ey,
            t1 - t0, RADIUS)
        assert core.dubins(x0, y0, t0, x1, y1, t1, RADIUS, word) == pytest.approx(cost * RADIUS, abs=1e-6)


def test_brute_force_never_finds_anything_shorter():
    """Try every (first turn, last turn) on a grid and join them with a straight.

    Any grid path that lands on the goal is a real path, so none may beat ours,
    and the best of them must come close.
    """
    word = np.zeros(6)
    turns = np.linspace(0, 2 * math.pi, 361)[:-1]

    def after(x, y, t, sign, turn):
        cx, cy = x - sign * RADIUS * math.sin(t), y + sign * RADIUS * math.cos(t)
        h = t + sign * turn
        return cx + sign * RADIUS * np.sin(h), cy - sign * RADIUS * np.cos(h), h

    compared = 0
    for x0, y0, t0, x1, y1, t1 in problems(80, 3):
        ours = core.dubins(x0, y0, t0, x1, y1, t1, RADIUS, word)
        best = math.inf
        for first in (1, -1):
            ax, ay, ah = after(x0, y0, t0, first, turns)
            for last in (1, -1):
                # Walk the last turn backwards from the goal.
                bx, by, bh = after(x1, y1, t1, last, -turns)
                bx, by, bh = bx[None, :], by[None, :], bh[None, :]
                dx, dy = bx - ax[:, None], by - ay[:, None]
                run = np.hypot(dx, dy)
                off = np.abs(np.angle(np.exp(1j * (np.arctan2(dy, dx) - ah[:, None]))))
                bend = np.abs(np.angle(np.exp(1j * (bh - ah[:, None]))))
                ok = (off < 0.012) & (bend < 0.012)
                if ok.any():
                    total = RADIUS * (turns[:, None] + turns[None, :]) + run
                    best = min(best, total[ok].min())
        if best < math.inf and word[2] == 0:  # the middle leg is a straight
            compared += 1
            assert ours <= best + 0.15
            assert best <= ours + 0.15
    assert compared > 20
