"""Runs the page's JavaScript in Node and compares it with the Python."""
import json
import random
import subprocess
from pathlib import Path

import numpy as np
import pytest

from Sharath.tow_train import Train, check, core, plan, route_states
from Sharath.tow_train.train import steady_radii
from Sharath.tow_train.worlds import DOCK_BAY, corner, dock, narrowest_corner, random_floor

COUNTS = [1, 2, 3, 4, 5]
NARROW = [[1, 1.5, 0.4], [2, 1.0, 0.3], [3, 1.5, 0.4], [3, 1.5, 1.2]]
WIDTHS = {1: 1.9, 2: 2.3, 3: 2.6, 4: 2.9, 5: 3.2}


def pack(world):
    return {"boxes": world.boxes.tolist(), "bounds": list(world.bounds), "goal": list(world.goal),
            "start": world.start.tolist(), "tolerance": list(world.tolerance)}


@pytest.fixture(scope="module")
def both():
    rng = random.Random(4)
    ask = {"counts": COUNTS, "drives": [], "gaps": [], "dubins": [], "plans": [], "narrow": NARROW,
           "corners": [[n, WIDTHS[n]] for n in COUNTS]}
    worlds = []
    for n in COUNTS:
        train = Train.standard(n)
        for _ in range(30):
            heads = [rng.uniform(-3, 3)]
            for _ in range(n):
                heads.append(heads[-1] + rng.uniform(-0.8, 0.8))
            state = [rng.uniform(-3, 3), rng.uniform(-3, 3)] + heads
            ask["drives"].append({"n": n, "start": state, "route": [
                [rng.uniform(-0.69, 0.69), rng.uniform(0.1, 3)] for _ in range(5)]})
            boxes = [[x, y, x + rng.uniform(0.2, 3), y + rng.uniform(0.2, 3)] for x, y in
                     [(rng.uniform(-10, 10), rng.uniform(-10, 10)) for _ in range(5)]]
            ask["gaps"].append({"n": n, "state": state, "boxes": boxes})
        # And a 1 cm post in every body, because random racks rarely touch a thin drawbar alone.
        for owner, back, front, _ in train.rects:
            x, y = train.axles(np.array(state))[int(owner)]
            mid, th = 0.5 * (back + front), state[2 + int(owner)]
            x, y = x + mid * np.cos(th), y + mid * np.sin(th)
            ask["gaps"].append({"n": n, "state": state, "boxes": [[x - .005, y - .005, x + .005, y + .005]]})
        worlds += [(n, corner(train, WIDTHS[n])), (n, dock(train)), (n, corner(train, 1.8))]
        worlds += [(n, random_floor(s, WIDTHS[n] + 0.2, train)) for s in range(3)]
    ask["plans"] = [{"n": n, "world": pack(w)} for n, w in worlds]
    ask["dubins"] = [[rng.uniform(-6, 6) for _ in range(6)] for _ in range(300)]
    run = subprocess.run(["node", str(Path(__file__).with_name("browser_module.mjs"))],
                         input=json.dumps(ask), capture_output=True, text=True, timeout=240)
    assert run.returncode == 0, run.stderr
    return ask, json.loads(run.stdout), worlds


def test_same_trains_and_floors(both):
    ask, js, _ = both
    for n, t in zip(COUNTS, js["trains"]):
        train = Train.standard(n)
        assert t["a"] == list(train.hitches) and t["L"] == list(train.trailers)
        assert np.allclose(t["rects"], train.rects)
        assert t["length"] == pytest.approx(train.length)
    ours = dock(Train.standard(3))
    assert js["dock"]["boxes"] == ours.boxes.tolist()
    assert js["dock"]["start"] == pytest.approx(ours.start)
    assert js["dock"]["goal"] == pytest.approx(ours.goal)
    assert js["dock"]["tolerance"] == pytest.approx(ours.tolerance)
    assert js["bay"] == list(DOCK_BAY)
    for (n, w), c in zip(ask["corners"], js["corners"]):
        ours = corner(Train.standard(n), w)
        assert np.allclose(c["boxes"], ours.boxes) and np.allclose(c["start"], ours.start)
        assert np.allclose(c["goal"], ours.goal) and np.allclose(c["bounds"], ours.bounds)


def test_same_motion(both):
    ask, js, _ = both
    for q, end in zip(ask["drives"], js["drives"]):
        train = Train.standard(q["n"])
        assert end == pytest.approx(route_states(train, q["start"], q["route"])[-1], abs=1e-10)
    assert js["steady"] == pytest.approx(steady_radii(4, (0.6, 0.4, 0.4), (1.5, 1.6, 1.4)))


def test_same_gaps_and_hits(both):
    ask, js, _ = both
    hits = 0
    for q, (gap, hit, contacts) in zip(ask["gaps"], js["gaps"]):
        train, n = Train.standard(q["n"]), q["n"]
        state, boxes = np.array(q["state"]), np.array(q["boxes"])
        ax, ws = np.zeros((n + 1, 2)), np.zeros((len(train.rects), 6))
        assert gap == pytest.approx(
            core.closest_gap(state, n, train.a, train.L, train.rects, boxes, ax), abs=1e-10)
        assert hit == core.first_hit(state, n, train.a, train.L, train.rects, boxes, 0.0, ax, ws)
        assert (contacts > 0) == (gap == 0)
        hits += hit >= 0
    assert 10 < hits < len(js["gaps"]) - 10


def test_same_dubins(both):
    ask, js, _ = both
    word = np.zeros(6)
    for q, got in zip(ask["dubins"], js["dubins"]):
        assert got[0] == pytest.approx(core.dubins(*q, 1.43, word), abs=1e-9)


def test_same_plans(both):
    """Same verdict and same length, and the JavaScript route passes the Python checker."""
    _, js, worlds = both
    seen = set()
    for (n, world), got in zip(worlds, js["plans"]):
        train = Train.standard(n)
        ours = plan(train, world)
        assert got["status"] == ours.status
        seen.add(got["status"])
        assert got["expanded"] == pytest.approx(ours.expanded, rel=0.02)
        if ours.found:
            route = np.array(got["route"])
            assert route[:, 1].sum() == pytest.approx(ours.length, abs=1e-6)
            assert check.audit(train, world, route, every=0.02, ds=0.004)["gap"] > 0.03
    assert {"found", "no route"} <= seen


def test_same_narrowest_corner(both):
    _, js, _ = both
    assert js["narrow"] == [narrowest_corner(Train.uniform(*q), plan) for q in NARROW]
