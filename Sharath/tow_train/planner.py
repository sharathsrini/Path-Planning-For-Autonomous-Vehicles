"""plan(): the call most people want."""
import time
from dataclasses import dataclass

import numpy as np

from . import core
from .train import Train
from .worlds import World

STATUS = {core.FOUND: "found", core.NO_ROUTE: "no route",
          core.GAVE_UP: "gave up", core.BAD_START: "bad start"}
MARGIN = 0.04       # metres kept clear on every side of every body
MAX_EXPAND = 20000  # search steps per pass before it gives up


@dataclass(frozen=True)
class Plan:
    status: str          # "found", "no route", "gave up" or "bad start"
    route: np.ndarray    # rows of [curvature, length]
    expanded: int        # states taken off the queue
    stored: int          # states kept in memory
    seconds: float

    @property
    def found(self):
        return self.status == "found"

    @property
    def length(self):
        return float(self.route[:, 1].sum())


def plan(train: Train, world: World, margin=MARGIN, max_expand=MAX_EXPAND,
         passes=(core.NORMAL, core.SECOND)) -> Plan:
    """Plan a forwards-only route. Always returns, with a reason when it fails.

    Each pass searches at its own resolution, up to max_expand steps, and runs
    only when the one before found nothing. "no route" means that every pass ran
    out of states; "gave up" means that at least one reached the step limit.
    """
    t = time.perf_counter()
    expanded = stored = 0
    verdict = core.NO_ROUTE
    for resolution in passes:
        status, route, e, m = core.search(
            world.start, np.array(world.goal, dtype=float),
            np.array(world.tolerance, dtype=float), train.a, train.L, train.rects,
            world.boxes, np.array(world.bounds, dtype=float), train.wheelbase,
            train.steer_max, train.joint_max, margin, train.width / 2, max_expand,
            np.array(resolution, dtype=float))
        expanded += int(e)
        stored = max(stored, int(m))
        if status in (core.FOUND, core.BAD_START):
            verdict = status
            break
        verdict = max(verdict, status)
    return Plan(STATUS[verdict], route, expanded, stored, time.perf_counter() - t)


def route_states(train: Train, start, route, ds=0.05, slip=None):
    """Every state along a route, at most ds metres apart."""
    slip = np.zeros(train.count + 1) if slip is None else np.asarray(slip, dtype=float)
    return core.trace(np.asarray(start, dtype=float), np.asarray(route, dtype=float),
                      train.a, train.L, slip, ds)
