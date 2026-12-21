"""Runs the Hybrid A* planner in Sharath/local_planner.py headless.

Two adapters let the 2018 script run on current NumPy without editing it:
`np.int` is put back as plain `int`, and set_printoptions(threshold=nan) is
read as "print everything". The planner's own figure is saved, and every
pose on the returned path is checked against the occupancy grid with the
car's full footprint. Writes ci-results/summary.md; fails on any collision.
"""
import contextlib
import io
import math
import os
import runpy
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

np.int = int
_set = np.set_printoptions
def _printoptions(*args, **kwargs):
    t = kwargs.get("threshold")
    if isinstance(t, float) and math.isnan(t):
        kwargs["threshold"] = sys.maxsize
    return _set(*args, **kwargs)
np.set_printoptions = _printoptions

paths = []
_scatter = plt.scatter
def _record(x, y, *a, **k):
    paths.append((list(x), list(y)))
    return _scatter(x, y, *a, **k)
plt.scatter = _record
plt.show = lambda *a, **k: None

os.makedirs("ci-results", exist_ok=True)
here = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "Sharath")
sys.path.insert(0, here)
log = io.StringIO()
with contextlib.redirect_stdout(log):
    g = runpy.run_path(os.path.join(here, "local_planner.py"), run_name="__main__")

xs, ys = paths[-1]
trace = {(round(t.state.x, 6), round(t.state.y, 6)): t.state.theta for t in g["trace_list"]}
hits = 0
for x, y in zip(xs, ys):
    theta = trace.get((round(x, 6), round(y, 6)), math.pi / 2)
    # Footprint placed independently of the planner's own code: rotate the
    # car's points about its centre by (theta - 90 deg), then move to (x, y).
    a = theta - math.pi / 2
    rot = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
    for px, py in np.asarray(g["vehicle_points"]) @ rot + [x, y]:
        if g["checkLimits"](px, py) and g["check_occupancy"](px, py):
            hits += 1
goal = g["Goal"]
end = math.hypot(xs[0] - goal.x, ys[0] - goal.y)

ax = plt.gca()
ax.set_aspect("equal"); ax.set_title("Hybrid A*: start (bottom), goal (top), walls in red", fontsize=10)
plt.savefig("ci-results/hybrid_astar.png", dpi=130)

with open("ci-results/summary.md", "w") as f:
    f.write("| Check | Result |\n|---|---|\n")
    f.write(f"| Poses on the path | {len(xs)} |\n")
    f.write(f"| Footprint points inside a wall | {hits} |\n")
    f.write(f"| Distance from the last pose to the goal | {end:.2f} m |\n")
    f.write(f"| States expanded | {len(g['trace_list'])} |\n")
print(open("ci-results/summary.md").read())
sys.exit(0 if hits == 0 and len(xs) > 5 else 1)
