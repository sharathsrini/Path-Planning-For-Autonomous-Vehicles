"""Where each planner breaks, measured. Writes examples/planners.json and the README table.

    python examples/planners.py            everything, about half an hour
    python examples/planners.py --readme   only put the saved numbers into the README
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

from pathplanning import Car, HybridAStar, PurePursuit, Route, RRTStar, World, follow

CAR = Car()
HERE = Path(__file__).parent
SAVED, README = HERE / "planners.json", HERE.parent / "README.md"
MARKS = "<!-- planners:begin -->", "<!-- planners:end -->"
START, GOAL = (3, 3, 0.7), (35, 35, 0.7)


def random_map(seed):
    """A 40 m yard with 20 boxes of 1 to 6 m, clear around the start and the goal."""
    rng = np.random.default_rng(seed)
    at, size = rng.uniform(2, 38, (20, 2)), rng.uniform(1, 6, (20, 2))
    boxes = np.hstack([at - size / 2, at + size / 2])
    keep = [b for b in boxes if not (b[0] < 9 and b[1] < 9) and not (b[2] > 31 and b[3] > 31)]
    return World((0, 0, 40, 40), keep)


def gap_map(widths):
    half = widths * CAR.width / 2
    return World((0, 0, 40, 20), [(19, 0, 21, 10 - half), (19, 10 + half, 21, 20)])


def attempt(planner, world, start, goal, **options):
    began = time.perf_counter()
    route = planner.plan(CAR, world, start, goal, **options)
    took = time.perf_counter() - began
    return None if route is None else round(route.length, 3), round(took, 3)


def maps(count, planners):
    return {
        name: [attempt(make(), random_map(seed), START, GOAL, **({"seed": seed} if "RRT" in name else {}))
               for seed in range(count)]
        for name, make in planners.items()
    }


PLANNERS = {
    "Hybrid A*": HybridAStar,
    "Hybrid A*, 24 headings": lambda: HybridAStar(headings=24),
    "RRT*, 100 samples": lambda: RRTStar(samples=100),
    "RRT*, 300 samples": lambda: RRTStar(samples=300),
    "RRT*, 1000 samples": lambda: RRTStar(samples=1000),
    "RRT, 1000 samples": lambda: RRTStar(samples=1000, rewire=False),
}


def gaps():
    """A gap in a wall, entered from 20 random poses on one side."""
    rng = np.random.default_rng(0)
    starts = np.column_stack([rng.uniform(5, 11, 20), rng.uniform(4, 16, 20), rng.uniform(-math.pi, math.pi, 20)])
    out = {}
    for widths in (2.0, 1.5, 1.25, 1.15, 1.1, 1.05):
        world = gap_map(widths)
        good = [s for s in starts if world.free(CAR, [s])[0]]
        out[str(widths)] = {
            "tries": len(good),
            "Hybrid A*": sum(attempt(HybridAStar(), world, s, (33, 10, 0))[0] is not None for s in good),
            "RRT*, 1000 samples": sum(
                attempt(RRTStar(samples=1000), world, s, (33, 10, 0), seed=i)[0] is not None for i, s in enumerate(good)
            ),
        }
    return out


class SampledWorld(World):
    """The usual shortcut: stand the car at poses along the arc and look at nothing in between."""

    every = 0.1

    def free_arcs(self, car, starts, curvatures, lengths):
        starts = np.broadcast_to(starts, (len(lengths), 3))
        return np.array([
            self.free(car, Route(a, [(k, d)]).poses(self.every)).all() for a, k, d in zip(starts, curvatures, lengths)
        ], bool)


def clipping(count):
    """Plan with the shortcut, then ask how deep the finished route cuts into a box."""
    out = {}
    for every in (0.4, 0.2, 0.1):
        depths = []
        for seed in range(count):
            world = random_map(seed)
            shortcut = SampledWorld(world.fence, world.boxes)
            shortcut.every = every
            route = HybridAStar().plan(CAR, shortcut, START, GOAL)
            if route is None:
                continue
            poses = route.poses(0.005)
            depth = 0.0
            while not world.free(CAR, poses, -depth).all():
                depth += 0.001
            depths.append(round(depth, 3))
        out[str(every)] = depths
    return out


def pursuit():
    """The worst distance from an S-bend of 15 m radius, for a car whose steering takes 0.2 s."""
    s = np.linspace(0, 100, 1001)
    bend = np.where((s > 20) & (s < 45), 1 / 15, 0) - np.where((s >= 45) & (s < 70), 1 / 15, 0)
    heading = np.concatenate([[0], np.cumsum(bend[:-1] * 0.1)])
    xy = np.cumsum(np.column_stack([np.cos(heading), np.sin(heading)]) * 0.1, axis=0)
    path = np.column_stack([xy, heading])
    out = {}
    for speed in (3, 6, 9, 12):
        for look in (1, 2, 4, 8):
            poses, off = follow(CAR, path, speed, PurePursuit(look, 0.0), limit=60)
            out[f"{speed},{look}"] = round(float(off.max()), 2)
    return out


def gave_up(runs):
    """Of the yards where the fine search found nothing, how many hit its limit rather than a dead end."""
    count = 0
    for seed, (length, _) in enumerate(runs):
        if length is None:
            planner = HybridAStar()
            planner.plan(CAR, random_map(seed), START, GOAL)
            count += planner.outcome == "gave up"
    return count


def measure(count=200):
    found = maps(count, PLANNERS)
    return {
        "maps": found, "gave up": gave_up(found["Hybrid A*"]), "gaps": gaps(), "pursuit": pursuit(),
        "clipping": clipping(count),
    }


def render(data):
    every = data["maps"]
    count = len(next(iter(every.values())))
    best = [min((runs[i][0] for runs in every.values() if runs[i][0]), default=None) for i in range(count)]
    solvable = [i for i in range(count) if best[i]]
    lines = [
        f"**{count} random yards.** {len(solvable)} of them have a way through that at least one planner found. "
        "“Longer” compares each route with the shortest one any planner found for the same yard.",
        "",
        "| Planner | Found a way | Longer than the best, median | Worst | Median time |",
        "|---|--:|--:|--:|--:|",
    ]
    for name, runs in every.items():
        found = [i for i in solvable if runs[i][0]]
        extra = [100 * (runs[i][0] / best[i] - 1) for i in found]
        took = np.median([runs[i][1] for i in solvable])
        lines.append(f"| {name} | {len(found)} of {len(solvable)} | {np.median(extra):.0f}% | {max(extra):.0f}% | {took:.2f} s |")
    fine, coarse = (sum(r[0] is not None for r in every[k]) for k in ("Hybrid A*", "Hybrid A*, 24 headings"))
    small = sum(r[0] is not None for r in every["RRT*, 100 samples"])
    lines += [
        "",
        f"**What I did not expect.** The coarser search solves more yards, {coarse} against {fine}. All {data['gave up']} yards the fine one missed "
        "hit its limit of 20,000 cells. With three times as many headings there are three times as many cells to look into, and it ran out. "
        "The price of the coarse one is a longer drive now and then.",
        "",
        f"*Why RRT\\* fails on a small budget:* it throws poses into the yard at random. With 100 of them, {count - small} yards had none in the right place.",
    ]
    assert data["gave up"] == count - fine
    lines += [
        "", "**A gap in a wall**, from 20 random starts:", "",
        "| Gap, in car widths | Spare on each side | Hybrid A* | RRT*, 1000 samples |", "|--:|--:|--:|--:|",
    ]
    for widths, row in data["gaps"].items():
        spare = (float(widths) - 1) * CAR.width / 2 * 100
        lines.append(f"| {widths} | {spare:.0f} cm | {row['Hybrid A*']} of {row['tries']} | {row['RRT*, 1000 samples']} of {row['tries']} |")
    lines += [
        "",
        "*Why RRT\\* fails here:* a random pose has to land in the gap at nearly the right angle. The grid search simply tries the squares next to the ones it knows.",
    ]
    lines += [
        "", "**Pure pursuit on an S-bend** of 15 m radius: the furthest the car strays from the line, in metres.", "",
        "| Speed | Looking 1 m ahead | 2 m | 4 m | 8 m |", "|--:|--:|--:|--:|--:|",
    ]
    for speed in (3, 6, 9, 12):
        cells = " | ".join(f"{data['pursuit'][f'{speed},{look}']:.2f}" for look in (1, 2, 4, 8))
        lines.append(f"| {speed} m/s | {cells} |")
    lines += [
        "",
        "*Why it fails at both ends:* the wheels need 0.2 s to get there. Looking 1 m ahead at 9 m/s gives them half of that, and the car swings wider and wider. "
        "Looking 8 m ahead is calm but cuts the corners.",
    ]
    lines += [
        "", "**Checking only some poses.** The same yards, planned by Hybrid A* with the usual shortcut: "
        "test the car every so often and assume the best in between.", "",
        "| Tested every | Routes that touch a box | Deepest cut |", "|--:|--:|--:|",
    ]
    for every_m, depths in data["clipping"].items():
        lines.append(f"| {100 * float(every_m):.0f} cm | {sum(d > 0 for d in depths)} of {len(depths)} | {100 * max(depths):.1f} cm |")
    lines += ["", "*Why:* a corner can pass through a box between two tests. The planners here check the whole sweep instead, and none of their routes touches."]
    return "\n".join(lines)


def put_in_readme(text):
    page = README.read_text(encoding="utf-8")
    before, rest = page.split(MARKS[0])
    after = rest.split(MARKS[1])[1]
    README.write_text(f"{before}{MARKS[0]}\n{text}\n{MARKS[1]}{after}", encoding="utf-8")


if __name__ == "__main__":
    if "--readme" not in sys.argv:
        SAVED.write_text(json.dumps(measure()) + "\n")
    text = render(json.loads(SAVED.read_text()))
    print(text)
    if MARKS[0] in README.read_text(encoding="utf-8"):
        put_in_readme(text)
