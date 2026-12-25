"""Where the tow-train planner breaks. Produces every number in the README.

    python examples/limits.py                  measure everything, print, save, update README
    python examples/limits.py --trailers 3     measure one trailer count only
    python examples/limits.py --check          measure again and compare with the saved numbers
    python examples/limits.py --readme         no measuring: rewrite the README from the saved file

Seeds are fixed, so a second run gives the same counts. Milliseconds depend on
the machine and are never compared.
"""
import argparse
import json
import math
import os
import random
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from Sharath.tow_train import Train, World, plan  # noqa: E402
from Sharath.tow_train import check, core  # noqa: E402
from Sharath.tow_train.replay import follow, longer_trailer, random_slip  # noqa: E402
from Sharath.tow_train.train import tightest_steady_radius  # noqa: E402
from Sharath.tow_train.worlds import corner, random_floor  # noqa: E402

SAVED = ROOT / "results" / "tow_train" / "limits.json"
README = ROOT / "README.md"
BEGIN, END = "<!-- limits:begin -->", "<!-- limits:end -->"

COUNTS = (1, 2, 3, 4, 5)
SEEDS = range(200)
WIDTHS = (1.8, 2.0, 2.2, 2.4, 2.6, 2.8, 3.0, 3.2, 3.4, 3.6)
CORNER = range(36, 81)  # 1.80 m to 4.00 m in 5 cm steps
TIMING_WIDTH = 3.4
AUDITED = 20            # routes per trailer count re-driven by the second checker
CASES = ("as planned", "slip out, up to 2%", "slip out, up to 5%", "slip out, up to 10%",
         "slip out, up to 5%, trailers only", "slip in, up to 5%", "one trailer 10% longer",
         "one trailer 10% shorter")


def quantiles(v, digits):
    q = np.percentile(np.asarray(v, dtype=float), [10, 50, 90])
    return {"p10": round(float(q[0]), digits), "p50": round(float(q[1]), digits),
            "p90": round(float(q[2]), digits), "max": round(float(max(v)), digits)}


def interval(k, n, z=1.96):
    """95% Wilson interval for k successes in n, in percent."""
    p = k / n
    mid = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return round(100 * max(mid - half, 0)), round(100 * min(mid + half, 1))


def floor_job(job):
    count, width, seed = job
    train = Train.standard(count)
    p = plan(train, random_floor(seed, width, train))
    return width, p.status, p.expanded, p.seconds


def corner_job(job):
    count, cells, fine = job
    train = Train.standard(count)
    world = corner(train, cells * 0.05)
    if fine:
        return cells, plan(train, world, passes=(core.FINE,), max_expand=60000).status
    return cells, plan(train, world).status


def carry_gap(count, narrowest, wider):
    """Closest gap in cm when the route for the narrowest corner is driven in wider ones.

    The route is lined up with the same rack corner and judged by check.audit, so a
    good gap here means the wider aisle has a route even if the search missed it.
    """
    if not wider:
        return None
    train = Train.standard(count)
    base = corner(train, narrowest)
    route = plan(train, base).route
    gaps = []
    for w in wider:
        world = corner(train, w)
        start = base.start.copy()
        start[0] += w - narrowest
        gaps.append(check.audit(train, World(world.boxes, world.bounds, start, world.goal), route)["gap"])
    return round(100 * min(gaps), 1)


def arc_job(count):
    return round(float(check.one_arc_corner(Train.standard(count), (1.44, 1.8, 2.2, 2.6))), 2)


def replay_job(job):
    count, width, seed = job
    train = Train.standard(count)
    world = random_floor(seed, width, train)
    p = plan(train, world)
    if not p.found:
        return None
    index = random.Random(seed).randrange(count)
    only = random_slip(train, seed, 0.05)
    only[0] = 0.0
    runs = [(train, None), (train, random_slip(train, seed, 0.02)),
            (train, random_slip(train, seed, 0.05)), (train, random_slip(train, seed, 0.10)),
            (train, only), (train, -random_slip(train, seed, 0.05)),
            (longer_trailer(train, index, 1.1), None), (longer_trailer(train, index, 0.9), None)]
    gaps = [follow(t, world.start, p.route, world.boxes, slip)[0] for t, slip in runs]
    second = check.audit(train, world, p.route, ds=0.002)["gap"] if seed < AUDITED else None
    return gaps, second


def measure(count, pool):
    """Every number for one trailer count."""
    out = {}
    jobs = [(count, w, s) for w in WIDTHS for s in SEEDS]
    rows = pool.map(floor_job, jobs, chunksize=5)
    out["floors"] = []
    for w in WIDTHS:
        st = [r[1] for r in rows if r[0] == w]
        out["floors"].append({"width": w, "runs": len(st), "found": st.count("found"),
                              "no_route": st.count("no route"), "gave_up": st.count("gave up")})
    timed = [r for r in rows if r[0] == TIMING_WIDTH]
    out["search"] = {"width": TIMING_WIDTH, "expanded": quantiles([r[2] for r in timed], 0),
                     "ms": quantiles([1000 * r[3] for r in timed], 1)}

    st = dict(pool.map(corner_job, [(count, c, False) for c in CORNER], chunksize=1))
    works = [c for c in CORNER if st[c] == "found"]
    solid = next(c for c in CORNER if all(st[d] == "found" for d in CORNER if d >= c))
    below = range(works[0] - 1, works[0] - 7, -1)
    fine = dict(pool.map(corner_job, [(count, c, True) for c in below], chunksize=1))
    finer = [c for c in below if fine[c] == "found"]
    out["corner"] = {
        "from": round(solid * 0.05, 2), "narrowest": round(works[0] * 0.05, 2),
        "gaps": [round(c * 0.05, 2) for c in CORNER if works[0] < c < solid and st[c] != "found"],
        "carried_gap": None,
        "one_arc": arc_job(count),
        "fine": round((min(finer) if finer else works[0]) * 0.05, 2),
        "steady_radius": round(tightest_steady_radius(Train.standard(count).hitches,
                                                      Train.standard(count).trailers), 2)}

    c = out["corner"]
    c["carried_gap"] = carry_gap(count, c["narrowest"], c["gaps"])

    width = working_width(out["floors"])
    rows = [r for r in pool.map(replay_job, [(count, width, s) for s in SEEDS], chunksize=5) if r]
    out["replay"] = {
        "width": width, "routes": len(rows),
        "cases": [{"name": name, "touched": sum(r[0][i] == 0.0 for r in rows),
                   "gap": quantiles([100 * r[0][i] for r in rows], 1)}
                  for i, name in enumerate(CASES)],
        "audited": sum(r[1] is not None for r in rows),
        "audit_gap": round(100 * min(r[1] for r in rows if r[1] is not None), 1)}
    return out


def working_width(floors, share=0.95):
    """Narrowest width from which at least 95% of the floors work, there and wider."""
    good = None
    for row in reversed(floors):
        if row["found"] < share * row["runs"]:
            break
        good = row["width"]
    return good if good is not None else floors[-1]["width"]


def reaches(floors, share=0.95):
    return floors[-1]["found"] >= share * floors[-1]["runs"]


def names(numbers):
    text = [str(n) for n in numbers]
    return text[0] if len(text) == 1 else ", ".join(text[:-1]) + " and " + text[-1]


def render(data):
    """The whole "Where it breaks" section: tables, and every number in the sentences."""
    d = {int(k): v for k, v in data.items()}
    out = []
    add = out.append
    head = "|---|" + "---|" * len(COUNTS)
    each = " | ".join(f"{n} trailer{'s' if n > 1 else ''}" for n in COUNTS)

    add("**Narrowest working aisles**, in metres between racks:")
    add("")
    add(f"| | {each} |")
    add(head)
    corner_row = [f"**{d[n]['corner']['from']:.2f}**" for n in COUNTS]
    add("| One closed right-angle corner | " + " | ".join(corner_row) + " |")
    floors = [f"{working_width(d[n]['floors']):.1f}" if reaches(d[n]["floors"])
              else f"over {WIDTHS[-1]:.1f}" for n in COUNTS]
    add("| Random floors, at least 95% solved | " + " | ".join(floors) + " |")
    add("| Same corner, much slower search | "
        + " | ".join(f"{d[n]['corner']['fine']:.2f}" for n in COUNTS) + " |")
    add("| Same corner, geometry only, no margin | "
        + " | ".join(f"{d[n]['corner']['one_arc']:.2f}" for n in COUNTS) + " |")
    add("")
    extra = max(d[n]["corner"]["from"] - d[n]["corner"]["one_arc"] for n in COUNTS)
    add("*Why it fails:* every trailer follows a tighter curve than the one in front, so the last "
        "one reaches the inside rack first. The last row is the best single arc, with no search. "
        f"The planner asks for up to {100 * extra:.0f} cm more than that, because it keeps 4 cm "
        "clear on each side and steers in coarse steps.")
    add("")

    add(f"**Success against aisle width.** {len(SEEDS)} random floors per cell, seeds {SEEDS[0]} "
        f"to {SEEDS[-1]}. A seed gives the same racks and the same job for every trailer count. "
        "Percent solved, with the 95% interval in brackets:")
    add("")
    add(f"| Aisle (m) | {each} |")
    add(head)
    for i, w in enumerate(WIDTHS):
        cells = []
        for n in COUNTS:
            r = d[n]["floors"][i]
            lo, hi = interval(r["found"], r["runs"])
            cells.append(f"{100 * r['found'] / r['runs']:.1f} ({lo}–{hi})".replace(".0 (", " ("))
        add(f"| {w:.1f} | " + " | ".join(cells) + " |")
    add("")
    fails = {k: sum(r[k] for n in COUNTS for r in d[n]["floors"]) for k in ("no_route", "gave_up")}
    add(f"*Why it fails:* of {sum(fails.values()):,} failures, {fails['no_route']:,} ran out of "
        f"moves to try. The other {fails['gave_up']:,} hit the limit of 20,000 search steps per "
        "pass, so a route may exist that it did not find.")
    add("")

    add(f"**Planning time.** The same {len(SEEDS)} floors with {TIMING_WIDTH} m aisles. The times "
        "come from one 4-core cloud machine running four plans at once:")
    add("")
    add(f"| | {each} |")
    add(head)
    for label, key, unit in (("Search steps", "expanded", ""), ("Time", "ms", " ms")):
        cells = []
        for n in COUNTS:
            q = d[n]["search"][key]
            cells.append(f"{q['p50']:,.0f}{unit} ({q['p10']:,.0f}–{q['p90']:,.0f})")
        add(f"| {label}, median (10th–90th percentile) | " + " | ".join(cells) + " |")
        add(f"| {label}, worst | " + " | ".join(
            f"{d[n]['search'][key]['max']:,.0f}{unit}" for n in COUNTS) + " |")
    add("")
    add("*Why it slows down:* a longer train hits something on more of the moves near a corner, "
        "so the search has to back out and try more of them.")
    add("")

    add("**When the real train is not the planned one.** Each solved floor is driven again with "
        "something the planner was not told. The truck steers back towards its route and the "
        "trailers follow. Slip is sideways speed as a share of forward speed on the tightest "
        "curve, drawn at random for each axle. Aisles are the 95% width from the first table. Each cell is the share "
        "of runs that touch a rack, then the median closest gap in cm (10th–90th percentile):")
    add("")
    add("| | " + " | ".join(f"{n} trailer{'s' if n > 1 else ''}, {d[n]['replay']['width']:.1f} m, "
                            f"{d[n]['replay']['routes']} runs" for n in COUNTS) + " |")
    add(head)
    case = {}
    for i, name in enumerate(CASES):
        cells = []
        for n in COUNTS:
            r = d[n]["replay"]
            c = r["cases"][i]
            g = c["gap"]
            case[name, n] = 100 * c["touched"] / r["routes"], g["p50"]
            cells.append(f"{case[name, n][0]:.0f}%, {g['p50']:.1f} ({g['p10']:.1f}–{g['p90']:.1f})")
        add(f"| {name[0].upper() + name[1:]} | " + " | ".join(cells) + " |")
    add("")
    longer = [case["one trailer 10% longer", n][0] for n in COUNTS]
    add(f"*Why it fails:* a trailer 10% longer than planned cuts the corner further, and the route "
        f"leaves only a few centimetres. Between {min(longer):.0f}% and {max(longer):.0f}% of runs "
        "touch a rack. Measure your trailers.")
    add("")
    out5 = [case["slip out, up to 5%", n] for n in COUNTS]
    in5 = [case["slip in, up to 5%", n] for n in COUNTS]
    plan0 = [case["as planned", n] for n in COUNTS]
    worst = max(o[0] for o in out5)
    better = sum(o[1] > p[1] for o, p in zip(out5, plan0))
    add("**What I did not expect.** I thought any sideways slip would hurt. Slip of up to 5% "
        f"towards the outside of the turn made the median gap larger for {better} of "
        f"{len(COUNTS)} trailer counts, and {'no run touched a rack' if worst == 0 else f'at most {worst:.1f}% of runs touched a rack'}. "
        "The tight spot is the rack on the inside, and this slip moves the trailers away "
        "from it. The same slip towards the inside, as on a sloping floor, touches in "
        f"{min(i[0] for i in in5):.0f}% to {max(i[0] for i in in5):.0f}% of runs.")
    gaps = [(n, d[n]["corner"]) for n in COUNTS if d[n]["corner"]["gaps"]]
    if gaps:
        n, c = gaps[0]
        add("")
        add(f"A wider aisle can also fail where a narrower one works. With {n} trailers the corner "
            f"works at {c['narrowest']:.2f} m but not at {names([f'{g:.2f}' for g in c['gaps']])} m. "
            "There is a route there: the one for the narrower aisle, lined up with the same rack "
            f"corner, clears everything by {c['carried_gap']:.1f} cm. The coarse search misses it, so the "
            f"table gives the width from which every wider one works, up to {CORNER[-1] * 0.05:.1f} m.")
    add("")
    routes = sum(d[n]["replay"]["audited"] for n in COUNTS)
    add(f"**Second check.** Separate motion and collision code drove {routes} of these routes "
        "again in 2 mm steps. The closest any body came to a rack was "
        f"{min(d[n]['replay']['audit_gap'] for n in COUNTS):.1f} cm. The planner aims for 4.0 cm.")
    return "\n".join(out)


def readme_block(text):
    return text[text.index(BEGIN) + len(BEGIN):text.index(END)].strip()


def write_readme(data):
    text = README.read_text()
    head, tail = text[:text.index(BEGIN) + len(BEGIN)], text[text.index(END):]
    README.write_text(f"{head}\n{render(data)}\n{tail}")


def differences(old, new, path=""):
    """Compare two result trees. Another CPU's sin() can flip a borderline floor,
    so counts may move by 2 in 200 and gaps by half a centimetre. Times are skipped.
    """
    if isinstance(old, dict):
        return [x for k in old if k != "ms" for x in differences(old[k], new[k], f"{path}/{k}")]
    if isinstance(old, list):
        if len(old) != len(new):
            return [f"{path}: length {len(old)} became {len(new)}"]
        return [x for i, (a, b) in enumerate(zip(old, new)) for x in differences(a, b, f"{path}/{i}")]
    if isinstance(old, str) or old is None or new is None:
        return [] if old == new else [f"{path}: {old} became {new}"]
    slack = max(2, 0.1 * abs(old)) if "/expanded" in path else 0.5 if "/gap/" in path or \
        path.endswith("_gap") else 0 if "/corner" in path or path.endswith("width") else 2
    return [] if abs(old - new) <= slack + 1e-9 else [f"{path}: {old} became {new}"]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--trailers", type=int, choices=COUNTS, action="append")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--readme", action="store_true")
    args = ap.parse_args()
    saved = json.loads(SAVED.read_text()) if SAVED.exists() else {}
    if args.readme:
        write_readme(saved)
        return 0
    bad = []
    floor_job((1, 3.0, 0))  # compile once before the pool starts
    with Pool(os.cpu_count()) as pool:
        for n in args.trailers or COUNTS:
            t = time.time()
            new = json.loads(json.dumps(measure(n, pool)))
            print(f"{n} trailers, {time.time() - t:.0f} s: {json.dumps(new)}", flush=True)
            if args.check:
                bad += differences(saved[str(n)], new, str(n))
            else:
                saved = json.loads(SAVED.read_text()) if SAVED.exists() else {}
                saved[str(n)] = new
                SAVED.parent.mkdir(parents=True, exist_ok=True)
                SAVED.write_text(json.dumps(dict(sorted(saved.items())), indent=1) + "\n")
    if args.check:
        print("\n".join(bad) if bad else "Same as the saved numbers.")
        return 1 if bad else 0
    if len(saved) == len(COUNTS):
        print(render(saved))
        if BEGIN in README.read_text():
            write_readme(saved)
    return 0


if __name__ == "__main__":
    sys.exit(main())
