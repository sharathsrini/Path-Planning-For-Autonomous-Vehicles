<p align="center"><a href="https://sharathsrini.github.io/tow-train/"><img src="assets/tow_train.gif" width="100%" alt="A white tow train driven by hand clips two racks, then a blue one driven by the planner does the same job without touching"></a></p>

**[Park the tow train](https://sharathsrini.github.io/tow-train/)**: drive a truck with three trailers to the dock, then let the planner do the same job. White is a hand-driven attempt, blue is the planner. The second tab, **Will it fit?**, answers a real question: how many trailers can this truck pull through my aisle?

It is a planning aid, not a safety check. Every truck, trailer and floor here is made up.

### Where it breaks

Everything in this section comes from [`examples/limits.py`](examples/limits.py). A test fails if the two disagree.

<!-- limits:begin -->
**Narrowest working aisles**, in metres between racks:

| | 1 trailer | 2 trailers | 3 trailers | 4 trailers | 5 trailers |
|---|---|---|---|---|---|
| One closed right-angle corner | **1.95** | **2.25** | **2.55** | **2.80** | **2.95** |
| Random floors, at least 95% solved | 2.0 | 2.4 | 2.6 | 2.8 | 3.0 |
| Same corner, much slower search | 1.95 | 2.20 | 2.45 | 2.60 | 2.95 |
| Same corner, geometry only, no margin | 1.81 | 2.13 | 2.32 | 2.51 | 2.68 |

*Why it fails:* every trailer follows a tighter curve than the one in front, so the last one reaches the inside rack first. The last row is the best single arc, with no search. The planner asks for up to 29 cm more than that, because it keeps 4 cm clear on each side and steers in coarse steps.

**Success against aisle width.** 200 random floors per cell, seeds 0 to 199. A seed gives the same racks and the same job for every trailer count. Percent solved, with the 95% interval in brackets:

| Aisle (m) | 1 trailer | 2 trailers | 3 trailers | 4 trailers | 5 trailers |
|---|---|---|---|---|---|
| 1.8 | 0 (0–2) | 0 (0–2) | 0 (0–2) | 0 (0–2) | 0 (0–2) |
| 2.0 | 100 (98–100) | 0 (0–2) | 0 (0–2) | 0 (0–2) | 0 (0–2) |
| 2.2 | 100 (98–100) | 26.5 (21–33) | 0 (0–2) | 0 (0–2) | 0 (0–2) |
| 2.4 | 100 (98–100) | 100 (98–100) | 16 (12–22) | 0 (0–2) | 0 (0–2) |
| 2.6 | 100 (98–100) | 100 (98–100) | 99.5 (97–100) | 11.5 (8–17) | 0 (0–2) |
| 2.8 | 100 (98–100) | 100 (98–100) | 100 (98–100) | 99.5 (97–100) | 8 (5–13) |
| 3.0 | 100 (98–100) | 100 (98–100) | 100 (98–100) | 100 (98–100) | 99 (96–100) |
| 3.2 | 100 (98–100) | 100 (98–100) | 100 (98–100) | 100 (98–100) | 99.5 (97–100) |
| 3.4 | 100 (98–100) | 100 (98–100) | 100 (98–100) | 100 (98–100) | 98 (95–99) |
| 3.6 | 100 (98–100) | 100 (98–100) | 100 (98–100) | 100 (98–100) | 100 (98–100) |

*Why it fails:* of 3,685 failures, 2,469 ran out of moves to try. The other 1,216 hit the limit of 20,000 search steps per pass, so a route may exist that it did not find.

**Planning time.** The same 200 floors with 3.4 m aisles. The times come from one 4-core cloud machine running four plans at once:

| | 1 trailer | 2 trailers | 3 trailers | 4 trailers | 5 trailers |
|---|---|---|---|---|---|
| Search steps, median (10th–90th percentile) | 25 (9–63) | 22 (10–72) | 36 (11–189) | 870 (28–2,233) | 4,662 (2,061–13,092) |
| Search steps, worst | 84 | 217 | 549 | 4,239 | 40,000 |
| Time, median (10th–90th percentile) | 4 ms (3–7) | 5 ms (3–10) | 8 ms (4–21) | 113 ms (9–286) | 895 ms (383–2,659) |
| Time, worst | 16 ms | 22 ms | 54 ms | 697 ms | 6,624 ms |

*Why it slows down:* a longer train hits something on more of the moves near a corner, so the search has to back out and try more of them.

**When the real train is not the planned one.** Each solved floor is driven again with something the planner was not told. The truck steers back towards its route and the trailers follow. Slip is sideways speed as a share of forward speed on the tightest curve, drawn at random for each axle. Aisles are the 95% width from the first table. Each cell is the share of runs that touch a rack, then the median closest gap in cm (10th–90th percentile):

| | 1 trailer, 2.0 m, 200 runs | 2 trailers, 2.4 m, 200 runs | 3 trailers, 2.6 m, 199 runs | 4 trailers, 2.8 m, 199 runs | 5 trailers, 3.0 m, 198 runs |
|---|---|---|---|---|---|
| As planned | 0%, 5.2 (4.2–7.7) | 0%, 5.7 (4.2–9.5) | 0%, 5.8 (4.2–8.7) | 0%, 5.8 (4.3–8.4) | 0%, 5.9 (4.3–8.9) |
| Slip out, up to 2% | 0%, 5.9 (4.7–8.5) | 0%, 7.0 (5.1–10.6) | 0%, 7.3 (5.4–10.1) | 0%, 7.3 (5.4–10.3) | 0%, 7.7 (5.1–10.7) |
| Slip out, up to 5% | 0%, 6.1 (4.7–9.7) | 0%, 8.3 (4.9–12.7) | 0%, 7.7 (5.4–11.7) | 0%, 7.6 (5.0–11.9) | 0%, 7.8 (4.9–14.3) |
| Slip out, up to 10% | 1%, 6.2 (4.4–9.9) | 0%, 8.3 (4.5–14.3) | 0%, 7.5 (5.0–13.4) | 0%, 7.2 (4.4–12.3) | 1%, 7.8 (4.5–15.2) |
| Slip out, up to 5%, trailers only | 0%, 6.0 (4.7–8.6) | 0%, 7.8 (5.3–12.1) | 0%, 7.8 (5.4–11.2) | 0%, 7.7 (5.4–11.8) | 0%, 8.0 (5.2–13.3) |
| Slip in, up to 5% | 18%, 2.4 (0.0–6.0) | 40%, 1.2 (0.0–6.3) | 52%, 0.0 (0.0–5.5) | 58%, 0.0 (0.0–5.4) | 66%, 0.0 (0.0–4.7) |
| One trailer 10% longer | 79%, 0.0 (0.0–3.9) | 64%, 0.0 (0.0–5.4) | 49%, 0.1 (0.0–5.5) | 43%, 0.7 (0.0–6.8) | 29%, 1.3 (0.0–7.3) |
| One trailer 10% shorter | 0%, 6.3 (4.8–10.2) | 0%, 8.2 (5.3–13.8) | 0%, 7.8 (5.4–11.6) | 0%, 7.8 (5.4–11.3) | 0%, 8.0 (5.2–11.6) |

*Why it fails:* a trailer 10% longer than planned cuts the corner further, and the route leaves only a few centimetres. Between 29% and 79% of runs touch a rack. Measure your trailers.

**What I did not expect.** I thought any sideways slip would hurt. Slip of up to 5% towards the outside of the turn made the median gap larger for 5 of 5 trailer counts, and no run touched a rack. The tight spot is the rack on the inside, and this slip moves the trailers away from it. The same slip towards the inside, as on a sloping floor, touches in 18% to 66% of runs.

A wider aisle can also fail where a narrower one works. With 4 trailers the corner works at 2.60 m but not at 2.70 and 2.75 m. There is a route there: the one for the narrower aisle, lined up with the same rack corner, clears everything by 4.7 cm. The coarse search misses it, so the table gives the width from which every wider one works, up to 4.0 m.

**Second check.** Separate motion and collision code drove 100 of these routes again in 2 mm steps. The closest any body came to a rack was 3.9 cm. The planner aims for 4.0 cm.
<!-- limits:end -->

**What it leaves out.** The truck only drives forwards. Steering can jump by up to 20° between steps, and more where the final curve begins, so a real truck would have to slow down there. Loads, speed, tyre scrub and people are not modelled.

### How the tow-train planner works

It is this repo's [first Hybrid A\*](#the-first-planner-2018), with trailers added. The code is in [`Sharath/tow_train/`](Sharath/tow_train), next to the planner it extends.

- **State.** The old planner searched over (x, y, heading). This one also carries the heading of every trailer. Trailer `i` hangs on a hitch `a` behind the axle in front, with its own axle `L` behind that hitch:

  ```
  Δ  = θ[i−1] − θ[i]
  ω[i] = (v[i−1] · sin Δ − a[i−1] · ω[i−1] · cos Δ) / L[i]
  v[i] =  v[i−1] · cos Δ + a[i−1] · ω[i−1] · sin Δ
  ```

- **Moves.** Same as before: 0.8 m steps, and the steering changes by at most 20° a step.
- **Collisions.** Every 5 cm it checks the truck, every trailer and every drawbar against the racks, with 4 cm to spare. It also checks bodies further apart in the train against each other.
- **Guide.** The distance-to-go estimate charges extra close to racks. A long train needs the wide line, and the plain shortest path hugs the corner.
- **Saying no.** If the search runs out of moves it answers "no route". If it reaches its step limit it answers "gave up". It never runs forever.

```bash
pip install -r ci/requirements-tow-train.txt
python -m pytest tests                     # formulas, planner, browser code, README
python examples/limits.py --trailers 2     # measure one trailer count
python -m http.server -d playground        # the page, at http://localhost:8000
```

```python
from Sharath.tow_train import Train, plan
from Sharath.tow_train.worlds import corner

train = Train.standard(3)
p = plan(train, corner(train, 2.8))
print(p.status, p.length)                  # p.route is rows of [curvature, length]
```

The page runs a JavaScript port of the same search, [`playground/towtrain.js`](playground/towtrain.js), in a web worker. A test runs both and compares them.

---

<p align="center"><img src="assets/banner.svg" width="100%" alt="Path Planning for Autonomous Vehicles: Drivable paths for a car-like robot: Hybrid A*, RRT*, Dubins"></p>

## The planners

Plain A* finds the shortest path on a grid, but a car cannot follow it: it cannot turn on the spot and its steering has limits. `pathplanning` is a small package of planners whose every path a car can drive. It needs only numpy and scipy.

```bash
pip install git+https://github.com/sharathsrini/Path-Planning-For-Autonomous-Vehicles.git
```

```python
from math import pi
from pathplanning import Car, HybridAStar, World

car = Car(wheelbase=2.7, width=1.8)
street = World(fence=(0, 0, 24, 11.5), boxes=[(0, 6, 10.7, 11.5), (13.3, 6, 24, 11.5)])

route = HybridAStar().plan(car, street, start=(4, 3, 0), goal=(12, 10.4, -pi / 2))
print(route.length, route.reversals)     # rows of [curvature, length] are in route.arcs
print(route.poses(every=0.1))            # x, y, heading along the way
```

<p align="center"><img src="assets/parking.png" width="80%" alt="The car pulls past a bay, then reverses into it"><br><sub>That example. Blue is forwards, amber is reverse. <a href="examples/scenes.py"><code>examples/scenes.py</code></a> draws it.</sub></p>

<table>
<tr><td width="50%" align="center"><img src="assets/left_turn.png" width="100%" alt="A left turn between two buildings"></td><td width="50%" align="center"><img src="assets/u_turn.png" width="100%" alt="A three-point turn in a narrow street"></td></tr>
</table>

| Module | What it does | Worked out from |
|---|---|---|
| [`hybrid_astar.py`](src/pathplanning/hybrid_astar.py) | Searches with short arcs, forwards and in reverse, around obstacles | This repo's 2018 planner; Dolgov et al. 2010 |
| [`sampling.py`](src/pathplanning/sampling.py) | RRT*: grows a tree of curves at random and keeps improving it | Karaman and Frazzoli 2011 |
| [`dubins.py`](src/pathplanning/dubins.py) | The shortest forward path between two poses, with nothing in the way | Dubins 1957; Shkel and Lumelsky 2001 |
| [`lanes.py`](src/pathplanning/lanes.py) | Lane changes: many smooth manoeuvres beside a road, and the best that works | Werling et al. 2010 |
| [`spline.py`](src/pathplanning/spline.py) | A smooth curve through waypoints, with heading and curvature | Natural cubic splines |
| [`follow.py`](src/pathplanning/follow.py) | Pure pursuit: steers a car along a path | Coulter 1992 |
| [`vehicle.py`](src/pathplanning/vehicle.py) | The car, the obstacles, and collision checks that miss nothing between poses | Geometry |

### Where the planners break

These numbers come from [`examples/planners.py`](examples/planners.py). A test fails if the two disagree. Times are from one core of a small cloud machine.

<!-- planners:begin -->
**200 random yards.** 200 of them have a way through that at least one planner found. “Longer” compares each route with the shortest one any planner found for the same yard.

| Planner | Found a way | Longer than the best, median | Worst | Median time |
|---|--:|--:|--:|--:|
| Hybrid A* | 193 of 200 | 0% | 2% | 0.65 s |
| Hybrid A*, 24 headings | 200 of 200 | 1% | 55% | 0.31 s |
| RRT*, 100 samples | 97 of 200 | 8% | 76% | 0.12 s |
| RRT*, 300 samples | 137 of 200 | 5% | 69% | 0.56 s |
| RRT*, 1000 samples | 169 of 200 | 4% | 48% | 2.14 s |
| RRT, 1000 samples | 169 of 200 | 8% | 122% | 1.80 s |

**What I did not expect.** The coarser search solves more yards, 200 against 193. All 7 yards the fine one missed hit its limit of 20,000 cells. With three times as many headings there are three times as many cells to look into, and it ran out. The price of the coarse one is a longer drive now and then.

*Why RRT\* fails on a small budget:* it throws poses into the yard at random. With 100 of them, 103 yards had none in the right place.

**A gap in a wall**, from 20 random starts:

| Gap, in car widths | Spare on each side | Hybrid A* | RRT*, 1000 samples |
|--:|--:|--:|--:|
| 2.0 | 90 cm | 20 of 20 | 18 of 20 |
| 1.5 | 45 cm | 20 of 20 | 13 of 20 |
| 1.25 | 22 cm | 20 of 20 | 6 of 20 |
| 1.15 | 13 cm | 20 of 20 | 3 of 20 |
| 1.1 | 9 cm | 20 of 20 | 3 of 20 |
| 1.05 | 5 cm | 20 of 20 | 2 of 20 |

*Why RRT\* fails here:* a random pose has to land in the gap at nearly the right angle. The grid search simply tries the squares next to the ones it knows.

**Pure pursuit on an S-bend** of 15 m radius: the furthest the car strays from the line, in metres.

| Speed | Looking 1 m ahead | 2 m | 4 m | 8 m |
|--:|--:|--:|--:|--:|
| 3 m/s | 0.02 | 0.03 | 0.16 | 0.79 |
| 6 m/s | 0.37 | 0.08 | 0.11 | 0.65 |
| 9 m/s | 6.34 | 0.14 | 0.17 | 0.52 |
| 12 m/s | 10.27 | 1.83 | 0.34 | 0.41 |

*Why it fails at both ends:* the wheels need 0.2 s to get there. Looking 1 m ahead at 9 m/s gives them half of that, and the car swings wider and wider. Looking 8 m ahead is calm but cuts the corners.

**Checking only some poses.** The same yards, planned by Hybrid A* with the usual shortcut: test the car every so often and assume the best in between.

| Tested every | Routes that touch a box | Deepest cut |
|--:|--:|--:|
| 40 cm | 18 of 193 | 8.3 cm |
| 20 cm | 4 of 193 | 1.3 cm |
| 10 cm | 5 of 193 | 1.0 cm |

*Why:* a corner can pass through a box between two tests. The planners here check the whole sweep instead, and none of their routes touches.
<!-- planners:end -->

**How it is tested.** Dubins paths are compared with a brute-force search over all six kinds on 1,000 random pairs of poses. Splines are compared with SciPy, motion with a numerical integrator, and lane changes with numerical derivatives. Every route is driven again in 2 cm steps against polygons from Shapely, which shares no code with the planners. [`ci/break_it.py`](ci/break_it.py) then breaks the code in eight places and expects the tests to notice each time.

---

## The first planner, 2018

This is where the repo began: [`Sharath/local_planner.py`](Sharath/local_planner.py), one script that still runs on every push. The tow train extends it.

<p align="center"><a href="https://github.com/sharathsrini/Path-Planning-For-Autonomous-Vehicles/actions/workflows/run.yml"><img src="https://github.com/sharathsrini/Path-Planning-For-Autonomous-Vehicles/actions/workflows/run.yml/badge.svg" alt="Run the Hybrid A* planner"></a></p>

### How it works

```mermaid
flowchart LR
    S(["Start pose<br/>x, y, heading"]) --> E["Expand<br/>short arcs at steering angles<br/>within ±45°"]
    E --> C{"Hits an<br/>obstacle cell?"}
    C -- yes --> X["Drop branch"]
    C -- no --> D["Seen this x, y, heading<br/>cell before?"]
    D -- yes --> X
    D -- no --> F["Cost = distance so far<br/>+ distance to goal<br/>+ penalty for steering and for changing it"]
    F --> Q["Priority queue"]
    Q --> E
    Q --> G(["Goal reached:<br/>trace the path back"])
```

The search space is (x, y, heading), with heading split into 360 one-degree cells. Penalising large and sudden steering changes keeps the path smooth enough for a controller to follow.

### Results

Blue lines are branches the planner explored, red is the path it chose, black circles are obstacles.

<table>
<tr><td width="50%" align="center"><img src="results/90_left_turn.png" width="100%" alt="90° left turn around two obstacles"><br><sub>90° left turn around two obstacles</sub></td><td width="50%" align="center"><img src="results/Uturn.png" width="100%" alt="U-turn in a tight space"><br><sub>U-turn in a tight space</sub></td></tr>
<tr><td width="50%" align="center"><img src="results/straight_obstacle_zoom.png" width="100%" alt="Passing an obstacle on a straight"><br><sub>Passing an obstacle on a straight</sub></td><td width="50%" align="center"><img src="results/90_left_turn_steer.png" width="100%" alt="Steering command over the left turn"><br><sub>Steering command over the left turn</sub></td></tr>
</table>

Every scenario in [`results/`](results) has three plots: the path, the steering angle and the heading over time.

### What else is in the repo

| Folder | What it holds |
|---|---|
| [`Sharath/tow_train/`](Sharath/tow_train) | The 2018 search for a truck with trailers |
| [`playground/`](playground) | The browser page: plain JavaScript, no build step |
| [`examples/`](examples) | The scenes above, and the scripts that measure where things break |
| [`archive/`](archive) | The notebooks used to tune the 2018 planner, and its ROS version |

### Rerun on every push

GitHub Actions runs [`Sharath/local_planner.py`](Sharath/local_planner.py) headless with [`ci/run_planner.py`](ci/run_planner.py) and checks every pose on the returned path against the occupancy grid with the car's full footprint, using its own footprint code rather than the planner's.

<table>
<tr><td width="70%" align="center"><img src="ci-results/hybrid_astar.png" width="100%" alt="Hybrid A* path around the walls"><br><sub>Latest run: the car swings round the left end of the wall ahead, with no part of its footprint touching a wall</sub></td></tr>
</table>

The run fails if any footprint point lands in a wall. Latest numbers: [`ci-results/summary.md`](ci-results/summary.md).

That check found two bugs that are now fixed. The footprint was turned about the map origin instead of the car's centre, so the collision check looked in the wrong place and the old path ran through the wall. The heading bins divided by 2 and multiplied by π instead of dividing by 2π. The walls were also drawn in different places from where the grid had them. With the footprint fixed, the car can't clear a wall 5 m ahead at its turning radius, so that wall now sits 10 m ahead.

### Run it all

```bash
git clone https://github.com/sharathsrini/Path-Planning-For-Autonomous-Vehicles.git
cd Path-Planning-For-Autonomous-Vehicles
pip install -r ci/requirements-tow-train.txt -e .
python -m pytest tests
python examples/scenes.py                  # the three figures
python Sharath/local_planner.py            # the 2018 planner; its grid, start and goal are at the top
```

### Related

[Experiments](https://github.com/sharathsrini/Expirements) holds the earlier drafts of these planners; [results](https://github.com/sharathsrini/results) runs the hybrid A* inside ROS on a simulated car.

### Licence and credits

[MIT](LICENSE). Until December 2026 this repo also held nine files that closely followed [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) by Atsushi Sakai and contributors, also MIT: Dubins paths, RRT*, the Frenet planner, the spline, pure pursuit and the unicycle model. They are gone, and the package above was written from the papers instead. The old files are still in the git history, under that project's licence. If you want a wide collection of robotics algorithms to learn from, start there.

---

<sub>By <a href="https://github.com/sharathsrini">Sharath Srinivasan</a> · more work at <a href="https://sharathsrini.github.io">sharathsrini.github.io</a></sub>
