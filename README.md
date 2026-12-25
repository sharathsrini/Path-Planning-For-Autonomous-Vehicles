<p align="center"><a href="https://sharathsrini.github.io/tow-train/"><img src="assets/tow_train.gif" width="100%" alt="A white tow train driven by hand clips two racks, then a blue one driven by the planner does the same job without touching"></a></p>

**[Park the tow train](https://sharathsrini.github.io/tow-train/)**: drive a truck with three trailers to the dock, then let the planner do the same job. White is a hand-driven attempt, blue is the planner. The second tab, **Will it fit?**, answers a real question: how many trailers can this truck pull through my aisle?

It is a planning aid, not a safety check. Every truck, trailer and floor here is made up.

### Where it breaks

Everything in this section comes from [`examples/limits.py`](examples/limits.py). A test fails if the two disagree.

<!-- limits:begin -->
<!-- limits:end -->

**What it leaves out.** The truck only drives forwards. Steering can jump by up to 20° between steps, and more where the final curve begins, so a real truck would have to slow down there. Loads, speed, tyre scrub and people are not modelled.

### How the tow-train planner works

It is the Hybrid A\* below, with trailers added. The code is in [`Sharath/tow_train/`](Sharath/tow_train), next to the planner it extends.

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

<p align="center"><a href="https://github.com/sharathsrini/Path-Planning-For-Autonomous-Vehicles/actions/workflows/run.yml"><img src="https://github.com/sharathsrini/Path-Planning-For-Autonomous-Vehicles/actions/workflows/run.yml/badge.svg" alt="Run the Hybrid A* planner"></a></p>

Plain A* finds the shortest path on a grid, but a car cannot follow it: it cannot turn on the spot and its steering has limits. This repo plans paths a car can actually drive. The main planner is a **Hybrid A\*** that expands the search with short arcs at different steering angles, so every branch it explores is already drivable.

### How the hybrid A* planner works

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

### What is in the repo

| File | What it does |
|---|---|
| [`Sharath/local_planner.py`](Sharath/local_planner.py) | Hybrid A* on an occupancy grid with a bicycle model |
| [`Sharath/tow_train/`](Sharath/tow_train) | The same search for a truck with trailers |
| [`playground/`](playground) | The browser page: plain JavaScript, no build step |
| [`examples/limits.py`](examples/limits.py) | Measures where the tow-train planner breaks |
| [`Sharath/rrt_star.py`](Sharath/rrt_star.py) | RRT*: random sampling that rewires toward shorter paths |
| [`Sharath/dubins_path.py`](Sharath/dubins_path.py) | Shortest forward-only path between two poses with a turning radius |
| [`Sharath/pure_pursuit.py`](Sharath/pure_pursuit.py) | Path follower that steers toward a look-ahead point |
| [`frenet_optimal_trajectory.py`](frenet_optimal_trajectory.py) | Lane-relative trajectories in the Frenet frame, with [`cubic_spline_planner.py`](cubic_spline_planner.py) |
| [`Hybrid_Astar_Cart.ipynb`](Hybrid_Astar_Cart.ipynb), [`heuristic.ipynb`](heuristic.ipynb) | Notebooks used to tune the planner and its heuristic |

Screen recordings of the planner running are in the root (`path.mp4`, `local.mkv`, `Global.mkv`).

### Rerun on every push

GitHub Actions runs [`Sharath/local_planner.py`](Sharath/local_planner.py) headless with [`ci/run_planner.py`](ci/run_planner.py) and checks every pose on the returned path against the occupancy grid with the car's full footprint, using its own footprint code rather than the planner's.

<table>
<tr><td width="70%" align="center"><img src="ci-results/hybrid_astar.png" width="100%" alt="Hybrid A* path around the walls"><br><sub>Latest run: the car swings round the left end of the wall ahead, with no part of its footprint touching a wall</sub></td></tr>
</table>

The run fails if any footprint point lands in a wall. Latest numbers: [`ci-results/summary.md`](ci-results/summary.md).

That check found two bugs that are now fixed. The footprint was turned about the map origin instead of the car's centre, so the collision check looked in the wrong place and the old path ran through the wall. The heading bins divided by 2 and multiplied by π instead of dividing by 2π. The walls were also drawn in different places from where the grid had them. With the footprint fixed, the car can't clear a wall 5 m ahead at its turning radius, so that wall now sits 10 m ahead.

### Run it

```bash
git clone https://github.com/sharathsrini/Path-Planning-For-Autonomous-Vehicles.git
cd Path-Planning-For-Autonomous-Vehicles
pip install numpy scipy matplotlib
python Sharath/local_planner.py
```

The grid, start and goal are set at the top of the script. The Frenet and spline files follow the well-known PythonRobotics implementations.

### Related

[Experiments](https://github.com/sharathsrini/Expirements) holds the earlier drafts of these planners; [results](https://github.com/sharathsrini/results) runs the hybrid A* inside ROS on a simulated car.

---

<sub>By <a href="https://github.com/sharathsrini">Sharath Srinivasan</a> · more work at <a href="https://sharathsrini.github.io">sharathsrini.github.io</a></sub>
