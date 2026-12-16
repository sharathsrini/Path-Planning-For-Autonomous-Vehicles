<p align="center"><img src="assets/banner.svg" width="100%" alt="Path Planning for Autonomous Vehicles: Drivable paths for a car-like robot: Hybrid A*, RRT*, Dubins"></p>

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
| [`Sharath/rrt_star.py`](Sharath/rrt_star.py) | RRT*: random sampling that rewires toward shorter paths |
| [`Sharath/dubins_path.py`](Sharath/dubins_path.py) | Shortest forward-only path between two poses with a turning radius |
| [`Sharath/pure_pursuit.py`](Sharath/pure_pursuit.py) | Path follower that steers toward a look-ahead point |
| [`frenet_optimal_trajectory.py`](frenet_optimal_trajectory.py) | Lane-relative trajectories in the Frenet frame, with [`cubic_spline_planner.py`](cubic_spline_planner.py) |
| [`Hybrid_Astar_Cart.ipynb`](Hybrid_Astar_Cart.ipynb), [`heuristic.ipynb`](heuristic.ipynb) | Notebooks used to tune the planner and its heuristic |

Screen recordings of the planner running are in the root (`path.mp4`, `local.mkv`, `Global.mkv`).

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
