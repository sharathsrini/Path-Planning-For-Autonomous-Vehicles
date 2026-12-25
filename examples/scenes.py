"""Three jobs for Hybrid A*, each drawn to its own figure in assets/.

    python examples/scenes.py
"""
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle

from pathplanning import Car, HybridAStar, World

CAR = Car()
ASSETS = Path(__file__).parents[1] / "assets"
SCENES = {
    "left_turn": ("Left turn between two buildings", World((0, 0, 32, 20), [(0, 7, 17, 20), (24, 7, 32, 20)]),
                  (3, 3.5, 0), (20.5, 15.5, math.pi / 2)),
    "u_turn": ("U-turn in a street too narrow for one sweep", World((0, 0, 32, 8.5), [(0, 0, 9, 0.6), (23, 0, 32, 0.6)]),
               (5, 2.2, 0), (5, 6.3, math.pi)),
    "parking": ("Backing into a bay 2.6 m wide", World((0, 0, 24, 11.5), [(0, 6, 10.7, 11.5), (13.3, 6, 24, 11.5)]),
                (4, 3, 0), (12, 10.4, -math.pi / 2)),
}


def draw(name, title, world, start, goal):
    route = HybridAStar().plan(CAR, world, start, goal)
    left, bottom, right, top = world.fence
    fig, ax = plt.subplots(figsize=(8, 8 * (top - bottom) / (right - left) + 0.7), facecolor="#0b0e13")
    ax.set(xlim=(left - 0.2, right + 0.2), ylim=(bottom - 0.2, top + 0.2), aspect="equal")
    ax.axis("off")
    ax.add_patch(Rectangle((left, bottom), right - left, top - bottom, fc="#11161e", ec="#39424f", lw=1.5))
    for x0, y0, x1, y1 in world.boxes:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#2a323e", ec="none"))
    poses = route.poses(0.05)
    for pose in poses[::14]:
        ax.add_patch(Polygon(CAR.corners(pose), fc="#6ea0ff", ec="none", alpha=0.08))
    here = start
    for curvature, length in route.arcs:
        piece = type(route)(here, [(curvature, length)]).poses(0.05)
        ax.plot(piece[:, 0], piece[:, 1], color="#6ea0ff" if length > 0 else "#ffb400", lw=2.4, solid_capstyle="round")
        here = piece[-1]
    ax.add_patch(Polygon(CAR.corners(start), fill=False, ec="#8b94a5", lw=1.5))
    ax.add_patch(Polygon(CAR.corners(goal), fill=False, ec="#1fd17f", lw=2))
    changes = f"{route.reversals} change{'s' * (route.reversals != 1)} of direction"
    ax.set_title(f"{title}\n{route.length:.1f} m, {changes}", color="#f1f3f7", fontsize=13)
    fig.savefig(ASSETS / f"{name}.png", dpi=130, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)
    return route


if __name__ == "__main__":
    for name, scene in SCENES.items():
        route = draw(name, *scene)
        print(f"{name}: {route.length:.1f} m, reversals: {route.reversals}")
