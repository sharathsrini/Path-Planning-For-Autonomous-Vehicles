"""Breaks the code on purpose, one place at a time, and expects the tests to notice.

    python ci/break_it.py
"""
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).parents[1]
BREAKS = [
    ("dubins.py", "heading = bearing + first * tilt", "heading = bearing - first * tilt", "dubins"),
    ("vehicle.py", "sure = self.free(car, poses, abs(size) / 2 * fastest)", "sure = self.free(car, poses)", "swept"),
    ("vehicle.py", "np.sinc(turned / (2 * np.pi))", "np.ones_like(turned)", "equations_of_motion"),
    ("spline.py", "2 * (gaps[:-1] + gaps[1:])", "2 * gaps[:-1]", "spline_matches"),
    ("follow.py", "2 * left", "left", "pursuit"),
    ("hybrid_astar.py", "for k, d in dubins(goal, pose, car.tightest).arcs[::-1]", "for k, d in dubins(goal, pose, car.tightest).arcs", "bay"),
    ("lanes.py", "forward, left = along - d0 * turn, d1", "forward, left = along + d0 * turn, d1", "road_to_world"),
    ("lanes.py", "now.acceleration), (speed, 0), duration), duration, t)", "now.acceleration), (speed, 0), duration), duration, np.minimum(t, duration))", "lane_change"),
]

missed = 0
for name, good, bad, tests in BREAKS:
    with tempfile.TemporaryDirectory() as folder:
        shutil.copytree(ROOT / "src", Path(folder) / "src")
        target = Path(folder) / "src" / "pathplanning" / name
        text = target.read_text()
        assert text.count(good) == 1, f"{name}: the line to break has changed: {good}"
        target.write_text(text.replace(good, bad))
        run = subprocess.run(
            [sys.executable, "-m", "pytest", "-q", "-x", "-k", tests, str(ROOT / "tests" / "test_pathplanning.py"),
             "-p", "no:cacheprovider", "-o", f"pythonpath={Path(folder) / 'src'}"],
            capture_output=True, text=True, cwd=folder,
        )
        caught = run.returncode == 1 and "failed" in run.stdout
        missed += not caught
        print(f"{'caught' if caught else 'MISSED'}  {name}: {good}  ->  {bad}", flush=True)
sys.exit(missed)
