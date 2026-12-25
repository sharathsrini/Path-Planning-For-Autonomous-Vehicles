"""Pure pursuit: steer along the circle that passes through a point further down the path.

After Coulter, "Implementation of the pure pursuit path tracking algorithm" (1992).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .vehicle import Car, move


@dataclass
class PurePursuit:
    look_ahead: float = 4.0  # metres, at walking pace
    look_time: float = 0.3  # seconds added to it at speed

    def steer(self, car: Car, pose, speed, path, nearest):
        """Steering angle, and the index of the closest path point to start from next time."""
        window = path[nearest : nearest + 200, :2]
        nearest += int(np.argmin(np.hypot(*(window - pose[:2]).T)))
        distance = self.look_ahead + self.look_time * speed
        beyond = np.hypot(*(path[nearest:, :2] - pose[:2]).T) >= distance
        aim = path[nearest + int(np.argmax(beyond))] if beyond.any() else path[-1]
        dx, dy = aim[0] - pose[0], aim[1] - pose[1]
        left = -dx * math.sin(pose[2]) + dy * math.cos(pose[2])
        # A circle that starts along the car and passes through the point has this curvature.
        curvature = 2 * left / max(dx * dx + dy * dy, 1e-9)
        return float(np.clip(math.atan(car.wheelbase * curvature), -car.steer_limit, car.steer_limit)), nearest


def follow(car: Car, path, speed, pursuit=None, start=None, lag=0.2, dt=0.02, limit=120.0):
    """Drives a car with slow steering along `path`. Returns poses and distances from the path.

    The wheels move towards the wanted angle and cover most of the gap in `lag` seconds.
    """
    pursuit = pursuit or PurePursuit()
    path = np.asarray(path, float)
    pose, wheel, nearest = np.array(path[0] if start is None else start, float), 0.0, 0
    poses, off = [pose], []
    for _ in range(int(limit / dt)):
        wanted, nearest = pursuit.steer(car, pose, speed, path, nearest)
        wheel += (wanted - wheel) * (1 - math.exp(-dt / lag) if lag else 1.0)
        off.append(distance_to_path(pose, path, nearest))
        if math.hypot(*(path[-1, :2] - pose[:2])) < max(speed * dt, 0.3) or nearest == len(path) - 1:
            break
        pose = move(pose, math.tan(wheel) / car.wheelbase, speed * dt)
        poses.append(pose)
    return np.array(poses), np.array(off)


def distance_to_path(pose, path, i):
    """Distance to the line between path points, near point i."""
    best = math.inf
    for a, b in zip(path[max(0, i - 1) : i + 1, :2], path[max(1, i) : i + 2, :2]):
        line = b - a
        share = np.clip(np.dot(pose[:2] - a, line) / max(np.dot(line, line), 1e-12), 0, 1)
        best = min(best, math.hypot(*(a + share * line - pose[:2])))
    return best
