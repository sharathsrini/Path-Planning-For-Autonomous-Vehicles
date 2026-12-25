"""A smooth curve through waypoints, with its heading and curvature.

Each stretch between two waypoints is a cubic. Asking for matching slope and bend where
they meet gives one equation per waypoint for the unknown bends, and each equation only
involves its neighbours, so the system is solved in one sweep. The ends are left unbent.
"""
from __future__ import annotations

import numpy as np
from scipy.linalg import solve_banded


class Spline:
    def __init__(self, points):
        self.points = np.asarray(points, float)
        if len(self.points) < 2:
            raise ValueError("a curve needs at least two points")
        gaps = np.hypot(*np.diff(self.points, axis=0).T)
        if (gaps == 0).any():
            raise ValueError("two waypoints in a row are the same")
        self.knots = np.concatenate([[0.0], np.cumsum(gaps)])
        self.length = float(self.knots[-1])
        self._gaps = gaps

        n = len(self.points)
        slopes = np.diff(self.points, axis=0) / gaps[:, None]
        self.bends = np.zeros((n, 2))
        if n > 2:
            band = np.zeros((3, n - 2))
            band[0, 1:] = gaps[1:-1]
            band[1] = 2 * (gaps[:-1] + gaps[1:])
            band[2, :-1] = gaps[1:-1]
            self.bends[1:-1] = solve_banded((1, 1), band, 6 * np.diff(slopes, axis=0))

    def _parts(self, s):
        s = np.asarray(s, float)
        i = np.clip(np.searchsorted(self.knots, s, side="right") - 1, 0, len(self._gaps) - 1)
        gap = self._gaps[i][..., None]
        after = (s - self.knots[i])[..., None]
        return gap, after, gap - after, self.points[i], self.points[i + 1], self.bends[i], self.bends[i + 1]

    def __call__(self, s):
        """Positions at distances s along the straight lines between waypoints."""
        h, a, b, p, q, m, n = self._parts(s)
        return (b * p + a * q) / h + ((b**3 / h - b * h) * m + (a**3 / h - a * h) * n) / 6

    def velocity(self, s):
        h, a, b, p, q, m, n = self._parts(s)
        return (q - p) / h + ((h - 3 * b**2 / h) * m + (3 * a**2 / h - h) * n) / 6

    def bend(self, s):
        h, a, b, _, _, m, n = self._parts(s)
        return (b * m + a * n) / h

    def heading(self, s):
        v = self.velocity(s)
        return np.arctan2(v[..., 1], v[..., 0])

    def curvature(self, s):
        v, w = self.velocity(s), self.bend(s)
        return (v[..., 0] * w[..., 1] - v[..., 1] * w[..., 0]) / np.hypot(v[..., 0], v[..., 1]) ** 3
