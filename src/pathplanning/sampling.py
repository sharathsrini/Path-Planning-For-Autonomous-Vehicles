"""RRT*: grow a tree of drivable curves at random, and keep improving it.

After Karaman and Frazzoli, "Sampling-based algorithms for optimal motion planning" (2011),
with Dubins paths as the curves. Each new pose first picks the cheapest way in from the
poses around it, then offers itself to them as a cheaper way.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .dubins import dubins, dubins_lengths
from .vehicle import Car, Route, World


@dataclass
class RRTStar:
    samples: int = 1000
    reach: float = 12.0  # metres, longest curve added at once
    goal_share: float = 0.1  # share of samples that aim straight for the goal
    spread: float = 30.0  # how wide "around it" starts; it shrinks as the tree fills up
    rewire: bool = True  # False gives the plain RRT, which never goes back

    def plan(self, car: Car, world: World, start, goal, seed=0):
        """The best Route after all samples, or None."""
        rng = np.random.default_rng(seed)
        start, goal = np.asarray(start, float), np.asarray(goal, float)
        self.first_found = None
        if not world.free(car, [start, goal]).all():
            return None
        radius = car.tightest
        poses = np.empty((self.samples + 1, 3))
        cost = np.empty(self.samples + 1)
        parent = np.full(self.samples + 1, -1)
        children = [[] for _ in range(self.samples + 1)]
        poses[0], cost[0], n = start, 0.0, 1
        arrivals = []  # (tree index, curve length to the goal)

        def drivable(a, b):
            return world.free_route(car, dubins(a, b, radius))

        for k in range(self.samples):
            if rng.random() < self.goal_share:
                target = goal
            else:
                low, high = np.array(world.fence[:2]), np.array(world.fence[2:])
                target = np.append(rng.uniform(low, high), rng.uniform(-math.pi, math.pi))
            lengths = dubins_lengths(poses[:n], target, radius)
            near = int(np.argmin(lengths))
            if lengths[near] < 1e-6:
                continue
            new = self._toward(poses[near], target, radius)
            if not world.free(car, new[None])[0]:
                continue

            ways_in = dubins_lengths(poses[:n], new, radius)
            around = np.array([near])
            if self.rewire:
                ball = min(self.reach, self.spread * (math.log(n + 1) / (n + 1)) ** (1 / 3))
                around = np.union1d(around, np.flatnonzero(ways_in <= ball))
            for i in around[np.argsort(cost[around] + ways_in[around])]:
                if drivable(poses[i], new):
                    break
            else:
                continue
            poses[n], cost[n], parent[n] = new, cost[i] + ways_in[i], i
            children[i].append(n)

            if self.rewire:
                ways_out = dubins_lengths(new, poses[:n], radius)
                for j in np.flatnonzero((ways_out <= ball) & (cost[n] + ways_out < cost[:n] - 1e-9)):
                    if drivable(new, poses[j]):
                        children[parent[j]].remove(j)
                        parent[j] = n
                        children[n].append(j)
                        self._carry(j, cost[n] + ways_out[j] - cost[j], cost, children)

            last = float(dubins_lengths(new, goal, radius))
            if last <= self.reach and drivable(new, goal):
                arrivals.append((n, last))
                self.first_found = self.first_found or k + 1
            n += 1

        if not arrivals:
            return None
        i, _ = min(arrivals, key=lambda a: cost[a[0]] + a[1])
        stops = [goal]
        while i >= 0:
            stops.append(poses[i])
            i = parent[i]
        stops.reverse()
        arcs = [arc for a, b in zip(stops, stops[1:]) for arc in dubins(a, b, radius).arcs]
        return Route(tuple(start), arcs)

    def _toward(self, a, b, radius):
        """The pose `reach` metres along the curve from a to b, or b itself if that is nearer."""
        route = dubins(a, b, radius)
        left, arcs = self.reach, []
        for curvature, length in route.arcs:
            arcs.append((curvature, min(length, left)))
            left -= arcs[-1][1]
            if left <= 0:
                return Route(tuple(a), arcs).poses(self.reach)[-1]
        return np.array(b, float)

    @staticmethod
    def _carry(j, change, cost, children):
        """A cheaper way into j is a cheaper way into everything grown from it."""
        stack = [j]
        while stack:
            i = stack.pop()
            cost[i] += change
            stack.extend(children[i])
