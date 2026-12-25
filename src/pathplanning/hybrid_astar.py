"""Hybrid A*: a grid search in which every step is an arc the car can really drive.

The idea of this repository's first planner, `Sharath/local_planner.py`, with three
additions after Dolgov, Thrun, Montemerlo and Diebel (2010): the car can reverse, the
distance still to go is measured around the obstacles, and now and then the search
tries to finish with one exact curve.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from .dubins import dubins
from .vehicle import Car, Route, World, move


@dataclass
class HybridAStar:
    cell: float = 0.5  # metres
    headings: int = 72  # directions told apart
    step: float = 0.8  # metres per move, longer than a cell's diagonal
    notches: int = 2  # steering positions on either side of straight
    steer_cost: float = 0.1  # per radian of steering, as in local_planner.py
    change_cost: float = 0.1  # per radian of steering change, as in local_planner.py
    reverse_cost: float = 2.0  # a metre backwards counts as this many
    switch_cost: float = 3.0  # metres charged for changing direction
    limit: int = 20_000  # cells opened before giving up

    def plan(self, car: Car, world: World, start, goal):
        """A Route, or None. `self.outcome` says why, and `self.opened` how hard it was."""
        self.opened, self.outcome = 0, "blocked"
        start, goal = np.asarray(start, float), np.asarray(goal, float)
        if not world.free(car, [start, goal]).all():
            return None
        to_go = self._distance_field(car, world, goal)
        if not math.isfinite(to_go(start[None])[0]):
            self.outcome = "no route"
            return None

        steering = np.linspace(-car.steer_limit, car.steer_limit, 2 * self.notches + 1)
        moves = [(math.tan(a) / car.wheelbase, a, way) for way in (1, -1) for a in steering]
        curvature, angle, way = map(np.array, zip(*moves))

        nodes = [(start, 0.0, 0.0, 1, -1, None)]  # pose, cost, steering, direction, parent, arc
        queue = [(to_go(start[None])[0], 0)]
        closed = set()
        while queue:
            _, i = heapq.heappop(queue)
            pose, cost, steer, direction, _, _ = nodes[i]
            key = self._key(pose)
            if key in closed:
                continue
            closed.add(key)
            self.opened += 1
            if self.opened > self.limit:
                self.outcome = "gave up"
                return None

            left = to_go(pose[None])[0]
            if left < 6 or self.opened % max(1, int(left)) == 1:
                finish = self._finish(car, world, pose, goal)
                if finish is not None:
                    self.outcome = "found"
                    return Route(tuple(start), self._trace(nodes, i) + finish)

            ends = move(pose, curvature, way * self.step)
            remaining = to_go(ends)
            fresh = [m for m in np.flatnonzero(np.isfinite(remaining)) if self._key(ends[m]) not in closed]
            clear = world.free_arcs(car, pose, curvature[fresh], way[fresh] * self.step)
            for m in np.array(fresh, int)[clear]:
                price = self.step * (1 if way[m] > 0 else self.reverse_cost)
                price += self.switch_cost * (way[m] != direction)
                price += self.steer_cost * abs(angle[m]) + self.change_cost * abs(angle[m] - steer)
                arc = (curvature[m], way[m] * self.step)
                nodes.append((ends[m], cost + price, angle[m], way[m], i, arc))
                heapq.heappush(queue, (cost + price + remaining[m], len(nodes) - 1))
        self.outcome = "no route"
        return None

    def _key(self, pose):
        turn = round(pose[2] / (2 * math.pi) * self.headings) % self.headings
        return math.floor(pose[0] / self.cell), math.floor(pose[1] / self.cell), turn

    @staticmethod
    def _trace(nodes, i):
        arcs = []
        while nodes[i][4] >= 0:
            arcs.append(nodes[i][5])
            i = nodes[i][4]
        return arcs[::-1]

    def _finish(self, car, world, pose, goal):
        """One exact curve to the goal, forwards or all in reverse, if nothing is in the way."""
        ahead = dubins(pose, goal, car.tightest)
        # Backing up from here to the goal is driving forwards from the goal to here.
        back = Route(tuple(pose), [(k, -d) for k, d in dubins(goal, pose, car.tightest).arcs[::-1]])
        choices = [(ahead.length, ahead), (self.reverse_cost * back.length + self.switch_cost, back)]
        for _, route in sorted(choices, key=lambda c: c[0]):
            if world.free_route(car, route):
                return [tuple(arc) for arc in route.arcs]
        return None

    def _distance_field(self, car, world, goal):
        """Metres to the goal for a point that must stay half a car's width from the boxes."""
        left, bottom, right, top = world.fence
        nx, ny = math.ceil((right - left) / self.cell), math.ceil((top - bottom) / self.cell)
        x = left + (np.arange(nx) + 0.5) * self.cell
        y = bottom + (np.arange(ny) + 0.5) * self.cell
        gx, gy = np.meshgrid(x, y, indexing="ij")
        # A cell counts as open if any point in it could be, so the estimate stays optimistic.
        room = car.width / 2 - self.cell * math.sqrt(0.5)
        open_ = np.ones((nx, ny), bool)
        for x0, y0, x1, y1 in world.boxes:
            dx = np.maximum(np.maximum(x0 - gx, gx - x1), 0)
            dy = np.maximum(np.maximum(y0 - gy, gy - y1), 0)
            open_ &= np.hypot(dx, dy) > room

        index = np.arange(nx * ny).reshape(nx, ny)
        rows, cols, dist = [], [], []
        for i, j in ((1, 0), (0, 1), (1, 1), (1, -1)):
            a = (slice(0, nx - i), slice(max(0, -j), ny - max(0, j)))
            b = (slice(i, nx), slice(max(0, j), ny + min(0, j)))
            both = open_[a] & open_[b]
            rows.append(index[a][both])
            cols.append(index[b][both])
            dist.append(np.full(both.sum(), self.cell * math.hypot(i, j)))
        graph = coo_matrix((np.concatenate(dist), (np.concatenate(rows), np.concatenate(cols))), (nx * ny,) * 2)

        def cell_of(poses):
            i = np.clip(((poses[:, 0] - left) / self.cell).astype(int), 0, nx - 1)
            j = np.clip(((poses[:, 1] - bottom) / self.cell).astype(int), 0, ny - 1)
            return i, j

        field = dijkstra(graph.tocsr(), directed=False, indices=index[cell_of(goal[None])][0])
        field = field.reshape(nx, ny)

        def to_go(poses):
            straight = np.hypot(poses[:, 0] - goal[0], poses[:, 1] - goal[1])
            return np.maximum(field[cell_of(poses)], straight)

        return to_go
