"""Where robots can go, from the hangar map and what the scans have shown."""

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from pipeline.hardware import RobotModel

RES = 0.2
MARGIN_M = 0.35  # odometry drift over one leg plus map error
CRANE_MARGIN_M = 0.7
X0, Y0, NX, NY = -40.0, -36.0, 400, 360


def _cell(xy):
    i = np.floor((xy[..., 0] - X0) / RES).astype(int)
    j = np.floor((xy[..., 1] - Y0) / RES).astype(int)
    return np.clip(i, 0, NX - 1), np.clip(j, 0, NY - 1)


def _centre(i, j):
    return np.stack([X0 + (np.asarray(i) + 0.5) * RES, Y0 + (np.asarray(j) + 0.5) * RES], axis=-1)


class GroundMap:
    """2D map for ground robots. Only cells seen to be clear may be entered."""

    LOW, REACH = 0.08, 12.0

    def __init__(self, hangar_points: np.ndarray, robot: RobotModel):
        self.robot = robot
        self.high = robot.top + 0.12
        self.occupied = np.zeros((NX, NY), bool)
        self.seen = np.zeros((NX, NY), bool)
        self._mark(hangar_points)
        self.occupied[[0, -1], :] = self.occupied[:, [0, -1]] = True

    def _mark(self, points):
        band = points[(points[:, 2] > self.LOW) & (points[:, 2] < self.high)]
        self.occupied[_cell(band)] = True
        return band

    def observe(self, points: np.ndarray, viewer: np.ndarray, from_ground: bool) -> None:
        band = self._mark(points)
        self.seen[_cell(points[np.abs(points[:, 2]) < 0.03])] = True
        if not from_ground:
            return
        # Anything standing in the way would have returned points, so each bearing is
        # clear up to its nearest obstacle.
        bins = 720
        offset = band[:, :2] - viewer[:2]
        reach = np.full(bins, self.REACH)
        distance = np.hypot(offset[:, 0], offset[:, 1])
        order = np.argsort(-distance)
        bearing = ((np.arctan2(offset[order, 1], offset[order, 0]) + np.pi) / (2 * np.pi) * bins).astype(int) % bins
        reach[bearing] = np.minimum(distance[order], self.REACH)
        reach = np.minimum(np.minimum(reach, np.roll(reach, 1)), np.roll(reach, -1))
        ii, jj = np.mgrid[0:NX, 0:NY]
        away = _centre(ii, jj) - viewer[:2]
        bearing = ((np.arctan2(away[..., 1], away[..., 0]) + np.pi) / (2 * np.pi) * bins).astype(int) % bins
        self.seen |= np.hypot(away[..., 0], away[..., 1]) < reach[bearing] + RES
        self.seen |= np.hypot(away[..., 0], away[..., 1]) < 1.2

    def block(self, xy, radius: float) -> None:
        ii, jj = np.mgrid[0:NX, 0:NY]
        self.occupied |= np.linalg.norm(_centre(ii, jj) - xy, axis=-1) < radius

    def free(self, others=()) -> np.ndarray:
        wall = self.occupied | ~self.seen
        free = ndimage.distance_transform_edt(~wall) * RES > self.robot.radius + MARGIN_M
        return free & (self._gap(others) > 2 * self.robot.radius + 2 * MARGIN_M)

    @staticmethod
    def _gap(others) -> np.ndarray:
        """Distance from every cell to the nearest place another robot is or will be."""
        if len(others) == 0:
            return np.full((NX, NY), np.inf)
        empty = np.ones((NX, NY), bool)
        empty[_cell(np.asarray(others, float))] = False
        return ndimage.distance_transform_edt(empty) * RES

    def routes(self, start, others=()):
        """Distance to every reachable cell, and a function that returns a route."""
        free = self.free(others)
        si, sj = _cell(np.asarray(start, float))
        # The robot may stand somewhere tight (its dock), so let it get out.
        ii, jj = np.mgrid[0:NX, 0:NY]
        free = free | ((np.hypot(ii - si, jj - sj) * RES < self.robot.radius + MARGIN_M + 2 * RES) & ~self.occupied
                       & (self._gap(others) > 2 * self.robot.radius + MARGIN_M))
        index = np.arange(NX * NY).reshape(NX, NY)
        a, b, w = [], [], []
        for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
            p = (slice(0, NX - di), slice(max(0, -dj), NY - max(0, dj)))
            q = (slice(di, NX), slice(max(0, dj), NY - max(0, -dj)))
            both = free[p] & free[q]
            a.append(index[p][both])
            b.append(index[q][both])
            w.append(np.full(both.sum(), RES * np.hypot(di, dj)))
        graph = coo_matrix((np.concatenate(w), (np.concatenate(a), np.concatenate(b))), (NX * NY, NX * NY)).tocsr()
        distance, previous = dijkstra(graph, directed=False, indices=index[si, sj], return_predecessors=True)

        def route(goal):
            gi, gj = _cell(np.asarray(goal, float))
            node = index[gi, gj]
            if not np.isfinite(distance[node]):
                return None
            cells = []
            while node >= 0:
                cells.append(node)
                node = previous[node]
            cells = np.array(cells[::-1])
            points = np.vstack([start, _centre(cells // NY, cells % NY)[1:-1].reshape(-1, 2), goal])
            return self._straighten(points, free)

        return distance.reshape(NX, NY), route

    @staticmethod
    def _straighten(points, free):
        out, i = [points[0]], 0
        while i < len(points) - 1:
            j = len(points) - 1
            while j > i + 1:
                n = int(np.linalg.norm(points[j] - points[i]) / (RES / 4)) + 2
                if free[_cell(np.linspace(points[i], points[j], n))].all():
                    break
                j -= max(1, (j - i) // 8)
            out.append(points[j])
            i = j
        return np.array(out)


class CraneMap:
    """Highest thing seen in each column. The hoist hangs on a cable, so a column must
    be clear all the way up."""

    def __init__(self, hangar_distance, robot: RobotModel):
        self.robot = robot
        self.height = np.zeros((NX, NY))
        self.seen = np.zeros((NX, NY), bool)
        self._distance = hangar_distance
        bx, by, bz = robot.base[:3, 3]
        (x0, x1), (y0, y1), (z0, z1) = (robot.limits[a] for a in "xyz")
        x, y = np.meshgrid(np.arange(x0, x1 + 0.1, 0.5) + bx, np.arange(y0, y1 + 0.1, 0.5) + by)
        middle = (robot.bottom + robot.top) / 2
        for z in np.arange(z1, z0, -0.1):  # highest level where the head clears the roof trusses
            at = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, bz + z + middle)])
            if hangar_distance(at).min() > max(robot.radius, (robot.top - robot.bottom) / 2) + 0.25:
                break
        self.travel = bz + z

    def observe(self, points: np.ndarray, from_crane: bool) -> None:
        inside = points[points[:, 2] < self.travel + 1]
        inside = inside[np.argsort(inside[:, 2])]
        i, j = _cell(inside)
        layer = np.zeros((NX, NY))
        layer[i, j] = inside[:, 2]
        self.height = np.maximum(self.height, layer)
        if from_crane:
            self.seen[i, j] = True

    def floor_level(self):
        """Lowest allowed hook height per cell. Unseen columns allow only travel height."""
        size = 2 * int(np.ceil((self.robot.radius + CRANE_MARGIN_M) / RES)) + 1
        top = ndimage.maximum_filter(self.height, size)
        seen = ndimage.binary_closing(np.pad(self.seen, 5, mode="edge"), iterations=2)[5:-5, 5:-5]
        known = ndimage.minimum_filter(seen, size)
        lowest = np.maximum(top, 1.5) + CRANE_MARGIN_M - self.robot.bottom
        return np.where(known, lowest, np.maximum(lowest, self.travel))

    def crossing(self, level, a, b) -> float:
        """Hook height needed to travel in a straight line from a to b."""
        n = int(np.linalg.norm(b - a) / (RES / 2)) + 2
        return float(level[_cell(np.linspace(a, b, n))].max())

    def route(self, a, b):
        """Corner points from a to b and the hook height they need, going round anything
        too tall to pass over. None if there is no way."""
        level = self.floor_level()
        base, limits = self.robot.base[:2, 3], self.robot.limits
        low, high = (np.array([limits[k][e] for k in "xy"]) + base for e in (0, 1))
        options = [[a, b], [a, (b[0], a[1]), b], [a, (a[0], b[1]), b]]
        for y in np.linspace(low[1], high[1], 9):
            options.append([a, (a[0], y), (b[0], y), b])
        for x in np.linspace(low[0], high[0], 9):
            options.append([a, (x, a[1]), (x, b[1]), b])
        best = None
        for corners in options:
            corners = np.array(corners, float)
            legs = list(zip(corners[:-1], corners[1:]))
            length = sum(np.abs(q - p).max() for p, q in legs)
            if best is not None and length >= best[0]:
                continue
            need = max(self.crossing(level, p, q) for p, q in legs)
            if need <= self.travel + 1e-6:
                best = (length, corners, need)
        return None if best is None else best[1:]
