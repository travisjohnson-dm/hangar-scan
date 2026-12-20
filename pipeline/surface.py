"""Map of the object's surface as small patches, and how well each has been scanned.

A patch is one cell of surface facing one way. Its `missing` value is the expected
share of the patch with no scan point within the detail distance (3 mm).
"""

import numpy as np
from scipy.spatial import cKDTree

MAX_INCIDENCE_COS = np.cos(np.radians(70))
MAX_STANDOFF_M = 12.0
_BIN = np.radians(1.5)  # depth-buffer cell for occlusion
_TABLE = None


def thin(points: np.ndarray, size: float) -> np.ndarray:
    """Indices of one measured point per cube."""
    cell = np.floor(points / size).astype(np.int64) + (1 << 20)
    key = (cell[:, 0] << 42) | (cell[:, 1] << 21) | cell[:, 2]
    return np.unique(key, return_index=True)[1]


def normals_towards(points: np.ndarray, viewer: np.ndarray, k: int = 10):
    """Unit normals from each point's neighbours, facing the viewer, and flatness
    (0 is a perfect plane)."""
    if len(points) < 4:
        return np.zeros((len(points), 3)), np.ones(len(points))
    k = min(k, len(points))
    _, index = cKDTree(points).query(points, k=k, workers=-1)
    near = points[index] - points[index].mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(np.einsum("nki,nkj->nij", near, near))
    normal = vectors[:, :, 0]
    normal = normal * np.where(np.einsum("ij,ij->i", normal, viewer - points) < 0, -1, 1)[:, None]
    return normal, np.sqrt(np.maximum(values[:, 0], 0) / np.maximum(values[:, 1], 1e-18))


def grid_coverage(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Share of a surface within distance 1 of an a x b grid of points."""
    global _TABLE
    if _TABLE is None:
        side = np.linspace(0, 12, 121)
        u, v = np.meshgrid((np.arange(24) + 0.5) / 48, (np.arange(24) + 0.5) / 48)
        _TABLE = np.array([[np.mean((x * u) ** 2 + (y * v) ** 2 <= 1) for y in side] for x in side])
    i, j = (np.clip(np.rint(s * 10), 0, 120).astype(int) for s in (a, b))
    return _TABLE[i, j]


class SurfaceMap:
    def __init__(self, detail_m: float):
        self.detail = detail_m * 0.95  # leave room for noise
        self.cell = None
        self.key = np.empty(0, np.int64)
        self.centre = np.empty((0, 3))
        self.normal = np.empty((0, 3))
        self.missing = np.empty(0)
        self.tries = np.empty(0, int)
        self._next_key = 0

    def _keys(self, points, normals):
        cell = np.floor(points / self.cell).astype(np.int64) + (1 << 18)
        axis = np.abs(normals).argmax(axis=1)
        side = 2 * axis + (normals[np.arange(len(normals)), axis] > 0)
        return (((cell[:, 0] << 19) | cell[:, 1]) << 19 | cell[:, 2]) * 6 + side

    def observe(self, points: np.ndarray, viewer: np.ndarray, spacing_rad: float | None, expected=None) -> None:
        """Add one scan's object points. spacing_rad is None for a scan whose points
        don't go into the result (a search scan)."""
        if len(points) < 20:
            return
        if self.cell is None:  # about 30k patches whatever the size of the object
            area = len(thin(points, 0.2)) * 0.04
            self.cell = float(np.clip(np.sqrt(3 * area / 30000), 0.05, 0.25))
        points = points[thin(points, self.cell / 3)]
        normal, flat = normals_towards(points, viewer)
        order = np.argsort(flat, kind="stable")  # let the flattest point speak for its cell
        points, normal = points[order], normal[order]
        _, first = np.unique(self._keys(points, normal), return_index=True)
        points, normal = points[first], normal[first]

        # Near edges two scans rarely agree on a direction, so a patch counts as seen if
        # any similar-facing surface turned up next to it, and only unfamiliar surface is
        # added. Otherwise the map fills with patches no scan can ever tick off.
        seen = np.zeros(len(self.key), bool)
        if len(self.key):
            near, at = self._similar(self.centre, self.normal, points, normal)
            seen = near
            if spacing_rad is not None:
                self.missing[near] *= 1 - self._share(points[at[near]], normal[at[near]], viewer, spacing_rad)
            familiar, _ = self._similar(points, normal, self.centre, self.normal)
        else:
            familiar = np.zeros(len(points), bool)
        if expected is not None:  # should have been seen but wasn't
            keys, share = expected
            failed = np.isin(self.key, keys[share > 0.5]) & ~seen
            self.tries[failed] += 1
        points, normal = points[~familiar], normal[~familiar]
        share = self._share(points, normal, viewer, spacing_rad) if spacing_rad is not None else np.zeros(len(points))
        self.key = np.concatenate([self.key, self._next_key + np.arange(len(points))])
        self._next_key += len(points)
        self.centre = np.concatenate([self.centre, points])
        self.normal = np.concatenate([self.normal, normal])
        self.missing = np.concatenate([self.missing, 1 - share])
        self.tries = np.concatenate([self.tries, np.zeros(len(points), int)])

    def _similar(self, points, normals, others, other_normals):
        """For each point: is one of its nearest others close and facing a similar way,
        and which."""
        k = min(6, len(others))
        distance, index = cKDTree(others).query(points, k=k, distance_upper_bound=1.3 * self.cell, workers=-1)
        distance, index = distance.reshape(len(points), k), index.reshape(len(points), k)
        found = np.isfinite(distance)
        index = np.where(found, index, 0)
        agree = found & (np.einsum("ij,ikj->ik", normals, other_normals[index]) > 0.5)
        return agree.any(axis=1), index[np.arange(len(points)), agree.argmax(axis=1)]

    def _share(self, points, normal, viewer, spacing_rad):
        to = viewer - points
        distance = np.linalg.norm(to, axis=-1)
        cos = np.einsum("...ij,...ij->...i", normal, to) / np.maximum(distance, 1e-9)
        a = spacing_rad * distance / self.detail
        share = grid_coverage(a, a / np.maximum(cos, 0.05))
        return np.where((cos > MAX_INCIDENCE_COS) & (distance < MAX_STANDOFF_M), share, 0.0)

    @property
    def wanted(self) -> np.ndarray:
        """Area still to be scanned per patch, in patches."""
        return self.missing * np.array([1.0, 0.5, 0.0])[np.minimum(self.tries, 2)]

    def upper_gain(self, viewers: np.ndarray, spacing_rad: float, wanted: np.ndarray) -> np.ndarray:
        """Gain per viewpoint ignoring occlusion: an upper bound on the real gain."""
        use = wanted > 0.05
        centre, normal, weight = self.centre[use], self.normal[use], wanted[use]
        out = np.zeros(len(viewers))
        for i, v in enumerate(viewers):
            near = np.einsum("ij,ij->i", centre - v, centre - v) < MAX_STANDOFF_M**2
            out[i] = self._share(centre[near], normal[near], v, spacing_rad) @ weight[near]
        return out

    def predict(self, viewer: np.ndarray, spacing_rad: float) -> np.ndarray:
        """Expected coverage of every patch from a viewpoint, with occlusion."""
        share = np.zeros(len(self.key))
        to = self.centre - viewer
        distance = np.linalg.norm(to, axis=1)
        near = np.flatnonzero(distance < MAX_STANDOFF_M)
        if len(near) == 0:
            return share
        near = near[np.argsort(-distance[near])]  # far first, so near ones overwrite
        to, d = to[near], distance[near]
        azimuth = np.arctan2(to[:, 1], to[:, 0])
        elevation = np.arcsin(np.clip(to[:, 2] / np.maximum(d, 1e-9), -1, 1))
        rows, columns = int(np.pi / _BIN) + 1, int(2 * np.pi / _BIN) + 1
        row = ((elevation + np.pi / 2) / _BIN).astype(int)
        column = ((azimuth + np.pi) / _BIN).astype(int)
        size = np.clip(np.ceil(0.5 * self.cell / np.maximum(d, 0.1) / _BIN), 0, 6).astype(int)
        depth = np.full((rows, columns), np.inf)
        most = int(size.max())
        for dr in range(-most, most + 1):
            for dc in range(-most, most + 1):
                big = size >= max(abs(dr), abs(dc))
                if big.any():
                    r, c = np.clip(row[big] + dr, 0, rows - 1), (column[big] + dc) % columns
                    layer = np.full((rows, columns), np.inf)
                    layer[r, c] = d[big]
                    np.minimum(depth, layer, out=depth)
        normal = self.normal[near]
        cos = np.abs(np.einsum("ij,ij->i", normal, to)) / np.maximum(d, 1e-9)
        slack = self.cell * (1 + 1 / np.maximum(cos, 0.3))
        clear = d <= depth[row, column] + slack
        # The scanner can't see inside its blind cone (30 deg about straight down, or up
        # for an inverted one); ignored here, the observation step catches it.
        share[near] = np.where(clear, self._share(self.centre[near], normal, viewer, spacing_rad), 0.0)
        return share
