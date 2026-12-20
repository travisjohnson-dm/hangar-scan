"""TRUTH SIDE. Continuous collision detection for every robot against the object,
the hangar and the other robots.

Each check yields a clearance. No sphere can travel further than its robot's motion
bound, so nothing is checked again until that clearance could be used up. Thin
surfaces therefore can't be skipped over, whatever the time step.
"""

from dataclasses import dataclass, field
from itertools import combinations

import numpy as np
import open3d as o3d
from scipy.spatial.distance import cdist

from sim.platforms import Platform
from sim.scene import Scene

MIN_ADVANCE_M = 0.002  # robots stop within about this distance of what they hit
MARGIN_M = 0.0005  # re-measure this early, so rounding never looks like contact


@dataclass
class Contact:
    fraction: float  # where in the step it happened, 0..1
    robot: str
    link: str
    other: str  # "object", "hangar" or a robot id
    other_link: str
    position: np.ndarray


@dataclass
class _Pair:
    """One thing that must stay clear of another. b is None for static geometry."""

    a: int
    b: int | None
    other: str
    slack: float = 0.0  # distance the two can still close before a new check


@dataclass
class CollisionChecker:
    scene: Scene
    platforms: list[Platform]
    _pairs: list[_Pair] = field(default_factory=list)

    def __post_init__(self):
        self._static = {}
        for name, mesh in (("object", self.scene.object_mesh), ("hangar", self.scene.hangar_mesh)):
            rays = o3d.t.geometry.RaycastingScene()
            rays.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
            self._static[name] = rays
        for i, p in enumerate(self.platforms):
            if len(p.sphere_radius):
                self._pairs.append(_Pair(i, None, "object"))
                if p.sphere_hits_hangar.any():
                    self._pairs.append(_Pair(i, None, "hangar"))
        for i, j in combinations(range(len(self.platforms)), 2):
            if len(self.platforms[i].sphere_radius) and len(self.platforms[j].sphere_radius):
                self._pairs.append(_Pair(i, j, self.platforms[j].id))

    def _measure(self, pair: _Pair, q: list[np.ndarray], cache: dict):
        """Clearance (negative when touching), sphere index on a, sphere index on b."""

        def centres(i):
            if i not in cache:
                cache[i] = self.platforms[i].spheres(q[i])
            return cache[i]

        a = self.platforms[pair.a]
        if pair.b is not None:
            gap = cdist(centres(pair.a), centres(pair.b))
            gap -= a.sphere_radius[:, None] + self.platforms[pair.b].sphere_radius
            i, j = np.unravel_index(np.argmin(gap), gap.shape)
            return gap[i, j], i, j
        use = np.arange(len(a.sphere_radius))
        if pair.other == "hangar":
            use = np.flatnonzero(a.sphere_hits_hangar)
        points = o3d.core.Tensor(centres(pair.a)[use].astype(np.float32))
        gap = self._static[pair.other].compute_distance(points).numpy() - a.sphere_radius[use]
        k = int(np.argmin(gap))
        return float(gap[k]), use[k], None

    def _contact(self, pair, i, j, fraction, cache) -> Contact:
        a = self.platforms[pair.a]
        other_link = ""
        if pair.b is not None:
            b = self.platforms[pair.b]
            other_link = b.links[b.sphere_link[j]]
        return Contact(fraction, a.id, a.links[a.sphere_link[i]], pair.other, other_link,
                       cache[pair.a][i].copy())

    def reset(self, q: list[np.ndarray]) -> list[Contact]:
        """Measure everything at a starting configuration and return what touches."""
        cache, found = {}, []
        for pair in self._pairs:
            pair.slack, i, j = self._measure(pair, q, cache)
            if pair.slack <= 0:
                found.append(self._contact(pair, i, j, 0.0, cache))
        return found

    def sweep(self, start: list[np.ndarray], end: list[np.ndarray]):
        """Move all robots together from start to end. A robot that makes contact
        stops at its last clear position while the rest carry on, so robots never
        overlap anything, however often they are driven at it.

        Returns (contacts, fraction of the step each robot completed).
        """
        n = len(self.platforms)
        delta = [e - s for s, e in zip(start, end)]
        rate = np.array([float(np.abs(d) @ p.reach) for d, p in zip(delta, self.platforms)])
        reached = np.ones(n)
        contacts: list[Contact] = []
        if not rate.any():
            return contacts, reached
        u = 0.0
        while u < 1.0:
            moving = [
                (pair, r) for pair in self._pairs
                if (r := rate[pair.a] + (rate[pair.b] if pair.b is not None else 0.0)) > 0
            ]
            if not moving:
                break
            du = min([1.0 - u] + [max(pair.slack - MARGIN_M, MIN_ADVANCE_M) / r for pair, r in moving])
            before, u = u, (1.0 if du >= 1.0 - u else u + du)
            for pair, r in moving:
                pair.slack -= r * du
            due = [pair for pair, _ in moving if pair.slack <= MARGIN_M + 1e-9]
            # Stopping one robot changes what the others may touch, so repeat until
            # nothing new stops. At worst all are back at `before`, which was clear.
            while due:
                q = [s + d * min(u, f) for s, d, f in zip(start, delta, reached)]
                cache: dict = {}
                stopped = set()
                for pair in due:
                    pair.slack, i, j = self._measure(pair, q, cache)
                    # Only a robot that advanced can have made a new contact.
                    if pair.slack <= 0 and any(k is not None and rate[k] > 0 for k in (pair.a, pair.b)):
                        contacts.append(self._contact(pair, i, j, u, cache))
                        stopped |= {k for k in (pair.a, pair.b) if k is not None and rate[k] > 0}
                for k in stopped:
                    reached[k], rate[k] = before, 0.0
                due = [pair for pair in self._pairs if stopped & {pair.a, pair.b}]
        return contacts, reached
