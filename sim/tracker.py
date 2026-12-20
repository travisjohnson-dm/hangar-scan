"""TRUTH SIDE. A 6DoF laser tracker that measures one target at a time.

It needs a clear line of sight past the object, the hangar and the other robots.
The target's acceptance angle is not modelled, because no figure is confirmed.
"""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from sim.scene import Scene


@dataclass(frozen=True)
class TrackerSpec:
    id: str
    kind: str
    product: str
    range_m: tuple[float, float]
    elevation_deg: tuple[float, float]
    position_floor_m: float  # 1 sigma per axis
    position_per_m: float
    rotation_deg: float  # 1 sigma per axis
    acquire_s: float
    measure_s: float


def line_of_sight(spec: TrackerSpec, scene: Scene, tracker: np.ndarray, target: np.ndarray,
                  blockers: list[tuple[np.ndarray, np.ndarray]] = ()) -> str:
    """Why the target can't be measured, or "" if it can. Blockers are sphere sets."""
    start, end = tracker[:3, 3], target[:3, 3]
    local = np.linalg.inv(tracker) @ target[:, 3]
    distance = float(np.linalg.norm(end - start))
    if not spec.range_m[0] <= distance <= spec.range_m[1]:
        return "target out of range"
    elevation = np.degrees(np.arctan2(local[2], np.hypot(local[0], local[1])))
    if not spec.elevation_deg[0] <= elevation <= spec.elevation_deg[1]:
        return "target outside the field of view"
    if scene.occluded(start[None], end[None])[0]:
        return "no line of sight"
    for centres, radius in blockers:
        if len(centres):
            along = np.clip((centres - start) @ (end - start) / distance**2, 0, 1)
            gap = np.linalg.norm(start + along[:, None] * (end - start) - centres, axis=1)
            if np.any(gap < radius):
                return "no line of sight"
    return ""


def measure(spec: TrackerSpec, tracker: np.ndarray, target: np.ndarray, rng: np.random.Generator):
    """Noisy 4x4 target-in-tracker transform."""
    result = np.linalg.inv(tracker) @ target
    sigma = spec.position_floor_m + spec.position_per_m * np.linalg.norm(result[:3, 3])
    result[:3, 3] += rng.normal(0, sigma, 3)
    wobble = Rotation.from_rotvec(np.radians(rng.normal(0, spec.rotation_deg, 3)))
    result[:3, :3] = result[:3, :3] @ wobble.as_matrix()
    return result
