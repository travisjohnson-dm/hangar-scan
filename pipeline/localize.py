"""Finds where a scanner stood by matching its scan to the hangar map.

Point-to-plane registration from a rough guess (odometry). Points are matched to the
nearest hangar surface inside a gate that tightens from metres to a centimetre, so
the scanned object, which is nowhere near a hangar surface, drops out by itself.
The scanner's range offset is solved together with the pose.
"""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from pipeline.hangar_map import HangarMap

GATES_M = (1.5, 0.8, 0.4, 0.2, 0.1, 0.05, 0.02, 0.01)
MAX_STEPS = 12  # per gate
THIN_M = 0.25
RETRIES = [  # metres and degrees of yaw around the guess
    (0, 0, 0, 5), (0, 0, 0, -5), (1, 0, 0, 0), (-1, 0, 0, 0), (0, 1, 0, 0), (0, -1, 0, 0),
    (0, 0, 0.7, 0), (0, 0, -0.7, 0), (0, 0, 0, 12), (0, 0, 0, -12),
]


@dataclass(frozen=True)
class RangeModel:
    """Datasheet noise of the scanner, used to weight points."""

    range_sigma_m: float = 0.0005
    angular_sigma_rad: float = np.radians(10 / 3600)
    offset_sigma_m: float = 0.001  # 0 turns off solving for the range offset


@dataclass(frozen=True)
class Fix:
    sensor_in_world: np.ndarray  # (4, 4)
    range_offset_m: float  # measured minus actual range
    residual_m: float  # median distance of matched points to the map
    matched: float  # fraction of points that fit the map
    position_sigma_m: float  # predicted from the fit, random error only
    rotation_sigma_deg: float

    @property
    def ok(self) -> bool:
        return self.matched > 0.6 and self.residual_m < 0.004


def thin(points: np.ndarray, size: float = THIN_M) -> np.ndarray:
    """Keep one measured point per cube, so near surfaces don't outvote far ones."""
    cell = np.floor(points / size).astype(np.int64) + (1 << 20)
    key = (cell[:, 0] << 42) | (cell[:, 1] << 21) | cell[:, 2]
    return points[np.unique(key, return_index=True)[1]]


def locate(hangar: HangarMap, points: np.ndarray, guess: np.ndarray, model: RangeModel = RangeModel()) -> Fix:
    """Pose of the scanner, given thinned sensor-frame points and a rough pose.

    If the match is poor, tries again from starting poses spread around the guess and
    returns the best. Check `ok` before using the result.
    """
    best = _register(hangar, points, guess, model)
    for dx, dy, dz, yaw in RETRIES:
        if best.ok:
            break
        start = guess.copy()
        start[:3, :3] = Rotation.from_euler("z", yaw, degrees=True).as_matrix() @ start[:3, :3]
        start[:3, 3] += (dx, dy, dz)
        fix = _register(hangar, points, start, model)
        if fix.matched > best.matched:
            best = fix
    return best


def _register(hangar: HangarMap, points: np.ndarray, guess: np.ndarray, model: RangeModel) -> Fix:
    points = np.asarray(points, float)
    distance = np.linalg.norm(points, axis=1)
    beam = points / distance[:, None]
    base_weight = 1 / (model.range_sigma_m**2 + (distance * model.angular_sigma_rad) ** 2)
    rotation, position, offset = guess[:3, :3].copy(), guess[:3, 3].copy(), 0.0

    def match(gate):
        lever = (points - beam * offset) @ rotation.T
        near, normal = hangar.closest(lever + position)
        gap = lever + position - near
        # A scanner only ever sees the front of a surface.
        keep = (np.einsum("ij,ij->i", gap, gap) < gate**2) & (np.einsum("ij,ij->i", normal, lever) < 0)
        residual = np.einsum("ij,ij->i", normal, gap)
        return lever[keep], normal[keep], residual[keep], keep

    for gate in GATES_M:
        for _ in range(MAX_STEPS):
            lever, normal, residual, keep = match(gate)
            if len(residual) < 100:
                break
            scale = max(2 * np.median(np.abs(residual)), 1e-4)
            weight = base_weight[keep] / (1 + (residual / scale) ** 2)
            jacobian = np.column_stack(
                [np.cross(lever, normal), normal, -np.einsum("ij,ij->i", normal, beam[keep] @ rotation.T)]
            )
            information = (jacobian * weight[:, None]).T @ jacobian
            right = -(jacobian * weight[:, None]).T @ residual
            # Until the fit is close, or if turned off, hold the offset at its prior.
            free = model.offset_sigma_m > 0 and gate <= 0.05
            prior = 1 / model.offset_sigma_m**2 if free else 1e18
            information[6, 6] += prior
            right[6] -= prior * offset
            step = np.linalg.solve(information + np.eye(7) * 1e-6, right)
            rotation = Rotation.from_rotvec(step[:3]).as_matrix() @ rotation
            position = position + step[3:6]
            offset += step[6]
            if np.linalg.norm(step[:3]) < 1e-7 and np.linalg.norm(step[3:6]) < 1e-6:
                break

    _, _, residual, keep = match(GATES_M[-1])
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rotation, position
    if len(residual) < 100:
        return Fix(pose, offset, np.inf, float(np.mean(keep)), np.inf, np.inf)
    covariance = np.linalg.inv(information)
    return Fix(
        pose, float(offset), float(np.median(np.abs(residual))), float(np.mean(keep)),
        float(np.sqrt(np.trace(covariance[3:6, 3:6]))),
        float(np.degrees(np.sqrt(np.trace(covariance[:3, :3])))),
    )
