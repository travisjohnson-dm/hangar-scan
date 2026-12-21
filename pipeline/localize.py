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
WEAK_SHARE = 0.03  # full views of the hangar give 0.05 or more
# How far off a guess may be, 1 sigma. Far too loose to affect a direction that the scan
# holds, but it keeps the solution finite, and its uncertainty honest, in one it doesn't.
GUESS_SIGMA = np.array([np.radians(5)] * 3 + [1.0] * 3)
RETRIES = [  # metres and degrees of yaw around the guess
    (0, 0, 0, 5), (0, 0, 0, -5), (1, 0, 0, 0), (-1, 0, 0, 0), (0, 1, 0, 0), (0, -1, 0, 0),
    (0, 0, 0.7, 0), (0, 0, -0.7, 0), (0, 0, 0, 12), (0, 0, 0, -12),
]


@dataclass(frozen=True)
class RangeModel:
    """Datasheet noise of the scanner, used to weight points."""

    range_sigma_m: float = 0.0005
    angular_sigma_rad: float = np.radians(10 / 3600)
    offset_sigma_m: float = 0.0012  # datasheet 1.2 mm + 10 ppm; 0 turns off solving for the range offset


@dataclass(frozen=True)
class Fix:
    sensor_in_world: np.ndarray  # (4, 4)
    range_offset_m: float  # measured minus actual range
    residual_m: float  # median distance of matched points to the map
    matched: float  # fraction of points that fit the map
    map_error_m: float  # how far whole areas of the hangar sit off the model
    covariance: np.ndarray  # (6, 6) rotation (rad) then position (m), random error only
    weak_direction: np.ndarray  # world direction in which position is held least firmly
    weak_share: float  # fraction of the matched points' weight that holds it, 0..1/3

    @property
    def ok(self) -> bool:
        """Safe to use: the scan fits the map and every direction is held."""
        return self.fits and not self.weak

    @property
    def fits(self) -> bool:
        return self.matched > 0.6 and self.residual_m < 0.004

    @property
    def weak(self) -> bool:
        """One direction rests on so few points that small map errors could shift it."""
        return self.weak_share < WEAK_SHARE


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
        if best.fits:  # a weak view stays weak from any start
            break
        start = guess.copy()
        start[:3, :3] = Rotation.from_euler("z", yaw, degrees=True).as_matrix() @ start[:3, :3]
        start[:3, 3] += (dx, dy, dz)
        fix = _register(hangar, points[::4], start, model)  # a quick look is enough to tell
        if fix.matched > best.matched:
            best = _register(hangar, points, fix.sensor_in_world, model)
    return best


def _map_error(at: np.ndarray, residual: np.ndarray, block_m: float = 4.0) -> float:
    """Noise averages out over a 4 m block of hangar surface. What remains is the
    surface not being where the model says."""
    cell = np.floor(at / block_m).astype(np.int64) + 100
    _, group = np.unique(cell[:, 0] * 1000000 + cell[:, 1] * 1000 + cell[:, 2], return_inverse=True)
    count = np.bincount(group)
    mean = np.bincount(group, residual) / count
    mean = mean[count >= 30]
    return float(1.48 * np.median(np.abs(mean))) if len(mean) else np.inf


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
            information[range(6), range(6)] += 1 / GUESS_SIGMA**2
            step = np.linalg.solve(information, right)
            rotation = Rotation.from_rotvec(step[:3]).as_matrix() @ rotation
            position = position + step[3:6]
            offset += step[6]
            if np.linalg.norm(step[:3]) < 1e-7 and np.linalg.norm(step[3:6]) < 1e-6:
                break

    lever, _, residual, keep = match(GATES_M[-1])
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rotation, position
    if len(residual) < 100:
        return Fix(pose, offset, np.inf, float(np.mean(keep)), np.inf,
                   np.full((6, 6), np.inf), np.zeros(3), 0.0)
    # Inverting the whole system first accounts for rotation and range offset being
    # able to imitate a shift.
    covariance = np.linalg.inv(information)[:6, :6]
    variance, direction = np.linalg.eigh(covariance[3:, 3:])
    return Fix(
        pose, float(offset), float(np.median(np.abs(residual))), float(np.mean(keep)),
        _map_error(lever + position, residual), covariance, direction[:, -1], float(1 / (variance[-1] * weight.sum())),
    )
