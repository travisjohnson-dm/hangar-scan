"""Independent check of the matched scanner poses with a laser tracker.

The tracker reports reflector positions in its own frame. Where it stands isn't
known exactly, so it is fitted: one rigid transform must explain every station's
reflectors at once. Whatever it can't explain is disagreement between the two
methods. Never feeds back into the poses.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class TrackerCheck:
    tracker_in_world: np.ndarray  # (4, 4)
    residual_m: np.ndarray  # (N,) distance between the two methods, per reading

    def suspects(self, station: np.ndarray, limit_m: float = 0.003) -> list:
        """Stations whose typical disagreement exceeds the limit."""
        station = np.asarray(station)
        return [s for s in np.unique(station) if np.median(self.residual_m[station == s]) > limit_m]


def compare(measured: np.ndarray, predicted: np.ndarray, steps: int = 50) -> TrackerCheck:
    """measured: reflectors in the tracker frame. predicted: the same reflectors in
    the world frame, from matched poses and the mounting calibration. Both (N, 3)."""
    measured, predicted = np.asarray(measured, float), np.asarray(predicted, float)
    if len(measured) < 4 or measured.shape != predicted.shape:
        raise ValueError("need at least 4 matching readings")
    weight = np.ones(len(measured))
    for _ in range(steps):  # robust, so one bad station can't bend the fit
        w = weight / weight.sum()
        a, b = measured - w @ measured, predicted - w @ predicted
        u, _, vt = np.linalg.svd((a * w[:, None]).T @ b)
        flip = np.diag([1, 1, np.sign(np.linalg.det(vt.T @ u.T))])
        rotation = vt.T @ flip @ u.T
        shift = w @ predicted - rotation @ (w @ measured)
        residual = np.linalg.norm(measured @ rotation.T + shift - predicted, axis=1)
        weight = 1 / np.maximum(residual, 1e-4)
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rotation, shift
    return TrackerCheck(pose, residual)
