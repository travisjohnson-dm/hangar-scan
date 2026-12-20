"""Which hangar triangles are the crane's moving bridge and trolley."""

import numpy as np

BOX = np.array([[-14.2, -35.5, 19.4], [-9.8, 35.5, 23.5]])
TROLLEY_Y = (4.0, 11.0)


def split(corners: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """corners: (N, 3, 3). Masks of the bridge and the trolley; empty for other hangars."""
    low, high = corners.min(axis=1), corners.max(axis=1)
    crane = np.all(low > BOX[0], axis=1) & np.all(high < BOX[1], axis=1)
    if not 200 < crane.sum() < 400:
        return np.zeros(len(corners), bool), np.zeros(len(corners), bool)
    trolley = crane & (low[:, 1] > TROLLEY_Y[0]) & (high[:, 1] < TROLLEY_Y[1])
    return crane & ~trolley, trolley
