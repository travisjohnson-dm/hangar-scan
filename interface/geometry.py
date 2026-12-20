"""Small geometry helper used on both sides of the wall. Holds no model data."""

import numpy as np

MAX_EDGE_M = 0.5


def split_long_triangles(corners: np.ndarray, limit: float = MAX_EDGE_M) -> np.ndarray:
    """Halve triangles at their longest edge until no edge exceeds `limit`.

    Open3D's nearest-point queries work in float32 and are centimetres wrong on
    triangles tens of metres long and a few centimetres wide, which hangars are full of.
    corners: (N, 3, 3). Returns (M, 3, 3) covering exactly the same surface.
    """
    todo, done = np.asarray(corners, float), []
    while len(todo):
        edge = np.linalg.norm(np.roll(todo, -1, axis=1) - todo, axis=2)  # 0-1, 1-2, 2-0
        long = edge.max(axis=1) > limit
        done.append(todo[~long])
        todo, k = todo[long], edge[long].argmax(axis=1)
        row = np.arange(len(todo))
        a, b, c = todo[row, k], todo[row, (k + 1) % 3], todo[row, (k + 2) % 3]
        middle = (a + b) / 2
        todo = np.concatenate([np.stack([a, middle, c], axis=1), np.stack([middle, b, c], axis=1)])
    return np.concatenate(done) if done else todo
