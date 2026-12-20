import numpy as np

from sim.scene import HANGAR_STL, load_mesh, misplaced


def corners(mesh):
    return np.asarray(mesh.vertices)[np.asarray(mesh.triangles)]


def test_misplaced_hangar_is_millimetres_off_and_still_closed():
    mesh = load_mesh(HANGAR_STL)
    before, after = corners(mesh), corners(misplaced(mesh, 0.005))
    size = np.linalg.norm(after - before, axis=2)
    assert 0.002 < np.median(size) < 0.015 and size.max() < 0.05
    assert np.allclose(after, corners(misplaced(mesh, 0.005)))
    # Faces that shared a corner still share it, so no beam can slip between them.
    _, shared = np.unique(np.round(before.reshape(-1, 3), 5), axis=0, return_inverse=True)
    moved = after.reshape(-1, 3)
    lowest = np.full((shared.max() + 1, 3), np.inf)
    np.minimum.at(lowest, shared.ravel(), moved)
    assert np.allclose(moved, lowest[shared.ravel()], atol=1e-9)
