"""TRUTH SIDE. Loads the hangar and object STLs and answers ray queries."""

from pathlib import Path

import numpy as np
import open3d as o3d

from interface.geometry import split_long_triangles

ROOT = Path(__file__).resolve().parent.parent
HANGAR_STL = ROOT / "assets" / "hangar.stl"


def load_mesh(path: str | Path) -> o3d.geometry.TriangleMesh:
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(path)
    mesh = o3d.io.read_triangle_mesh(str(path))
    if len(mesh.triangles) == 0:
        raise ValueError(f"no triangles in {path}")
    return mesh


def distance_scene(mesh: o3d.geometry.TriangleMesh) -> o3d.t.geometry.RaycastingScene:
    """For nearest-distance queries, which need long triangles split to be accurate."""
    corners = split_long_triangles(np.asarray(mesh.vertices)[np.asarray(mesh.triangles)])
    rays = o3d.t.geometry.RaycastingScene()
    rays.add_triangles(
        o3d.core.Tensor(corners.reshape(-1, 3).astype(np.float32)),
        o3d.core.Tensor(np.arange(3 * len(corners), dtype=np.uint32).reshape(-1, 3)),
    )
    return rays


def misplaced(mesh: o3d.geometry.TriangleMesh, sigma: float, seed: int = 0) -> o3d.geometry.TriangleMesh:
    """The same building with every flat part shifted along its normal by a random
    amount, for testing a hangar that was not built exactly to its model. Corners
    follow the faces that meet there, so no gaps open up."""
    corners = np.asarray(mesh.vertices)[np.asarray(mesh.triangles)]
    normal = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    normal /= np.maximum(np.linalg.norm(normal, axis=1), 1e-12)[:, None]
    facing = np.sign(normal[np.arange(len(normal)), np.abs(normal).argmax(1)])
    normal *= np.where(facing == 0, 1, facing)[:, None]
    offset = np.einsum("ij,ij->i", normal, corners.mean(1))
    _, first, plane = np.unique(np.round(np.column_stack([normal * 50, offset * 20])).astype(int),
                                axis=0, return_index=True, return_inverse=True)
    shift = np.random.default_rng(seed).normal(0, sigma, len(first))
    _, vertex, use = np.unique(np.round(corners.reshape(-1, 3), 5), axis=0, return_index=True, return_inverse=True)
    meets = np.unique(np.column_stack([use.ravel(), np.repeat(plane.ravel(), 3)]), axis=0)
    n = normal[first][meets[:, 1]]
    a = np.tile(0.02 * np.eye(3), (len(vertex), 1, 1))  # keeps nearly parallel faces from adding up
    b = np.zeros((len(vertex), 3))
    np.add.at(a, meets[:, 0], n[:, :, None] * n[:, None])
    np.add.at(b, meets[:, 0], n * shift[meets[:, 1], None])
    moved = corners.reshape(-1, 3)[vertex] + np.linalg.solve(a, b[..., None])[..., 0]
    return o3d.geometry.TriangleMesh(
        o3d.utility.Vector3dVector(moved), o3d.utility.Vector3iVector(use.reshape(-1, 3).astype(np.int32)))


class Scene:
    """Hangar plus one object, in the hangar world frame (metres, z up)."""

    def __init__(self, object_stl: str | Path, hangar_stl: str | Path = HANGAR_STL,
                 hangar_off_m: float = 0.0):
        self.object_mesh = load_mesh(object_stl)
        self.hangar_mesh = load_mesh(hangar_stl)
        if hangar_off_m:
            self.hangar_mesh = misplaced(self.hangar_mesh, hangar_off_m)
        self._rays = o3d.t.geometry.RaycastingScene()
        to_t = o3d.t.geometry.TriangleMesh.from_legacy
        self.hangar_id = self._rays.add_triangles(to_t(self.hangar_mesh))
        self.object_id = self._rays.add_triangles(to_t(self.object_mesh))

    def cast(self, origins: np.ndarray, directions: np.ndarray):
        """Cast unit rays. Returns (range, unit normal, geometry id); misses are inf."""
        rays = np.concatenate([origins, directions], axis=1).astype(np.float32)
        hit = self._rays.cast_rays(o3d.core.Tensor(rays))
        return (
            hit["t_hit"].numpy(),
            hit["primitive_normals"].numpy(),
            hit["geometry_ids"].numpy(),
        )

    def occluded(self, start: np.ndarray, end: np.ndarray, margin: float = 1e-3):
        """True where something blocks the segment, ignoring `margin` m at the end."""
        delta = end - start
        length = np.linalg.norm(delta, axis=1)
        unit = delta / np.maximum(length, 1e-9)[:, None]
        distance, _, _ = self.cast(start, unit)
        return distance < length - margin
