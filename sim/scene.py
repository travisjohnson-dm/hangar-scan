"""TRUTH SIDE. Loads the hangar and object STLs and answers ray queries."""

from pathlib import Path

import numpy as np
import open3d as o3d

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


class Scene:
    """Hangar plus one object, in the hangar world frame (metres, z up)."""

    def __init__(self, object_stl: str | Path, hangar_stl: str | Path = HANGAR_STL):
        self.object_mesh = load_mesh(object_stl)
        self.hangar_mesh = load_mesh(hangar_stl)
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
