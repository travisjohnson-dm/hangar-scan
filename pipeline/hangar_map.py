"""The published hangar model, used as the robots' map.

This is the only pipeline module allowed to load a mesh, and it can only load that
one file: the path is fixed and the contents must match a known SHA-256.
tests/test_wall.py enforces both.
"""

import hashlib
from pathlib import Path

import numpy as np
import open3d as o3d

_PATH = Path(__file__).resolve().parent.parent / "assets" / "hangar.stl"
_SHA256 = "cb89b50e0e96f290c0e971c1e5ae00c18b4b4fd3ed5c4d58014fffac062ab006"


def _inside_only(mesh: o3d.geometry.TriangleMesh) -> o3d.geometry.TriangleMesh:
    """Drop the outside of the building. Walls and floor are 0.5 m slabs, and a scan
    with a rough starting pose can otherwise lock onto the wrong face of one.
    A triangle is outside if nothing lies in front of it."""
    mesh.compute_triangle_normals()
    normals = np.asarray(mesh.triangle_normals)
    centres = np.asarray(mesh.vertices)[np.asarray(mesh.triangles)].mean(axis=1)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    rays = np.hstack([centres + normals * 1e-3, normals]).astype(np.float32)
    outside = ~np.isfinite(scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy())
    mesh.remove_triangles_by_mask(outside)
    return mesh


class HangarMap:
    def __init__(self):
        if hashlib.sha256(_PATH.read_bytes()).hexdigest() != _SHA256:
            raise ValueError("the hangar file is not the published hangar model")
        mesh = _inside_only(o3d.io.read_triangle_mesh(str(_PATH)))
        self._scene = o3d.t.geometry.RaycastingScene()
        self._scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))

    def closest(self, points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Nearest hangar surface point and unit surface normal for each point."""
        hit = self._scene.compute_closest_points(o3d.core.Tensor(points.astype(np.float32)))
        return hit["points"].numpy().astype(float), hit["primitive_normals"].numpy().astype(float)
