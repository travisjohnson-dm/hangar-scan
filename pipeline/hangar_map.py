"""The published hangar model, used as the robots' map.

This is the only pipeline module allowed to load a mesh, and it can only load that
one file: the path is fixed and can't be passed in, which tests/test_wall.py enforces.
The judges supply the hangar, so a file that differs from the one we were given is
used anyway, with a warning.
"""

import hashlib
import logging
from pathlib import Path

import numpy as np
import open3d as o3d

from interface.geometry import split_long_triangles

_PATH = Path(__file__).resolve().parent.parent / "assets" / "hangar.stl"
_SHA256 = "cb89b50e0e96f290c0e971c1e5ae00c18b4b4fd3ed5c4d58014fffac062ab006"


def _solid_side_in(mesh: o3d.geometry.TriangleMesh) -> o3d.geometry.TriangleMesh:
    """Make normals point out of the walls into the air, whichever way the file was
    written. The signed volume of the solid parts is negative if they point in."""
    corners = np.asarray(mesh.vertices)[np.asarray(mesh.triangles)]
    if np.einsum("ij,ij->", corners[:, 0], np.cross(corners[:, 1], corners[:, 2])) < 0:
        mesh.triangles = o3d.utility.Vector3iVector(np.asarray(mesh.triangles)[:, ::-1].copy())
    return mesh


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
        found = hashlib.sha256(_PATH.read_bytes()).hexdigest()
        self.as_published = found == _SHA256
        if not self.as_published:
            logging.getLogger(__name__).warning(
                "hangar model differs from the published one (sha256 %s, expected %s); using it anyway",
                found[:12], _SHA256[:12],
            )
        mesh = _inside_only(_solid_side_in(o3d.io.read_triangle_mesh(str(_PATH))))
        self._mesh = mesh
        self._scene = o3d.t.geometry.RaycastingScene()
        corners = split_long_triangles(np.asarray(mesh.vertices)[np.asarray(mesh.triangles)])
        self._scene.add_triangles(
            o3d.core.Tensor(corners.reshape(-1, 3).astype(np.float32)),
            o3d.core.Tensor(np.arange(3 * len(corners), dtype=np.uint32).reshape(-1, 3)),
        )

    def distance(self, points: np.ndarray) -> np.ndarray:
        """Distance from each point to the nearest hangar surface."""
        return self._scene.compute_distance(o3d.core.Tensor(np.asarray(points, np.float32))).numpy()

    def samples(self, spacing: float) -> np.ndarray:
        """Points spread over the hangar's inside surfaces, about `spacing` apart."""
        count = int(2 * self._mesh.get_surface_area() / spacing**2)
        o3d.utility.random.seed(0)
        return np.asarray(self._mesh.sample_points_uniformly(count).points)

    def closest(self, points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Nearest hangar surface point and unit surface normal for each point."""
        hit = self._scene.compute_closest_points(o3d.core.Tensor(points.astype(np.float32)))
        return hit["points"].numpy().astype(float), hit["primitive_normals"].numpy().astype(float)
