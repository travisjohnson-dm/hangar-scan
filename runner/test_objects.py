"""Makes the two synthetic objects of the fleet comparison. Both are closed surfaces
in odd poses, so nothing is tuned to the aircraft.

    uv run python -m runner.test_objects <folder>
"""

import sys
from pathlib import Path

import numpy as np
import open3d as o3d

from sim.platforms import transform


def beam() -> o3d.geometry.TriangleMesh:
    """30 m box beam, tilted and turned."""
    mesh = o3d.geometry.TriangleMesh.create_box(30, 0.6, 0.8)
    mesh.translate((-15, -0.3, -0.4))
    return mesh.transform(transform((-8, 6, 4.5), (0, 8, 35)))


def part(around: int = 96, along: int = 240) -> o3d.geometry.TriangleMesh:
    """A pipe elbow about 2.5 m across with a swelling middle, flanges and closed ends."""
    t = np.linspace(0, 1, along)
    bend = np.pi * 0.75 * t
    centre = np.column_stack([np.cos(bend), np.sin(bend), 0.25 * np.sin(2 * bend)])
    radius = 0.22 + 0.10 * np.exp(-((t - 0.5) / 0.12) ** 2)
    radius = np.where((t < 0.04) | (t > 0.96), 0.36, radius)
    forward = np.gradient(centre, axis=0)
    forward /= np.linalg.norm(forward, axis=1)[:, None]
    side = np.cross(forward, [0, 0, 1.0])
    side /= np.linalg.norm(side, axis=1)[:, None]
    up = np.cross(side, forward)
    a = np.linspace(0, 2 * np.pi, around, endpoint=False)
    ring = np.cos(a)[None, :, None] * side[:, None] + np.sin(a)[None, :, None] * up[:, None]
    points = np.vstack([(centre[:, None] + radius[:, None, None] * ring).reshape(-1, 3), centre[[0, -1]]])
    i, j = (g.ravel() for g in np.meshgrid(np.arange(along - 1), np.arange(around), indexing="ij"))
    k = (j + 1) % around
    p, q, r, s = i * around + j, i * around + k, (i + 1) * around + j, (i + 1) * around + k
    first, last, n = along * around, along * around + 1, np.arange(around)
    end = (along - 1) * around
    faces = np.vstack([np.column_stack([p, q, r]), np.column_stack([q, s, r]),
                       np.column_stack([np.full(around, first), (n + 1) % around, n]),
                       np.column_stack([np.full(around, last), end + n, end + (n + 1) % around])])
    mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(points), o3d.utility.Vector3iVector(faces))
    mesh.orient_triangles()
    if mesh.get_volume() < 0:
        mesh.triangles = o3d.utility.Vector3iVector(np.asarray(mesh.triangles)[:, ::-1])
    return mesh.transform(transform((14, -9, 1.9), (25, 15, 70)))


def write(folder: Path) -> dict[str, Path]:
    folder.mkdir(parents=True, exist_ok=True)
    paths = {}
    for name, make in (("beam", beam), ("part", part)):
        mesh = make()
        mesh.compute_triangle_normals()
        paths[name] = folder / f"{name}.stl"
        o3d.io.write_triangle_mesh(str(paths[name]), mesh)
    return paths


if __name__ == "__main__":
    print(write(Path(sys.argv[1])))
