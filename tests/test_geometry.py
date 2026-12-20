"""Nearest distances must be right on long thin triangles, where Open3D alone is not."""

import numpy as np
import open3d as o3d
import pytest

from interface.geometry import split_long_triangles
from pipeline.hangar_map import HangarMap
from sim.scene import HANGAR_STL, distance_scene, load_mesh


def exact_distance(points, corners):
    """Point to nearest of several triangles, double precision, brute force."""
    best = np.full(len(points), np.inf)
    for a, b, c in corners:
        n = np.cross(b - a, c - a)
        n /= np.linalg.norm(n)
        height = (points - a) @ n
        foot = points - height[:, None] * n
        inside = np.ones(len(points), bool)
        for p, q in ((a, b), (b, c), (c, a)):
            inside &= np.cross(q - p, foot - p) @ n >= 0
            t = np.clip((points - p) @ (q - p) / ((q - p) @ (q - p)), 0, 1)
            best = np.minimum(best, np.linalg.norm(points - p - t[:, None] * (q - p), axis=1))
        best = np.where(inside, np.minimum(best, np.abs(height)), best)
    return best


def test_split_keeps_the_surface_and_orientation():
    corners = np.random.default_rng(0).uniform(-20, 20, (50, 3, 3))
    parts = split_long_triangles(corners)
    cross = lambda t: np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    assert np.linalg.norm(np.roll(parts, -1, axis=1) - parts, axis=2).max() <= 0.5
    np.testing.assert_allclose(cross(parts).sum(0), cross(corners).sum(0), atol=1e-6)
    assert np.linalg.norm(cross(parts), axis=1).sum() == pytest.approx(np.linalg.norm(cross(corners), axis=1).sum())


def test_distance_on_an_80_m_sliver():
    y, z0, z1 = -34.5, 11.85, 12.0
    corners = np.array([[[-40, y, z0], [40, y, z0], [40, y, z1]], [[-40, y, z0], [40, y, z1], [-40, y, z1]]], float)
    mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(corners.reshape(-1, 3)),
                                     o3d.utility.Vector3iVector(np.arange(6).reshape(-1, 3)))
    rng = np.random.default_rng(0)
    points = rng.uniform([-39, y - 0.3, z0 - 0.2], [39, y + 0.3, z1 + 0.2], (20000, 3))
    points[:5000, 1], points[:5000, 2] = y, rng.uniform(z0, z1, 5000)  # exactly on it
    found = distance_scene(mesh).compute_distance(o3d.core.Tensor(points.astype(np.float32))).numpy()
    np.testing.assert_allclose(found, exact_distance(points, corners), atol=2e-4)


def test_points_on_the_hangar_are_on_the_hangar():
    """Uniform samples of the real model, thin parts included."""
    mesh = load_mesh(HANGAR_STL)
    corners = np.asarray(mesh.vertices)[np.asarray(mesh.triangles)]
    rng = np.random.default_rng(0)
    u, v = rng.random((2, len(corners), 1))
    u, v = np.where(u + v > 1, 1 - u, u), np.where(u + v > 1, 1 - v, v)
    points = corners[:, 0] + u * (corners[:, 1] - corners[:, 0]) + v * (corners[:, 2] - corners[:, 0])
    assert distance_scene(mesh).compute_distance(o3d.core.Tensor(points.astype(np.float32))).numpy().max() < 3e-4  # worst on slivers a few mm wide
    inside = np.all((points > [-39.9, -35.9, -0.01]) & (points < [39.9, 35.9, 23]), axis=1)
    assert HangarMap().distance(points[inside]).max() < 3e-4
