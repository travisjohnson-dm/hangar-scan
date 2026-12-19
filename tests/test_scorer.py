import numpy as np
import open3d as o3d
import pytest

from pipeline.ply_writer import PlyWriter
from sim.scene import ROOT
from sim.scorer import score

SAMPLES = ROOT / "assets" / "samples"


@pytest.fixture
def plate(tmp_path):
    """Thin 1 x 1 m plate: top and bottom faces 0.5 m apart, sides 2 m2 of 4 m2."""
    mesh = o3d.geometry.TriangleMesh.create_box(1, 1, 0.5)
    mesh.compute_triangle_normals()
    path = tmp_path / "plate.stl"
    o3d.io.write_triangle_mesh(str(path), mesh)
    return path


def grid(spacing, z):
    a = np.arange(0, 1 + 1e-9, spacing)
    x, y = np.meshgrid(a, a)
    return np.stack([x.ravel(), y.ravel(), np.full(x.size, z)], axis=1)


def write(path, *chunks):
    with PlyWriter(path) as w:
        for c in chunks:
            w.write(c)
    return path


def test_dense_top_face_scores_its_area_share(plate, tmp_path):
    s = score(plate, write(tmp_path / "c.ply", grid(0.004, 0.5)), samples=200_000)
    # Top is 1 of 4 m2; a 4 mm grid leaves no gap over 2.83 mm.
    assert s.coverage_3mm == pytest.approx(0.25, abs=0.006)
    assert s.rms_m < 1e-6


def test_offset_points_count_in_rms_but_do_not_cover(plate, tmp_path):
    s = score(plate, write(tmp_path / "c.ply", grid(0.01, 0.51)), samples=50_000)
    assert s.coverage_3mm == 0
    assert s.coverage_100mm > 0.25
    assert s.rms_m == pytest.approx(0.01, rel=1e-3)


def test_points_past_100mm_are_discarded(plate, tmp_path):
    good, far = grid(0.01, 0.5), grid(0.01, 0.7)
    s = score(plate, write(tmp_path / "c.ply", good, far), samples=50_000)
    assert s.points_discarded == len(far)
    assert s.rms_m < 1e-6


def test_empty_cloud(plate, tmp_path):
    s = score(plate, write(tmp_path / "c.ply"), samples=1_000)
    assert s.coverage_100mm == 0 and np.isnan(s.rms_m)


def test_matches_known_result_for_gmr_sample():
    s = score(SAMPLES / "b787_10.stl", SAMPLES / "scan.ply")
    assert s.coverage_3mm == pytest.approx(0.0013, abs=0.0002)
    assert s.coverage_100mm == pytest.approx(0.109, abs=0.002)
    assert s.median_error_m == pytest.approx(0.0028, abs=0.0002)
    assert s.points_total == 297_459
