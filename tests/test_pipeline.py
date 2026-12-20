"""Object map, navigation, refinement, merging, and a small mission end to end."""

import json
import sys

import numpy as np
import open3d as o3d
import pytest

from pipeline.hangar_map import HangarMap
from pipeline.hardware import load_robots
from pipeline.merge import STORED, Placed, merge
from pipeline.navigate import RES, CraneMap, GroundMap
from pipeline.refine import make_patch, refine
from pipeline.surface import SurfaceMap, grid_coverage
from runner import run
from sim.platforms import transform
from sim.scorer import stream_ply


def test_grid_coverage():
    assert grid_coverage(np.array(1.0), np.array(1.0)) == 1.0  # 1 x 1 grid: half diagonal 0.71
    assert grid_coverage(np.array(4.0), np.array(4.0)) == pytest.approx(np.pi / 16, abs=0.02)


def plate(y, n=200):
    """Dense 4 x 2 m upright plate facing -y."""
    x, z = np.meshgrid(np.linspace(-2, 2, 2 * n), np.linspace(0.5, 2.5, n))
    return np.column_stack([x.ravel(), np.full(x.size, float(y)), z.ravel()])


def test_surface_prediction_knows_occlusion_and_facing():
    m, viewer = SurfaceMap(0.003), np.array([0.0, 0, 1])
    m.observe(plate(3), viewer, None)
    front = len(m.key)
    assert m.predict(viewer, 0.0003).mean() > 0.95
    assert m.predict(np.array([0.0, 6, 1]), 0.0003).max() == 0  # from behind
    m.observe(plate(5) * [0.5, 1, 1], viewer, None)  # hidden behind the first plate
    share = m.predict(viewer, 0.0003)
    assert share[:front].mean() > 0.95 and share[front:].mean() < 0.15
    m.observe(plate(3) + [0.04, 0.005, 0.03], viewer, None)  # same surface, sampled elsewhere
    assert len(m.key) < 1.05 * len(share)
    share = m.predict(viewer, 0.0003)
    m.observe(plate(3), viewer, 0.0003)
    assert m.missing[:front].mean() < 0.05 and m.missing[front:].min() == 1


def test_ground_robot_routes_round_obstacles_and_avoids_the_unseen():
    robot = next(r for r in load_robots("A") if r.kind == "ground")
    g = GroundMap(np.empty((0, 3)), robot)
    g.seen[:] = True
    wall = np.column_stack([np.zeros(400), np.linspace(-8, 8, 400), np.full(400, 0.5)])
    g.observe(wall, np.array([-5.0, 0, 0.8]), False)
    _, route = g.routes(np.array([-5.0, 0]))
    path = route(np.array([5.0, 0]))
    fine = np.vstack([np.linspace(a, b, 200) for a, b in zip(path[:-1], path[1:])])
    gap = np.linalg.norm(fine[:, None] - wall[None, ::4, :2], axis=2).min()
    assert gap > robot.radius + 0.1
    g.seen[int(43 / RES) :, :] = False  # x > 3 never seen
    assert g.routes(np.array([-5.0, 0]))[1](np.array([5.0, 0])) is None


def test_crane_stays_above_what_it_sees_and_off_unseen_columns():
    robot = next(r for r in load_robots("A") if r.kind == "crane")
    c = CraneMap(HangarMap().distance, robot)
    assert 15 < c.travel < 21
    x, y = np.meshgrid(np.arange(-10, 10, 0.1), np.arange(-10, 10, 0.1))
    c.observe(np.column_stack([x.ravel(), y.ravel(), np.where(np.abs(x) < 2, 8.0, 0.0).ravel()]), True)
    level = c.floor_level()
    at = lambda px, py: level[int((px + 40) / RES), int((py + 36) / RES)]
    assert at(0, 0) + robot.bottom >= 8.5
    assert at(6, 0) < 4
    assert at(20, 0) == c.travel


def test_crane_goes_round_what_it_cannot_pass_over():
    robot = next(r for r in load_robots("A") if r.kind == "crane")
    c = CraneMap(HangarMap().distance, robot)
    y, z = np.meshgrid(np.arange(-12, 30, 0.1), np.arange(0, 19, 0.1))
    c.observe(np.column_stack([np.zeros(y.size), y.ravel(), z.ravel()]), True)  # a fin 19 m tall
    a, b = np.array([-10.0, 0]), np.array([10.0, 0])
    corners, need = c.route(a, b)
    level = c.floor_level()
    assert len(corners) > 2 and need <= c.travel
    assert all(c.crossing(level, p, q) <= c.travel + 1e-6 for p, q in zip(corners[:-1], corners[1:]))
    y, z = np.meshgrid(np.arange(-36, 36, 0.1), np.arange(0, 19, 0.1))
    c.observe(np.column_stack([np.zeros(y.size), y.ravel(), z.ravel()]), True)  # now wall to wall
    assert c.route(a, b) is None


def views_of(shape, stations, rng):
    """Synthetic scans of a surface function: points in each sensor frame, 0.3 mm noise."""
    patches, poses = [], []
    for s in stations:
        points, normals = shape(rng, 3_000_000)
        to = s[:3, 3] - points
        distance = np.linalg.norm(to, axis=1)
        seen = (np.einsum("ij,ij->i", normals, to) / distance > 0.35) & (distance < 12)
        local = (points[seen] - s[:3, 3]) @ s[:3, :3]
        r = np.linalg.norm(local, axis=1)
        patches.append(make_patch(local * (1 + rng.normal(0, 0.0003, len(r)) / r)[:, None]))
        poses.append(s)
    return patches, poses


def cylinder(rng, n):
    a, x = rng.uniform(0, 2 * np.pi, n), rng.uniform(-8, 8, n)
    normal = np.column_stack([np.zeros(n), np.cos(a), np.sin(a)])
    return np.column_stack([x, 1.5 * np.cos(a), 5 + 1.5 * np.sin(a)]), normal


def beam(rng, n):
    side, x, t = rng.integers(0, 4, n), rng.uniform(-8, 8, n), rng.uniform(-0.4, 0.4, n)
    normal = np.array([[0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1.0]])[side]
    across = np.array([[0, 0, 1], [0, 0, 1], [0, 1, 0], [0, 1, 0.0]])[side]
    return np.column_stack([x, np.zeros(n), np.full(n, 3.0)]) + 0.4 * normal + t[:, None] * across, normal


STATIONS = [transform((x, y, z)) for x in (-5, 0, 5) for y, z in ((-7, 1), (7, 1), (-4, 11), (4, 11))]


def point_errors(poses, actual, patches):
    """Offsets after removing the shift all stations share, which overlap can't see."""
    moved = [p.points @ e[:3, :3].T + e[:3, 3] - (p.points @ a[:3, :3].T + a[:3, 3]) for p, e, a in zip(patches, poses, actual)]
    common = np.mean([m.mean(0) for m in moved], axis=0)
    return np.sqrt(np.mean(np.sum((np.concatenate(moved) - common) ** 2, axis=1)))


@pytest.mark.parametrize("shape", [cylinder, beam])
def test_refinement_pulls_disagreeing_stations_together(shape):
    rng = np.random.default_rng(0)
    patches, actual = views_of(shape, STATIONS, rng)
    start = [a @ transform(rng.normal(0, 0.003, 3), rng.normal(0, 0.01, 3)) for a in actual]
    result = refine(start, patches, [(0.004, 0.0004)] * len(start))
    assert result.used and result.after_m < 0.6 * result.before_m
    assert point_errors(result.poses, actual, patches) < 0.85 * point_errors(start, actual, patches)
    # Nothing on these shapes holds x, so only the prior may: no sliding away.
    assert max(abs(p[0, 3] - s[0, 3]) for p, s in zip(result.poses, start)) < 0.008


def test_refinement_does_not_spoil_good_poses():
    rng = np.random.default_rng(1)
    patches, actual = views_of(cylinder, STATIONS, rng)
    start = [a @ transform(rng.normal(0, 0.0001, 3), rng.normal(0, 0.0003, 3)) for a in actual]
    result = refine(start, patches, [(0.0002, 0.00002)] * len(start))
    assert point_errors(result.poses, actual, patches) <= 1.1 * point_errors(start, actual, patches)


def test_merge_keeps_only_measured_points_and_the_best_per_cell(tmp_path):
    rng = np.random.default_rng(0)
    rows = np.empty(20000, STORED)
    rows["xyz"], rows["error"] = rng.uniform(1, 1.2, (20000, 3)), rng.integers(10, 250, 20000)
    rows.tofile(tmp_path / "a.bin")
    rows["error"] = 0
    rows[:50].tofile(tmp_path / "b.bin")
    pose = transform((3, -4, 2), (0, 0, 30))
    count = merge([Placed(tmp_path / "a.bin", pose, 0.0, 1), Placed(tmp_path / "b.bin", pose, 0.0, 2)],
                  tmp_path / "out.ply", 0.01, tmp_path / "work")
    out = np.concatenate(list(stream_ply(tmp_path / "out.ply")))
    assert len(out) == count < 9300  # at most one per 1 cm cube
    placed = rows["xyz"].astype(float) @ pose[:3, :3].T + pose[:3, 3]
    from scipy.spatial import cKDTree
    assert cKDTree(placed).query(out)[0].max() < 1e-5
    best = cKDTree(out).query(placed[:50])[0] < 1e-5
    assert best.mean() > 0.9  # zero-error points win their cell


@pytest.fixture
def raised_box(tmp_path):
    """4 x 4 x 2 m, high enough for a ground robot to look at its underside."""
    mesh = o3d.geometry.TriangleMesh.create_box(4, 4, 2)
    mesh.translate((3, -6, 2.2))
    mesh.compute_triangle_normals()
    o3d.io.write_triangle_mesh(str(tmp_path / "box.stl"), mesh)
    return tmp_path / "box.stl"


def test_small_mission_end_to_end(raised_box, tmp_path, monkeypatch):
    """Unknown object: find it, scan it, stitch it, without touching anything."""
    monkeypatch.setattr(sys, "argv", ["run", str(raised_box), "--draft", "10", "--out", str(tmp_path / "run")])
    run.main()
    report = json.loads((tmp_path / "run" / "report.json").read_text())
    assert report["collisions"] == 0
    assert report["score"]["coverage_3mm"] > 0.95  # at the draft's 30 mm
    assert report["score"]["rms_m"] < 0.002
    assert report["offset_at_10m_mm_after_refinement"]["median"] < 1.0

    # The viewer's files describe the same run.
    play = tmp_path / "run" / "playback"
    scene = json.loads((play / "scene.json").read_text())
    count = scene["points"]["count"]
    assert count > 1000 and (play / "points.bin").stat().st_size == 9 * count
    assert sum(s["count"] for s in scene["scans"]) == count
    assert sum(s["ok"] for s in scene["scans"]) == report["stations"] + report["search_scans"]
    raw = np.fromfile(play / "points.bin", "<u2", 3 * count).reshape(-1, 3) / 65535
    shown = raw * scene["points"]["size"] + scene["points"]["low"]
    assert np.all(shown > np.array([3, -6, 2.2]) - 0.01) and np.all(shown < np.array([7, -2, 4.2]) + 0.01)
