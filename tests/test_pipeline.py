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
from pipeline.surface import SurfaceMap, grid_coverage, normals_towards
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
    front = m.known  # guessed patches come after the known ones
    assert m.predict(viewer, 0.0003)[:front].mean() > 0.95
    assert m.predict(np.array([0.0, 6, 1]), 0.0003).max() == 0  # from behind
    m.observe(plate(5) * [0.5, 1, 1], viewer, None)  # hidden behind the first plate
    share = m.predict(viewer, 0.0003)[: m.known]
    assert share[:front].mean() > 0.95 and share[front:].mean() < 0.15
    m.observe(plate(3) + [0.04, 0.005, 0.03], viewer, None)  # same surface, sampled elsewhere
    assert m.known < 1.05 * len(share)
    m.observe(plate(3), viewer, 0.0003)
    assert m.missing[:front].mean() < 0.05 and m.missing[front : m.known].min() == 1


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


def test_ground_robot_keeps_off_the_path_another_is_walking():
    robot = next(r for r in load_robots("B") if r.kind == "ground")
    g = GroundMap(np.empty((0, 3)), robot)
    g.seen[:] = True
    walking = np.column_stack([np.linspace(-6, 6, 30), np.zeros(30)])
    start, goal = np.array([0.0, -5]), np.array([0.0, 5])
    path = g.routes(start, walking)[1](goal)
    fine = np.vstack([np.linspace(a, b, 200) for a, b in zip(path[:-1], path[1:])])
    assert np.linalg.norm(fine[:, None] - walking[None], axis=2).min() > 2 * robot.radius + 0.3
    assert g.routes(start, walking)[1](np.array([0.0, 0.5])) is None  # not into its way


def closed_box(n):
    """Points on a 3 x 2 x 1 m box, with the face each belongs to."""
    rng, size = np.random.default_rng(0), np.array([3.0, 2, 1])
    k, side = rng.integers(0, 3, n), rng.integers(0, 2, n)
    p = rng.uniform(0, 1, (n, 3)) * size
    p[np.arange(n), k] = side * size[k]
    normal = np.zeros((n, 3))
    normal[np.arange(n), k] = 2 * side - 1
    return p + [0, 0, 2], normal


def test_open_edges_send_the_planner_round_the_back():
    points, normal = closed_box(200_000)
    m = SurfaceMap(0.003)
    look = lambda v: points[np.einsum("ij,ij->i", normal, v - points) / np.linalg.norm(v - points, axis=1) > 0.2]
    front, back = np.array([6.0, -4, 5]), np.array([-3.0, 6, 0.5])  # between them they see all six faces
    m.observe(look(front), front, 0.0003)
    guesses = m.normal[m.guess]
    assert len(guesses) > 150  # about 12 m of open edge in 5 cm cells
    assert (m.predict(back, 0.0003) @ m.wanted) > 5 * (m.predict(front, 0.0003) @ m.wanted)
    m.observe(look(back), back, 0.0003)
    assert m.guess.sum() < 0.5 * len(guesses)  # closed, so only noise at corners is left


def test_a_guess_is_dropped_when_nothing_is_there():
    x, z = np.meshgrid(np.linspace(0, 3, 300), np.linspace(1, 3, 200))
    sheet = np.column_stack([x.ravel(), np.zeros(x.size), z.ravel()])  # a sheet that just ends
    m, v = SurfaceMap(0.003), np.array([1.5, -4, 2])
    m.observe(sheet, v, 0.0003)
    first = m.guess.sum()
    assert first > 150
    for at in ([8.0, -1, 2], [-5.0, -1, 2], [1.5, -1, 7], [1.5, -1, 0.1]):
        m.observe(sheet[::50], np.array(at), 0.0003)
    assert m.guess.sum() < 0.3 * first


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
    assert not result.used and result.reason == "stations already agree"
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
    monkeypatch.setattr(sys, "argv", ["run", str(raised_box), "--draft", "10", "--out", str(tmp_path / "run"), "--live"])
    monkeypatch.setattr(run, "LIVE_EVERY_S", 0.5)  # often, but not every step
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

    # Live snapshots were written along the way, and the last one shows the run so far.
    live = tmp_path / "run" / "live"
    scene = json.loads((live / "scene.json").read_text())
    assert scene["live"] and scene["snapshot"] >= 1 and scene["report"]["live"]
    kept = {p.name for p in live.glob("points-*.bin")}
    assert scene["points_file"] in kept and len(kept) <= 2
    count = scene["points"]["count"]
    assert count > 1000 and (live / scene["points_file"]).stat().st_size == 9 * count
    assert all(s["t1"] is not None for s in scene["scans"])


def test_sparse_scan_lines_do_not_invent_surface_directions():
    """Close together along each scan line, far apart across: a flat top must not seem
    to have sides, or the planner keeps going back for them."""
    x, y = np.meshgrid(np.arange(-1, 1, 0.004), np.arange(-1, 1, 0.08))
    top = np.column_stack([x.ravel(), y.ravel(), np.random.default_rng(0).normal(0, 0.0003, x.size)])
    normal, flat = normals_towards(top, np.array([0.0, 0, 10]))
    known = np.isfinite(flat)
    assert (normal[known, 2] > 0.95).all()
    line = top[np.abs(top[:, 1] + 1) < 1e-6]
    assert np.isinf(normals_towards(line, np.array([0.0, 0, 10]))[1]).all()
