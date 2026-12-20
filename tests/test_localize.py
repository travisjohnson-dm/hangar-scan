import logging

import numpy as np
import open3d as o3d
import pytest

from interface.messages import Command, CommandResult, SensorPacket
from pipeline import hangar_map
from pipeline.hangar_map import HangarMap
from pipeline.localize import locate, thin
from pipeline.tracker_check import compare
from sim.platforms import Platform, transform
from sim.scene import HANGAR_STL, Scene
from sim.sensors import load_specs
from sim.world import World


@pytest.fixture(scope="module")
def hangar():
    return HangarMap()


def scan_from(box_stl, pose_args):
    rig = Platform({"id": "rig", "kind": "t", "product": "t", "base": dict(zip(("xyz", "rpy_deg"), pose_args)),
                    "sensors": [{"id": "tls", "spec": "rtc500", "link": "base"}]})
    world = World(Scene(box_stl), [rig], load_specs(), seed=1)
    world.submit(Command("rig", "capture", {"sensor": "tls", "mode": "search"}))
    points = []
    while True:
        messages = world.step()[0]
        points += [m.points for m in messages if isinstance(m, SensorPacket)]
        if any(isinstance(m, CommandResult) for m in messages):
            return rig.base, thin(np.concatenate(points))


def errors(fix, actual):
    e = np.linalg.inv(actual) @ fix.sensor_in_world
    return np.linalg.norm(e[:3, 3]), np.degrees(np.arccos(np.clip((np.trace(e[:3, :3]) - 1) / 2, -1, 1)))


STATIONS = [((-6, 3, 0.8), (0, 0, 40)), ((30, -28, 0.8), (1, -1, 200)), ((5, 0, 14), (180, 0, 10))]


@pytest.mark.parametrize("station", STATIONS)
def test_finds_the_scanner_from_a_rough_guess(hangar, box_stl, station):
    actual, points = scan_from(box_stl, station)
    for sign in (1, -1):
        # 0.5 m of slab is thinner than this error: must not lock onto a wall's far face.
        guess = actual @ transform((0.3 * sign, -0.3, 0.3 * sign), (1, -1, 4 * sign))
        fix = locate(hangar, points, guess)
        move, turn = errors(fix, actual)
        assert fix.ok
        assert move < 0.001 and turn < 0.003


def test_a_hopeless_guess_is_not_accepted_as_a_good_fix(hangar, box_stl):
    actual, points = scan_from(box_stl, STATIONS[0])
    fix = locate(hangar, points, actual @ transform((15, 9, 6), (0, 30, 80)))
    assert not fix.ok or errors(fix, actual)[0] < 0.001


def test_tracker_check_agrees_and_singles_out_a_bad_station():
    rng = np.random.default_rng(0)
    tracker = transform((0, -34.8, 7.2), (0.5, -0.3, 20))
    station = np.repeat(np.arange(6), 3)
    world = np.repeat(rng.uniform([-30, -30, 0], [30, 30, 15], (6, 3)), 3, axis=0) + rng.uniform(-0.4, 0.4, (18, 3))
    measured = (world - tracker[:3, 3]) @ tracker[:3, :3] + rng.normal(0, 5e-5, world.shape)
    good = compare(measured, world)
    assert good.residual_m.max() < 0.0005 and good.suspects(station) == []
    np.testing.assert_allclose(good.tracker_in_world, tracker, atol=1e-3)
    world[station == 2] += [0.01, 0, 0]
    assert compare(measured, world).suspects(station) == [2]


def test_a_different_hangar_file_warns_and_still_works(box_stl, tmp_path, monkeypatch, caplog):
    """Rewritten with every triangle facing the other way, the worst harmless change."""
    mesh = o3d.io.read_triangle_mesh(str(HANGAR_STL))
    mesh.triangles = o3d.utility.Vector3iVector(np.asarray(mesh.triangles)[:, ::-1].copy())
    mesh.compute_triangle_normals()
    other = tmp_path / "hangar.stl"
    o3d.io.write_triangle_mesh(str(other), mesh)
    monkeypatch.setattr(hangar_map, "_PATH", other)
    with caplog.at_level(logging.WARNING):
        different = HangarMap()
    assert not different.as_published and "differs from the published one" in caplog.text
    actual, points = scan_from(box_stl, STATIONS[0])
    fix = locate(different, points, actual @ transform((0.3, -0.3, 0.3), (1, -1, 4)))
    assert fix.ok and errors(fix, actual)[0] < 0.001


def test_published_hangar_gives_no_warning(caplog):
    assert HangarMap().as_published and caplog.text == ""


def test_weak_direction_is_found_when_only_one_wall_and_the_floor_are_seen(hangar, box_stl):
    actual, points = scan_from(box_stl, ((20, -31, 0.8), (0, 0, 0)))
    full = locate(hangar, points, actual)
    at = points @ actual[:3, :3].T + actual[:3, 3]
    flat = (at[:, 2] < 0.02) | ((at[:, 1] < -35.8) & (at[:, 2] < 5))  # nothing faces along x
    bare = locate(hangar, points[flat & (np.abs(at[:, 0] - 20) < 8)], actual)
    assert full.ok and bare.fits and not bare.ok
    assert bare.weak and abs(bare.weak_direction[0]) > 0.95
    assert np.sqrt(bare.covariance[3, 3]) > 0.5  # admits it doesn't know x to better than the guess
    assert np.sqrt(full.covariance[3, 3]) < 0.001
