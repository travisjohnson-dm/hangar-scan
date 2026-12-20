"""Uses a synthetic box object so the expected geometry is known exactly."""

import dataclasses

import numpy as np
import open3d as o3d
import pytest

from sim.scene import ROOT, Scene
from sim.sensors import RaycastSensor, load_specs, ray_directions

SPECS = load_specs(ROOT / "tests/data/sensors.yaml")
TOP = 3.0


@pytest.fixture(scope="module")
def scene(tmp_path_factory):
    """4 x 4 m box with its top at z = 3 m."""
    mesh = o3d.geometry.TriangleMesh.create_box(4, 4, 2)
    mesh.translate((-2, -2, TOP - 2))
    mesh.compute_triangle_normals()
    path = tmp_path_factory.mktemp("stl") / "box.stl"
    o3d.io.write_triangle_mesh(str(path), mesh)
    return Scene(path)


def looking_down(height):
    pose = np.diag([1.0, -1.0, -1.0, 1.0])
    pose[2, 3] = height
    return pose


def ideal(spec, **changes):
    quiet = dict(noise_floor_m=0.0, noise_per_m2=0.0, angular_noise_deg=0.0, dropout=0.0)
    return dataclasses.replace(spec, **{**quiet, **changes})


def to_world(packet, pose):
    return packet.points @ pose[:3, :3].T + pose[:3, 3]


def test_spec_patterns_are_unit_and_sized():
    for spec in SPECS.values():
        d = ray_directions(spec)
        assert len(d) == spec.resolution[0] * spec.resolution[1]
        np.testing.assert_allclose(np.linalg.norm(d, axis=1), 1, atol=1e-9)


@pytest.mark.parametrize("name", ["area_camera", "line_profiler"])
def test_noiseless_points_land_on_the_surface(scene, name):
    pose = looking_down(TOP + 1.0)
    packet = RaycastSensor(ideal(SPECS[name]), scene, np.random.default_rng(0)).capture(pose, 1.5)
    assert packet.frame == "sensor" and packet.timestamp == 1.5
    assert len(packet.points) == np.prod(SPECS[name].resolution)
    np.testing.assert_allclose(to_world(packet, pose)[:, 2], TOP, atol=1e-5)


def test_range_noise_matches_the_spec(scene):
    spec = ideal(SPECS["area_camera"], noise_floor_m=0.001, noise_per_m2=0.001, fov_deg=(2.0, 2.0))
    pose = looking_down(TOP + 2.0)
    packet = RaycastSensor(spec, scene, np.random.default_rng(0)).capture(pose, 0.0)
    assert (to_world(packet, pose)[:, 2] - TOP).std() == pytest.approx(0.005, rel=0.02)


def test_angular_noise_grows_with_range(scene):
    def spread(height):
        spec = ideal(SPECS["spinning_lidar"], angular_noise_deg=0.1)
        pose = np.eye(4)
        pose[:3, 3] = (2 + height, 0, 2)  # beside the box, looking at its +x face
        pts = to_world(RaycastSensor(spec, scene, np.random.default_rng(0)).capture(pose, 0.0), pose)
        oblique = (abs(pts[:, 0] - 2) < 0.2) & (abs(pts[:, 1]) < 1.9) & (pts[:, 2] > 1.1) & (pts[:, 2] < 2.9)
        return (pts[oblique, 0] - 2).std()

    assert spread(4.0) > 1.2 * spread(1.0) > 0


def test_range_limits_and_dropout(scene):
    rng = np.random.default_rng(0)
    far = RaycastSensor(ideal(SPECS["area_camera"], range_m=(0.1, 0.5)), scene, rng)
    assert len(far.capture(looking_down(TOP + 1.0), 0.0).points) == 0
    lossy = RaycastSensor(ideal(SPECS["area_camera"], dropout=0.25), scene, rng)
    n = len(lossy.capture(looking_down(TOP + 1.0), 0.0).points)
    assert n / np.prod(SPECS["area_camera"].resolution) == pytest.approx(0.75, abs=0.01)


def test_baseline_casts_a_shadow(scene):
    # Camera just outside the -x edge of the box. With a 0.4 m baseline the emitter
    # sits at x = -1.8, so the top edge (x = -2, 1 m below it) shadows the region
    # under the line falling 0.2 m outward per metre. The box is solid from z = 1
    # to 3 and the floor is at z = 0, so floor points stay beyond x = -2.6.
    pose = looking_down(TOP + 1.0)
    pose[0, 3] = -2.2
    spec = ideal(SPECS["area_camera"], range_m=(0.1, 10.0), max_incidence_deg=89.0)
    nearest = {}
    for baseline in (0.0, 0.4):
        s = RaycastSensor(dataclasses.replace(spec, baseline_m=baseline), scene, np.random.default_rng(0))
        world = to_world(s.capture(pose, 0.0), pose)
        nearest[baseline] = world[world[:, 2] < 0.5, 0].max()
    assert nearest[0.0] > -2.3
    assert nearest[0.4] == pytest.approx(-2.6, abs=0.01)


def test_same_seed_same_packet(scene):
    a, b = (
        RaycastSensor(SPECS["area_camera"], scene, np.random.default_rng(7)).capture(looking_down(4), 0.0)
        for _ in range(2)
    )
    np.testing.assert_array_equal(a.points, b.points)
