"""The real fleets and sensors in config/."""

import dataclasses

import numpy as np
import pytest

from interface.messages import Command, CommandResult, SensorPacket, TrackerMeasurement
from sim.platforms import Platform, load_fleet, sensor_count
from sim.scene import Scene
from sim.sensors import RaycastSensor, load_specs
from sim.world import World

SPECS = load_specs()


@pytest.fixture(scope="module")
def scene(box_stl):
    return Scene(box_stl)


def run(world, command):
    if rejected := world.submit(command):
        return [rejected]
    messages = []
    while not any(isinstance(m, CommandResult) for m in messages):
        messages += world.step()[0]
    return messages


def outcome(messages):
    (r,) = [m for m in messages if isinstance(m, CommandResult)]
    return r.status, r.reason


def still(id, xyz, rpy=(0, 0, 0), **kw):
    return Platform({"id": id, "kind": "t", "product": "t", "base": {"xyz": xyz, "rpy_deg": rpy}, **kw})


def scanner(xyz, **kw):
    return still("rig", xyz, sensors=[{"id": "tls", "spec": "rtc500", "link": "base"}],
                 targets=[{"id": "tmac", "link": "base", "xyz": [0.3, 0, 0]}], **kw)


def tracker(xyz, rpy=(0, 0, 0)):
    return still("tracker", xyz, rpy, sensors=[{"id": "head", "spec": "at960", "link": "base"}])


TRACK = Command("tracker", "track", {"sensor": "head", "target": "tmac"})


@pytest.mark.parametrize("name, sensors", [("A", 4), ("B", 8), ("C", 9), ("D", 13)])
def test_fleets_match_the_plan(scene, name, sensors):
    fleet = load_fleet(name)
    assert sensor_count(fleet) == sensors
    World(scene, fleet, SPECS)  # raises if anything starts in contact


def looking_at_box_top(distance, tilt_deg=0.0):
    a = np.radians(tilt_deg)
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack([[0, 1, 0], [np.cos(a), 0, -np.sin(a)], [-np.sin(a), 0, -np.cos(a)]])
    pose[:3, 3] = [distance * np.sin(a), 0, 3 + distance * np.cos(a)]
    return pose


def range_errors(scene, pose, captures, **changes):
    """Measured minus ideal range for a narrow beam bundle with the scanner's noise."""
    spec = dataclasses.replace(SPECS["rtc500"], kind="area_camera", fov_deg=(2.0, 2.0),
                               resolution=(20, 20), scan_modes={}, dropout=0.0, **changes)
    ideal = dataclasses.replace(spec, noise_floor_m=0.0, noise_per_m=0.0, range_bias_m=0.0, angular_noise_deg=0.0)
    truth = RaycastSensor(ideal, scene, np.random.default_rng(0)).capture(pose, 0).points
    sensor = RaycastSensor(spec, scene, np.random.default_rng(1))
    ranges = np.array([np.linalg.norm(sensor.capture(pose, 0).points, axis=1) for _ in range(captures)])
    return ranges - np.linalg.norm(truth, axis=1)


def test_scanner_accuracy_matches_the_datasheet(scene):
    """3D point accuracy 1.3 mm at 10 m, 1 sigma, from its range and angular parts."""
    along = np.sqrt(np.mean(range_errors(scene, looking_at_box_top(10), 1000, angular_noise_deg=0.0) ** 2))
    # On a 45 degree surface an angular error across the beam shows up 1:1 in range.
    quiet = dict(noise_floor_m=0.0, noise_per_m=0.0, range_bias_m=0.0)
    across = range_errors(scene, looking_at_box_top(10, 45), 20, **quiet).std()
    assert along == pytest.approx(np.hypot(0.0010, 0.0002), rel=0.08)
    assert across == pytest.approx(10 * np.radians(10 / 3600), rel=0.05)
    assert np.sqrt(along**2 + 2 * across**2) == pytest.approx(0.0013, rel=0.1)


def test_incidence_raises_noise(scene):
    quiet = dict(range_bias_m=0.0, angular_noise_deg=0.0)
    square, oblique = (range_errors(scene, looking_at_box_top(5, t), 10, **quiet).std() for t in (0, 60))
    assert oblique == pytest.approx(2 * square, rel=0.1)


def test_long_scan_streams_over_its_published_time(scene):
    world = World(scene, [scanner((-6, 0, 2))], SPECS)
    messages = run(world, Command("rig", "capture", {"sensor": "tls", "mode": "search"}))
    packets = [m for m in messages if isinstance(m, SensorPacket)]
    assert outcome(messages) == ("done", "")
    assert world.time == pytest.approx(30.0)
    assert len(packets) == 60 and packets[0].timestamp == pytest.approx(0.5)
    points = np.concatenate([p.points for p in packets])
    # Every direction exactly once: 25 mm @ 10 m over 360 x 150 deg, less dropouts and misses.
    azimuth = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
    assert np.histogram(azimuth, 36, (-180, 180))[0].min() > 0
    assert 0.6 * 2514 * 1048 < len(points) < 2514 * 1048
    world_points = points + [-6, 0, 2]
    on_box = np.all(np.abs(world_points - [-2, 0, 2]) < [0.05, 1.9, 0.9], axis=1)
    assert on_box.sum() > 10_000
    assert abs(world_points[on_box, 0] + 2).max() < 0.006


def test_scan_rejections(scene):
    world = World(scene, load_fleet("A"), SPECS)
    for command, reason in [
        (Command("spot_1", "capture", {"sensor": "spot_1_tls", "mode": "warp"}), "unknown scan mode"),
        (Command("spot_1", "follow_path", {"waypoints": [{"x": 1}], "capture": "spot_1_tls"}), "standstill"),
        (Command("tracker_1", "capture", {"sensor": "tracker_1_head"}), "no sensor"),
        (Command("spot_1", "track", {"sensor": "tracker_1_head", "target": "spot_1_tmac"}), "no tracker"),
        (Command("tracker_1", "track", {"sensor": "tracker_1_head", "target": "ghost"}), "unknown target"),
    ]:
        result = world.submit(command)
        assert result is not None and reason in result.reason


def test_tracker_accuracy_matches_the_datasheet(scene):
    world = World(scene, [scanner((-6, 0, 2)), tracker((-6, -10, 2))], SPECS)
    readings = []
    for _ in range(300):
        readings += [m.target_in_sensor for m in run(world, TRACK) if isinstance(m, TrackerMeasurement)]
    offset = np.array([r[:3, 3] for r in readings]) - [0.3, 10, 0]
    assert offset.std(axis=0) * 3 == pytest.approx(np.full(3, 75e-6), rel=0.15)  # 15 um + 6 um/m
    angle = [np.arccos(np.clip((np.trace(r[:3, :3]) - 1) / 2, -1, 1)) for r in readings]
    per_axis = np.degrees(np.sqrt(np.mean(np.square(angle)) / 3))
    assert per_axis * 2 == pytest.approx(0.01, rel=0.15)


@pytest.mark.parametrize(
    "fleet, reason",
    [
        ([scanner((-6, 0, 2)), tracker((6, 0, 2))], "no line of sight"),  # box in the way
        ([scanner((-6, 0, 2)), tracker((-6, -30, 2))], "out of range"),
        ([scanner((-6, 0, 10)), tracker((-6, -1.5, 2))], "field of view"),
        ([scanner((-6, 0, 2)), tracker((-6, -10, 2)),
          still("post", (-6, -5, 2), capsules=[{"link": "base", "start": [0, 0, 0], "radius": 0.5}])], "no line of sight"),
    ],
)
def test_tracker_failures(scene, fleet, reason):
    messages = run(World(scene, fleet, SPECS), TRACK)
    assert outcome(messages)[0] == "aborted" and reason in outcome(messages)[1]
    assert not any(isinstance(m, TrackerMeasurement) for m in messages)


def test_tracker_will_not_measure_a_moving_robot(scene):
    world = World(scene, load_fleet("A"), SPECS)
    world.submit(Command("spot_1", "move_to", {"x": -14.0}))
    messages = []
    world.submit(Command("tracker_1", "track", {"sensor": "tracker_1_head", "target": "spot_1_tmac"}))
    while not any(isinstance(m, CommandResult) and m.robot_id == "tracker_1" for m in messages):
        messages += world.step()[0]
    assert ("aborted", "target is moving") in [(m.status, m.reason) for m in messages if isinstance(m, CommandResult)]


def test_tracker_pose_puts_scan_points_on_the_surface(scene):
    """The whole measurement chain, using only what the pipeline is given plus the
    fixed calibration (tracker location, T-Mac to scanner offset)."""
    rig = scanner((-6, 0, 2), jitter_m=0.005, jitter_deg=0.3, sway_m=0.0002)
    head = tracker((-10, -10, 2), (0, 0, 45))
    world = World(scene, [rig, head], SPECS, seed=5)
    world.robots["rig"].new_stance()
    (reading,) = [m for m in run(world, TRACK) if isinstance(m, TrackerMeasurement)]
    packets = run(world, Command("rig", "capture", {"sensor": "tls", "mode": "search"}))
    points = np.concatenate([m.points for m in packets if isinstance(m, SensorPacket)])
    estimate = head.base @ reading.target_in_sensor @ np.linalg.inv(rig.targets[0].offset) @ rig.mounts[0].offset
    assert np.linalg.norm(estimate[:3, 3] - [-6, 0, 2]) > 0.001  # the nominal pose is wrong
    found = points @ estimate[:3, :3].T + estimate[:3, 3]
    face = np.all(np.abs(found - [-2, 0, 2]) < [0.05, 1.8, 0.8], axis=1)
    error = found[face, 0] + 2
    assert face.sum() > 5_000 and np.sqrt(np.mean(error**2)) < 0.003
