import json

import numpy as np
import pytest

from interface.messages import Command, CommandResult, ProprioPacket, SensorPacket
from runner.session import Session
from sim.platforms import Platform, load_platforms
from sim.scene import ROOT, Scene
from sim.sensors import load_specs
from sim.world import World

SPECS = load_specs(ROOT / "tests/data/sensors.yaml")
GENERIC = ROOT / "tests/data/platforms.yaml"


@pytest.fixture(scope="module")
def scene(box_stl):
    return Scene(box_stl)


def ball(id="ball", home=(-6, 0, 2), radius=0.25, **kw):
    """A flying ball with perfect odometry: easy to predict exactly."""
    joints = [{"name": n, "type": "prismatic", "axis": a, "max_speed": 2.0, "max_accel": 2.0}
              for n, a in (("x", [1, 0, 0]), ("y", [0, 1, 0]), ("z", [0, 0, 1]))]
    joints.append({"name": "yaw", "type": "revolute", "axis": [0, 0, 1], "max_speed": 90, "max_accel": 180})
    return Platform({"id": id, "kind": "t", "product": "t", "home": [*home, 0], "joints": joints,
                     "capsules": [{"link": "yaw", "start": [0, 0, 0], "radius": radius}], **kw})


def run(world, *commands, limit_s=600.0):
    """Returns (messages, events) up to the last command's result."""
    messages = [r for c in commands if (r := world.submit(c))]
    events, waiting = [], len(commands) - len(messages)
    end = world.time + limit_s
    while waiting:
        assert world.time < end, "timed out"
        m, e = world.step()
        messages += m
        events += e
        waiting -= sum(isinstance(x, CommandResult) for x in m)
    return messages, events


def results(messages):
    return [(m.status, m.reason) for m in messages if isinstance(m, CommandResult)]


# --- collisions ---------------------------------------------------------------


def test_hits_the_object_at_the_right_place_and_time(scene):
    world = World(scene, [ball()], SPECS)
    messages, events = run(world, Command("ball", "move_to", {"x": 6.0}))
    assert results(messages) == [("aborted", "contact")]
    (hit,) = events
    assert (hit["type"], hit["robot"], hit["link"], hit["other"]) == ("collision", "ball", "yaw", "object")
    # Box face at x = -2, ball radius 0.25: contact at -2.25 after 3.75 m.
    assert world.robots["ball"].true[0] == pytest.approx(-2.25, abs=0.003)
    assert hit["time"] == pytest.approx(1.0 + (3.75 - 1.0) / 2.0, abs=0.06)


def test_a_coarse_time_step_cannot_tunnel(scene):
    world = World(scene, [ball(radius=0.02)], SPECS, dt=5.0)  # up to 10 m per step
    _, events = run(world, Command("ball", "move_to", {"x": 6.0}))
    assert [e["other"] for e in events] == ["object"]
    assert world.robots["ball"].true[0] == pytest.approx(-2.02, abs=0.003)


def test_hits_the_hangar(scene):
    world = World(scene, [ball()], SPECS)
    _, events = run(world, Command("ball", "move_to", {"z": -5.0}))
    assert [e["other"] for e in events] == ["hangar"]
    assert world.robots["ball"].true[2] == pytest.approx(0.25, abs=0.003)


def test_two_robots_meet_in_the_middle(scene):
    fleet = [ball("a", (-6, -6, 2)), ball("b", (6, -6, 2)), ball("c", (0, -12, 2))]
    world = World(scene, fleet, SPECS)
    messages, events = run(world, Command("a", "move_to", {"x": 6}), Command("b", "move_to", {"x": -6}),
                           Command("c", "move_to", {"x": 5}))
    (hit,) = events
    assert (hit["robot"], hit["other"], hit["other_link"]) == ("a", "b", "yaw")
    gap = world.robots["b"].true[0] - world.robots["a"].true[0]
    assert gap == pytest.approx(0.5, abs=0.005)
    assert sorted(results(messages)) == [("aborted", "contact")] * 2 + [("done", "")]


def test_moving_robot_hits_a_parked_one(scene):
    world = World(scene, [ball("a", (-6, -6, 2)), ball("b", (0, -6, 2))], SPECS)
    messages, events = run(world, Command("a", "move_to", {"x": 6}))
    assert len(events) == 1 and results(messages) == [("aborted", "contact")]
    np.testing.assert_array_equal(world.robots["b"].true, world.robots["b"].platform.home)


def test_back_off_is_clean_but_pushing_on_is_reported(scene):
    world = World(scene, [ball()], SPECS)
    run(world, Command("ball", "move_to", {"x": 6.0}))
    _, events = run(world, Command("ball", "move_to", {"x": 6.0}))
    assert len(events) == 1 and world.robots["ball"].true[0] < -2.24
    messages, events = run(world, Command("ball", "move_to", {"x": -6.0}))
    assert events == [] and results(messages) == [("done", "")]
    _, events = run(world, Command("ball", "move_to", {"x": 6.0}))
    assert len(events) == 1


def test_repeated_pushing_never_digs_in(scene):
    world = World(scene, [ball()], SPECS)
    for _ in range(20):
        _, events = run(world, Command("ball", "move_to", {"x": 6.0}))
        assert len(events) == 1
        assert world.robots["ball"].true[0] <= -2.25 + 1e-6


def test_clear_path_has_no_collisions(scene):
    world = World(scene, [ball()], SPECS)
    path = [{"z": 3.3}, {"x": 6.0}, {"z": 2.0}]  # 5 cm over the top of the box
    messages, events = run(world, Command("ball", "follow_path", {"waypoints": path}))
    assert events == [] and results(messages) == [("done", "")]


def test_start_in_contact_is_an_error(scene):
    with pytest.raises(ValueError, match="starts in contact with object"):
        World(scene, [ball(home=(-2.1, 0, 2))], SPECS)


def test_hoist_cable_collides_even_when_the_hook_is_clear(scene):
    crane = next(p for p in load_platforms(GENERIC) if p.id == "crane")
    world = World(scene, [crane], SPECS)
    # Lower beside the box to z = 0.7, below its underside, then travel under it.
    run(world, Command("crane", "move_to", {"x": 5.0}))
    _, events = run(world, Command("crane", "move_to", {"z": -19.0}))
    assert events == []
    _, events = run(world, Command("crane", "move_to", {"x": 0.0}))
    assert events and events[0]["other"] == "object"


# --- commands -----------------------------------------------------------------


@pytest.mark.parametrize(
    "command, reason",
    [
        (Command("ghost", "move_to", {"x": 1}), "unknown robot"),
        (Command("crane", "dance"), "unknown command"),
        (Command("crane", "move_to", {"x": 99}), "limits of x"),
        (Command("crane", "move_to", {"yaw": 1}), "no 'yaw' axis"),
        (Command("crane", "move_to", {"x": float("nan")}), "not finite"),
        (Command("crane", "joint_target", {"q": [0, 0]}), "3 joint values"),
        (Command("crane", "joint_target", {}), "bad params"),
        (Command("crane", "follow_path", {"waypoints": []}), "empty path"),
        (Command("crane", "move_to", {"x": 0, "speed_scale": 2}), "speed_scale"),
        (Command("crane", "capture", {"sensor": "drone_cam"}), "no sensor"),
        (Command("crane", "charge"), "no battery"),
        (Command("ground", "joint_target", {"q": [0, 0, 0]}), "differential"),
    ],
)
def test_bad_commands_are_rejected(scene, command, reason):
    world = World(scene, load_platforms(GENERIC), SPECS)
    result = world.submit(command)
    assert result.status == "rejected" and reason in result.reason
    assert all(r.task is None for r in world.robots.values())


def test_busy_robot_rejects_a_second_command(scene):
    world = World(scene, [ball()], SPECS)
    assert world.submit(Command("ball", "move_to", {"y": 5})) is None
    assert world.submit(Command("ball", "move_to", {"y": 0})).reason == "robot is busy"


def test_differential_drive_never_slides_sideways(scene):
    ground = next(p for p in load_platforms(GENERIC) if p.id == "ground")
    world = World(scene, [ground], SPECS)
    r = world.robots["ground"]
    world.submit(Command("ground", "move_to", {"x": -26.0, "y": -27.0, "yaw": 3.0}))
    while r.task:
        before = r.odom
        world.step()
        step, yaw = r.odom - before, (before[2] + r.odom[2]) / 2
        if np.hypot(*step[:2]) > 1e-6 and abs(step[2]) < 1e-9:
            assert abs(-np.sin(yaw) * step[0] + np.cos(yaw) * step[1]) < 1e-9
    np.testing.assert_allclose([*r.odom[:2], np.cos(r.odom[2])], [-26, -27, np.cos(3.0)], atol=1e-9)


# --- battery ------------------------------------------------------------------

BATTERY = {"capacity_wh": 1.0, "idle_w": 60.0, "move_w": 60.0, "charge_s": 100.0}


def test_battery_drains_at_the_rated_power(scene):
    world = World(scene, [ball(battery=BATTERY)], SPECS)
    for _ in range(100):
        world.step()
    assert world.robots["ball"].charge == 1.0  # docked costs nothing
    start = world.time
    run(world, Command("ball", "move_to", {"y": 10.0}))
    assert 1 - world.robots["ball"].charge == pytest.approx(120 * (world.time - start) / 3600, rel=0.02)


def test_empty_battery_drops_an_aircraft_onto_what_is_below(scene):
    tiny = {**BATTERY, "capacity_wh": 0.2}  # about 6 s of flight
    over_box = ball(home=(-3, 0, 5), battery=tiny, airborne=True)
    world = World(scene, [over_box], SPECS)
    run(world, Command("ball", "move_to", {"x": 0.0}))
    events = []
    for _ in range(400):
        events += world.step()[1]
    assert [e["type"] for e in events] == ["battery_depleted", "collision"]
    assert events[1]["other"] == "object"
    assert world.robots["ball"].true[2] == pytest.approx(3.25, abs=0.003)
    assert "out of battery" in world.submit(Command("ball", "move_to", {"x": 0})).reason


def test_battery_abort_mid_move(scene):
    world = World(scene, [ball(battery={**BATTERY, "capacity_wh": 0.1})], SPECS)
    messages, events = run(world, Command("ball", "move_to", {"y": 30.0}))
    assert results(messages) == [("aborted", "battery depleted")]
    assert world.time == pytest.approx(3.0, abs=0.06)


def test_charging_needs_the_dock_and_takes_real_time(scene):
    world = World(scene, [ball(battery=BATTERY)], SPECS)
    run(world, Command("ball", "move_to", {"y": 5.0}))
    assert "dock" in world.submit(Command("ball", "charge")).reason
    run(world, Command("ball", "move_to", {"y": 0.0}))
    used, start = 1 - world.robots["ball"].charge, world.time
    messages, _ = run(world, Command("ball", "charge"))
    assert world.time - start == pytest.approx(used * 100, abs=0.06)
    assert world.robots["ball"].charge == 1.0
    assert [m.battery for m in messages if isinstance(m, ProprioPacket)] == [1.0]


# --- localization and sensing -------------------------------------------------


def test_dead_reckoning_drifts_and_stays_hidden(scene):
    loc = {"mode": "dead_reckoning", "walk_m": 0.02, "walk_deg": 0.2, "scale": 0.005}
    errors = []
    for seed in range(8):
        world = World(scene, [ball(home=(-20, -20, 2), localization=loc)], SPECS, seed=seed)
        messages, _ = run(world, Command("ball", "move_to", {"x": 20.0}))
        r = world.robots["ball"]
        assert r.odom[0] == pytest.approx(20.0)  # the robot believes it arrived
        errors.append(np.linalg.norm(r.true[:3] - r.odom[:3]))
        # Chained odometry reproduces the belief, not the truth.
        pose = np.eye(4)
        pose[:3, 3] = [-20, -20, 2]
        for m in messages:
            if isinstance(m, ProprioPacket):
                pose = pose @ m.odometry_delta
        np.testing.assert_allclose(pose[:3, 3], r.odom[:3], atol=1e-9)
    assert 0.02 < np.mean(errors) < 1.0


def test_capture_waits_for_the_payload_to_settle(scene):
    mount = {"id": "cam", "spec": "area_camera", "link": "yaw", "rpy_deg": [180, 0, 0]}
    world = World(scene, [ball(home=(-3, 0, 4), settle_s=5.0, sensors=[mount])], SPECS)
    run(world, Command("ball", "move_to", {"x": 0.0}))
    moved = world.time
    messages, _ = run(world, Command("ball", "capture", {"sensor": "cam"}))
    (packet,) = [m for m in messages if isinstance(m, SensorPacket)]
    assert packet.sensor_id == "cam"
    assert packet.timestamp - moved == pytest.approx(5.5, abs=0.06)  # 5 s settle + 2 Hz exposure
    assert np.median(packet.points[:, 2]) == pytest.approx(1.0, abs=0.002)  # 1 m above the box


def test_line_profiler_sweeps_along_a_path(scene):
    mount = {"id": "line", "spec": "line_profiler", "link": "yaw", "rpy_deg": [180, 0, 0]}
    world = World(scene, [ball(home=(0, -1, 4), sensors=[mount])], SPECS)
    command = Command("ball", "follow_path", {"waypoints": [{"y": -0.8}], "capture": "line"})
    start = world.time
    messages, _ = run(world, command)
    stamps = [m.timestamp for m in messages if isinstance(m, SensorPacket)]
    duration = 2 * np.sqrt(0.2 / 2.0)
    assert len(stamps) == pytest.approx(duration * 500, abs=2)
    np.testing.assert_allclose(np.diff(stamps), 0.002, atol=1e-9)
    assert stamps[-1] <= start + duration + 1e-9


# --- runner -------------------------------------------------------------------


def test_full_fleet_is_deterministic_and_collision_free(scene, tmp_path):
    def once(name):
        world = World(scene, load_platforms(GENERIC), SPECS, seed=3)
        with Session(world, tmp_path / name) as s:
            s.run([Command("crane", "move_to", {"x": 28.0}), Command("ground", "move_to", {"x": -27.0}),
                   Command("drone", "move_to", {"z": 2.0}), Command("rail_arm", "joint_target", {"q": [1, .2, .3, .2, 0, 0, 0]})])
            assert s.collisions == 0
        return (tmp_path / name / "log.jsonl").read_text()

    assert once("a") == once("b")


def test_session_logs_collisions_but_tells_the_pipeline_only_of_a_bump(scene, tmp_path):
    world = World(scene, [ball()], SPECS)
    with Session(world, tmp_path) as s:
        messages = s.run([Command("ball", "move_to", {"x": 6.0})])
    assert {type(m) for m in messages} <= {SensorPacket, ProprioPacket, CommandResult}
    assert "object" not in repr([m for m in messages if isinstance(m, CommandResult)])
    rows = [json.loads(line) for line in (tmp_path / "log.jsonl").read_text().splitlines()]
    (hit,) = [r for r in rows if r["type"] == "collision"]
    assert hit["side"] == "truth" and hit["robot"] == "ball" and hit["other"] == "object" and hit["t"] > 0
    assert {"command", "proprio", "result", "state"} <= {r["type"] for r in rows}


def test_session_refuses_to_pass_truth(scene, tmp_path, monkeypatch):
    world = World(scene, [ball()], SPECS)
    monkeypatch.setattr(world, "step", lambda: ([{"true_pose": 1}], []))
    with Session(world, tmp_path) as s, pytest.raises(TypeError, match="may not cross"):
        s.step()
