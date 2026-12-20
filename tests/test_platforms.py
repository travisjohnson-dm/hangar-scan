import numpy as np
import pytest

from sim.platforms import Platform, Trajectory, check_fleet, load_fleet, load_platforms
from sim.scene import ROOT

FLEET = {p.id: p for p in load_platforms(ROOT / "tests/data/platforms.yaml") + load_fleet("A") if p.joints}


def axis(name, vec, **kw):
    return {"name": name, "type": "prismatic", "axis": vec, "max_speed": 2.0, "max_accel": 1.0, **kw}


def cart(**kw):
    return Platform({"id": "c", "kind": "t", "product": "t", "home": [0, 0],
                     "joints": [axis("x", [1, 0, 0]), axis("y", [0, 1, 0])], **kw})


def test_trapezoid_time_matches_theory():
    # 10 m at 2 m/s and 1 m/s2: 2 s up, 2 s down, 4 m ramps, 6 m cruise.
    assert Trajectory(cart(), [[0, 0], [10, 0]]).duration == pytest.approx(7.0)
    # 1 m never reaches top speed: 2 * sqrt(1 / 1).
    assert Trajectory(cart(), [[0, 0], [1, 0]]).duration == pytest.approx(2.0)


def test_linear_speed_cap_applies_to_diagonals():
    traj = Trajectory(cart(max_linear_speed=1.0), [[0, 0], [30, 40]])
    q = np.array([traj.sample(t) for t in np.linspace(0, traj.duration, 2000)])
    speed = np.linalg.norm(np.diff(q, axis=0), axis=1) / (traj.duration / 1999)
    assert speed.max() == pytest.approx(1.0, rel=1e-3)


@pytest.mark.parametrize("name", FLEET)
def test_random_paths_respect_joint_limits(name):
    p = FLEET[name]
    rng = np.random.default_rng(0)
    path = np.vstack([p.home, rng.uniform(np.maximum(p.lower, -3), np.minimum(p.upper, 3), (6, len(p.home)))])
    traj = Trajectory(p, path)
    dt = 1e-3
    q = np.array([traj.sample(t) for t in np.arange(0, traj.duration + dt, dt)])
    v = np.diff(q, axis=0) / dt
    assert np.all(np.abs(v) <= p.max_speed * 1.001)
    assert np.allclose(q[-1], path[-1])
    for point in path:  # passes through every waypoint
        assert np.linalg.norm(q - point, axis=1).min() < 0.02
    # Over any blend-length window the average acceleration stays within limits:
    # at most the ramp's max_accel plus one corner's max_accel.
    window = 100
    a = (v[window:] - v[:-window]) / (window * dt)
    assert np.all(np.abs(a) <= 2.05 * p.max_accel)


def test_dense_straight_path_is_not_slowed_by_waypoints():
    sparse = Trajectory(cart(), [[0, 0], [10, 0]])
    dense = Trajectory(cart(), np.stack([np.linspace(0, 10, 500), np.zeros(500)], axis=1))
    assert dense.duration == pytest.approx(sparse.duration, rel=1e-6)


def test_arm_forward_kinematics():
    arm = FLEET["rail_arm"]
    q = np.zeros(7)
    np.testing.assert_allclose(arm.forward(q)[-1][:3, 3], [0, -33, 0.5 + 0.2 + 0.6 + 0.55 + 0.1])
    q[0], q[2] = 3.0, np.pi / 2  # 3 m along the rail, shoulder pitched to horizontal
    np.testing.assert_allclose(arm.forward(q)[-1][:3, 3], [3 + 1.25, -33, 0.7], atol=1e-12)


@pytest.mark.parametrize("name", FLEET)
def test_reach_bounds_every_sphere_displacement(name):
    """The collision skip logic is only sound if this bound holds."""
    p = FLEET[name]
    rng = np.random.default_rng(1)
    low, high = np.maximum(p.lower, -20), np.minimum(p.upper, 20)
    for _ in range(300):
        a = rng.uniform(low, high)
        b = np.clip(a + rng.normal(0, 0.3, len(a)), low, high)
        moved = np.linalg.norm(p.spheres(b) - p.spheres(a), axis=1).max()
        assert moved <= np.abs(b - a) @ p.reach + 1e-9


def test_spheres_enclose_their_capsule():
    p = Platform({"id": "c", "kind": "t", "product": "t",
                  "capsules": [{"link": "base", "start": [0, 0, 0], "end": [1, 0, 0], "radius": 0.1}]})
    x, angle = np.meshgrid(np.linspace(0, 1, 400), np.linspace(0, 2 * np.pi, 40))
    skin = np.stack([x.ravel(), 0.1 * np.cos(angle).ravel(), 0.1 * np.sin(angle).ravel()], axis=1)
    gap = np.linalg.norm(skin[:, None] - p.spheres(np.empty(0)), axis=2) - p.sphere_radius
    assert gap.min(axis=1).max() <= 1e-9
    assert p.sphere_radius.max() < 0.104


def test_hoist_cable_spans_trolley_to_hook():
    crane = FLEET["crane"]
    centres = crane.spheres(np.array([5.0, 2.0, -12.0]))
    cable = centres[np.all(np.abs(centres[:, :2] - [5, 2]) < 1e-9, axis=1)]
    assert cable[:, 2].max() == pytest.approx(20.5)
    assert cable[:, 2].min() == pytest.approx(8.5)


def test_config_errors_are_caught():
    with pytest.raises(ValueError, match="limit is 20"):
        check_fleet([Platform({"id": "m", "kind": "t", "product": "t", "sensors": [
            {"id": f"s{i}", "spec": "area_camera", "link": "base"} for i in range(21)]})])
    with pytest.raises(ValueError, match="unique"):
        check_fleet([cart(), cart()])
    with pytest.raises(ValueError, match="home"):
        cart(home=[0])
    with pytest.raises(ValueError, match="mobile base"):
        cart(drive="differential")
