"""TRUTH SIDE. Generic robots: a joint chain with limits, battery and drift.

Every platform (crane, drone, ground robot, arm on a rail, fixed mount) is a serial
chain of prismatic and revolute joints read from config/platforms.yaml. Collision
shapes are capsules on the links, covered by spheres that always enclose them.
"""

import copy
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from sim.scene import ROOT

PLATFORMS_YAML = ROOT / "config" / "platforms.yaml"
MAX_SENSORS = 20  # challenge rule
BASE_AXES = ("x", "y", "z", "yaw")
_CORNER_BLEND_S = 0.1  # time the controller gets to change direction at a waypoint


def transform(xyz=(0, 0, 0), rpy_deg=(0, 0, 0)) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler("xyz", rpy_deg, degrees=True).as_matrix()
    t[:3, 3] = xyz
    return t


@dataclass(frozen=True)
class Joint:
    name: str
    type: str  # prismatic | revolute
    axis: np.ndarray
    origin: np.ndarray  # (4, 4) from the parent link
    lower: float
    upper: float
    max_speed: float  # m/s or rad/s
    max_accel: float


@dataclass(frozen=True)
class Battery:
    capacity_wh: float  # usable
    idle_w: float  # drawn whenever undocked; hover power for a drone
    move_w: float  # extra while moving
    charge_s: float  # empty to full


@dataclass(frozen=True)
class Localization:
    """encoder: fixed offset per joint. dead_reckoning: error grows with travel."""

    mode: str
    bias_m: float = 0.0  # 1-sigma, encoder offset or dead-reckoning start error
    bias_deg: float = 0.0
    scale: float = 0.0  # 1-sigma fractional distance error, fixed per run
    walk_m: float = 0.0  # 1-sigma per sqrt(metre)
    walk_deg: float = 0.0


@dataclass(frozen=True)
class SensorMount:
    id: str
    spec: str  # id in sensors.yaml, "" for a tracker target
    link: int
    offset: np.ndarray


class Platform:
    """Immutable description plus kinematics. Link 0 is the fixed base."""

    def __init__(self, entry: dict):
        self.id: str = entry["id"]
        self.kind: str = entry["kind"]
        self.product: str = entry["product"]
        self.drive: str = entry.get("drive", "holonomic")
        self.airborne: bool = entry.get("airborne", False)
        self.settle_s: float = entry.get("settle_s", 0.0)
        self.jitter_m: float = entry.get("jitter_m", 0.0)
        self.jitter_deg: float = entry.get("jitter_deg", 0.0)
        self.sway_m: float = entry.get("sway_m", 0.0)
        self.sway_deg: float = entry.get("sway_deg", 0.0)
        self.sway_period_s: float = entry.get("sway_period_s", 1.0)
        self.builtin_sensors: int = entry.get("builtin_sensors", 0)
        self.max_linear_speed: float = entry.get("max_linear_speed", np.inf)
        self.dock_tolerance_m: float = entry.get("dock_tolerance_m", 0.1)
        self.base = transform(*(entry.get("base", {}).get(k, (0, 0, 0)) for k in ("xyz", "rpy_deg")))
        self.joints = [self._joint(j) for j in entry.get("joints", [])]
        self.names = [j.name for j in self.joints]
        self.prismatic = np.array([j.type == "prismatic" for j in self.joints], bool)
        self.lower, self.upper, self.max_speed, self.max_accel = (
            np.array([getattr(j, k) for j in self.joints], float)
            for k in ("lower", "upper", "max_speed", "max_accel")
        )
        self.home = self._to_si(np.array(entry.get("home", []), float))
        self.battery = Battery(**entry["battery"]) if entry.get("battery") else None
        self.localization = Localization(**entry.get("localization", {"mode": "encoder"}))
        self.links = ["base", *self.names]
        self.mounts, self.targets = (
            [
                SensorMount(m["id"], m.get("spec", ""), self.links.index(m["link"]),
                            transform(m.get("xyz", (0, 0, 0)), m.get("rpy_deg", (0, 0, 0))))
                for m in entry.get(key, [])
            ]
            for key in ("sensors", "targets")
        )
        self._validate()
        self._build_spheres(entry.get("capsules", []))

    @staticmethod
    def _joint(j: dict) -> Joint:
        if j["type"] not in ("prismatic", "revolute"):
            raise ValueError(f"unknown joint type {j['type']!r}")
        # YAML angles are degrees; everything in memory is radians.
        unit = 1.0 if j["type"] == "prismatic" else np.pi / 180
        low, high = j.get("limits") or (-np.inf, np.inf)
        axis = np.array(j["axis"], float)
        return Joint(
            j["name"], j["type"], axis / np.linalg.norm(axis),
            transform(j.get("xyz", (0, 0, 0)), j.get("rpy_deg", (0, 0, 0))),
            low * unit, high * unit, j["max_speed"] * unit, j["max_accel"] * unit,
        )

    def _to_si(self, q: np.ndarray) -> np.ndarray:
        if len(q) != len(self.joints):
            raise ValueError(f"{self.id}: home needs {len(self.joints)} values")
        return np.where(self.prismatic, q, np.radians(q))

    def _validate(self) -> None:
        if len(set(self.names)) != len(self.names):
            raise ValueError(f"{self.id}: duplicate joint names")
        if np.any(self.max_speed <= 0) or np.any(self.max_accel <= 0):
            raise ValueError(f"{self.id}: joint speeds and accelerations must be positive")
        if np.any(self.home < self.lower) or np.any(self.home > self.upper):
            raise ValueError(f"{self.id}: home is outside the joint limits")
        if self.drive not in ("holonomic", "differential"):
            raise ValueError(f"{self.id}: unknown drive {self.drive!r}")
        if self.localization.mode not in ("encoder", "dead_reckoning"):
            raise ValueError(f"{self.id}: unknown localization {self.localization.mode!r}")
        if self.drive == "differential" or self.localization.mode == "dead_reckoning":
            if not {"x", "y", "yaw"} <= set(self.names):
                raise ValueError(f"{self.id}: a mobile base needs x, y and yaw joints")
        if self.airborne and "z" not in self.names:
            raise ValueError(f"{self.id}: an airborne platform needs a z joint")

    # --- kinematics -------------------------------------------------------

    def forward(self, q: np.ndarray) -> np.ndarray:
        """World transform of every link, (links, 4, 4)."""
        frames = np.empty((len(self.links), 4, 4))
        frames[0] = self.base
        for i, (joint, value) in enumerate(zip(self.joints, q)):
            motion = np.eye(4)
            if joint.type == "prismatic":
                motion[:3, 3] = joint.axis * value
            else:
                motion[:3, :3] = Rotation.from_rotvec(joint.axis * value).as_matrix()
            frames[i + 1] = frames[i] @ joint.origin @ motion
        return frames

    # --- collision geometry -----------------------------------------------

    def _build_spheres(self, capsules: list[dict]) -> None:
        """Cover each capsule with spheres spaced r/2 apart, inflated about 3% so the
        union contains the whole capsule. `to_parent` spans the link and its parent
        (a hoist cable, whose length changes)."""
        local_a, local_b, link_a, link_b, radius, hangar = [], [], [], [], [], []
        for c in capsules:
            link, r = self.links.index(c["link"]), float(c["radius"])
            if c.get("to_parent"):
                if link == 0:
                    raise ValueError(f"{self.id}: the base has no parent link")
                joint = self.joints[link - 1]
                longest = np.linalg.norm(joint.origin[:3, 3]) + max(abs(joint.lower), abs(joint.upper))
                if joint.type != "prismatic" or not np.isfinite(longest):
                    raise ValueError(f"{self.id}: to_parent needs a limited prismatic joint")
                start, end, parent = np.zeros(3), np.zeros(3), link - 1
            else:
                start = np.array(c["start"], float)
                end = np.array(c.get("end", c["start"]), float)
                longest, parent = np.linalg.norm(end - start), link
            n = int(np.ceil(longest / (r / 2))) + 1
            gap = longest / max(n - 1, 1)
            for s in np.linspace(0, 1, n):
                local_a.append(start * (1 - s))
                local_b.append(end * s)
                link_a.append(parent)
                link_b.append(link)
                radius.append(np.hypot(r, gap / 2))
                hangar.append(c.get("hangar", True))
            if c.get("to_parent"):
                for s, k in zip(np.linspace(0, 1, n), range(-n, 0)):
                    local_a[k], local_b[k] = np.array([1 - s]), np.array([s])
        # Each centre is wa * A(pa) + wb * B(pb) over its two links.
        self.sphere_link = np.array(link_b, int)
        self.sphere_radius = np.array(radius, float)
        self.sphere_hits_hangar = np.array(hangar, bool)
        n = len(radius)
        self._pa, self._pb = np.zeros((n, 4)), np.zeros((n, 4))
        for i in range(n):
            if len(local_a[i]) == 1:
                self._pa[i, 3], self._pb[i, 3] = local_a[i][0], local_b[i][0]
            else:
                self._pb[i] = [*(local_a[i] + local_b[i]), 1.0]
        self._la = np.array(link_a, int)
        self.reach = self._reach()

    def _reach(self) -> np.ndarray:
        """Per joint, the most any sphere centre can move per unit of joint motion."""
        bound = np.ones(len(self.joints))
        tail = {i: 0.0 for i in range(len(self.links))}
        for link, offset in zip(self.sphere_link, self._pb):
            tail[link] = max(tail[link], float(np.linalg.norm(offset[:3])))
        out = tail[len(self.joints)]
        for i in reversed(range(len(self.joints))):
            joint = self.joints[i]
            if joint.type == "revolute":
                bound[i] = max(out, 1e-6)
            travel = max(abs(joint.lower), abs(joint.upper)) if joint.type == "prismatic" else 0.0
            # Travel only matters to revolute joints further up the chain.
            if np.isinf(travel) and not any(j.type == "revolute" for j in self.joints[:i]):
                travel = 0.0
            out = max(out + np.linalg.norm(joint.origin[:3, 3]) + travel, tail[i])
        return bound

    def spheres(self, q: np.ndarray) -> np.ndarray:
        """World sphere centres, (N, 3)."""
        frames = self.forward(q)[:, :3, :]
        return np.einsum("nij,nj->ni", frames[self._la], self._pa) + np.einsum(
            "nij,nj->ni", frames[self.sphere_link], self._pb
        )


class Trajectory:
    """Time-optimal run along a joint-space polyline within speed and accel limits.

    Waypoints are passed without stopping when the change of direction is small
    enough to make at max_accel within the corner blend time.
    """

    def __init__(self, platform: Platform, waypoints: np.ndarray, speed_scale: float = 1.0):
        q = np.atleast_2d(np.asarray(waypoints, float))
        step = np.diff(q, axis=0)
        length = np.linalg.norm(step, axis=1)
        keep = length > 1e-9
        self.start, self.end = q[:-1][keep], q[-1]
        self._length = length = length[keep]
        self._unit = unit = step[keep] / length[:, None]
        k = len(length)
        self._times = np.zeros(1)
        self.duration = 0.0
        if k == 0:
            return
        vmax, amax = platform.max_speed * speed_scale, platform.max_accel
        size = np.maximum(np.abs(unit), 1e-12)
        cap = np.min(vmax / size, axis=1)
        linear = np.linalg.norm(unit[:, platform.prismatic], axis=1)
        cap = np.minimum(cap, platform.max_linear_speed * speed_scale / np.maximum(linear, 1e-12))
        accel = np.min(amax / size, axis=1)

        v = np.zeros(k + 1)
        if k > 1:
            turn = np.maximum(np.abs(np.diff(unit, axis=0)), 1e-12)
            corner = np.min(amax * _CORNER_BLEND_S / turn, axis=1)
            v[1:-1] = np.minimum(corner, np.minimum(cap[:-1], cap[1:]))
        for i in range(k):
            v[i + 1] = min(v[i + 1], np.sqrt(v[i] ** 2 + 2 * accel[i] * length[i]))
        for i in reversed(range(k)):
            v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2 * accel[i] * length[i]))
        v0, v1 = v[:-1], v[1:]
        peak = np.minimum(cap, np.sqrt(accel * length + (v0**2 + v1**2) / 2))
        self._v0, self._peak, self._accel = v0, peak, accel
        self._t1 = (peak - v0) / accel
        self._t3 = (peak - v1) / accel
        cruise = length - (2 * peak**2 - v0**2 - v1**2) / (2 * accel)
        self._t2 = np.maximum(cruise, 0) / peak
        self._times = np.concatenate([[0], np.cumsum(self._t1 + self._t2 + self._t3)])
        self.duration = float(self._times[-1])

    def sample(self, t: float) -> np.ndarray:
        if t >= self.duration:
            return self.end.copy()
        i = int(np.searchsorted(self._times, t, side="right")) - 1
        t = t - self._times[i]
        v0, vp, a = self._v0[i], self._peak[i], self._accel[i]
        up = min(t, self._t1[i])
        s = v0 * up + a * up**2 / 2
        s += vp * min(max(t - self._t1[i], 0), self._t2[i])
        down = max(t - self._t1[i] - self._t2[i], 0)
        s += vp * down - a * down**2 / 2
        return self.start[i] + self._unit[i] * min(s, self._length[i])


def load_platforms(path: str | Path) -> list[Platform]:
    """Build robots from an explicit `platforms` list."""
    platforms = [Platform(e) for e in yaml.safe_load(Path(path).read_text())["platforms"]]
    check_fleet(platforms)
    return platforms


def load_fleet(name: str, path: str | Path = PLATFORMS_YAML) -> list[Platform]:
    """Build the robots of a named fleet from the type templates."""
    config = yaml.safe_load(Path(path).read_text())
    platforms = []
    for kind, count in config["fleets"][name].items():
        for k in range(count):
            entry = copy.deepcopy(config["types"][kind])
            entry["id"] = f"{kind}_{k + 1}"
            for plural, single in (("homes", "home"), ("bases", "base")):
                if plural in entry:
                    if count > len(entry[plural]):
                        raise ValueError(f"fleet {name} needs {count} {plural} for {kind}")
                    entry[single] = entry.pop(plural)[k]
            for item in entry.get("sensors", []) + entry.get("targets", []):
                item["id"] = f"{entry['id']}_{item['id']}"
            platforms.append(Platform(entry))
    check_fleet(platforms)
    return platforms


def sensor_count(platforms: list[Platform]) -> int:
    return sum(len(p.mounts) + p.builtin_sensors for p in platforms)


def check_fleet(platforms: list[Platform]) -> None:
    ids = [p.id for p in platforms]
    sensors = [m.id for p in platforms for m in p.mounts + p.targets]
    if len(set(ids)) != len(ids) or len(set(sensors)) != len(sensors):
        raise ValueError("platform and sensor ids must be unique")
    if (total := sensor_count(platforms)) > MAX_SENSORS:
        raise ValueError(f"{total} sensors configured, the limit is {MAX_SENSORS}")
