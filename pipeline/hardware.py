"""What the robots know about themselves, read from the published hardware config."""

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

_CONFIG = Path(__file__).resolve().parent.parent / "config"


@dataclass(frozen=True)
class Mode:
    spacing_rad: float
    duration_s: float


@dataclass(frozen=True)
class RobotModel:
    """A robot that carries its scanner on x, y and either z (crane) or yaw (ground)."""

    id: str
    kind: str  # ground | crane | tracker
    base: np.ndarray
    home: dict[str, float]  # joint values, angles in rad
    limits: dict[str, tuple[float, float]]
    speed: dict[str, float]
    accel: dict[str, float]
    settle_s: float
    scanner: str
    scanner_offset: np.ndarray  # (4, 4) from the moving link
    reflectors: dict[str, np.ndarray]
    radius: float  # horizontal reach of the body
    bottom: float  # lowest and highest points relative to the link origin
    top: float
    has_battery: bool
    modes: dict[str, Mode] = field(default_factory=dict)


def _transform(item: dict) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler("xyz", item.get("rpy_deg", (0, 0, 0)), degrees=True).as_matrix()
    t[:3, 3] = item.get("xyz", (0, 0, 0))
    return t


def load_robots(fleet: str, coarsen: float = 1.0) -> list[RobotModel]:
    """coarsen multiplies the point spacing, for quick draft runs."""
    config = yaml.safe_load((_CONFIG / "platforms.yaml").read_text())
    sensors = {s["id"]: s for s in yaml.safe_load((_CONFIG / "sensors.yaml").read_text())["sensors"]}
    kinds = {"ground_robot": "ground", "crane_hoist": "crane", "fixed_mount": "tracker"}
    robots = []
    for name, count in config["fleets"][fleet].items():
        t = config["types"][name]
        joints = t.get("joints", [])
        unit = {j["name"]: 1.0 if j["type"] == "prismatic" else np.pi / 180 for j in joints}
        body = [c for c in t.get("capsules", []) if not c.get("to_parent")]
        ends = [(np.array(p, float), c["radius"]) for c in body for p in (c["start"], c.get("end", c["start"]))]
        sensor = t["sensors"][0]
        for k in range(count):
            me = f"{name}_{k + 1}"
            home = t["homes"][k] if "homes" in t else []
            base = t["bases"][k] if "bases" in t else t.get("base", {})
            robots.append(RobotModel(
                id=me, kind=kinds[t["kind"]], base=_transform(base),
                home={j["name"]: v * unit[j["name"]] for j, v in zip(joints, home)},
                limits={j["name"]: tuple(j.get("limits", (-np.inf, np.inf))) for j in joints},
                speed={j["name"]: j["max_speed"] * unit[j["name"]] for j in joints},
                accel={j["name"]: j["max_accel"] * unit[j["name"]] for j in joints},
                settle_s=t.get("settle_s", 0.0),
                scanner=f"{me}_{sensor['id']}", scanner_offset=_transform(sensor),
                reflectors={f"{me}_{r['id']}": np.array(r["xyz"], float) for r in t.get("targets", [])},
                radius=max((np.hypot(p[0], p[1]) + r for p, r in ends), default=0.0),
                bottom=min((p[2] - r for p, r in ends), default=0.0),
                top=max((p[2] + r for p, r in ends), default=0.0),
                has_battery="battery" in t,
                modes={m: Mode(v["spacing_mrad"] / 1000 * (coarsen if m != "search" else 1.0), v["duration_s"])
                       for m, v in sensors[sensor["spec"]].get("scan_modes", {}).items()},
            ))
    return robots
