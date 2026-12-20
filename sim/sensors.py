"""TRUTH SIDE. Generic ray-cast range sensors driven by config/sensors.yaml.

A sensor is a ray pattern plus a noise model. The caller supplies the true pose;
the packet that comes back holds only noisy sensor-frame points.

Frames: cameras and line profilers look along +z (x right, y down). Lidars and
terrestrial scanners spin about +z (z up).

Robots are not in the ray-cast scene, so a sensor never sees (or is blocked by) one.
"""

from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from interface.messages import SensorPacket
from sim.scene import ROOT, Scene
from sim.tracker import TrackerSpec

SENSORS_YAML = ROOT / "config" / "sensors.yaml"
_RAYS_PER_BATCH = 2_000_000


@dataclass(frozen=True)
class ScanMode:
    spacing_mrad: float
    duration_s: float


@dataclass(frozen=True)
class SensorSpec:
    id: str
    kind: str  # area_camera | line_profiler | spinning_lidar | terrestrial_scanner
    product: str
    fov_deg: tuple[float, float]  # horizontal, vertical (vertical 0 for profilers)
    range_m: tuple[float, float]
    noise_floor_m: float  # 1-sigma range noise at zero range
    resolution: tuple[int, int] = (0, 0)  # samples per FOV axis, unless scan_modes is set
    scan_modes: dict[str, ScanMode] = field(default_factory=dict)  # slow rotating scans
    noise_per_m: float = 0.0  # added 1-sigma, times range
    noise_per_m2: float = 0.0  # added 1-sigma, times range squared (triangulation)
    range_bias_m: float = 0.0  # 1-sigma offset shared by a whole capture
    incidence_noise: float = 0.0  # 0: none, 1: range noise grows as 1/cos(incidence)
    angular_noise_deg: float = 0.0
    max_incidence_deg: float = 80.0
    dropout: float = 0.0  # fraction of returns lost at random
    baseline_m: float = 0.0  # emitter offset along +x; casts triangulation shadows
    elevation_center_deg: float = 0.0  # spinning sensors only
    rate_hz: float = 1.0


def load_specs(path: str | Path = SENSORS_YAML) -> dict[str, SensorSpec | TrackerSpec]:
    entries = yaml.safe_load(Path(path).read_text())["sensors"]
    specs = {}
    for entry in entries:
        values = {k: v for k, v in entry.items() if k not in ("datasheet", "mount")}
        for key in ("fov_deg", "resolution", "range_m", "elevation_deg"):
            if key in values:
                values[key] = tuple(values[key])
        if "scan_modes" in values:
            values["scan_modes"] = {k: ScanMode(**m) for k, m in values["scan_modes"].items()}
        spec = (TrackerSpec if values["kind"] == "laser_tracker" else SensorSpec)(**values)
        if spec.id in specs:
            raise ValueError(f"duplicate sensor id {spec.id}")
        specs[spec.id] = spec
    return specs


def ray_directions(spec: SensorSpec) -> np.ndarray:
    """Nominal unit ray directions in the sensor frame, (N, 3)."""
    (h_fov, v_fov), (nu, nv) = np.radians(spec.fov_deg), spec.resolution
    if spec.kind in ("area_camera", "line_profiler"):
        u = np.tan(h_fov / 2) * np.linspace(-1, 1, nu)
        v = np.tan(v_fov / 2) * np.linspace(-1, 1, nv) if nv > 1 else np.zeros(1)
        uu, vv = np.meshgrid(u, v)
        d = np.stack([uu.ravel(), vv.ravel(), np.ones(uu.size)], axis=1)
        return d / np.linalg.norm(d, axis=1, keepdims=True)
    if spec.kind in ("spinning_lidar", "terrestrial_scanner"):
        azimuth = np.linspace(-h_fov / 2, h_fov / 2, nu, endpoint=False)
        center = np.radians(spec.elevation_center_deg)
        elevation = np.linspace(center - v_fov / 2, center + v_fov / 2, nv)
        az, el = np.meshgrid(azimuth, elevation)
        az, el = az.ravel(), el.ravel()
        return np.stack(
            [np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], axis=1
        )
    raise ValueError(f"unknown sensor kind {spec.kind!r}")


class RaycastSensor:
    def __init__(self, spec: SensorSpec, scene: Scene, rng: np.random.Generator):
        self.spec = spec
        self._scene = scene
        self._rng = rng
        self._nominal = None if spec.scan_modes else ray_directions(spec)

    def capture(self, true_pose: np.ndarray, timestamp: float) -> SensorPacket:
        """Measure from `true_pose` (4x4 world-from-sensor) in one shot."""
        if self._nominal is None:
            raise ValueError(f"{self.spec.id} scans over time, use scan_slab")
        return self._packet([self._nominal], true_pose, timestamp, self.draw_bias())

    def draw_bias(self) -> float:
        return self._rng.normal(0, self.spec.range_bias_m) if self.spec.range_bias_m else 0.0

    def scan_slab(self, mode: str, start: float, end: float, true_pose: np.ndarray,
                  timestamp: float, bias: float) -> SensorPacket:
        """The part of a rotating scan between two fractions of its duration."""
        return self._packet(self._slab_rays(mode, start, end), true_pose, timestamp, bias)

    def _slab_rays(self, mode: str, start: float, end: float) -> Iterator[np.ndarray]:
        (h_fov, v_fov), step = np.radians(self.spec.fov_deg), self.spec.scan_modes[mode].spacing_mrad / 1000
        columns, rows = int(np.ceil(h_fov / step)), int(np.ceil(v_fov / step))
        center = np.radians(self.spec.elevation_center_deg)
        el = np.linspace(center - v_fov / 2, center + v_fov / 2, rows)
        azimuth = np.arange(round(start * columns), round(end * columns)) * (h_fov / columns) - h_fov / 2
        per_batch = max(_RAYS_PER_BATCH // rows, 1)
        for i in range(0, len(azimuth), per_batch):
            az = azimuth[i : i + per_batch, None]
            yield np.stack([
                (np.cos(az) * np.cos(el)).ravel(),
                (np.sin(az) * np.cos(el)).ravel(),
                np.broadcast_to(np.sin(el), (len(az), rows)).ravel(),
            ], axis=1)

    def _packet(self, rays, true_pose, timestamp, bias) -> SensorPacket:
        points, intensity = [np.empty((0, 3))], [np.empty(0)]
        for nominal in rays:
            for start in range(0, len(nominal), _RAYS_PER_BATCH):
                p, i = self._measure(nominal[start : start + _RAYS_PER_BATCH], true_pose, bias)
                points.append(p)
                intensity.append(i)
        return SensorPacket(
            sensor_id=self.spec.id,
            timestamp=timestamp,
            points=np.concatenate(points).astype(np.float32),
            intensity=np.concatenate(intensity).astype(np.float32),
        )

    def _measure(self, nominal: np.ndarray, true_pose: np.ndarray, bias: float):
        spec, rng = self.spec, self._rng
        rotation, position = true_pose[:3, :3], true_pose[:3, 3]

        # The beam really leaves at a jittered angle, but the sensor reports the
        # nominal one, so angular noise becomes position error that grows with range.
        actual = nominal
        if spec.angular_noise_deg > 0:
            sigma = np.radians(spec.angular_noise_deg)
            actual = nominal + rng.normal(0, sigma, nominal.shape)
            actual /= np.linalg.norm(actual, axis=1, keepdims=True)
        world_dirs = actual @ rotation.T
        origins = np.broadcast_to(position, world_dirs.shape)
        distance, normals, _ = self._scene.cast(origins, world_dirs)

        cos_incidence = np.abs(np.einsum("ij,ij->i", normals, world_dirs))
        seen = (
            np.isfinite(distance)
            & (distance >= spec.range_m[0])
            & (distance <= spec.range_m[1])
            & (cos_incidence >= np.cos(np.radians(spec.max_incidence_deg)))
        )
        if spec.dropout > 0:
            seen &= rng.random(len(seen)) >= spec.dropout
        index = np.flatnonzero(seen)
        if spec.baseline_m > 0 and len(index):
            emitter = position + rotation[:, 0] * spec.baseline_m
            hits = position + world_dirs[index] * distance[index, None]
            blocked = self._scene.occluded(np.broadcast_to(emitter, hits.shape), hits)
            index = index[~blocked]

        true_range = distance[index]
        sigma = spec.noise_floor_m + spec.noise_per_m * true_range + spec.noise_per_m2 * true_range**2
        sigma = sigma * (1 + spec.incidence_noise * (1 / cos_incidence[index] - 1))
        measured = true_range + bias + rng.normal(0, 1, len(index)) * sigma
        return nominal[index] * measured[:, None], cos_incidence[index]
