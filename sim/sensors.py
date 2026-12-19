"""TRUTH SIDE. Generic ray-cast range sensors driven by config/sensors.yaml.

A sensor is a ray pattern plus a noise model. The caller supplies the true pose;
the packet that comes back holds only noisy sensor-frame points.

Frames: cameras and line profilers look along +z (x right, y down). Lidars and
terrestrial scanners spin about +z (z up).
"""

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from interface.messages import SensorPacket
from sim.scene import ROOT, Scene

SENSORS_YAML = ROOT / "config" / "sensors.yaml"
_RAYS_PER_BATCH = 2_000_000


@dataclass(frozen=True)
class SensorSpec:
    id: str
    kind: str  # area_camera | line_profiler | spinning_lidar | terrestrial_scanner
    product: str
    fov_deg: tuple[float, float]  # horizontal, vertical (vertical 0 for profilers)
    resolution: tuple[int, int]  # samples across each FOV axis
    range_m: tuple[float, float]
    noise_floor_m: float  # 1-sigma range noise at zero range
    noise_per_m2: float = 0.0  # added 1-sigma, times range squared (triangulation)
    angular_noise_deg: float = 0.0
    max_incidence_deg: float = 80.0
    dropout: float = 0.0  # fraction of returns lost at random
    baseline_m: float = 0.0  # emitter offset along +x; casts triangulation shadows
    elevation_center_deg: float = 0.0  # spinning sensors only
    rate_hz: float = 1.0


def load_specs(path: str | Path = SENSORS_YAML) -> dict[str, SensorSpec]:
    entries = yaml.safe_load(Path(path).read_text())["sensors"]
    specs = {}
    for entry in entries:
        values = {k: v for k, v in entry.items() if k not in ("datasheet", "mount")}
        for key in ("fov_deg", "resolution", "range_m"):
            values[key] = tuple(values[key])
        spec = SensorSpec(**values)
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
        self._nominal = ray_directions(spec)

    def capture(self, true_pose: np.ndarray, timestamp: float) -> SensorPacket:
        """Measure from `true_pose` (4x4 world-from-sensor)."""
        points, intensity = [], []
        for start in range(0, len(self._nominal), _RAYS_PER_BATCH):
            p, i = self._measure(self._nominal[start : start + _RAYS_PER_BATCH], true_pose)
            points.append(p)
            intensity.append(i)
        return SensorPacket(
            sensor_id=self.spec.id,
            timestamp=timestamp,
            points=np.concatenate(points).astype(np.float32),
            intensity=np.concatenate(intensity).astype(np.float32),
        )

    def _measure(self, nominal: np.ndarray, true_pose: np.ndarray):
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
        sigma = spec.noise_floor_m + spec.noise_per_m2 * true_range**2
        measured = true_range + rng.normal(0, 1, len(index)) * sigma
        return nominal[index] * measured[:, None], cos_incidence[index]
