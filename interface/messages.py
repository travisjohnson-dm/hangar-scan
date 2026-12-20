"""Message types that cross the wall between sim/ and pipeline/.

Plain data only. Nothing here may carry ground truth: no true poses, no mesh
data, no hit-geometry ids. tests/test_wall.py checks the field names.
"""

from dataclasses import dataclass, field
from typing import Any

import numpy as np


@dataclass(frozen=True)
class SensorPacket:
    """One capture. Points are in the sensor's own frame, noise already applied."""

    sensor_id: str
    timestamp: float
    points: np.ndarray  # (N, 3) float32, metres
    intensity: np.ndarray | None = None  # (N,) float32 in 0..1
    frame: str = "sensor"


@dataclass(frozen=True)
class ProprioPacket:
    """What a robot knows about its own motion, noise already applied."""

    robot_id: str
    timestamp: float
    odometry_delta: np.ndarray  # (4, 4) motion since the previous packet
    joint_states: np.ndarray  # encoder/odometry readings, in joint order
    battery: float | None = None  # 0..1, None when mains powered
    imu: np.ndarray | None = None  # None until a platform carries a modelled IMU


@dataclass(frozen=True)
class TrackerMeasurement:
    """A laser tracker's reading of one reflector, noise already applied."""

    sensor_id: str
    timestamp: float
    target_id: str
    position: np.ndarray  # (3,) in the tracker's frame, metres


@dataclass(frozen=True)
class Command:
    """pipeline -> sim. Targets are in the robot's own odometry frame.

    move_to       {x?, y?, z?, yaw?, speed_scale?}
    follow_path   {waypoints: [{x?, y?, z?, yaw?} | [q...]], speed_scale?, capture?: sensor_id}
    joint_target  {q: [...], speed_scale?}
    capture       {sensor: sensor_id, mode?: scan mode}   long scans stream as many packets
    track         {sensor: sensor_id, target: target_id}  the target must be standing still
    charge        {to?: 0..1}   only at the robot's dock
    """

    robot_id: str
    type: str
    params: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class CommandResult:
    """sim -> pipeline. A contact is reported as a bump, not as what was hit."""

    robot_id: str
    timestamp: float
    command_type: str
    status: str  # done | rejected | aborted
    reason: str = ""
