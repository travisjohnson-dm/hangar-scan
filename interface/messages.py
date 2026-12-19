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
    joint_states: np.ndarray
    imu: np.ndarray


@dataclass(frozen=True)
class Command:
    """pipeline -> sim. type: move_to | follow_path | joint_target | capture."""

    robot_id: str
    type: str
    params: dict[str, Any] = field(default_factory=dict)
