"""Carries messages across the wall and logs everything to log.jsonl.

Only interface types are ever handed to the pipeline. Collisions, true joint states
and other truth-side records go to the log, marked "side": "truth", and stop there.
"""

import json
from pathlib import Path
from typing import Any

import numpy as np

from interface.messages import (
    Command, CommandResult, ProprioPacket, SensorPacket, TrackerMeasurement,
)
from sim.world import World

STATE_PERIOD_S = 0.2
TO_PIPELINE = (SensorPacket, ProprioPacket, TrackerMeasurement, CommandResult)


def _plain(value: Any) -> Any:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f"cannot log {type(value).__name__}")


class Session:
    def __init__(self, world: World, run_dir: str | Path):
        self._world = world
        self.run_dir = Path(run_dir)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self._log = open(self.run_dir / "log.jsonl", "w")
        self._last_state: dict = {}
        self._next_state = 0.0
        self.collisions = 0
        self.scan_truth: list[np.ndarray] = []  # truth side: pose of each scan in start order, for the report only
        self._log_state()

    @property
    def time(self) -> float:
        return self._world.time

    def submit(self, command: Command) -> CommandResult | None:
        self._write("pipeline", "command", self.time, robot=command.robot_id,
                    command=command.type, params=command.params)
        rejected = self._world.submit(command)
        if rejected:
            self._log_message(rejected)
        return rejected

    def step(self) -> list[SensorPacket | ProprioPacket | TrackerMeasurement | CommandResult]:
        messages, events = self._world.step()
        for event in events:
            event = dict(event)
            kind = event.pop("type")
            self.collisions += kind == "collision"
            if kind == "scan":
                self.scan_truth.append(np.array(event["pose"]))
            self._write("truth", kind, event.pop("time"), **event)
        for message in messages:
            if type(message) not in TO_PIPELINE:
                raise TypeError(f"{type(message).__name__} may not cross the wall")
            self._log_message(message)
        if events or self.time >= self._next_state - 1e-9:
            self._log_state()
        return messages

    def run(self, commands: list[Command], timeout_s: float = 3600.0) -> list:
        """Submit commands together, step until each has a result, return all messages."""
        out = [r for c in commands if (r := self.submit(c))]
        waiting = {c.robot_id for c in commands} - {r.robot_id for r in out}
        deadline = self.time + timeout_s
        while waiting:
            if self.time > deadline:
                raise TimeoutError(f"no result from {sorted(waiting)}")
            for message in self.step():
                out.append(message)
                if isinstance(message, CommandResult):
                    waiting.discard(message.robot_id)
        return out

    def flush(self) -> None:
        self._log.flush()

    def close(self) -> None:
        self._log_state()
        self._log.close()

    def __enter__(self) -> "Session":
        return self

    def __exit__(self, *_) -> None:
        self.close()

    def _log_state(self) -> None:
        state = self._world.state()
        changed = {k: v for k, v in state.items() if v != self._last_state.get(k)}
        if changed:
            self._write("truth", "state", self.time, robots=changed)
        self._last_state, self._next_state = state, self.time + STATE_PERIOD_S

    def _log_message(self, m: Any) -> None:
        if isinstance(m, SensorPacket):  # points are far too many for JSON
            self._write("sim", "sensor", m.timestamp, sensor=m.sensor_id, points=len(m.points))
        elif isinstance(m, ProprioPacket):
            self._write("sim", "proprio", m.timestamp, robot=m.robot_id, joints=m.joint_states,
                        odometry_delta=m.odometry_delta, battery=m.battery)
        elif isinstance(m, TrackerMeasurement):
            self._write("sim", "tracker", m.timestamp, sensor=m.sensor_id, target=m.target_id,
                        position=m.position)
        else:
            self._write("sim", "result", m.timestamp, robot=m.robot_id, command=m.command_type,
                        status=m.status, reason=m.reason)

    def _write(self, side: str, kind: str, time: float, **fields) -> None:
        row = {"t": round(float(time), 4), "side": side, "type": kind, **fields}
        self._log.write(json.dumps(row, default=_plain) + "\n")
