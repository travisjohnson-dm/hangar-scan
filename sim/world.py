"""TRUTH SIDE. Moves robots, drains batteries, fires sensors and records collisions.

All robots share one fixed-step clock. Commands are executed in the robot's own
odometry frame: the simulator keeps both what the robot believes (`odom`) and where
it really is (`true`), and only ever reports the first.
"""

import dataclasses
from dataclasses import dataclass
from typing import Any

import numpy as np

from interface.messages import Command, CommandResult, ProprioPacket, TrackerMeasurement
from sim.collision import CollisionChecker
from sim.platforms import BASE_AXES, Platform, Trajectory, check_fleet, transform
from sim.scene import Scene
from sim.sensors import RaycastSensor, SensorSpec
from sim.tracker import TrackerSpec, line_of_sight, measure

PROPRIO_PERIOD_S = 0.1
SLAB_S = 0.5  # long scans are delivered in slabs of this much scan time
FALL_SPEED_M_S = 5.0


class Rejected(Exception):
    pass


@dataclass
class Task:
    command: Command
    start: float
    end: float
    trajectory: Trajectory | None = None
    sensor: str | None = None
    next_capture: float = np.inf
    mode: str = ""  # scan mode of a long scan
    scan_start: float = 0.0
    scanned: float = 0.0  # fraction delivered
    bias: float = 0.0
    target: str = ""
    charge_from: float = 0.0
    charge_to: float = 0.0


class Robot:
    def __init__(self, platform: Platform, rng: np.random.Generator):
        self.platform, self.rng = platform, rng
        self.odom = platform.home.copy()
        loc = platform.localization
        sigma = np.where(platform.prismatic, loc.bias_m, np.radians(loc.bias_deg))
        if loc.mode == "dead_reckoning":  # arm joints on a mobile base keep encoders
            sigma = sigma * np.array([n in BASE_AXES for n in platform.names])
        self.true = self.odom + rng.normal(0, 1, len(self.odom)) * sigma
        self.scale = 1 + rng.normal(0, loc.scale) if loc.scale else 1.0
        self.energy_wh = platform.battery.capacity_wh if platform.battery else np.inf
        self.docked = platform.battery is not None
        self.dead = False
        self.falling = False
        self.task: Task | None = None
        self.settled_at = 0.0
        self.last_proprio = 0.0
        self.stance = np.eye(4)  # small offset that changes each time it stops
        self.sway_phase = rng.uniform(0, 2 * np.pi, 5)
        self.last_odom_frame = self.base_frame(self.odom)

    def base_frame(self, q: np.ndarray) -> np.ndarray:
        """Pose of the mobile base (the last of x, y, z, yaw), or of the fixed base."""
        base = [i + 1 for i, n in enumerate(self.platform.names) if n in BASE_AXES]
        return self.platform.forward(q)[base[-1] if base else 0]

    def new_stance(self) -> None:
        p = self.platform
        if p.jitter_m or p.jitter_deg:
            self.stance = transform(self.rng.normal(0, 1, 3) * p.jitter_m,
                                    self.rng.normal(0, 1, 3) * p.jitter_deg)

    def mounted(self, mount, q: np.ndarray, t: float | None) -> np.ndarray:
        """True world pose of a sensor or target, including stance and, unless t is
        None, sway."""
        p = self.platform
        link = p.forward(q)[mount.link] @ self.stance
        if t is not None and (p.sway_m or p.sway_deg):
            wave = np.sqrt(2) * np.sin(2 * np.pi * t / p.sway_period_s + self.sway_phase)
            link[:2, 3] += wave[:2] * p.sway_m
            link = link @ transform(rpy_deg=wave[2:] * p.sway_deg)
        return link @ mount.offset

    @property
    def charge(self) -> float | None:
        battery = self.platform.battery
        return None if battery is None else max(self.energy_wh, 0.0) / battery.capacity_wh

    def advance_true(self, new_odom: np.ndarray) -> np.ndarray:
        """Where the robot really ends up when it believes it moved to new_odom."""
        p, loc = self.platform, self.platform.localization
        step = new_odom - self.odom
        if loc.mode == "encoder" or not step.any():
            return self.true + step
        x, y, yaw = (p.names.index(n) for n in ("x", "y", "yaw"))
        heading_error = self.true[yaw] - self.odom[yaw]
        c, s = np.cos(heading_error), np.sin(heading_error)
        true_step = step.copy()
        true_step[x] = (c * step[x] - s * step[y]) * self.scale
        true_step[y] = (s * step[x] + c * step[y]) * self.scale
        linear = [x, y] + ([p.names.index("z")] if "z" in p.names else [])
        travel = float(np.linalg.norm(step[linear]))
        true_step[linear] += self.rng.normal(0, loc.walk_m * np.sqrt(travel), len(linear))
        turning = travel + abs(step[yaw])
        true_step[yaw] += self.rng.normal(0, np.radians(loc.walk_deg) * np.sqrt(turning))
        return self.true + true_step


class World:
    def __init__(
        self,
        scene: Scene,
        platforms: list[Platform],
        sensor_specs: dict[str, SensorSpec | TrackerSpec],
        seed: int = 0,
        dt: float = 0.05,
    ):
        check_fleet(platforms)
        self.dt, self._tick = dt, 0
        seeds = np.random.SeedSequence(seed).spawn(2 * len(platforms))
        self.robots = {
            p.id: Robot(p, np.random.default_rng(s)) for p, s in zip(platforms, seeds)
        }
        self._scene = scene
        self._sensors: dict[str, RaycastSensor] = {}
        self._trackers: dict[str, tuple[TrackerSpec, np.random.Generator]] = {}
        self._mounts = {m.id: m for p in platforms for m in p.mounts + p.targets}
        self._target_owner = {m.id: p.id for p in platforms for m in p.targets}
        for p, s in zip(platforms, seeds[len(platforms):]):
            rng = np.random.default_rng(s)
            for m in p.mounts:
                spec = dataclasses.replace(sensor_specs[m.spec], id=m.id)
                if isinstance(spec, TrackerSpec):
                    self._trackers[m.id] = (spec, rng)
                else:
                    self._sensors[m.id] = RaycastSensor(spec, scene, rng)
        self._checker = CollisionChecker(scene, platforms)
        touching = self._checker.reset([r.true for r in self.robots.values()])
        if touching:
            c = touching[0]
            raise ValueError(f"{c.robot} ({c.link}) starts in contact with {c.other} {c.other_link}")

    @property
    def time(self) -> float:
        return self._tick * self.dt

    # --- commands ---------------------------------------------------------

    def submit(self, command: Command) -> CommandResult | None:
        """Start a command. Returns a result only if it is rejected."""
        try:
            robot = self.robots.get(command.robot_id)
            if robot is None:
                raise Rejected("unknown robot")
            if robot.dead:
                raise Rejected("robot is out of battery")
            if robot.task is not None:
                raise Rejected("robot is busy")
            robot.task = self._plan(robot, command)
            if robot.task.trajectory is not None and robot.task.trajectory.duration > 0:
                robot.docked = False
            return None
        except Rejected as error:
            reason = str(error)
        except (KeyError, TypeError, ValueError) as error:
            reason = f"bad params: {error!r}"
        return CommandResult(command.robot_id, self.time, command.type, "rejected", reason)

    def _plan(self, robot: Robot, command: Command) -> Task:
        params, now, p = command.params, self.time, robot.platform
        if command.type in ("move_to", "follow_path", "joint_target"):
            path = self._waypoints(robot, command)
            scale = float(params.get("speed_scale", 1.0))
            if not 0 < scale <= 1:
                raise Rejected("speed_scale must be in (0, 1]")
            trajectory = Trajectory(p, path, scale)
            task = Task(command, now, now + trajectory.duration, trajectory)
            if (sensor := params.get("capture")) is not None:
                self._own_sensor(robot, sensor)
                task.sensor, task.next_capture = sensor, now + self._period(sensor)
            return task
        if command.type == "capture":
            sensor = self._own_sensor(robot, params["sensor"])
            start = max(now, robot.settled_at)
            if modes := self._sensors[sensor].spec.scan_modes:
                mode = params.get("mode", "fine")
                if mode not in modes:
                    raise Rejected(f"unknown scan mode {mode!r}")
                return Task(command, now, start + modes[mode].duration_s, sensor=sensor, mode=mode,
                            scan_start=start, bias=self._sensors[sensor].draw_bias())
            end = start + self._period(sensor)
            return Task(command, now, end, sensor=sensor, next_capture=end)
        if command.type == "track":
            if params["sensor"] not in self._trackers or params["sensor"] not in {m.id for m in p.mounts}:
                raise Rejected(f"no tracker {params['sensor']!r} on this robot")
            if params["target"] not in self._target_owner:
                raise Rejected(f"unknown target {params['target']!r}")
            spec, _ = self._trackers[params["sensor"]]
            return Task(command, now, now + spec.acquire_s + spec.measure_s, target=params["target"])
        if command.type == "charge":
            if p.battery is None:
                raise Rejected("robot has no battery")
            if not self._at_dock(robot):
                raise Rejected("robot is not at its dock")
            target = float(params.get("to", 1.0))
            if not 0 < target <= 1:
                raise Rejected("charge target must be in (0, 1]")
            level = robot.charge
            robot.docked = True
            duration = max(target - level, 0.0) * p.battery.charge_s
            return Task(command, now, now + duration, charge_from=level, charge_to=max(target, level))
        raise Rejected(f"unknown command type {command.type!r}")

    def _own_sensor(self, robot: Robot, sensor: str) -> str:
        if sensor not in self._sensors or sensor not in {m.id for m in robot.platform.mounts}:
            raise Rejected(f"no sensor {sensor!r} on this robot")
        return sensor

    def _period(self, sensor: str) -> float:
        spec = self._sensors[sensor].spec
        if spec.scan_modes:
            raise Rejected(f"{sensor} only scans from a standstill")
        return 1.0 / spec.rate_hz

    def _at_dock(self, robot: Robot) -> bool:
        gap = self._base_position(robot, robot.true) - self._base_position(robot, robot.platform.home)
        return float(np.linalg.norm(gap)) <= robot.platform.dock_tolerance_m

    @staticmethod
    def _base_position(robot: Robot, q: np.ndarray) -> np.ndarray:
        return robot.base_frame(q)[:3, 3]

    def _waypoints(self, robot: Robot, command: Command) -> np.ndarray:
        p, params = robot.platform, command.params
        if command.type == "move_to":
            goals = [{k: v for k, v in params.items() if k not in ("speed_scale", "capture")}]
        elif command.type == "joint_target":
            goals = [params["q"]]
        else:
            goals = list(params["waypoints"])
            if not goals:
                raise Rejected("empty path")
        path = [robot.odom.copy()]
        for goal in goals:
            path.extend(self._reach_goal(p, path[-1], goal))
        path = np.array(path)
        if not np.isfinite(path).all():
            raise Rejected("target is not finite")
        outside = np.any((path < p.lower - 1e-9) | (path > p.upper + 1e-9), axis=0)
        if outside.any():
            raise Rejected(f"outside the limits of {p.names[int(np.argmax(outside))]}")
        return path

    @staticmethod
    def _reach_goal(p: Platform, current: np.ndarray, goal: Any) -> list[np.ndarray]:
        named = isinstance(goal, dict)
        if named:
            target = current.copy()
            for name, value in goal.items():
                if name not in BASE_AXES or name not in p.names:
                    raise Rejected(f"no {name!r} axis on this robot")
                target[p.names.index(name)] = float(value)
        else:
            target = np.array(goal, float)
            if target.shape != current.shape:
                raise Rejected(f"expected {len(current)} joint values")
        if "yaw" in p.names:  # take the short way round when yaw is unlimited
            i = p.names.index("yaw")
            if not np.isfinite(p.lower[i]) and np.isfinite(target[i]):
                target[i] = current[i] + (target[i] - current[i] + np.pi) % (2 * np.pi) - np.pi
        if p.drive != "differential":
            return [target]
        x, y, yaw = (p.names.index(n) for n in ("x", "y", "yaw"))
        dx, dy = target[x] - current[x], target[y] - current[y]
        if np.hypot(dx, dy) < 1e-9:
            return [target]
        if not named:
            raise Rejected("a differential drive base moves by named axes, not joint_target")
        # Turn to face the goal, drive straight, then turn to the final heading.
        turn = (np.arctan2(dy, dx) - current[yaw] + np.pi) % (2 * np.pi) - np.pi
        facing = current.copy()
        facing[yaw] += turn
        arrived = facing.copy()
        arrived[[x, y]] = target[[x, y]]
        if "yaw" not in goal:
            return [facing, arrived]
        final = target.copy()
        final[yaw] = facing[yaw] + (target[yaw] - facing[yaw] + np.pi) % (2 * np.pi) - np.pi
        return [facing, arrived, final]

    # --- time -------------------------------------------------------------

    def step(self) -> tuple[list[Any], list[dict]]:
        """Advance one tick. Returns (messages for the pipeline, truth-side events)."""
        t0, t1 = self.time, (self._tick + 1) * self.dt
        robots = list(self.robots.values())
        messages: list[Any] = []
        events: list[dict] = []

        odom_start = [r.odom for r in robots]
        true_start = [r.true for r in robots]
        odom_goal, true_goal = [], []
        for r in robots:
            odom, true = r.odom, r.true
            if r.falling:
                true = r.true.copy()
                true[r.platform.names.index("z")] -= FALL_SPEED_M_S * self.dt
            elif r.task is not None and r.task.trajectory is not None:
                odom = r.task.trajectory.sample(t1 - r.task.start)
                true = r.advance_true(odom)
            odom_goal.append(odom)
            true_goal.append(true)

        contacts, reached = self._checker.sweep(true_start, true_goal)
        self._tick += 1
        for c in contacts:
            events.append({
                "type": "collision", "time": t0 + c.fraction * self.dt,
                "robot": c.robot, "link": c.link, "other": c.other, "other_link": c.other_link,
                "position": c.position.tolist(),
            })
        touched = {c.robot for c in contacts} | {c.other for c in contacts}

        for i, r in enumerate(robots):
            f, task = reached[i], r.task
            moved = bool(np.any(true_goal[i] != true_start[i]))
            r.odom = odom_start[i] + (odom_goal[i] - odom_start[i]) * f
            r.true = true_start[i] + (true_goal[i] - true_start[i]) * f
            if r.falling:
                r.falling = r.platform.id not in touched
                continue

            if moved:
                r.new_stance()
            if task is not None and task.mode:
                done = np.clip((t1 - task.scan_start) / (task.end - task.scan_start), 0, 1)
                due = (done - task.scanned) * (task.end - task.scan_start) >= SLAB_S - 1e-9
                if due or (done >= 1 - 1e-9 and done > task.scanned):
                    done = 1.0 if done >= 1 - 1e-9 else float(done)
                    middle = task.scan_start + (task.scanned + done) / 2 * (task.end - task.scan_start)
                    pose = r.mounted(self._mounts[task.sensor], r.true, middle)
                    if task.scanned == 0:
                        events.append({"type": "scan", "time": t1, "robot": r.platform.id, "mode": task.mode,
                                       "pose": r.mounted(self._mounts[task.sensor], r.true, None).tolist()})
                    messages.append(self._sensors[task.sensor].scan_slab(
                        task.mode, task.scanned, done, pose, t1, task.bias))
                    task.scanned = done
            elif task is not None and task.sensor is not None:
                last = min(t1, task.end, t0 + f * self.dt)
                while task.next_capture <= last + 1e-9:
                    u = np.clip((task.next_capture - t0) / self.dt, 0, 1)
                    q = true_start[i] + (true_goal[i] - true_start[i]) * u
                    messages.append(self._capture(r, task.sensor, q, task.next_capture))
                    task.next_capture += self._period(task.sensor)

            self._drain(r, moved, events)
            if moved:
                r.settled_at = t0 + f * self.dt + r.platform.settle_s

            result = None
            if r.dead:
                if task is not None:
                    result = ("aborted", "battery depleted")
            elif moved and r.platform.id in touched:
                result = ("aborted", "contact")
            elif task is not None and t1 >= task.end - 1e-9:
                result = ("done", "")
                if task.target:
                    if reason := self._track(r, task, messages):
                        result = ("aborted", reason)
            if moved and (result or t1 - r.last_proprio >= PROPRIO_PERIOD_S - 1e-9):
                messages.append(self._proprio(r))
            if result:
                if task.command.type == "charge":
                    messages.append(self._proprio(r))
                messages.append(CommandResult(r.platform.id, t1, task.command.type, *result))
                r.task = None
        return messages, events

    def _drain(self, r: Robot, moved: bool, events: list[dict]) -> None:
        battery = r.platform.battery
        if battery is None or r.dead:
            return
        if r.task is not None and r.task.command.type == "charge":
            span = r.task.end - r.task.start
            done = 1.0 if span <= 0 else min((self.time - r.task.start) / span, 1.0)
            level = r.task.charge_from + (r.task.charge_to - r.task.charge_from) * done
            r.energy_wh = level * battery.capacity_wh
            return
        if r.docked:
            return
        r.energy_wh -= (battery.idle_w + (battery.move_w if moved else 0.0)) * self.dt / 3600
        if r.energy_wh <= 0:
            r.energy_wh, r.dead, r.falling = 0.0, True, r.platform.airborne
            events.append({"type": "battery_depleted", "time": self.time, "robot": r.platform.id})

    def _capture(self, r: Robot, sensor: str, q: np.ndarray, timestamp: float):
        return self._sensors[sensor].capture(r.mounted(self._mounts[sensor], q, timestamp), timestamp)

    def _track(self, r: Robot, task: Task, messages: list[Any]) -> str:
        """Measure the target. Returns why not, or "" on success."""
        sensor, now = task.command.params["sensor"], self.time
        owner = self.robots[self._target_owner[task.target]]
        spec, rng = self._trackers[sensor]
        busy = owner.task is not None and owner.task.trajectory is not None
        if busy or owner.falling or now - spec.measure_s < owner.settled_at - 1e-9:
            return "target is moving"
        middle = now - spec.measure_s / 2
        tracker = r.mounted(self._mounts[sensor], r.true, middle)
        target = owner.mounted(self._mounts[task.target], owner.true, middle)
        others = [(o.platform.spheres(o.true), o.platform.sphere_radius)
                  for o in self.robots.values() if o is not owner and o is not r]
        if reason := line_of_sight(spec, self._scene, tracker, target, others):
            return reason
        messages.append(TrackerMeasurement(sensor, now, task.target, measure(spec, tracker, target, rng)))
        return ""

    def _proprio(self, r: Robot) -> ProprioPacket:
        frame = r.base_frame(r.odom)
        delta = np.linalg.inv(r.last_odom_frame) @ frame
        r.last_odom_frame, r.last_proprio = frame, self.time
        return ProprioPacket(r.platform.id, self.time, delta, r.odom.copy(), r.charge)

    def state(self) -> dict[str, dict]:
        """Truth-side snapshot for the viewer log."""
        return {
            i: {"q": r.true.round(5).tolist(), "battery": r.charge, "task": r.task and r.task.command.type}
            for i, r in self.robots.items()
        }
