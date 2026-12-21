"""Runs the whole job: find the object, map it, choose stations, scan, stitch.

`update` is called with whatever the robots reported and returns their next commands.
Nothing here knows the object, its size or where it stands beforehand.
"""

import logging
import os
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from interface.messages import Command, CommandResult, ProprioPacket, SensorPacket, TrackerMeasurement
from pipeline import merge as merging
from pipeline.hangar_map import HangarMap
from pipeline.hardware import RobotModel, load_robots
from pipeline.localize import Fix, locate
from pipeline.localize import thin as thin_for_matching
from pipeline.navigate import CraneMap, GroundMap, _cell
from pipeline.refine import Patch, Refinement, make_patch, refine
from pipeline.surface import SurfaceMap, normals_towards, thin
from pipeline.tracker_check import compare

log = logging.getLogger(__name__)

KEEP_RANGE_M = 13.0
KEEP_COS = np.cos(np.radians(72))
OFF_HANGAR_M = 0.03  # for the object map
OFF_HANGAR_FINAL_M = 0.008  # for the output, if next to a part further off
NEXT_TO_M = 0.15
NEAR_HANGAR_M = 0.15  # an edge this close to the floor is where the object stands on it
LEG_M = 15.0  # furthest a ground robot goes on odometry alone
MIN_GAIN = 0.0025  # stop when no station would add this share of the known surface
LOW_BATTERY = 0.2
WAIT_S = 5.0
WORKERS = min(8, os.cpu_count() or 1)


@dataclass
class Station:
    number: int
    robot: RobotModel
    mode: str
    started: float
    guess: np.ndarray
    raw: Path | None = None
    sample: list = field(default_factory=list)
    expected: tuple | None = None
    fix: Fix | None = None
    stored: Path | None = None
    patch: Patch | None = None
    points: int = 0


@dataclass
class RobotState:
    model: RobotModel
    joints: dict[str, float]  # last reported
    pose: dict[str, float]  # where it is in the hangar, estimated at the last fix
    pose_joints: dict[str, float]  # joints at that moment
    tasks: deque = field(default_factory=deque)
    busy: str = ""
    station: Station | None = None
    target: tuple | None = None  # (viewpoint, mode) being worked on
    battery: float = 1.0
    scale: float = 1.0  # real distance per odometer distance
    located: bool = False
    surveyed: bool = False
    done_at: int = -1  # map version at which it found nothing to do
    wait_until: float = 0.0
    unreachable: list = field(default_factory=list)  # goals that had no route on the current map
    failures: int = 0
    path: np.ndarray | None = None  # where a ground robot is walking now


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Mission:
    def __init__(self, fleet: str, work_dir: Path, coarsen: float = 1.0):
        self.work = Path(work_dir)
        self.work.mkdir(parents=True, exist_ok=True)
        self.detail = 0.003 * coarsen
        self.hangar = HangarMap()
        models = load_robots(fleet, coarsen)
        self.robots = {m.id: RobotState(m, dict(m.home), dict(m.home), dict(m.home)) for m in models if m.kind != "tracker"}
        self.trackers = {m.id: m for m in models if m.kind == "tracker"}
        self.tracker_busy: dict[str, tuple | None] = {i: None for i in self.trackers}
        self.tracker_queue: deque = deque()
        self.readings: list[tuple[int, str, np.ndarray]] = []
        self.surface = SurfaceMap(self.detail)
        samples = self.hangar.samples(0.1)
        ground = [m for m in models if m.kind == "ground"]
        crane = [m for m in models if m.kind == "crane"]
        self.ground = GroundMap(samples, ground[0]) if ground else None
        self.crane = CraneMap(self.hangar.distance, crane[0]) if crane else None
        self.stations: list[Station] = []
        self.version = 0
        self.contacts = 0
        self.finished = False
        self.pool = ThreadPoolExecutor(WORKERS)
        self.poses: dict[int, tuple[np.ndarray, np.ndarray]] = {}  # station: matched, refined
        self.registration: dict = {}  # inputs of the last refinement, for inspection
        self.last_scan_s = 0.0
        self.reveal: list[tuple[int, np.ndarray]] = []  # thinned points each station was first to see, for playback
        self._live: dict = {"size": 0.0, "known": np.empty(0, np.int64), "out": [], "done": set()}  # the same, during the run

    # --- message handling -------------------------------------------------

    def update(self, time: float, messages: list) -> list[Command]:
        for m in messages:
            if isinstance(m, SensorPacket):
                self._collect(m)
            elif isinstance(m, ProprioPacket):
                r = self.robots.get(m.robot_id)
                if r is not None:
                    r.joints = dict(zip(r.joints, m.joint_states.tolist()))
                    r.battery = 1.0 if m.battery is None else m.battery
            elif isinstance(m, TrackerMeasurement):
                self.readings.append((self._tracked(m.sensor_id)[0], m.target_id, m.position))
            elif isinstance(m, CommandResult):
                self._result(m, time)
        commands = self._use_trackers()
        for r in self.robots.values():
            if not r.busy and time >= r.wait_until:
                if command := self._next(r, time):
                    r.busy = command.type
                    commands.append(command)
        idle = all(not r.busy and not r.tasks and r.done_at == self.version for r in self.robots.values())
        self.finished = idle and not self.tracker_queue and not any(self.tracker_busy.values())
        return commands

    def _result(self, m: CommandResult, time: float) -> None:
        if m.robot_id in self.tracker_busy:
            self.tracker_busy[m.robot_id] = None
            return
        r = self.robots[m.robot_id]
        r.busy = ""
        if r.path is not None:  # its way is free again for the others
            r.path = None
            for other in self.robots.values():
                other.unreachable.clear()
                if other.done_at == self.version:
                    other.done_at = -1
        if m.status == "done":
            if m.command_type == "capture":
                self._finish_scan(r, time)
            return
        log.warning("%.0f s %s: %s %s, %s", time, m.robot_id, m.command_type, m.status, m.reason)
        r.station, r.target = None, None
        r.tasks.clear()
        r.failures += 1
        if m.reason == "contact":
            self.contacts += 1
        if m.command_type == "charge":  # not quite on the dock: look again and retry
            r.tasks.extend([("scan", "search"), ("dock",), ("charge",)])
        elif m.command_type != "capture" and r.failures < 20:
            r.tasks.append(("scan", "search"))

    # --- trackers ---------------------------------------------------------

    def _tracked(self, sensor_id):
        return next(v for k, v in self.tracker_busy.items() if v and sensor_id.startswith(k))

    def _use_trackers(self) -> list[Command]:
        commands = []
        for i, model in self.trackers.items():
            while self.tracker_busy[i] is None and self.tracker_queue:
                number, robot_id, target = self.tracker_queue.popleft()
                station = self.robots[robot_id].station
                if station is None or station.number != number:
                    continue  # the robot has moved on
                self.tracker_busy[i] = (number, target)
                commands.append(Command(i, "track", {"sensor": model.scanner, "target": target}))
        return commands

    def check_with_tracker(self):
        """Compare hangar-matched poses with the tracker. Never changes a pose."""
        by_number = {s.number: s for s in self.stations}
        rows = []
        for number, target, position in self.readings:
            s = by_number.get(number)
            if s is not None and s.fix is not None and s.fix.ok:
                link = s.fix.sensor_in_world @ np.linalg.inv(s.robot.scanner_offset)
                rows.append((number, position, (link @ [*s.robot.reflectors[target], 1])[:3]))
        if len(rows) < 4:
            return None
        return np.array([r[0] for r in rows]), compare([r[1] for r in rows], [r[2] for r in rows])

    # --- where a robot is -------------------------------------------------

    def _where(self, r: RobotState) -> dict[str, float]:
        """Dead reckoning since the last fix."""
        moved = {k: r.joints[k] - r.pose_joints[k] for k in r.joints}
        if r.model.kind == "crane":
            return {k: r.pose[k] + moved[k] for k in moved}
        turn = r.pose["yaw"] - r.pose_joints["yaw"]
        c, s = np.cos(turn), np.sin(turn)
        return {
            "x": r.pose["x"] + (c * moved["x"] - s * moved["y"]) * r.scale,
            "y": r.pose["y"] + (s * moved["x"] + c * moved["y"]) * r.scale,
            "yaw": r.pose["yaw"] + moved["yaw"],
        }

    def _to_joints(self, r: RobotState, xy) -> dict[str, float]:
        """Ground robot: odometry-frame target for a hangar position."""
        turn = r.pose_joints["yaw"] - r.pose["yaw"]
        c, s = np.cos(turn), np.sin(turn)
        dx, dy = (xy[0] - r.pose["x"]) / r.scale, (xy[1] - r.pose["y"]) / r.scale
        return {"x": r.pose_joints["x"] + c * dx - s * dy, "y": r.pose_joints["y"] + s * dx + c * dy}

    def _scanner_pose(self, r: RobotState) -> np.ndarray:
        at, link = self._where(r), np.eye(4)
        link[:3, 3] = at["x"], at["y"], at.get("z", 0.0)
        if "yaw" in at:
            c, s = np.cos(at["yaw"]), np.sin(at["yaw"])
            link[:2, :2] = [[c, -s], [s, c]]
        return r.model.base @ link @ r.model.scanner_offset

    def _accept(self, r: RobotState, fix: Fix) -> None:
        link = np.linalg.inv(r.model.base) @ fix.sensor_in_world @ np.linalg.inv(r.model.scanner_offset)
        new = {"x": link[0, 3], "y": link[1, 3]}
        if r.model.kind == "crane":
            new["z"] = link[2, 3]
        else:
            new["yaw"] = float(np.arctan2(link[1, 0], link[0, 0]))
            driven = np.hypot(r.joints["x"] - r.pose_joints["x"], r.joints["y"] - r.pose_joints["y"])
            if driven > 4 and r.located:
                ratio = np.hypot(new["x"] - r.pose["x"], new["y"] - r.pose["y"]) / driven
                if abs(ratio - 1) < 0.1:
                    r.scale += 0.5 * (ratio - r.scale)
        r.pose, r.pose_joints, r.located = new, dict(r.joints), True

    # --- scanning ---------------------------------------------------------

    def _begin_scan(self, r: RobotState, mode: str, time: float) -> Command:
        s = Station(len(self.stations), r.model, mode, time, self._scanner_pose(r))
        self.stations.append(s)
        if mode != "search":
            s.raw = self.work / f"raw_{s.number}.bin"
            s.raw.write_bytes(b"")
            s.expected = (self.surface.key.copy(), self.surface.predict(s.guess[:3, 3], r.model.modes[mode].spacing_rad))
            self.tracker_queue.extend((s.number, r.model.id, t) for t in r.model.reflectors)
        r.station = s
        return Command(r.model.id, "capture", {"sensor": r.model.scanner, "mode": mode})

    def _collect(self, m: SensorPacket) -> None:
        s = next(r.station for r in self.robots.values() if r.model.scanner == m.sensor_id)
        if s.mode == "search":
            s.sample.append(m.points)
            return
        s.sample.append(m.points[:: 40 if len(m.points) > 100_000 else 2])
        near = np.einsum("ij,ij->i", m.points, m.points) < KEEP_RANGE_M**2
        with open(s.raw, "ab") as f:
            f.write(m.points[near].astype("<f4").tobytes())

    def _finish_scan(self, r: RobotState, time: float) -> None:
        s, r.station = r.station, None
        r.target = None
        points = np.concatenate(s.sample).astype(float)
        s.sample = []
        s.fix = fix = locate(self.hangar, thin_for_matching(points), s.guess)
        if not fix.ok:
            log.warning("%.0f s %s: scan %d not located (%.0f%% matched, weakest support %.1f%%)",
                        time, r.model.id, s.number, 100 * fix.matched, 100 * fix.weak_share)
            r.failures += 1
            if s.raw is not None:
                s.raw.unlink()
            return
        r.failures = 0
        self._accept(r, fix)
        viewer = fix.sensor_in_world[:3, 3]
        place = lambda p: self._place(p, fix)
        world = place(points)
        off = self.hangar.distance(world) > OFF_HANGAR_M
        spacing = None
        if s.mode != "search":
            spacing = r.model.modes[s.mode].spacing_rad
            self._store(s, fix)
            self.last_scan_s = time
        mapped = world[off & (np.linalg.norm(points, axis=1) < (40 if s.mode == "search" else KEEP_RANGE_M))]
        self.surface.observe(mapped, viewer, spacing, s.expected, lambda p: self.hangar.distance(p) > NEAR_HANGAR_M)
        s.expected = None
        coarse = world[thin(world, 0.08)]
        if self.ground:
            self.ground.observe(coarse, viewer, r.model.kind == "ground")
        if self.crane:
            self.crane.observe(coarse, r.model.kind == "crane")
        self.version += 1
        for other in self.robots.values():  # the map changed, so they may be reachable now
            other.unreachable.clear()
        log.info("%.0f s %s: %s scan %d at (%.1f, %.1f, %.1f), %.1fM points kept, %.1f%% of known surface done",
                 time, r.model.id, s.mode, s.number, *viewer, s.points / 1e6, 100 * self.progress())

    @staticmethod
    def _place(points, fix):
        distance = np.linalg.norm(points, axis=1)
        corrected = points * (1 - fix.range_offset_m / distance)[:, None]
        return corrected @ fix.sensor_in_world[:3, :3].T + fix.sensor_in_world[:3, 3]

    def _clear_of_hangar(self, points, fix: Fix) -> cKDTree:
        """Parts of the object well away from the hangar: in this scan and in the map."""
        found = self.surface.centre[~self.surface.guess]
        if len(points):
            world = self._place(points, fix)
            world = world[self.hangar.distance(world) > OFF_HANGAR_M]
            found = np.concatenate([found, world[thin(world, 0.05)]])
        return cKDTree(found)

    def _on_object(self, points, fix: Fix, clear: cKDTree) -> np.ndarray:
        """A wall built a centimetre off its model is not the object, so points that
        close to the hangar count only next to a part that is well clear of it."""
        world = self._place(points, fix)
        distance = self.hangar.distance(world)
        on = distance > OFF_HANGAR_M
        near = np.flatnonzero(~on & (distance > OFF_HANGAR_FINAL_M))
        if len(near) and clear.n:
            on[near] = np.isfinite(clear.query(world[near], distance_upper_bound=NEXT_TO_M, workers=-1)[0])
        return on

    def _store(self, s: Station, fix: Fix) -> None:
        """Keep the object's points, in the sensor frame, with their expected error."""
        s.stored = self.work / f"station_{s.number}.bin"
        raw = np.memmap(s.raw, "<f4", "r") if s.raw.stat().st_size else np.empty(0, np.float32)
        raw = raw.reshape(-1, 3)
        # Surface direction in 10 cm cells, to judge each point's incidence angle.
        some = np.asarray(raw[:: max(1, len(raw) // 4_000_000)], float)
        clear = self._clear_of_hangar(some, fix)
        some = some[self._on_object(some, fix, clear)] if len(some) else some
        size, patches = 0.1, []
        if len(some):
            some = some[thin(some, size / 3)]
            normal, _ = normals_towards(some, np.zeros(3))
            key = self._cells(some, size)
            key, first = np.unique(key, return_index=True)
            normal = normal[first]
        with open(s.stored, "wb") as f:
            for start in range(0, len(raw) if len(some) else 0, merging.CHUNK):
                part = np.asarray(raw[start : start + merging.CHUNK])
                part = part[self._on_object(part.astype(float), fix, clear)]
                distance = np.linalg.norm(part, axis=1)
                at = np.searchsorted(key, cell := self._cells(part, size)).clip(0, len(key) - 1)
                cos = np.minimum(np.abs(np.einsum("ij,ij->i", normal[at], part)) / distance, 1.0)
                cos[key[at] != cell] = 0.5  # sparse spot with no direction: neither good nor bad
                good = cos > KEEP_COS
                part, distance, cos = part[good], distance[good], cos[good]
                # Range noise along the beam plus beam-angle error seen across the surface.
                error = np.hypot(0.00015 + 0.000005 * distance, 4.8e-5 * distance * np.sqrt(1 - cos**2)) / cos
                out = np.empty(len(part), merging.STORED)
                out["xyz"], out["error"] = part, np.clip(error / 1e-5, 0, 255)
                f.write(out.tobytes())
                s.points += len(out)
                flat = part[cos > 0.4]
                flat = flat[:: max(1, int(len(flat) // 1_000_000))].astype(float)
                patches.append(flat * (1 - fix.range_offset_m / np.linalg.norm(flat, axis=1))[:, None])
        del raw
        s.raw.unlink()
        s.patch = make_patch(np.concatenate(patches)) if patches else Patch(np.empty((0, 3)), np.empty((0, 3)))

    @staticmethod
    def _cells(points, size):
        c = np.floor(points / size).astype(np.int64) + (1 << 20)
        return (c[:, 0] << 42) | (c[:, 1] << 21) | c[:, 2]

    def progress(self) -> float:
        """Share of the surface found so far that is scanned to the wanted detail."""
        known = ~self.surface.guess
        return float(1 - self.surface.missing[known].mean()) if known.any() else 0.0

    # --- deciding what to do ----------------------------------------------

    def _next(self, r: RobotState, time: float) -> Command | None:
        if not r.tasks:
            self._decide(r, time)
        while r.tasks:
            task = r.tasks.popleft()
            if task[0] == "scan":
                return self._begin_scan(r, task[1], time)
            if task[0] == "charge":
                return Command(r.model.id, "charge", {"to": 1.0})
            if task[0] == "dock":
                home = r.model.home
                here = self._where(r)
                r.path = np.array([[here["x"], here["y"]], [home["x"], home["y"]]])
                return Command(r.model.id, "move_to", self._to_joints(r, (home["x"], home["y"])))
            if task[0] == "go":
                command = self._go_crane(r, task[1]) if r.model.kind == "crane" else self._go_ground(r, task[1])
                if command is None:
                    log.info("%.0f s %s: no way to (%.1f, %.1f), choosing again", time, r.model.id, *task[1][:2])
                    r.tasks.clear()
                    r.target = None
                    r.unreachable.append(np.asarray(task[1][:2], float))
                    r.wait_until = time + WAIT_S
                    return None
                if command.params["waypoints"]:
                    return command
        return None

    def _go_ground(self, r: RobotState, goal) -> Command | None:
        here = self._where(r)
        start = np.array([here["x"], here["y"]])
        _, route = self.ground.routes(start, self._other_ground(r))
        path = route(goal)
        if path is None:
            return None
        steps = np.linalg.norm(np.diff(path, axis=0), axis=1)
        if steps.sum() > LEG_M + 3:  # stop on the way and look around
            total = np.cumsum(steps)
            k = int(np.searchsorted(total, LEG_M))
            before = total[k] - steps[k]
            stop = path[k] + (path[k + 1] - path[k]) * (LEG_M - before) / steps[k]
            path = np.vstack([path[: k + 1], stop])
            r.tasks.extendleft([("go", goal), ("scan", "search")])
        if len(path) > 1:
            r.path = path
        return Command(r.model.id, "follow_path", {"waypoints": [self._to_joints(r, p) for p in path[1:]]})

    def _other_ground(self, r: RobotState) -> list:
        spots = []
        for o in self.robots.values():
            if o is not r and o.model.kind == "ground":
                at = self._where(o)
                spots.append(np.array([at["x"], at["y"]]))
                if o.target is not None:
                    spots.append(o.target[0][:2])
                if o.path is not None:  # the whole way it is walking
                    for a, b in zip(o.path[:-1], o.path[1:]):
                        spots.extend(np.linspace(a, b, int(np.linalg.norm(b - a) / 0.5) + 2))
        return spots

    def _go_crane(self, r: RobotState, goal) -> Command | None:
        here, base = self._where(r), r.model.base[:3, 3]
        a, b = np.array([here["x"], here["y"]]) + base[:2], np.asarray(goal[:2], float)
        found = self.crane.route(a, b)
        if found is None:
            return None
        corners, need = found
        if np.linalg.norm(b - a) < 0.05:
            need = 0.0
        over = max(need, here["z"] + base[2], goal[2])
        # From above travel height (the parked position) come down first.
        over = min(over, self.crane.travel)
        shift = {k: r.pose_joints[k] - r.pose[k] for k in "xyz"}
        lift = {"z": over - base[2] + shift["z"]}
        across = [{"x": c[0] - base[0] + shift["x"], "y": c[1] - base[1] + shift["y"]} for c in corners[1:]]
        lower = {"z": goal[2] - base[2] + shift["z"]}
        limits = r.model.limits
        for step in (lift, *across, lower):
            for k in step:
                step[k] = float(np.clip(step[k], *limits[k]))
        return Command(r.model.id, "follow_path", {"waypoints": [lift, *across, lower]})

    def _decide(self, r: RobotState, time: float) -> None:
        if not r.located:
            if r.failures < 5:
                r.tasks.append(("scan", "search"))
            else:
                r.done_at = self.version
            return
        if r.failures >= 20:
            r.done_at = self.version
            return
        if r.model.has_battery and r.battery < LOW_BATTERY:
            home = r.model.home
            r.tasks.extend([("go", (home["x"], home["y"])), ("scan", "search"), ("dock",), ("charge",), ("scan", "search")])
            return
        if r.model.kind == "crane" and not r.surveyed:
            r.surveyed = True
            self._survey(r)
            if r.tasks:
                return
        if r.done_at == self.version or len(self.surface.key) == 0:
            r.done_at = self.version
            return
        choice = self._choose(r)
        if choice is None:
            r.done_at = self.version
            return
        viewpoint, goal, mode = choice
        r.target = (viewpoint, mode)
        r.tasks.extend([("go", goal), ("scan", mode)])

    def _survey(self, r: RobotState) -> None:
        """Quick looks from above along the object, to learn its upper side."""
        if len(self.surface.key) == 0:
            return
        low, high = np.percentile(self.surface.centre[:, :2], [1, 99], axis=0)
        middle, span = (low + high) / 2, high - low
        axis = int(np.argmax(span))
        count = int(np.clip(np.ceil(span[axis] / 25), 1, 3))
        for f in (np.arange(count) + 0.5) / count:
            at = middle.copy()
            at[axis] = low[axis] + f * span[axis]
            at = np.clip(at, [r.model.limits[k][0] for k in "xy"], [r.model.limits[k][1] for k in "xy"])
            r.tasks.extend([("go", (at[0], at[1], self.crane.travel)), ("scan", "search")])

    def _candidates(self, r: RobotState):
        """Viewpoints, robot goals and travel times."""
        here = self._where(r)
        if r.model.kind == "ground":
            start = np.array([here["x"], here["y"]])
            distance, _ = self.ground.routes(start, self._other_ground(r))
            distance = np.where(self.ground.free(self._other_ground(r)), distance, np.inf)
            i, j = np.nonzero(np.isfinite(distance[2::4, 2::4]))
            i, j = 2 + 4 * i, 2 + 4 * j
            goal = np.stack([-40 + (i + 0.5) * 0.2, -36 + (j + 0.5) * 0.2], axis=1)
            height = r.model.scanner_offset[2, 3]
            view = np.column_stack([goal, np.full(len(goal), height)])
            travel = distance[i, j]
            time = travel / r.model.speed["x"] + 2 + 35 * np.floor(travel / (LEG_M + 3))
            return view, goal, time
        base = r.model.base[:3, 3]
        (x0, x1), (y0, y1), (z0, _) = (r.model.limits[a] for a in "xyz")
        level = self.crane.floor_level()
        x, y = (g.ravel() for g in np.meshgrid(np.arange(x0 + 0.5, x1, 1.5), np.arange(y0 + 0.5, y1, 1.5)))
        low = np.maximum(level[_cell(np.column_stack([x, y]))], base[2] + z0)
        goals = np.concatenate([
            np.column_stack([x, y, low + up])[low + up <= self.crane.travel + 1e-6] for up in (0.01, 1.5, 3, 5, 7, 10, 13)
        ])
        offset = r.model.scanner_offset[:3, 3]
        goals = goals[self.hangar.distance(goals + offset) > r.model.radius + 0.4]
        dx, dy = np.abs(goals[:, 0] - here["x"] - base[0]), np.abs(goals[:, 1] - here["y"] - base[1])
        need = max(here["z"] + base[2], float(np.median(low)))
        dz = np.abs(need - goals[:, 2]) + 3
        speed = r.model.speed
        time = np.maximum(dx / speed["x"], dy / speed["y"]) + dz / speed["z"] + 8
        return goals + offset, goals, time

    def _choose(self, r: RobotState):
        """The station and scan mode that add the most surface per second."""
        view, goal, travel = self._candidates(r)
        for bad in r.unreachable:
            keep = np.linalg.norm(goal[:, :2] - bad, axis=1) > 1.0
            view, goal, travel = view[keep], goal[keep], travel[keep]
        if len(view) == 0:
            return None
        wanted = self.surface.wanted.copy()
        for o in self.robots.values():  # assume others finish what they are doing
            if o is not r and o.target is not None:
                wanted *= 1 - self.surface.predict(o.target[0], o.model.modes[o.target[1]].spacing_rad)
        least = MIN_GAIN * self.surface.known / self.surface.trust
        options = []
        for name, mode in r.model.modes.items():
            if name != "search":
                bound = self.surface.upper_gain(view, mode.spacing_rad, wanted)
                seconds = travel + r.model.settle_s + mode.duration_s
                options += [(bound[i] / seconds[i], i, name, seconds[i]) for i in np.flatnonzero(bound > least)]
        options.sort(key=lambda o: -o[0])
        # Neighbouring options score alike, so check the most promising ones and a spread
        # of the rest, a batch at a time, until no bound can beat the best found.
        if len(options) > 300:
            rest = np.random.default_rng(self.version).choice(np.arange(100, len(options)), 200, replace=False)
            options = options[:100] + [options[k] for k in sorted(rest)]
        best, pick = 0.0, None
        gain = lambda o: self.surface.predict(view[o[1]], r.model.modes[o[2]].spacing_rad) @ wanted
        for start in range(0, len(options), 2 * WORKERS):
            batch = options[start : start + 2 * WORKERS]
            if batch[0][0] <= best:
                break
            for o, g in zip(batch, self.pool.map(gain, batch)):
                if g > least and g / o[3] > best:
                    best, pick = g / o[3], (view[o[1]], goal[o[1]], o[2])
        return pick

    # --- the result -------------------------------------------------------

    def build_cloud(self, output: Path, cell_m: float, keep: bool = False) -> tuple[int, Refinement | None]:
        """Refine the poses on the object, then stitch everything into one file."""
        used = [s for s in self.stations if s.stored is not None and s.points]
        if not used:
            return merging.merge([], output, cell_m, self.work), None
        sigmas = [(max(1e-4, 2 * np.sqrt(np.trace(s.fix.covariance[3:, 3:])), s.fix.map_error_m),
                   max(1e-5, 2 * np.sqrt(np.trace(s.fix.covariance[:3, :3])), s.fix.map_error_m / 10)) for s in used]
        self.registration = {"numbers": [s.number for s in used], "patches": [s.patch for s in used], "sigmas": sigmas}
        result = refine([s.fix.sensor_in_world for s in used], [s.patch for s in used], sigmas)
        self.poses = {s.number: (s.fix.sensor_in_world, p) for s, p in zip(used, result.poses)}
        tags = {i: k + 1 for k, i in enumerate(self.robots)}
        placed = [merging.Placed(s.stored, p, s.fix.range_offset_m, tags[s.robot.id]) for s, p in zip(used, result.poses)]
        count = merging.merge(placed, output, cell_m, self.work)
        self.reveal = self._reveal(used, placed)
        for s in used if not keep else []:
            s.stored.unlink()
        return count, result

    def live_reveal(self) -> list[tuple[int, np.ndarray]]:
        """Like the final reveal, for watching a run as it happens: each stored station's
        points placed with its own hangar match, adding only stations not shown yet.
        Point spacing is set from the surface known so far and only grows, and then
        everything is placed again, so a large object never gets too many points."""
        live = self._live
        area = self.surface.known * (self.surface.cell or 0.0) ** 2
        size = float(np.clip(np.sqrt(area / 1e6), 0.002, 0.05))
        if size > 1.5 * live["size"]:
            live.update(size=size, known=np.empty(0, np.int64), out=[], done=set())
        for s in self.stations:
            if s.stored is None or not s.points or s.number in live["done"] or not s.stored.exists():
                continue
            rows = np.memmap(s.stored, merging.STORED, "r")
            local = np.asarray(rows["xyz"][:: max(1, len(rows) // 1_000_000)], float)
            local *= (1 - s.fix.range_offset_m / np.maximum(np.linalg.norm(local, axis=1), 1e-9))[:, None]
            pose = s.fix.sensor_in_world
            world = local @ pose[:3, :3].T + pose[:3, 3]
            key, first = np.unique(self._cells(world, live["size"]), return_index=True)
            new = ~np.isin(key, live["known"])
            live["known"] = np.concatenate([live["known"], key[new]])
            live["out"].append((s.number, world[first[new]].astype(np.float32)))
            live["done"].add(s.number)
        return list(live["out"])

    def _reveal(self, used: list[Station], placed: list) -> list[tuple[int, np.ndarray]]:
        """About a million measured points, each given to the first station that saw its spot."""
        area = self.surface.known * (self.surface.cell or 0.0) ** 2
        size = float(np.clip(np.sqrt(area / 1e6), 0.002, 0.05))
        out, known = [], np.empty(0, np.int64)
        for s, p in zip(used, placed):
            rows = np.memmap(s.stored, merging.STORED, "r")
            local = np.asarray(rows["xyz"][:: max(1, len(rows) // 4_000_000)], float)
            local *= (1 - p.range_offset_m / np.linalg.norm(local, axis=1))[:, None]
            world = local @ p.pose[:3, :3].T + p.pose[:3, 3]
            key, first = np.unique(self._cells(world, size), return_index=True)
            new = ~np.isin(key, known)
            known = np.concatenate([known, key[new]])
            out.append((s.number, world[first[new]].astype(np.float32)))
        return out
