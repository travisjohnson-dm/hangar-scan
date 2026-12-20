"""How accurately does scan-to-hangar matching locate the scanner?

Places the real scanner at random stations around an object, hands only the noisy
scan and a deliberately wrong starting guess to the pipeline, and compares the
answer with the simulator's true pose. Development tool, not part of a run.

    uv run python -m runner.localization_check <object.stl> [--stations 30]
"""

import argparse
import time

import numpy as np
import open3d as o3d

from interface.messages import Command, CommandResult, SensorPacket, TrackerMeasurement
from pipeline.hangar_map import HangarMap
from pipeline.localize import RangeModel, locate, thin
from pipeline.tracker_check import compare
from sim.platforms import load_fleet, transform
from sim.scene import Scene
from sim.sensors import load_specs
from sim.world import World

LEVER_M = 10.0  # planned maximum standoff
VARIANTS = {
    "as planned": {},
    "range offset not solved": {"offset": False},
    "guess off by 1 m, 5 deg": {"guess": (1.0, 5.0)},
    "guess off by 2 m, 15 deg": {"guess": (2.0, 15.0)},
    "hangar 5 mm off its model": {"hangar": 0.005},
}


class Stations:
    """Truth side of the experiment."""

    def __init__(self, stl: str, seed: int):
        self.scene = Scene(stl)
        self.world = World(self.scene, load_fleet("A"), load_specs(), seed=seed)
        self.rng = np.random.default_rng(seed)
        self.object_surface, self.hangar_surface = (self._rays(m) for m in (self.scene.object_mesh, self.scene.hangar_mesh))

    @staticmethod
    def _rays(mesh):
        rays = o3d.t.geometry.RaycastingScene()
        rays.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
        return rays

    def object_distance(self, points):
        return self.object_surface.compute_distance(o3d.core.Tensor(points.astype(np.float32))).numpy()

    def place(self, robot_id: str):
        """Teleport to a collision-free spot 1.5 to 10 m from the object."""
        robot = self.world.robots[robot_id]
        while True:
            q = robot.true.copy()
            if robot_id == "spot_1":
                q[:] = self.rng.uniform([-38, -33, -np.pi], [38, 33, np.pi])
            else:
                q[:] = self.rng.uniform([-34, -30, -16], [34, 30, -2])
            mount = robot.platform.mounts[0]
            at = (robot.platform.forward(q)[mount.link] @ mount.offset)[:3, 3]
            if not 1.5 < self.object_distance(at[None])[0] < LEVER_M:
                continue
            old, robot.true = robot.true, q
            if not self.world._checker.reset([r.true for r in self.world.robots.values()]):
                break
            robot.true = old
        robot.docked = False
        if robot.platform.battery:
            robot.energy_wh = robot.platform.battery.capacity_wh
        robot.new_stance()
        return robot.platform.forward(q)[mount.link] @ robot.stance @ mount.offset

    def scan(self, robot_id: str) -> np.ndarray:
        sensor = self.world.robots[robot_id].platform.mounts[0].id
        self.world.submit(Command(robot_id, "capture", {"sensor": sensor, "mode": "search"}))
        points = []
        while True:
            messages = self.world.step()[0]
            points += [m.points for m in messages if isinstance(m, SensorPacket)]
            if any(isinstance(m, CommandResult) for m in messages):
                return np.concatenate(points).astype(float)

    def track(self, robot_id: str) -> list[tuple[np.ndarray, np.ndarray]]:
        """(tracker reading, reflector position in the scanner frame) where visible."""
        platform = self.world.robots[robot_id].platform
        found = []
        for target in platform.targets:
            self.world.submit(Command("tracker_1", "track", {"sensor": "tracker_1_head", "target": target.id}))
            messages = []
            while not any(isinstance(m, CommandResult) for m in messages):
                messages = self.world.step()[0]
            mounting = (np.linalg.inv(platform.mounts[0].offset) @ target.offset)[:3, 3]
            found += [(m.position, mounting) for m in messages if isinstance(m, TrackerMeasurement)]
        return found

    def distort(self, points, pose, sigma):
        """As if every flat part of the real hangar sat a few mm from its model."""
        at = points @ pose[:3, :3].T + pose[:3, 3]
        hit = self.hangar_surface.compute_closest_points(o3d.core.Tensor(at.astype(np.float32)))
        normal, foot = hit["primitive_normals"].numpy(), hit["points"].numpy()
        normal *= np.sign(normal[np.arange(len(normal)), np.abs(normal).argmax(1)])[:, None]
        # The same distortion for every station, as in a real building.
        plane = np.round(np.column_stack([normal * 50, np.einsum("ij,ij->i", normal, foot) * 20])).astype(int)
        planes, group = np.unique(plane, axis=0, return_inverse=True)
        shift = np.array([np.random.default_rng(abs(hash(tuple(p)))).normal(0, sigma) for p in planes.tolist()])
        shift = shift[group.ravel()]
        on_hangar = np.linalg.norm(at - foot, axis=1) < 0.05
        return (at + normal * (shift * on_hangar)[:, None] - pose[:3, 3]) @ pose[:3, :3]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("object_stl")
    parser.add_argument("--stations", type=int, default=30, help="per robot")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    stations, hangar = Stations(args.object_stl, args.seed), HangarMap()
    rng = np.random.default_rng(args.seed + 1)
    rows = {v: [] for v in VARIANTS}
    clouds = []
    readings = []
    seconds = []
    for robot in ["spot_1"] * args.stations + ["crane_1"] * args.stations:
        true = stations.place(robot)
        points = stations.scan(robot)
        for name, v in VARIANTS.items():
            metres, degrees = v.get("guess", (0.3, 2.0))
            away, axis = rng.normal(size=3), rng.normal(size=3)
            away, axis = away / np.linalg.norm(away), axis / np.linalg.norm(axis)
            guess = true @ transform(away * metres)
            guess[:3, :3] = guess[:3, :3] @ o3d.geometry.get_rotation_matrix_from_axis_angle(axis * np.radians(degrees))
            measured = stations.distort(points, true, v["hangar"]) if "hangar" in v else points
            model = RangeModel() if v.get("offset", True) else RangeModel(offset_sigma_m=0.0)
            start = time.perf_counter()
            fix = locate(hangar, thin(measured), guess, model)
            seconds.append(time.perf_counter() - start)
            error = np.linalg.inv(true) @ fix.sensor_in_world
            turn = np.arccos(np.clip((np.trace(error[:3, :3]) - 1) / 2, -1, 1))
            move = np.linalg.norm(error[:3, 3])
            rows[name].append((robot, move, np.degrees(turn), np.hypot(move, turn * LEVER_M), fix.ok,
                               fix.matched, fix.residual_m, true[:3, :3] @ error[:3, 3]))
            if name == "as planned":
                readings += [(len(clouds), p, fix.sensor_in_world @ [*m, 1]) for p, m in stations.track(robot)]
                r = np.linalg.norm(points, axis=1)
                near = r < LEVER_M
                truly = points[near] @ true[:3, :3].T + true[:3, 3]
                hit = stations.object_distance(truly) < 0.02
                fixed = points[near] * (1 - fix.range_offset_m / r[near])[:, None]
                stitched = fixed @ fix.sensor_in_world[:3, :3].T + fix.sensor_in_world[:3, 3]
                clouds.append((stations.object_distance(truly[hit]), stations.object_distance(stitched[hit])))

    print(f"{args.stations} ground and {args.stations} crane stations, errors as median / 95% / worst\n")
    print(f"{'':27}{'position, mm':>22}{'rotation, deg':>27}{'at 10 m, mm':>22}   accepted  bad but accepted")
    for name, data in rows.items():
        move, turn, reach = (np.array([d[i] for d in data]) for i in (1, 2, 3))
        ok = np.array([d[4] for d in data])
        line = f"{name:27}"
        for x, k, width, digits in ((move, 1000, 7, 2), (turn, 1, 8, 4), (reach, 1000, 7, 2)):
            line += "".join(f"{v * k:{width + 1}.{digits}f}" for v in (np.median(x), np.percentile(x, 95), x.max()))
        print(line + f"   {ok.sum():3}/{len(ok)}  {np.sum(ok & (reach > 0.01)):3}")
    shifts = np.array([d[7] for d in rows["hangar 5 mm off its model"] if d[4]]) * 1000
    print(f"  hangar off its model: common shift {np.linalg.norm(shifts.mean(0)):.2f} mm, disagreement between "
          f"stations {np.sqrt(np.mean(np.sum((shifts - shifts.mean(0)) ** 2, axis=1))):.2f} mm RMS")
    good, bad = ([d for v in rows.values() for d in v if (d[3] > 0.02) == is_bad] for is_bad in (False, True))
    for name, group in (("good", good), ("bad (over 20 mm)", bad)):
        if group:
            m, r = np.array([d[5] for d in group]), np.array([d[6] for d in group]) * 1000
            print(f"  {name}: {len(group)} fixes, matched {m.min():.3f} to {m.max():.3f}, residual {r.min():.2f} to {r.max():.2f} mm")
    for robot in ("spot_1", "crane_1"):
        x = np.array([d[3] for d in rows["as planned"] if d[0] == robot]) * 1000
        print(f"  as planned, {robot}: at 10 m {np.median(x):.2f} / {np.percentile(x, 95):.2f} / {x.max():.2f} mm")
    raw, stitched = (np.concatenate([c[i] for c in clouds]) for i in (0, 1))
    for name, e in (("true poses", raw), ("matched poses", stitched)):
        print(f"object points under 10 m with {name:13}: RMS {np.sqrt(np.mean(e**2)) * 1000:.2f} mm, "
              f"{np.mean(e < 0.003):.1%} within 3 mm ({len(e):,} points)")
    if len(readings) >= 4:
        check = compare([r[1] for r in readings], [r[2][:3] for r in readings])
        seen = np.array([r[0] for r in readings])
        print(f"tracker check: {len(np.unique(seen))}/{2 * args.stations} stations visible, disagreement "
              f"{np.median(check.residual_m) * 1000:.2f} median / {check.residual_m.max() * 1000:.2f} mm worst, "
              f"{len(check.suspects(seen))} suspect")
    print(f"matching time {np.median(seconds):.1f} s median")


if __name__ == "__main__":
    main()
