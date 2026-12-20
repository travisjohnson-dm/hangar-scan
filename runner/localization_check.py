"""How far off are the object's points after scan-to-hangar matching?

Places the real scanner at random stations, hands only the noisy scan and a
deliberately wrong starting guess to the pipeline, and compares every object point
with where a perfect scanner at the true pose would have put it. One group of
stations hugs the long flat walls, where position along the wall could be weakly
held. Development tool, not part of a run.

    uv run python -m runner.localization_check <object.stl> [--stations 30]
"""

import argparse

import numpy as np
import open3d as o3d

from interface.messages import Command, CommandResult, SensorPacket, TrackerMeasurement
from pipeline.hangar_map import HangarMap
from pipeline.localize import locate, thin
from pipeline.tracker_check import compare
from sim.platforms import load_fleet, transform
from sim.scene import Scene
from sim.sensors import load_specs
from sim.world import World

STANDOFF_M = 10.0  # planned maximum
POINTS_PER_STATION = 5000
EDGE_M = 0.05  # further off than this along the beam, it struck something else
HANGARS = 5  # different random distortions of the hangar
VARIANTS = {
    "as planned": {},
    "guess off by 1 m, 5 deg": {"guess": (1.0, 5.0)},
    "hangar 5 mm off its model": {"hangar": 0.005},
    "hangar seen only to 15 m": {"reach": 15.0},
}
GROUPS = {"ground": "spot_1", "crane": "crane_1", "by long wall": "spot_1"}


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

    def place(self, group: str):
        """Teleport to a collision-free spot: within standoff of the object, or within
        about 5 m of a long wall with the object at any distance."""
        robot_id, wall = GROUPS[group], group == "by long wall"
        robot = self.world.robots[robot_id]
        while True:
            q = robot.true.copy()
            if robot_id == "spot_1":
                q[:] = self.rng.uniform([-38, -33, -np.pi], [38, 33, np.pi])
                if wall:
                    q[1] = self.rng.choice([-1, 1]) * self.rng.uniform(30.5, 33.2)
            else:
                q[:] = self.rng.uniform([-34, -30, -16], [34, 30, -2])
            mount = robot.platform.mounts[0]
            at = (robot.platform.forward(q)[mount.link] @ mount.offset)[:3, 3]
            if not 1.5 < self.object_distance(at[None])[0] < (np.inf if wall else STANDOFF_M):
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

    def object_points(self, points, pose):
        """Which points hit the object, and where a perfect scanner would put them."""
        beams = points / np.linalg.norm(points, axis=1)[:, None] @ pose[:3, :3].T
        distance, _, geometry = self.scene.cast(np.broadcast_to(pose[:3, 3], beams.shape), beams)
        on = np.flatnonzero(geometry == self.scene.object_id)
        if len(on) > POINTS_PER_STATION:
            on = self.rng.choice(on, POINTS_PER_STATION, replace=False)
        return points[on], pose[:3, 3] + beams[on] * distance[on, None]

    def distort(self, points, pose, sigma, version):
        """As if every flat part of the real hangar sat a few mm from its model."""
        at = points @ pose[:3, :3].T + pose[:3, 3]
        hit = self.hangar_surface.compute_closest_points(o3d.core.Tensor(at.astype(np.float32)))
        normal, foot = hit["primitive_normals"].numpy(), hit["points"].numpy()
        normal *= np.sign(normal[np.arange(len(normal)), np.abs(normal).argmax(1)])[:, None]
        # The same distortion for every station, as in a real building.
        plane = np.round(np.column_stack([normal * 50, np.einsum("ij,ij->i", normal, foot) * 20])).astype(int)
        planes, group = np.unique(plane, axis=0, return_inverse=True)
        shift = np.array([np.random.default_rng(abs(hash((version, *p)))).normal(0, sigma) for p in planes.tolist()])
        shift = shift[group.ravel()]
        on_hangar = np.linalg.norm(at - foot, axis=1) < 0.05
        return (at + normal * (shift * on_hangar)[:, None] - pose[:3, 3]) @ pose[:3, :3]


def spread(x) -> str:
    """median / 95% / worst, in mm"""
    x = np.asarray(x) * 1000
    return f"{np.median(x):7.2f}{np.percentile(x, 95):7.2f}{x.max():7.2f}"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("object_stl")
    parser.add_argument("--stations", type=int, default=20, help="per group")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    stations, hangar = Stations(args.object_stl, args.seed), HangarMap()
    rng = np.random.default_rng(args.seed + 1)
    rows, readings, count, edge, sampled = [], [], 0, 0, 0
    for group in GROUPS:
        for _ in range(args.stations):
            true = stations.place(group)
            points = stations.scan(GROUPS[group])
            seen, ideal = stations.object_points(points, true)
            # Near an outline a slightly deflected beam can miss the object altogether.
            # That is not a placement error, so count those points apart.
            on = np.abs(np.linalg.norm(seen, axis=1) - np.linalg.norm(ideal - true[:3, 3], axis=1)) < EDGE_M
            edge, sampled = edge + np.sum(~on), sampled + len(on)
            seen, ideal = seen[on], ideal[on]
            count += 1
            for name, v in VARIANTS.items():
                metres, degrees = v.get("guess", (0.3, 2.0))
                away, axis = rng.normal(size=3), rng.normal(size=3)
                guess = true @ transform(away / np.linalg.norm(away) * metres)
                turn = axis / np.linalg.norm(axis) * np.radians(degrees)
                guess[:3, :3] = guess[:3, :3] @ o3d.geometry.get_rotation_matrix_from_axis_angle(turn)
                measured = stations.distort(points, true, v["hangar"], count % HANGARS) if "hangar" in v else points
                if "reach" in v:
                    measured = measured[np.linalg.norm(measured, axis=1) < v["reach"]]
                fix = locate(hangar, thin(measured), guess)
                found = fix.sensor_in_world
                # The same measured points placed with the matched and the true pose.
                shift = (seen @ found[:3, :3].T + found[:3, 3]) - (seen @ true[:3, :3].T + true[:3, 3])
                r = np.linalg.norm(seen, axis=1)
                stitched = (seen * (1 - fix.range_offset_m / r)[:, None]) @ found[:3, :3].T + found[:3, 3]
                rows.append(dict(
                    group=group, name=name, fix=fix, hangar=count % HANGARS, range=r, shift=shift, total=stitched - ideal,
                    surface=stations.object_distance(stitched) if len(seen) else np.empty(0),
                    raw=stations.object_distance(seen @ true[:3, :3].T + true[:3, 3]) if len(seen) else np.empty(0),
                    position=found[:3, 3] - true[:3, 3],
                ))
                if name == "as planned":
                    readings += [(count, p, found @ [*m, 1]) for p, m in stations.track(GROUPS[group])]

    def pick(name, group, key):
        chosen = [r for r in rows if r["name"] == name and r["group"] == group and len(r["range"])]
        return np.concatenate([r[key] for r in chosen])

    print(f"{args.stations} stations per group. Object-point offsets in mm: median, 95%, worst point\n")
    print(f"{'':42}{'from matching alone':>21}   {'total, with noise':>21}   {'off the surface':>21}  accepted  worst if accepted")
    for name in VARIANTS:
        for group in GROUPS:
            chosen = [r for r in rows if r["name"] == name and r["group"] == group]
            shift, total = (np.linalg.norm(pick(name, group, k), axis=1) for k in ("shift", "total"))
            used = [np.linalg.norm(r["shift"], axis=1).max() for r in chosen if r["fix"].ok and len(r["shift"])]
            print(f"{name:27}{group:15}{spread(shift)}   {spread(total)}   {spread(pick(name, group, 'surface'))}"
                  f"  {sum(r['fix'].ok for r in chosen):4}/{len(chosen)}  {max(used) * 1000 if used else float('nan'):8.2f}")
    print(f"left out above: {edge} of {sampled} sampled points whose beam slipped past an edge of the object")
    healthy = [r for r in rows if "hangar" not in r["name"] or "off" in r["name"]]
    short = [r for r in rows if "15 m" in r["name"] and r["fix"].fits and len(r["shift"])]
    wrong = [r["fix"].weak_share for r in short if np.median(np.linalg.norm(r["shift"], axis=1)) > 0.01]
    print(f"least support: {min(r['fix'].weak_share for r in healthy):.1%} with a full view; "
          f"at most {max(wrong, default=0):.2%} where a short view was over 10 mm out")

    print("\nRMS offset of object points from matching alone, by direction, mm")
    print(f"{'':42}{'along wall (x)':>15}{'across (y)':>12}{'up (z)':>9}   weakest direction: x/y/z stations, least support")
    for name in VARIANTS:
        for group in GROUPS:
            fixes = [r["fix"] for r in rows if r["name"] == name and r["group"] == group]
            x, y, z = np.sqrt(np.mean(pick(name, group, "shift") ** 2, axis=0)) * 1000
            axes = np.bincount([int(np.abs(f.weak_direction).argmax()) for f in fixes], minlength=3)
            print(f"{name:27}{group:15}{x:15.2f}{y:12.2f}{z:9.2f}   {axes[0]:3}/{axes[1]}/{axes[2]}"
                  f"   {min(f.weak_share for f in fixes):.1%}")

    common, apart = [], []
    for k in range(HANGARS):
        off = [r["position"] for r in rows if r["name"] == "hangar 5 mm off its model" and r["hangar"] == k]
        common.append(np.mean(off, axis=0))
        apart.append(off - common[-1])
    print(f"\n{HANGARS} hangars off their model: stations share a {np.mean(np.linalg.norm(common, axis=1)) * 1000:.1f} mm "
          f"shift on average and disagree by x {{:.1f}}, y {{:.1f}}, z {{:.1f}} mm RMS".format(
              *np.sqrt(np.mean(np.concatenate(apart) ** 2, axis=0)) * 1000))
    near = [r for r in rows if r["name"] == "as planned" and r["group"] != "by long wall"]
    for label, key in (("true poses", "raw"), ("matched poses", "surface")):
        e = np.concatenate([r[key][r["range"] < STANDOFF_M] for r in near])
        print(f"points under {STANDOFF_M:.0f} m, {label:13}: RMS {np.sqrt(np.mean(e**2)) * 1000:.2f} mm off the surface, "
              f"{np.mean(e < 0.003):.2%} within 3 mm")
    if len(readings) >= 4:
        check = compare([r[1] for r in readings], [r[2][:3] for r in readings])
        seen = np.array([r[0] for r in readings])
        print(f"tracker check: {len(np.unique(seen))}/{count} stations visible, disagreement "
              f"{np.median(check.residual_m) * 1000:.2f} median / {check.residual_m.max() * 1000:.2f} mm worst, "
              f"{len(check.suspects(seen))} suspect")


if __name__ == "__main__":
    main()
