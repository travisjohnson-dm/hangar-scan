"""Milestone 2 demo: scan, track and move with a real fleet, then bump a wall on purpose.

Scripted, not the autonomous pipeline.   uv run python -m runner.demo <object.stl>
"""

import argparse

from interface.messages import Command, CommandResult, SensorPacket, TrackerMeasurement
from runner.session import Session
from sim.platforms import load_fleet
from sim.scene import ROOT, Scene
from sim.sensors import load_specs
from sim.world import World


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("object_stl")
    parser.add_argument("--out", default=ROOT / "runs" / "demo")
    parser.add_argument("--fleet", default="A")
    args = parser.parse_args()
    world = World(Scene(args.object_stl), load_fleet(args.fleet), load_specs())
    track = {"sensor": "tracker_1_head"}
    rounds = [
        [Command("spot_1", "move_to", {"x": 6.0, "y": -24.0}),
         Command("crane_1", "move_to", {"x": 10.0, "y": -22.0})],
        [Command("spot_1", "capture", {"sensor": "spot_1_tls", "mode": "search"}),
         Command("tracker_1", "track", {**track, "target": "spot_1_refl_1"}),
         Command("crane_1", "move_to", {"z": -6.0})],
        [Command("crane_1", "capture", {"sensor": "crane_1_tls", "mode": "search"})],
        [Command("tracker_1", "track", {**track, "target": "crane_1_refl_1"})],
        [Command("spot_1", "move_to", {"y": -40.0}), Command("crane_1", "move_to", {"x": 50.0})],
        [Command("spot_1", "move_to", {"x": 0.0, "y": -32.0})],
    ]
    with Session(world, args.out) as session:
        for commands in rounds:
            messages = session.run(commands)
            points = sum(len(m.points) for m in messages if isinstance(m, SensorPacket))
            if points:
                print(f"{'':9}  {points:,} scan points")
            for m in messages:
                if isinstance(m, TrackerMeasurement):
                    print(f"{m.timestamp:7.2f} s  {m.target_id} measured")
                if isinstance(m, CommandResult):
                    print(f"{m.timestamp:7.2f} s  {m.robot_id:9} {m.command_type:13} {m.status} {m.reason}")
        print(f"{session.collisions} collision(s), log in {session.run_dir / 'log.jsonl'}")


if __name__ == "__main__":
    main()
