"""Milestone 2 demo: every platform moves, one drone is deliberately flown into a wall.

Scripted, not the autonomous pipeline.   uv run python -m runner.demo <object.stl>
"""

import argparse

from interface.messages import Command, CommandResult
from runner.session import Session
from sim.platforms import load_platforms
from sim.scene import ROOT, Scene
from sim.sensors import load_specs
from sim.world import World


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("object_stl")
    parser.add_argument("--out", default=ROOT / "runs" / "demo")
    args = parser.parse_args()
    world = World(Scene(args.object_stl), load_platforms(), load_specs())
    rounds = [
        [
            Command("crane", "move_to", {"x": 5.0, "y": 2.0}),
            Command("ground", "move_to", {"x": -25.0, "y": -30.0, "yaw": 0.0}),
            Command("drone", "follow_path", {"waypoints": [{"z": 2.0}, {"x": -20.0}, {"yaw": 1.5}]}),
            Command("rail_arm", "joint_target", {"q": [4.0, 0.3, -0.8, 0.9, 0.0, 0.4, 0.0]}),
        ],
        [Command("crane", "capture", {"sensor": "crane_cam"})],
        [Command("drone", "move_to", {"y": 60.0}), Command("crane", "move_to", {"x": 50.0})],
        [Command("drone", "move_to", {"y": 30.0})],
    ]
    with Session(world, args.out) as session:
        for commands in rounds:
            for m in session.run(commands):
                if isinstance(m, CommandResult):
                    print(f"{m.timestamp:7.2f} s  {m.robot_id:9} {m.command_type:13} {m.status} {m.reason}")
        print(f"{session.collisions} collision(s), log in {session.run_dir / 'log.jsonl'}")


if __name__ == "__main__":
    main()
