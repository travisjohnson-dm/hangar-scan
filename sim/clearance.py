"""TRUTH SIDE. The closest each robot came to the object, the hangar and the other
robots during a run, replayed from the true states in its log.

Uses the same collision spheres as the simulator. States are logged every 0.2 s or
so; between them a robot moves at most a few cm, so the true minimum can be a
little lower than the one found here.

    uv run python -m sim.clearance <object.stl> <run folder>
"""

import argparse
import json
from pathlib import Path

import numpy as np

from sim.collision import CollisionChecker
from sim.platforms import load_fleet
from sim.scene import Scene


def clearance(object_stl, run: str | Path) -> dict:
    run = Path(run)
    report = json.loads((run / "report.json").read_text())
    platforms = load_fleet(report["fleet"])
    scene = Scene(object_stl, hangar_off_m=report.get("hangar_off_mm", 0.0) / 1000)
    checker = CollisionChecker(scene, platforms)
    index = {p.id: i for i, p in enumerate(platforms)}
    q: list = [None] * len(platforms)
    best: dict = {}
    with open(run / "log.jsonl") as f:
        for line in f:
            if '"type": "state"' not in line:
                continue
            state = json.loads(line)
            for rid, s in state["robots"].items():
                if rid in index and s["q"]:
                    q[index[rid]] = np.array(s["q"], float)
            if any(v is None for i, v in enumerate(q) if len(platforms[i].sphere_radius)):
                continue
            cache: dict = {}
            for pair in checker._pairs:
                gap, i, j = checker._measure(pair, q, cache)
                a = platforms[pair.a]
                key = (a.id, pair.other)
                if key not in best or gap < best[key]["gap_m"]:
                    other_link = platforms[pair.b].links[platforms[pair.b].sphere_link[j]] if pair.b is not None else ""
                    best[key] = {"gap_m": float(gap), "t": state["t"], "link": a.links[a.sphere_link[i]],
                                 "other_link": other_link}
    return {f"{r} to {o}": v for (r, o), v in sorted(best.items())}


def main() -> None:
    parser = argparse.ArgumentParser(description="Closest robot clearances in a run")
    parser.add_argument("object_stl")
    parser.add_argument("run")
    args = parser.parse_args()
    for name, v in clearance(args.object_stl, args.run).items():
        print(f"{name:28s} {v['gap_m'] * 1000:8.0f} mm  at {v['t']:7.1f} s  ({v['link']}"
              + (f" / {v['other_link']}" if v["other_link"] else "") + ")")


if __name__ == "__main__":
    main()
