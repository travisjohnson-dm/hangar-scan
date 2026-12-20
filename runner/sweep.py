"""Runs fleets A, B and C on several objects, one after another, and tabulates them.

    uv run python -m runner.sweep <aircraft.stl> [--out runs/sweep] [--draft N]

Finished runs are kept and skipped, so it can be stopped and restarted.
"""

import argparse
import json
import subprocess
import sys
from pathlib import Path

import yaml

from runner import test_objects
from sim.platforms import load_fleet, sensor_count
from sim.scene import ROOT


def hardware_cost(fleet: str) -> int:
    config = yaml.safe_load((ROOT / "config" / "platforms.yaml").read_text())
    return sum(config["prices_usd"][kind] * n for kind, n in config["fleets"][fleet].items())


def table(out: Path, names: list[str], fleets: list[str]) -> list[dict]:
    rows = []
    for name in names:
        for fleet in fleets:
            path = out / f"{name}_{fleet}" / "report.json"
            if not path.exists():
                continue
            r = json.loads(path.read_text())
            rows.append({"object": name, "fleet": fleet, "sensors": sensor_count(load_fleet(fleet)),
                         "cost_usd": hardware_cost(fleet), "scan_min": round(r["scan_time_s"] / 60, 1),
                         "coverage_3mm": r["score"]["coverage_3mm"], "coverage_100mm": r["score"]["coverage_100mm"],
                         "rms_mm": round(1000 * r["score"]["rms_m"], 3), "collisions": r["collisions"],
                         "draft": r["draft"]})
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("aircraft")
    parser.add_argument("--out", type=Path, default=ROOT / "runs" / "sweep")
    parser.add_argument("--fleets", default="ABC")
    parser.add_argument("--draft", type=float, default=1.0)
    args = parser.parse_args()
    objects = {**test_objects.write(args.out / "objects"), "aircraft": Path(args.aircraft)}
    for name, stl in objects.items():
        for fleet in args.fleets:
            out = args.out / f"{name}_{fleet}"
            if not (out / "report.json").exists():
                code = subprocess.run([sys.executable, "-m", "runner.run", str(stl), "--fleet", fleet,
                                       "--out", str(out), "--draft", str(args.draft)], cwd=ROOT).returncode
                print(f"== {name} {fleet}: exit {code}", flush=True)
            rows = table(args.out, list(objects), list(args.fleets))
            (args.out / "comparison.json").write_text(json.dumps(rows, indent=2))
    for r in rows:
        print(r)


if __name__ == "__main__":
    main()
