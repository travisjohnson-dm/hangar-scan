"""The full autonomous run: object STL in, stitched point cloud out.

    uv run python -m runner.run <object.stl> [--fleet A] [--out runs/name] [--draft 5]

--draft N makes every point spacing N times coarser, for a quick check of the whole
mission. Its coverage is judged at N x 3 mm.
"""

import argparse
import dataclasses
import json
import logging
import pickle
import time
from pathlib import Path

import numpy as np

from pipeline.mission import Mission
from runner import playback
from runner.session import Session
from sim.platforms import load_fleet, sensor_count
from sim.scene import ROOT, Scene
from sim.scorer import score
from sim.sensors import ScanMode, load_specs
from sim.world import World

CELL_M = 0.0025  # output thinning
TIME_LIMIT_S = 12 * 3600
LIVE_EVERY_S = 30.0  # wall-clock seconds between live snapshots


def coarser(specs: dict, factor: float) -> dict:
    out = {}
    for k, s in specs.items():
        if getattr(s, "scan_modes", None):
            modes = {n: m if n == "search" else ScanMode(m.spacing_mrad * factor, m.duration_s) for n, m in s.scan_modes.items()}
            s = dataclasses.replace(s, scan_modes=modes)
        out[k] = s
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("object_stl")
    parser.add_argument("--fleet", default="A")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--draft", type=float, default=1.0)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--no-score", action="store_true")
    parser.add_argument("--keep", action="store_true", help="keep station scans and registration inputs in work/")
    parser.add_argument("--live", action="store_true", help="write runs/<id>/live/ during the run, for watching it")
    stress = parser.add_argument_group("stress tests", "make the simulated world worse than the robots are told")
    stress.add_argument("--crane-sway", type=float, default=1.0, metavar="N", help="N times the configured motion of the crane head")
    stress.add_argument("--hangar-off", type=float, default=0.0, metavar="MM", help="each flat part of the real hangar sits off its model by this much (1 sigma)")
    args = parser.parse_args()
    run(args)


CHECKED_SHARE = 0.25  # the tracker must see at least this share of stations to vouch for a run


def position_check(report: dict) -> dict:
    """Verified, Degraded or Unverified, from the tracker's independent check alone.
    The planner's own estimate of coverage can't see a shared error, such as a hangar
    that is off its model, so this is what says whether the cloud can be trusted."""
    check, stations = report.get("tracker_check"), max(report.get("stations", 0), 1)
    if not check or check["stations"] < CHECKED_SHARE * stations:
        seen = check["stations"] if check else 0
        return {"status": "Unverified", "reason": f"the tracker could check only {seen} of {stations} stations"}
    if check["suspects"]:
        return {"status": "Degraded", "reason": f"the tracker disagreed by over 3 mm at {len(check['suspects'])} of the "
                f"{check['stations']} stations it checked, so parts of the cloud may be shifted"}
    return {"status": "Verified", "reason": f"the tracker agreed within {check['worst_mm']:.1f} mm at all "
            f"{check['stations']} stations it checked"}


def live_snapshot(out: Path, args, platforms, session, mission, live: dict) -> None:
    """Playback files for the run so far. Never allowed to stop the run."""
    try:
        session.flush()
        live["snapshot"] += 1
        reveal = mission.live_reveal()
        report = {"fleet": args.fleet, "draft": args.draft, "sensors": sensor_count(platforms),
                  "scan_time_s": round(session.time, 1), "points": int(sum(len(p) for _, p in reveal)),
                  "estimated_done": round(mission.progress(), 4), "live": True}
        playback.export(out, Path(args.object_stl), {"report": report, "reveal": reveal, "snapshot": live["snapshot"]})
    except Exception as error:  # watching is a nice extra; the scan matters more
        logging.getLogger("run").warning("live snapshot failed: %r", error)
    live["at"] = time.time()


def run(args) -> Path:
    out = args.out or ROOT / "runs" / time.strftime("%Y%m%d-%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(level=logging.INFO, format="%(message)s",
                        handlers=[logging.StreamHandler(), logging.FileHandler(out / "mission.log", "w")])
    log = logging.getLogger("run")

    began = time.time()
    platforms = load_fleet(args.fleet)
    for p in platforms:
        if p.id.startswith("crane"):
            p.sway_m, p.sway_deg = p.sway_m * args.crane_sway, p.sway_deg * args.crane_sway
    world = World(Scene(args.object_stl, hangar_off_m=args.hangar_off / 1000), platforms, coarser(load_specs(), args.draft), seed=args.seed)
    mission = Mission(args.fleet, out / "work", args.draft)
    live = {"snapshot": 0, "at": time.time()}
    with Session(world, out) as session:
        messages = []
        while not mission.finished:
            rejected = [r for c in mission.update(session.time, messages) if (r := session.submit(c))]
            messages = rejected + session.step()
            if getattr(args, "live", False) and time.time() - live["at"] >= LIVE_EVERY_S:
                live_snapshot(out, args, platforms, session, mission, live)
            if session.time > TIME_LIMIT_S:
                log.warning("stopped at the time limit")
                break
        collisions, truth = session.collisions, session.scan_truth
    flown = time.time()
    count, refinement = mission.build_cloud(out / "output.ply", CELL_M * args.draft, keep=args.keep)
    report = {
        "fleet": args.fleet, "draft": args.draft, "crane_sway": args.crane_sway, "hangar_off_mm": args.hangar_off, "sensors": sensor_count(platforms),
        "scan_time_s": round(mission.last_scan_s, 1), "stations": sum(s.stored is not None for s in mission.stations),
        "search_scans": sum(s.mode == "search" for s in mission.stations),
        "points": count, "file_gb": round((out / "output.ply").stat().st_size / 1e9, 2), "collisions": collisions,
        "estimated_done": round(mission.progress(), 4),
        "refinement": None if refinement is None else {
            k: v for k, v in dataclasses.asdict(refinement).items() if k != "poses"},
    }
    if (check := mission.check_with_tracker()) is not None:
        seen, result = check
        report["tracker_check"] = {
            "stations": len(np.unique(seen)), "median_mm": round(float(np.median(result.residual_m)) * 1000, 3),
            "worst_mm": round(float(result.residual_m.max()) * 1000, 3), "suspects": [int(s) for s in result.suspects(seen)]}
    report["check"] = position_check(report)
    with open(out / "reveal.pkl", "wb") as f:
        pickle.dump(mission.reveal, f)
    if args.keep:
        with open(out / "work" / "registration.pkl", "wb") as f:
            pickle.dump({**mission.registration, "poses": mission.poses, "truth": truth}, f)
    merged = time.time()
    if mission.poses:  # how far each layer leaves object points 10 m away from truth
        for layer, name in enumerate(("hangar_matching", "after_refinement")):
            errors = []
            for number, poses in mission.poses.items():
                # Scans are logged in start order but may begin in the same tick, so pair by place.
                actual = min(truth, key=lambda t: np.linalg.norm(t[:3, 3] - poses[0][:3, 3]))
                e = np.linalg.inv(actual) @ poses[layer]
                turn = np.arccos(np.clip((np.trace(e[:3, :3]) - 1) / 2, -1, 1))
                errors.append(1000 * np.hypot(np.linalg.norm(e[:3, 3]), 10 * turn))
            report[f"offset_at_10m_mm_{name}"] = {"median": round(float(np.median(errors)), 3), "worst": round(float(max(errors)), 3)}
    if not args.no_score:
        report["score"] = dataclasses.asdict(score(args.object_stl, out / "output.ply", detail_m=0.003 * args.draft))
    report["wall_s"] = {"mission": round(flown - began), "stitching": round(merged - flown), "scoring": round(time.time() - merged)}
    (out / "report.json").write_text(json.dumps(report, indent=2, default=float))
    playback.export(out, Path(args.object_stl))
    log.info(json.dumps(report, indent=2, default=float))
    return out


if __name__ == "__main__":
    main()
