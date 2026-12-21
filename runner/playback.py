"""Turns a finished run into files the web viewer can play: runs/<id>/playback/.

    uv run python -m runner.playback runs/<id> <object.stl>

This is for display only and sits on neither side of the wall: it shows true robot
positions from the log and the object's surface next to the measured points.
"""

import json
import os
import pickle
import sys
from pathlib import Path

import numpy as np
import open3d as o3d
import yaml

from pipeline.surface import normals_towards
from sim.platforms import load_fleet
from sim.scene import HANGAR_STL, ROOT, load_mesh
from sim.sensors import load_specs
from viewer.crane_parts import split

KINDS = {"ground_robot": "ground", "crane_hoist": "crane", "fixed_mount": "tracker"}
WORKING_RANGE_M = 12.0


def write_stl(path: Path, corners: np.ndarray) -> None:
    n = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
    rows = np.zeros(len(corners), np.dtype([("f", "<f4", 12), ("a", "<u2")]))
    rows["f"] = np.hstack([n, corners.reshape(-1, 9)])
    with open(path, "wb") as f:
        f.write(b"\0" * 80 + np.uint32(len(rows)).tobytes() + rows.tobytes())


def corners_of(mesh) -> np.ndarray:
    return np.asarray(mesh.vertices)[np.asarray(mesh.triangles)]


def room(corners: np.ndarray) -> np.ndarray:
    """Only the faces seen from inside, so the viewer can look in from anywhere."""
    middle = corners.mean(axis=1)
    n = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
    outside = (np.abs(middle[:, 0]) > 40.05) | (np.abs(middle[:, 1]) > 36.05) | (middle[:, 2] < -0.05)
    return corners[~(outside | ((middle[:, 2] > 23.8) & (n[:, 2] > 0.05)))]


def thinned(t: list, q: list, tolerance: float = 0.004) -> list:
    """Rows [t, q...] without the samples where nothing changes."""
    rows = []
    for k in range(len(t)):
        if 0 < k < len(t) - 1 and np.abs(np.subtract(q[k], rows[-1][1:])).max() < tolerance \
                and np.abs(np.subtract(q[k + 1], q[k])).max() < tolerance:
            continue
        rows.append([round(t[k], 2), *(round(x, 4) for x in q[k])])
    return rows


def export(run: Path, object_stl: Path, live: dict | None = None) -> Path:
    """live, while the run is still going: {"report": what is known so far,
    "reveal": the points shown so far, "snapshot": a number that goes up each time}.
    Live files go to runs/<id>/live/, and the points file is named per snapshot so a
    viewer never pairs a new points file with an older scene."""
    out = run / ("live" if live else "playback")
    out.mkdir(exist_ok=True)
    if live:
        report, reveal = live["report"], dict(live["reveal"])
    else:
        report = json.loads((run / "report.json").read_text())
        with open(run / "reveal.pkl", "rb") as f:  # our own file, written by runner.run
            reveal = dict(pickle.load(f))
    platforms = load_fleet(report["fleet"])
    spec = next(s for s in load_specs().values() if getattr(s, "scan_modes", None))
    raw = {e["id"]: e for e in yaml.safe_load((ROOT / "config" / "sensors.yaml").read_text())["sensors"]}

    states = {p.id: ([], []) for p in platforms}
    battery = {p.id: [] for p in platforms}
    activity = {p.id: [] for p in platforms}
    starts = {p.id: [] for p in platforms}  # true scan poses, in order
    running, scans, collisions, tracked, end = {}, [], [], [], 0.0
    with open(run / "log.jsonl") as f:
        for line in f:
            row = json.loads(line)
            t, kind = row["t"], row["type"]
            end = max(end, t)
            if kind == "state":
                for name, s in row["robots"].items():
                    if s["q"]:
                        states[name][0].append(t), states[name][1].append(s["q"])
                    level = s["battery"]
                    if level is not None and (not battery[name] or abs(battery[name][-1][1] - level) >= 0.005):
                        battery[name].append([t, round(level, 3)])
            elif kind == "command":
                entry = {"t0": t, "t1": None, "kind": row["command"]}
                if row["command"] == "capture":
                    entry["mode"] = row["params"]["mode"]
                    entry["scan"] = len(scans)
                    scans.append({"robot": row["robot"], "mode": entry["mode"], "t0": t, "t1": None, "ok": False})
                elif row["command"] == "track":
                    entry["target"] = row["params"]["target"]
                running[row["robot"]] = entry
            elif kind == "scan":
                starts[row["robot"]].append((t, row["pose"]))
                scans[running[row["robot"]]["scan"]] |= {"pose": np.round(row["pose"], 5).tolist(), "t0": t}
            elif kind == "result" and row["robot"] in running:
                entry = running.pop(row["robot"])
                entry["t1"], entry["status"] = t, row["status"]
                activity[row["robot"]].append(entry)
                if "scan" in entry:
                    scans[entry["scan"]] |= {"t1": t, "ok": row["status"] == "done"}
            elif kind == "collision":
                collisions.append({k: row[k] for k in ("t", "robot", "link", "other", "other_link", "position")})

    if live:  # what is still going on ends, for now, at the latest time logged
        for name, entry in running.items():
            activity[name].append(entry | {"t1": end, "status": "running"})
        for s in scans:
            if s["t1"] is None:
                s["t1"] = max(end, s["t0"] + 1e-3)

    # Points, per scan, in the order the turning scanner meets them.
    everything = np.concatenate([p for p in reveal.values() if len(p)] or [np.zeros((1, 3), np.float32)])
    low, size = everything.min(axis=0), np.maximum(np.ptp(everything, axis=0), 1e-3)
    position, normal, first = [], [], 0
    for number, s in enumerate(scans):
        points = reveal.get(number, np.empty((0, 3), np.float32)).astype(float)
        s |= {"first": first, "count": len(points)}
        if not len(points) or "pose" not in s:
            s["count"] = 0
            continue
        pose = np.array(s["pose"])
        local = (points - pose[:3, 3]) @ pose[:3, :3]
        order = np.argsort(np.arctan2(local[:, 1], local[:, 0]) % np.pi)
        points = points[order]
        n, _ = normals_towards(points, pose[:3, 3])
        position.append(np.round((points - low) / size * 65535).astype("<u2"))
        normal.append(np.round(n * 127).astype("i1"))
        first += len(points)
    points_file = f"points-{live['snapshot']}.bin" if live else "points.bin"
    replace(out / points_file, (np.concatenate(position) if position else np.empty((0, 3), "<u2")).tobytes()
            + (np.concatenate(normal) if normal else np.empty((0, 3), "i1")).tobytes())
    if live:  # keep the one before, which a viewer may still be fetching
        for old in out.glob("points-*.bin"):
            if int(old.stem[7:]) < live["snapshot"] - 1:
                old.unlink(missing_ok=True)

    hangar = corners_of(load_mesh(HANGAR_STL))
    bridge, trolley = split(hangar)
    body = corners_of(load_mesh(object_stl))
    if not live or not (out / "object.stl").exists():
        write_stl(out / "hangar.stl", room(hangar[~(bridge | trolley)]))
        write_stl(out / "object.stl", body)

    robots = []
    for p in platforms:
        entry = {"id": p.id, "kind": KINDS[p.kind], "product": p.product, "joints": p.names,
                 "base": np.round(p.base, 5).tolist(), "track": thinned(*states[p.id]),
                 "battery": battery[p.id], "activity": activity[p.id],
                 "sensors": [{"id": m.id, "product": raw[m.spec]["product"], "offset": np.round(m.offset, 5).tolist()} for m in p.mounts],
                 "reflectors": [{"id": m.id, "at": m.offset[:3, 3].tolist()} for m in p.targets]}
        robots.append(entry)
    scene = {"version": 1, "run": run.name, "live": bool(live), "snapshot": live["snapshot"] if live else None,
             "points_file": points_file, "object": object_stl.name, "duration": round(end, 1), "report": report,
             "robots": robots, "scans": scans, "collisions": collisions,
             "scanner": {"blind_deg": 90 - (spec.fov_deg[1] / 2 - spec.elevation_center_deg), "range_m": WORKING_RANGE_M,
                         "max_range_m": spec.range_m[1]},
             "points": {"count": first, "low": low.tolist(), "size": size.tolist()},
             "crane_parts": bool(bridge.any()),
             "box": [body.min((0, 1)).tolist(), body.max((0, 1)).tolist()]}
    replace(out / "scene.json", json.dumps(scene, separators=(",", ":")).encode())
    return out


def replace(path: Path, data: bytes) -> None:
    """Write whole or not at all, so nothing reads half a file."""
    part = path.with_name(path.name + ".part")
    part.write_bytes(data)
    os.replace(part, path)


if __name__ == "__main__":
    print(export(Path(sys.argv[1]), Path(sys.argv[2])))
