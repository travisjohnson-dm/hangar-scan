"""Stitches station scans into one PLY without holding the cloud in memory.

Station files hold measured points in the sensor frame. They are placed with the final
poses, split into slabs along x on disk, and each slab is thinned by keeping, per small
cube, the measured point with the lowest expected error. No point is ever averaged.
"""

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from pipeline.ply_writer import PlyWriter

STORED = np.dtype([("xyz", "<f4", 3), ("error", "u1")])  # error in units of 10 um
PLACED = np.dtype([("xyz", "<f4", 3), ("error", "u1"), ("sensor", "u1")])
CHUNK = 8_000_000
SLAB_M = 1.0


@dataclass(frozen=True)
class Placed:
    path: Path
    pose: np.ndarray
    range_offset_m: float
    sensor_tag: int


def merge(stations: list[Placed], output: Path, cell_m: float, work: Path) -> int:
    work.mkdir(parents=True, exist_ok=True)
    slabs: dict[int, object] = {}
    for s in stations:
        stored = np.memmap(s.path, STORED, "r") if s.path.stat().st_size else np.empty(0, STORED)
        for start in range(0, len(stored), CHUNK):
            part = stored[start : start + CHUNK]
            p = part["xyz"].astype(np.float64)
            p *= (1 - s.range_offset_m / np.linalg.norm(p, axis=1))[:, None]
            p = p @ s.pose[:3, :3].T + s.pose[:3, 3]
            out = np.empty(len(p), PLACED)
            out["xyz"], out["error"], out["sensor"] = p, part["error"], s.sensor_tag
            slab = np.floor(p[:, 0] / SLAB_M).astype(int)
            order = np.argsort(slab, kind="stable")
            values, starts = np.unique(slab[order], return_index=True)
            for v, rows in zip(values.tolist(), np.split(order, starts[1:])):
                if v not in slabs:
                    slabs[v] = open(work / f"slab_{v}.bin", "wb")
                slabs[v].write(out[rows].tobytes())
    with PlyWriter(output) as writer:
        for v in sorted(slabs):
            slabs[v].close()
            path = work / f"slab_{v}.bin"
            rows = np.fromfile(path, PLACED)
            path.unlink()
            # A slab is 1 m thick, the hangar under 80 m wide and 32 m high, so cells fit.
            c = np.floor((rows["xyz"].astype(np.float64) - [v * SLAB_M, -50, -5]) / cell_m).astype(np.int64)
            key = ((c[:, 0] << 40) | (c[:, 1] << 20) | c[:, 2]) << 4 | np.minimum(rows["error"] >> 3, 15)
            order = np.argsort(key)
            cell = key[order] >> 4
            first = np.r_[True, cell[1:] != cell[:-1]]
            keep = rows[order[first]]
            writer.write(keep["xyz"], keep["sensor"])
        return writer.count
