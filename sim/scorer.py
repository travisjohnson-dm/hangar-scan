"""TRUTH SIDE. Scores an output PLY against the object STL.

Coverage: area-uniform surface samples with an output point within a threshold.
RMS: exact point-to-surface distance. Points over 100 mm away are discarded first.
The PLY is streamed, so memory stays flat for clouds of 100M+ points.

    uv run python -m sim.scorer <object.stl> <cloud.ply>
"""

import argparse
import json
from collections.abc import Iterator
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from sim.scene import distance_scene, load_mesh

DISCARD_M = 0.100
THRESHOLDS_M = (0.003, 0.100)
MEDIAN_BIN_M = 1e-6  # the median comes from a histogram of errors in 1 um steps
_PLY_TYPES = {
    "char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1",
    "short": "i2", "int16": "i2", "ushort": "u2", "uint16": "u2",
    "int": "i4", "int32": "i4", "uint": "u4", "uint32": "u4",
    "float": "f4", "float32": "f4", "double": "f8", "float64": "f8",
}


@dataclass(frozen=True)
class Score:
    coverage_3mm: float  # fraction of the surface, 0..1
    coverage_100mm: float
    rms_m: float  # over kept points
    median_error_m: float
    points_total: int
    points_discarded: int
    surface_samples: int


def stream_ply(path: str | Path, chunk: int = 5_000_000) -> Iterator[np.ndarray]:
    """Yield (N, 3) float32 chunks from a binary little-endian vertex-only PLY."""
    with open(path, "rb") as f:
        if f.readline().strip() != b"ply":
            raise ValueError(f"{path} is not a PLY file")
        count, fields, element = None, [], None
        while (line := f.readline().decode("ascii").split()) != ["end_header"]:
            if not line:
                raise ValueError("truncated PLY header")
            if line[0] == "format" and line[1] != "binary_little_endian":
                raise ValueError(f"unsupported PLY format {line[1]}")
            if line[0] == "element":
                element = line[1]
                if element == "vertex":
                    count = int(line[2])
                elif count is None:
                    raise ValueError("vertex must be the first PLY element")
            if line[0] == "property" and element == "vertex":
                fields.append((line[2], "<" + _PLY_TYPES[line[1]]))
        if count is None:
            raise ValueError("PLY has no vertex element")
        dtype = np.dtype(fields)
        remaining = count
        while remaining:
            rows = np.fromfile(f, dtype, min(chunk, remaining))
            if len(rows) == 0:
                raise ValueError(f"PLY is truncated: {remaining} vertices missing")
            remaining -= len(rows)
            yield np.stack([rows["x"], rows["y"], rows["z"]], axis=1).astype(np.float32)


def sample_surface(mesh, count: int, rng: np.random.Generator) -> np.ndarray:
    """Area-uniform random points on the mesh, (count, 3)."""
    corners = np.asarray(mesh.vertices)[np.asarray(mesh.triangles)]
    a, ab, ac = corners[:, 0], corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
    area = np.linalg.norm(np.cross(ab, ac), axis=1)
    face = rng.choice(len(area), size=count, p=area / area.sum())
    u, v = rng.random((2, count))
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    return a[face] + u[:, None] * ab[face] + v[:, None] * ac[face]


def score(object_stl, cloud_ply, samples: int = 2_000_000, seed: int = 0, detail_m: float = THRESHOLDS_M[0]) -> Score:
    """detail_m replaces the 3 mm threshold when checking a coarse draft run."""
    mesh = load_mesh(object_stl)
    surface = sample_surface(mesh, samples, np.random.default_rng(seed))
    rays = distance_scene(mesh)

    nearest = np.full(samples, np.inf)
    # Running totals, not every error, so memory stays flat however big the cloud.
    bins = np.zeros(int(round(DISCARD_M / MEDIAN_BIN_M)) + 1, np.int64)
    squares, kept, total = 0.0, 0, 0
    for points in stream_ply(cloud_ply):
        total += len(points)
        error = rays.compute_distance(o3d.core.Tensor(points)).numpy()
        keep = error <= DISCARD_M
        good = error[keep].astype(np.float64)
        squares += float(np.sum(good**2))
        kept += len(good)
        bins += np.bincount(np.minimum((good / MEDIAN_BIN_M).astype(np.int64), len(bins) - 1), minlength=len(bins))
        if keep.any():
            distance, _ = cKDTree(points[keep]).query(
                surface, distance_upper_bound=THRESHOLDS_M[-1] * 1.0001, workers=-1
            )
            np.minimum(nearest, distance, out=nearest)

    middle = int(np.searchsorted(np.cumsum(bins), (kept + 1) / 2)) if kept else 0
    return Score(
        coverage_3mm=float(np.mean(nearest <= detail_m)),
        coverage_100mm=float(np.mean(nearest <= THRESHOLDS_M[1])),
        rms_m=float(np.sqrt(squares / kept)) if kept else float("nan"),
        median_error_m=(middle + 0.5) * MEDIAN_BIN_M if kept else float("nan"),  # to within half a micrometre
        points_total=total,
        points_discarded=total - kept,
        surface_samples=samples,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Score a PLY against an object STL")
    parser.add_argument("object_stl")
    parser.add_argument("cloud_ply")
    parser.add_argument("--samples", type=int, default=2_000_000)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    result = score(args.object_stl, args.cloud_ply, args.samples)
    if args.json:
        print(json.dumps(asdict(result), indent=2))
        return
    print(f"coverage @   3 mm  {result.coverage_3mm:8.3%}")
    print(f"coverage @ 100 mm  {result.coverage_100mm:8.3%}")
    print(f"RMS error          {result.rms_m * 1000:8.2f} mm")
    print(f"median error       {result.median_error_m * 1000:8.2f} mm")
    print(f"points             {result.points_total:,} ({result.points_discarded:,} discarded over 100 mm)")


if __name__ == "__main__":
    main()
