"""TRUTH SIDE. Coverage of the sample 787 broken down by part of the aircraft, for
the write-up. The boxes below were measured from the sample STL, so this only
makes sense for that aircraft. The robot software never sees any of it.

    uv run python -m sim.regions assets/samples/b787_10.stl <cloud.ply>
"""

import argparse

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from sim.scene import distance_scene, load_mesh
from sim.scorer import DISCARD_M, THRESHOLDS_M, sample_surface, stream_ply

REGIONS = ("Nose", "Fuselage", "Wings", "Engines", "Tail", "Landing gear")


def region_of(p: np.ndarray) -> np.ndarray:
    """Index into REGIONS for each surface point, first match wins."""
    x, y, z = p.T
    ay = np.abs(y)
    out = np.full(len(p), 2)  # wings: everything not claimed below
    body = ay < 3.2
    out[body] = 1
    out[body & (x > 22)] = 0
    out[(x < -24) & ~(body & (z < 8.3))] = 4  # fin and horizontal tail
    out[(z > 8.3) & (x < -15)] = 4
    out[(ay > 6.5) & (ay < 12.5) & (x > 1.5) & (x < 15) & (z < 4.2)] = 3
    out[(z < 1.9) & (ay < 6)] = 5
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description="Coverage by region of the sample 787")
    parser.add_argument("object_stl")
    parser.add_argument("cloud_ply")
    parser.add_argument("--samples", type=int, default=2_000_000)
    args = parser.parse_args()
    mesh = load_mesh(args.object_stl)
    surface = sample_surface(mesh, args.samples, np.random.default_rng(0))  # same samples as sim.scorer
    rays = distance_scene(mesh)
    nearest = np.full(len(surface), np.inf)
    for points in stream_ply(args.cloud_ply):
        keep = rays.compute_distance(o3d.core.Tensor(points)).numpy() <= DISCARD_M
        if keep.any():
            d, _ = cKDTree(points[keep]).query(surface, distance_upper_bound=THRESHOLDS_M[-1] * 1.0001, workers=-1)
            np.minimum(nearest, d, out=nearest)
    region = region_of(surface)
    print(f"{'Region':14s} {'Share of area':>13s} {'3 mm':>8s} {'100 mm':>8s}")
    for k, name in enumerate(REGIONS):
        m = region == k
        print(f"{name:14s} {m.mean():13.1%} {np.mean(nearest[m] <= THRESHOLDS_M[0]):8.1%} {np.mean(nearest[m] <= THRESHOLDS_M[1]):8.1%}")
    print(f"{'All':14s} {1:13.1%} {np.mean(nearest <= THRESHOLDS_M[0]):8.2%} {np.mean(nearest <= THRESHOLDS_M[1]):8.2%}")


if __name__ == "__main__":
    main()
