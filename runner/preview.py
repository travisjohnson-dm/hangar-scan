"""Still image of a scanned cloud from four sides, coloured by which robot saw it.

    uv run python -m runner.preview runs/<id>/output.ply [--title "..."]
"""

import argparse
from pathlib import Path

import matplotlib
import numpy as np
from scipy import ndimage

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402

from pipeline.ply_writer import VERTEX_DTYPE  # noqa: E402

VIEWS = {"From above, front left": (35, 35), "From below, front right": (-25, -40), "Top": (90, 0), "Side": (0, -90)}
COLOURS = np.array([[0.75, 0.75, 0.75], [0.16, 0.47, 0.84], [0.92, 0.41, 0.20]])  # none, ground, crane
WIDTH = 1500


def axes(elevation, azimuth):
    e, a = np.radians([elevation, azimuth])
    to_eye = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    right = np.array([-np.sin(a), np.cos(a), 0])
    return right, np.cross(to_eye, right), to_eye


def read(path, stride):
    with open(path, "rb") as f:
        while (line := f.readline()) != b"end_header\n":
            if line.startswith(b"element vertex"):
                count = int(line.split()[-1])
        start = f.tell()
    rows = np.memmap(path, VERTEX_DTYPE, "r", offset=start, shape=(count,)) if count else np.empty(0, VERTEX_DTYPE)
    for i in range(0, count, 20_000_000):
        part = rows[i : i + 20_000_000 : stride]
        yield np.stack([part["x"], part["y"], part["z"]], axis=1).astype(np.float32), np.asarray(part["sensor"])


def render(chunks, low, high, view):
    right, up, eye = axes(*view)
    corners = np.array(np.meshgrid(*zip(low, high))).reshape(3, -1).T
    u, v = corners @ right, corners @ up
    scale = (WIDTH - 60) / max(np.ptp(u), np.ptp(v) * 1.3)
    height = int(np.ptp(v) * scale) + 60
    depth, tag = np.full(WIDTH * height, -np.inf), np.zeros(WIDTH * height, np.uint8)
    for xyz, sensor in chunks():
        x = ((xyz @ right - u.min()) * scale + 30 + (WIDTH - 60 - np.ptp(u) * scale) / 2).astype(int)
        y = (height - 30 - (xyz @ up - v.min()) * scale).astype(int)
        d = xyz @ eye
        at = y.clip(0, height - 1) * WIDTH + x.clip(0, WIDTH - 1)
        order = np.argsort(d)
        layer, seen = np.full(WIDTH * height, -np.inf), np.zeros(WIDTH * height, np.uint8)
        layer[at[order]], seen[at[order]] = d[order], sensor[order]
        nearer = layer > depth
        depth[nearer], tag[nearer] = layer[nearer], seen[nearer]
    depth, tag = depth.reshape(height, WIDTH), tag.reshape(height, WIDTH)
    hit = np.isfinite(depth)
    smooth = ndimage.median_filter(np.where(hit, depth, depth[hit].min() if hit.any() else 0), 3)
    gy, gx = np.gradient(smooth * scale)
    light = (0.45 * gx + 0.45 * gy + 1) / np.sqrt(gx**2 + gy**2 + 1) / 1.2
    image = np.ones((height, WIDTH, 3))
    shade = np.clip(0.35 + 0.65 * light, 0.2, 1.1)[..., None]
    image[hit] = np.clip(COLOURS[np.clip(tag, 0, 2)] * shade, 0, 1)[hit]
    return image


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cloud", type=Path)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--title", default="")
    parser.add_argument("--max-points", type=int, default=60_000_000)
    args = parser.parse_args()
    total = args.cloud.stat().st_size // VERTEX_DTYPE.itemsize
    stride = max(1, total // args.max_points)
    chunks = lambda: read(args.cloud, stride)
    sample = np.concatenate([xyz[:: max(1, len(xyz) // 200_000)] for xyz, _ in chunks()])
    low, high = np.percentile(sample, 0.01, axis=0), np.percentile(sample, 99.99, axis=0)
    figure, grid = plt.subplots(2, 2, figsize=(16, 12), facecolor="white")
    for ax, (name, view) in zip(grid.ravel(), VIEWS.items()):
        ax.imshow(render(chunks, low, high, view))
        ax.set_title(name, fontsize=13)
        ax.axis("off")
    figure.legend(handles=[Patch(color=COLOURS[1], label="Seen from the ground"), Patch(color=COLOURS[2], label="Seen from the crane")],
                  loc="lower center", ncol=2, frameon=False, fontsize=13)
    figure.suptitle(args.title or args.cloud.name, fontsize=15)
    figure.tight_layout(rect=(0, 0.04, 1, 0.98))
    target = args.out or args.cloud.with_name("preview.png")
    figure.savefig(target, dpi=90)
    print(target)


if __name__ == "__main__":
    main()
