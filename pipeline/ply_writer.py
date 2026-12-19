"""Streaming binary PLY writer.

The final cloud can exceed 100M points, so chunks go straight to disk and the
vertex count is patched into the header on close. Layout matches the GMR sample:
little-endian float32 x, y, z plus a uchar sensor tag (13 bytes per point).
"""

import os
from pathlib import Path

import numpy as np

VERTEX_DTYPE = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("sensor", "u1")])
_COUNT_WIDTH = 20


def _header(count: int) -> bytes:
    digits = str(count)
    # A padding comment keeps the header length constant whatever the count is.
    pad = "." * (_COUNT_WIDTH - len(digits))
    return (
        "ply\n"
        "format binary_little_endian 1.0\n"
        f"comment hangar-scan {pad}\n"
        f"element vertex {digits}\n"
        "property float x\n"
        "property float y\n"
        "property float z\n"
        "property uchar sensor\n"
        "end_header\n"
    ).encode("ascii")


class PlyWriter:
    """Context manager. Writes to <path>.partial and renames on a clean close."""

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self.count = 0
        self._partial = self.path.with_name(self.path.name + ".partial")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = open(self._partial, "wb")
        self._file.write(_header(0))

    def write(self, points: np.ndarray, sensor: int | np.ndarray = 0) -> None:
        """Append (N, 3) world-frame points, with one sensor tag or N of them."""
        points = np.asarray(points)
        if points.ndim != 2 or points.shape[1] != 3:
            raise ValueError(f"expected (N, 3) points, got {points.shape}")
        if not np.isfinite(points).all():
            raise ValueError("points contain NaN or inf")
        tags = np.asarray(sensor)
        if tags.size and (tags.min() < 0 or tags.max() > 255):
            raise ValueError("sensor tag must fit in a uchar")
        rows = np.empty(len(points), VERTEX_DTYPE)
        rows["x"], rows["y"], rows["z"] = points.T
        rows["sensor"] = tags
        self._file.write(rows.tobytes())
        self.count += len(rows)

    def close(self) -> None:
        if self._file.closed:
            return
        self._file.seek(0)
        self._file.write(_header(self.count))
        self._file.close()
        os.replace(self._partial, self.path)

    def __enter__(self) -> "PlyWriter":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if exc_type is None:
            self.close()
        else:
            self._file.close()  # leave the .partial file for inspection
