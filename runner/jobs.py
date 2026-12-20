"""What the local web app and the deployed one share: run names and progress."""

import re
import time
from pathlib import Path

MAX_UPLOAD = 300_000_000
FLEETS = ("A", "B", "C")
_PROGRESS = re.compile(r"^(\d+) s .*scan (\d+) at .* ([\d.]+)% of known surface done")


def run_name(file_name: str) -> tuple[str, str]:
    """A new run id, and a safe label taken from the uploaded file's name."""
    label = re.sub(r"[^A-Za-z0-9_-]+", "-", Path(file_name).stem)[:40].strip("-") or "object"
    return f"{time.strftime('%Y%m%d-%H%M%S')}-{label}", label


def progress(mission_log: Path) -> dict:
    """Where a run has got to, from the last scan it logged."""
    if mission_log.exists():
        for line in reversed(mission_log.read_text().splitlines()):
            if m := _PROGRESS.match(line):
                return {"sim_time": int(m[1]), "scans": int(m[2]) + 1, "surface": float(m[3])}
    return {}
