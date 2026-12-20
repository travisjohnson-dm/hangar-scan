"""Local web app: upload an STL, watch the run's progress, play it back, download the PLY.

    uv run python -m runner.serve [--port 8000]
"""

import argparse
import json
import re
import subprocess
import sys
import threading
import time
from collections import deque
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

from sim.scene import ROOT, load_mesh

RUNS = ROOT / "runs"
VIEWER = ROOT / "viewer"
MAX_UPLOAD = 300_000_000
PROGRESS = re.compile(r"^(\d+) s .*scan (\d+) at .* ([\d.]+)% of known surface done")


class Jobs:
    """Runs uploads one at a time, in order."""

    def __init__(self):
        self.waiting, self.state, self.lock = deque(), {}, threading.Condition()
        threading.Thread(target=self._work, daemon=True).start()

    def add(self, name: str, stl: Path, fleet: str) -> None:
        with self.lock:
            self.state[name] = "waiting"
            self.waiting.append((name, stl, fleet))
            self.lock.notify()

    def _work(self) -> None:
        while True:
            with self.lock:
                while not self.waiting:
                    self.lock.wait()
                name, stl, fleet = self.waiting.popleft()
                self.state[name] = "running"
            with open(RUNS / name / "console.txt", "w") as console:
                code = subprocess.run([sys.executable, "-m", "runner.run", str(stl), "--fleet", fleet, "--out", str(RUNS / name)],
                                      cwd=ROOT, stdout=console, stderr=subprocess.STDOUT).returncode
            self.state[name] = "done" if code == 0 else "failed"


jobs: Jobs


def describe(name: str) -> dict:
    folder = RUNS / name
    out = {"id": name, "state": jobs.state.get(name, "done" if (folder / "playback" / "scene.json").exists() else "unknown")}
    if out["state"] == "done":
        scene = folder / "playback" / "scene.json"
        out["base"] = f"/runs/{name}/playback/"
        out["cloud"] = f"/runs/{name}/output.ply" if (folder / "output.ply").exists() else None
        report = json.loads((folder / "report.json").read_text())
        out |= {"fleet": report["fleet"], "draft": report["draft"], "finished": scene.stat().st_mtime,
                "coverage": report.get("score", {}).get("coverage_3mm")}
    elif out["state"] == "running" and (folder / "mission.log").exists():
        for line in reversed((folder / "mission.log").read_text().splitlines()):
            if m := PROGRESS.match(line):
                out |= {"sim_time": int(m[1]), "scans": int(m[2]) + 1, "surface": float(m[3])}
                break
    return out


class Handler(SimpleHTTPRequestHandler):
    extensions_map = {**SimpleHTTPRequestHandler.extensions_map, ".js": "text/javascript", ".glb": "model/gltf-binary"}

    def translate_path(self, path: str) -> str:
        path = unquote(urlparse(path).path)
        root, rest = (RUNS, path[6:]) if path.startswith("/runs/") else (VIEWER, path[1:])
        target = (root / rest).resolve()
        if not target.is_relative_to(root.resolve()):
            return str(VIEWER / "missing")
        if target.suffix == ".pkl" or (target.is_dir() and target != VIEWER.resolve()):
            return str(VIEWER / "missing")
        return str(target)

    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def log_message(self, *_) -> None:
        pass

    def _json(self, value, status=HTTPStatus.OK) -> None:
        body = json.dumps(value).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        path = unquote(urlparse(self.path).path)
        if path == "/api/runs":
            found = {str(p.parent.parent.relative_to(RUNS)) for p in RUNS.glob("**/playback/scene.json")}
            runs = [describe(n) for n in found | set(jobs.state)]
            return self._json(sorted(runs, key=lambda r: -r.get("finished", time.time())))
        if path.startswith("/api/runs/"):
            name = path[len("/api/runs/"):]
            return self._json(describe(name)) if name in jobs.state else self._json({"error": "no such run"}, HTTPStatus.NOT_FOUND)
        return super().do_GET()

    def do_POST(self) -> None:
        url = urlparse(self.path)
        size = int(self.headers.get("Content-Length") or 0)
        if url.path != "/api/runs" or self.headers.get("X-Requested-With") != "viewer":  # no cross-site posts
            return self._json({"error": "not found"}, HTTPStatus.NOT_FOUND)
        if not 84 <= size <= MAX_UPLOAD:
            self.close_connection = True
            return self._json({"error": "The file is empty or larger than 300 MB."}, HTTPStatus.BAD_REQUEST)
        query = parse_qs(url.query)
        fleet = query.get("fleet", ["A"])[0]
        if fleet not in ("A", "B", "C"):
            self.close_connection = True
            return self._json({"error": "Unknown fleet."}, HTTPStatus.BAD_REQUEST)
        label = re.sub(r"[^A-Za-z0-9_-]+", "-", Path(query.get("name", ["object"])[0]).stem)[:40].strip("-") or "object"
        name = f"{time.strftime('%Y%m%d-%H%M%S')}-{label}"
        folder = RUNS / name
        folder.mkdir(parents=True)
        stl, left = folder / f"{label}.stl", size
        with open(stl, "wb") as f:
            while left and (part := self.rfile.read(min(left, 1 << 20))):
                f.write(part)
                left -= len(part)
        try:
            load_mesh(stl)
        except Exception:  # whatever is wrong with it, the answer is the same
            stl.unlink()
            folder.rmdir()
            return self._json({"error": "That file could not be read as an STL."}, HTTPStatus.BAD_REQUEST)
        jobs.add(name, stl, fleet)
        return self._json(describe(name), HTTPStatus.CREATED)


def main() -> None:
    global jobs
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()
    RUNS.mkdir(exist_ok=True)
    jobs = Jobs()
    print(f"http://localhost:{args.port}", flush=True)
    ThreadingHTTPServer(("127.0.0.1", args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
