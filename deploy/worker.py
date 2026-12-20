"""Does one uploaded scan: fetch the STL, run the normal local command, store the results."""

import json
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from runner.jobs import progress

ROOT = Path(__file__).resolve().parent.parent
BUDGET_S = 110 * 60  # for one upload, from its first start, however often it is restarted


def scan(store, run: str, report_every_s: float = 10.0, extra: tuple[str, ...] = ()) -> None:
    key = f"runs/{run}/"
    status = json.loads(store.get(key + "status.json"))
    if status["state"] == "done":  # started twice
        return

    def say(**news) -> None:
        status.update(news, updated=time.time())
        store.put(key + "status.json", json.dumps(status).encode())

    began = status.setdefault("started", time.time())  # kept if the machine is replaced
    left = lambda: began + BUDGET_S - time.time()
    too_long = "The scan took longer than the time allowed for one upload."
    if left() <= 0:
        return say(state="failed", error=too_long)

    folder = Path(tempfile.mkdtemp())
    try:
        say(state="running")
        stl, out = folder / "input.stl", folder / "run"
        store.download(key + "input.stl", stl)
        with open(folder / "console.txt", "w") as console:
            job = subprocess.Popen([sys.executable, "-m", "runner.run", str(stl), "--fleet", status["fleet"], "--out", str(out), *extra],
                                   cwd=ROOT, stdout=console, stderr=subprocess.STDOUT)
            while True:
                try:
                    code = job.wait(max(0.1, min(report_every_s, left())))
                    break
                except subprocess.TimeoutExpired:
                    if left() <= 0:
                        job.kill()
                        job.wait()
                        return say(state="failed", error=too_long)
                    say(**progress(out / "mission.log"))
        if code:
            store.upload(key + "console.txt", folder / "console.txt")
            print((folder / "console.txt").read_text()[-4000:])
            return say(state="failed", error="Please check that the file is a closed STL in metres, placed inside the hangar.")
        report = json.loads((out / "report.json").read_text())
        say(**progress(out / "mission.log"))
        for file in sorted(p for p in (out / "playback").iterdir()):
            store.upload(f"{key}playback/{file.name}", file)
        for name in ("report.json", "log.jsonl", "mission.log", "output.ply"):
            store.upload(key + name, out / name)
        say(state="done", draft=report["draft"], coverage=report.get("score", {}).get("coverage_3mm"), finished=time.time())
    except Exception:
        say(state="failed", error="Something went wrong on our side. Please try again.")
        raise
    finally:
        shutil.rmtree(folder, ignore_errors=True)
