"""The hosted web app: the viewer plus the same API as runner/serve.py, with run
files in a bucket and scans started on other machines."""

import json
import os
import re
import tempfile
import time
from pathlib import Path
from typing import Callable

from fastapi import FastAPI, Request
from fastapi.concurrency import run_in_threadpool
from fastapi.responses import JSONResponse, RedirectResponse, Response
from fastapi.staticfiles import StaticFiles

from runner.jobs import FLEETS, MAX_UPLOAD, run_name

VIEWER = Path(__file__).resolve().parent.parent / "viewer"
RUNS_PER_DAY = 15  # anyone with the link can start a scan, and each one costs money
SILENT_S = 900  # a running scan reports every few seconds, so this long means it died
LINK_S = 6 * 3600
PLAYBACK = {"scene.json": "application/json", "points.bin": "application/octet-stream",
            "object.stl": "model/stl", "hangar.stl": "model/stl"}
ID = re.compile(r"[A-Za-z0-9_-]{1,80}")


def looks_like_stl(head: bytes, size: int) -> bool:
    """Binary files give their triangle count, ASCII ones their first words. The scan
    itself reads the file properly."""
    binary = len(head) >= 84 and 84 + 50 * int.from_bytes(head[80:84], "little") == size
    return (binary and size > 84) or (head.lstrip().startswith(b"solid") and b"facet" in head)


def claim_slot(store) -> bool:
    """Take one of today's numbered places (UTC day). Places are never given back, so
    the limit holds however many uploads arrive at once or fail later."""
    day = time.strftime("%Y%m%d", time.gmtime())
    return any(store.claim(f"slots/{day}/{n}") for n in range(RUNS_PER_DAY))


def create(store, start: Callable[[str], None]) -> FastAPI:
    app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)

    def refuse(message: str, code: int) -> JSONResponse:
        return JSONResponse({"error": message}, code)

    def describe(run: str) -> dict | None:
        if not ID.fullmatch(run) or (raw := store.get(f"runs/{run}/status.json")) is None:
            return None
        status = {"id": run, **json.loads(raw)}
        if status["state"] == "running" and time.time() - status["updated"] > SILENT_S:
            status |= {"state": "failed", "error": "The machine running it stopped. Please upload the file again."}
        if status["state"] == "done":
            status |= {"base": f"/runs/{run}/playback/", "cloud": f"/runs/{run}/output.ply"}
        return status

    @app.get("/api/runs")
    def runs():
        found = [s for run in store.runs() if (s := describe(run))]
        return sorted(found, key=lambda s: -s["updated"])

    @app.get("/api/runs/{run}")
    def one(run: str):
        return describe(run) or refuse("no such run", 404)

    @app.post("/api/runs")
    async def upload(request: Request, name: str = "object", fleet: str = "A"):
        if request.headers.get("x-requested-with") != "viewer":  # no cross-site posts
            return refuse("not found", 404)
        if fleet not in FLEETS:
            return refuse("Unknown fleet.", 400)
        with tempfile.NamedTemporaryFile(suffix=".stl") as f:
            size = 0
            async for part in request.stream():
                size += len(part)
                if size > MAX_UPLOAD:
                    return refuse("The file is larger than 300 MB.", 400)
                f.write(part)
            f.flush()
            f.seek(0)
            if not looks_like_stl(f.read(4096), size):
                return refuse("That file could not be read as an STL.", 400)
            if not await run_in_threadpool(claim_slot, store):
                return refuse("Today's limit of scans is used up. Please try again tomorrow.", 429)
            run, label = run_name(name)
            run += f"-{os.urandom(3).hex()}"  # two uploads in the same second
            await run_in_threadpool(store.upload, f"runs/{run}/input.stl", Path(f.name))
        status = {"state": "waiting", "fleet": fleet, "label": label, "updated": time.time()}
        await run_in_threadpool(store.put, f"runs/{run}/status.json", json.dumps(status).encode())
        try:
            await run_in_threadpool(start, run)
        except Exception:
            status |= {"state": "failed", "error": "The scan could not be started."}
            await run_in_threadpool(store.put, f"runs/{run}/status.json", json.dumps(status).encode())
            return refuse(status["error"], 503)
        return JSONResponse({"id": run, **status}, 201)

    @app.get("/runs/{run}/playback/{file}")
    def playback(run: str, file: str):
        if file not in PLAYBACK or not ID.fullmatch(run) or (data := store.get(f"runs/{run}/playback/{file}")) is None:
            return refuse("not found", 404)
        return Response(data, media_type=PLAYBACK[file])

    @app.get("/runs/{run}/{file}")
    def download(run: str, file: str):
        if file not in ("output.ply", "report.json", "log.jsonl") or (s := describe(run)) is None or s["state"] != "done":
            return refuse("not found", 404)
        return RedirectResponse(store.link(f"runs/{run}/{file}", f"{run}-{file}", LINK_S), 307)

    app.mount("/", StaticFiles(directory=VIEWER, html=True))
    return app
