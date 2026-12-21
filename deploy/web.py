"""The hosted web app: the viewer plus the same API as runner/serve.py, with run
files in a bucket and scans started on other machines."""

import contextlib
import gzip
import json
import os
import re
import tempfile
import time
from functools import lru_cache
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
WAITING_S = 8 * 3600  # 15 scans a day, 4 at a time, up to 110 min each: no fair wait is longer
# Uploaded objects stay private: the shared list shows only these sample runs (the
# provided 787 and our test part). Anyone else's run opens only from its own link,
# whose random part can't be guessed.
LISTED = {"20261220-180040-b787_10-a8a372", "20261220-173232-part-d68c29"}
LINK_S = 6 * 3600
PLAYBACK = {"scene.json": "application/json", "points.bin": "application/octet-stream",
            "object.stl": "model/stl", "hangar.stl": "model/stl"}
FOREVER = "public, max-age=31536000, immutable"  # a finished run never changes
A_DAY = "public, max-age=86400"
ASK_FIRST = "no-cache"  # keep a copy, but check it is current: these change when we deploy
ID = re.compile(r"[A-Za-z0-9_-]{1,80}")
LIVE = re.compile(r"scene\.json|object\.stl|hangar\.stl|points-\d{1,6}\.bin")


@lru_cache(maxsize=None)
def packed(path: str) -> bytes:
    """A viewer file, compressed once and kept in memory."""
    return gzip.compress(Path(path).read_bytes(), 6)


def accepts_gzip(headers) -> bool:
    return "gzip" in headers.get("accept-encoding", "") and "range" not in headers


class Viewer(StaticFiles):
    """The viewer's files, compressed and with caching rules."""

    async def get_response(self, path: str, scope) -> Response:
        reply = await super().get_response(path, scope)
        fixed = path.split(os.sep)[0] in ("models", "vendor")
        rules = {"Cache-Control": A_DAY if fixed else ASK_FIRST, "Vary": "Accept-Encoding"}
        if reply.status_code in (200, 304):
            reply.headers.update(rules)
        if reply.status_code == 200 and accepts_gzip(Request(scope).headers):
            body = await run_in_threadpool(packed, str(reply.path))
            kept = {k: reply.headers[k] for k in ("etag", "last-modified") if k in reply.headers}
            return Response(body, media_type=reply.media_type, headers={**rules, **kept, "Content-Encoding": "gzip"})
        return reply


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
        if status["state"] == "waiting" and time.time() - status["updated"] > WAITING_S:
            status |= {"state": "failed", "error": "It waited too long to start. Please upload the file again."}
        if status["state"] == "done":
            status |= {"base": f"/runs/{run}/playback/", "cloud": f"/runs/{run}/output.ply"}
        elif status["state"] == "running":
            status["base"] = f"/runs/{run}/live/"  # snapshots of the run so far
        return status

    @app.get("/api/runs")
    def runs():
        found = [s for run in sorted(LISTED) if (s := describe(run))]  # no bucket listing: it sometimes stalls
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
            run += f"-{os.urandom(8).hex()}"  # can't be guessed, so only its link opens it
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
    def playback(request: Request, run: str, file: str):
        if file not in PLAYBACK or not ID.fullmatch(run):
            return refuse("not found", 404)
        key, headers = f"runs/{run}/playback/{file}", {"Cache-Control": FOREVER, "Vary": "Accept-Encoding"}
        small = accepts_gzip(request.headers)
        data = store.get(key + ".gz") if small else None
        if data is None:
            if (data := store.get(key)) is None:
                return refuse("not found", 404)
            if small:  # first time this file is opened: keep a compressed copy for next time
                data = gzip.compress(data, 6)
                with contextlib.suppress(Exception):
                    store.put(key + ".gz", data)
        if small:
            headers["Content-Encoding"] = "gzip"
        return Response(data, media_type=PLAYBACK[file], headers=headers)

    @app.get("/runs/{run}/live/{file}")
    def live(request: Request, run: str, file: str):
        if not ID.fullmatch(run) or not LIVE.fullmatch(file):
            return refuse("not found", 404)
        if (data := store.get(f"runs/{run}/live/{file}")) is None:
            return refuse("not found", 404)
        # A points file is never rewritten under the same name; the scene changes every snapshot.
        headers = {"Cache-Control": "no-store" if file == "scene.json" else A_DAY, "Vary": "Accept-Encoding"}
        if accepts_gzip(request.headers):
            data, headers["Content-Encoding"] = gzip.compress(data, 1), "gzip"
        kind = PLAYBACK.get(file, "application/octet-stream")
        return Response(data, media_type=kind, headers=headers)

    @app.get("/runs/{run}/{file}")
    def download(run: str, file: str):
        if file not in ("output.ply", "report.json", "log.jsonl") or (s := describe(run)) is None or s["state"] != "done":
            return refuse("not found", 404)
        return RedirectResponse(store.link(f"runs/{run}/{file}", f"{run}-{file}", LINK_S), 307)

    for file in VIEWER.rglob("*.*"):  # before the first visitor
        if file.suffix in (".js", ".css", ".html", ".glb"):
            packed(str(file))
    app.mount("/", Viewer(directory=VIEWER, html=True))
    return app
