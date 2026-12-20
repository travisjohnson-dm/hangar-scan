"""The hosted web app and its worker, with a folder standing in for the bucket."""

import json
import shutil
import time

import pytest

pytest.importorskip("fastapi", reason="needs `uv sync --group deploy`")
from fastapi.testclient import TestClient

from deploy import web, worker

VIEWER = {"X-Requested-With": "viewer"}


class Folder:
    def __init__(self, root):
        self.root = root

    def runs(self):
        return [p.name for p in (self.root / "runs").glob("*")]

    def get(self, key):
        return (self.root / key).read_bytes() if (self.root / key).is_file() else None

    def put(self, key, data):
        (self.root / key).parent.mkdir(parents=True, exist_ok=True)
        (self.root / key).write_bytes(data)

    def download(self, key, path):
        shutil.copy(self.root / key, path)

    def upload(self, key, path):
        self.put(key, path.read_bytes())

    def link(self, key, file_name, seconds):
        assert (self.root / key).is_file()
        return f"https://bucket.example/{key}"


@pytest.fixture
def site(tmp_path):
    store, started = Folder(tmp_path), []
    return TestClient(web.create(store, started.append), follow_redirects=False), store, started


def test_upload_to_download(site, box_stl):
    ask, store, started = site
    assert "Hangar Scan" in ask.get("/").text and ask.get("/api/runs").json() == []
    reply = ask.post("/api/runs?fleet=A&name=..%2Fmy%20box.stl", content=box_stl.read_bytes(), headers=VIEWER)
    run = reply.json()["id"]
    assert reply.status_code == 201 and started == [run] and "my-box" in run
    assert ask.get(f"/api/runs/{run}").json()["state"] == "waiting"
    assert ask.get(f"/runs/{run}/output.ply").status_code == 404  # not finished

    worker.scan(store, run, 0.5, ("--draft", "12"))
    status = ask.get(f"/api/runs/{run}").json()
    # The box's underside, a quarter of it, is 1 m up: too low for Spot and its scanner.
    assert status["state"] == "done" and status["coverage"] > 0.74 and status["scans"] > 1
    for file in web.PLAYBACK:
        assert ask.get(status["base"] + file).status_code == 200
    reply = ask.get(status["cloud"])
    assert reply.status_code == 307 and reply.headers["location"].endswith(f"{run}/output.ply")
    assert store.get(f"runs/{run}/output.ply").startswith(b"ply\nformat binary_little_endian")


def test_refuses_bad_uploads(site, box_stl, monkeypatch):
    ask, store, started = site
    good = box_stl.read_bytes()
    post = lambda data, query="name=x.stl", headers=VIEWER: ask.post(f"/api/runs?{query}", content=data, headers=headers).status_code
    assert post(b"not an stl" * 20) == 400
    assert post(good, "name=x.stl&fleet=Z") == 400
    assert post(good, headers={}) == 404
    monkeypatch.setattr(web, "MAX_UPLOAD", 100)
    assert post(good) == 400
    monkeypatch.undo()
    monkeypatch.setattr(web, "RUNS_PER_DAY", 0)
    assert post(good) == 429
    assert not started and not store.runs()


def test_keeps_other_files_private(site):
    ask, store, _ = site
    store.put("runs/a/status.json", json.dumps({"state": "done", "updated": 0}).encode())
    store.put("runs/a/console.txt", b"x")
    store.put("secret", b"x")
    for path in ("/runs/a/console.txt", "/runs/a/playback/status.json", "/runs/..%2F/secret", "/api/runs/..%2Fa", "/deploy/web.py"):
        assert ask.get(path).status_code == 404, path


def test_a_dead_machine_counts_as_failed(site):
    ask, store, _ = site
    store.put("runs/a/status.json", json.dumps({"state": "running", "updated": time.time() - 2 * web.SILENT_S}).encode())
    assert ask.get("/api/runs/a").json()["state"] == "failed"


def test_a_failed_scan_says_so(site):
    ask, store, _ = site
    store.put("runs/a/status.json", json.dumps({"state": "waiting", "fleet": "A", "updated": time.time()}).encode())
    store.put("runs/a/input.stl", b"solid broken facet")
    worker.scan(store, "a", 0.5)
    assert ask.get("/api/runs/a").json()["state"] == "failed" and store.get("runs/a/console.txt")
