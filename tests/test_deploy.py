"""The hosted web app and its worker, with a folder standing in for the bucket."""

import json
import shutil
import threading
import time
from concurrent.futures import ThreadPoolExecutor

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

    def claim(self, key):
        (self.root / key).parent.mkdir(parents=True, exist_ok=True)
        try:
            (self.root / key).open("xb").close()
        except FileExistsError:
            return False
        return True

    def delete(self, key):
        (self.root / key).unlink(missing_ok=True)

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
    assert len(run.rsplit("-", 1)[1]) == 16 and ask.get("/api/runs").json() == []  # private: only its link opens it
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
    assert not started and not store.runs() and not list(store.root.glob("slots/*/*"))


def test_daily_limit_holds_for_simultaneous_uploads(site, box_stl, monkeypatch):
    ask, store, started = site
    monkeypatch.setattr(web, "RUNS_PER_DAY", 3)
    data, gate = box_stl.read_bytes(), threading.Barrier(12)

    def post(_):
        gate.wait()
        return ask.post("/api/runs?name=x.stl", content=data, headers=VIEWER).status_code

    with ThreadPoolExecutor(12) as pool:
        codes = sorted(pool.map(post, range(12)))
    assert codes == [201] * 3 + [429] * 9
    assert len(started) == len(store.runs()) == 3


def test_bucket_gives_a_slot_to_one_caller_only(monkeypatch):
    from botocore.exceptions import ClientError
    from botocore.stub import Stubber

    from deploy.store import Store

    for name in ("R2_BUCKET", "R2_ACCOUNT_ID", "R2_ACCESS_KEY_ID", "R2_SECRET_ACCESS_KEY"):
        monkeypatch.setenv(name, "x")
    store = Store()
    wanted = {"Bucket": "x", "Key": "slots/d/0", "Body": b"", "IfNoneMatch": "*"}
    with Stubber(store.s3) as bucket:
        bucket.add_response("put_object", {}, wanted)
        bucket.add_client_error("put_object", "PreconditionFailed", http_status_code=412, expected_params=wanted)
        bucket.add_client_error("put_object", "InternalError", http_status_code=500, expected_params=wanted)
        assert store.claim("slots/d/0") and not store.claim("slots/d/0")
        with pytest.raises(ClientError):  # an unclear answer must not start a scan
            store.claim("slots/d/0")


def waiting(store, **more):
    store.put("runs/a/status.json", json.dumps({"state": "waiting", "fleet": "A", "updated": time.time(), **more}).encode())
    return lambda: json.loads(store.get("runs/a/status.json"))


def test_a_scan_is_stopped_when_its_time_is_up(site, box_stl, monkeypatch):
    _, store, _ = site
    status = waiting(store)
    store.put("runs/a/input.stl", box_stl.read_bytes())
    monkeypatch.setattr(worker, "BUDGET_S", 3)
    began = time.time()
    worker.scan(store, "a", 0.5)
    assert time.time() - began < 15
    assert status()["state"] == "failed" and "longer" in status()["error"]


def test_a_restarted_machine_gets_no_extra_time(site, monkeypatch):
    _, store, _ = site
    started = time.time() - worker.BUDGET_S - 1
    status = waiting(store, state="running", started=started)
    monkeypatch.setattr(worker.subprocess, "Popen", lambda *a, **k: pytest.fail("started another scan"))
    worker.scan(store, "a")
    assert status()["state"] == "failed" and status()["started"] == started


def test_keeps_other_files_private(site):
    ask, store, _ = site
    store.put("runs/a/status.json", json.dumps({"state": "done", "updated": 0}).encode())
    store.put("runs/a/console.txt", b"x")
    store.put("secret", b"x")
    for path in ("/runs/a/console.txt", "/runs/a/playback/status.json", "/runs/..%2F/secret", "/api/runs/..%2Fa", "/deploy/web.py"):
        assert ask.get(path).status_code == 404, path


PLAIN = {"Accept-Encoding": "identity"}


def test_viewer_files_are_compressed_and_cached(site):
    ask, _, _ = site
    for path, rule in (("/", web.ASK_FIRST), ("/app.js", web.ASK_FIRST), ("/models/spot.glb", web.A_DAY), ("/vendor/three.module.min.js", web.A_DAY)):
        small, plain = ask.get(path), ask.get(path, headers=PLAIN)
        assert small.headers["content-encoding"] == "gzip" and "content-encoding" not in plain.headers
        assert small.content == plain.content  # the client unpacks it
        assert int(small.headers["content-length"]) < 0.7 * len(plain.content)
        assert small.headers["content-type"] == plain.headers["content-type"]
        assert small.headers["cache-control"] == plain.headers["cache-control"] == rule
        again = ask.get(path, headers={"If-None-Match": small.headers["etag"]})
        assert again.status_code == 304 and not again.content
    assert ask.get("/nothing.js").status_code == 404


def test_playback_is_compressed_once_and_kept(site, monkeypatch):
    ask, store, _ = site
    data = b"points " * 1000
    store.put("runs/a/playback/points.bin", data)
    path = "/runs/a/playback/points.bin"
    assert ask.get(path, headers=PLAIN).content == data
    assert store.get("runs/a/playback/points.bin.gz") is None
    first = ask.get(path)
    assert first.content == data and first.headers["content-encoding"] == "gzip" and first.headers["cache-control"] == web.FOREVER
    monkeypatch.setattr(web.gzip, "compress", lambda *_: pytest.fail("compressed again"))
    assert ask.get(path).content == data
    missing = ask.get("/runs/a/playback/object.stl")
    assert missing.status_code == 404 and "cache-control" not in missing.headers
    assert ask.get(path + ".gz").status_code == 404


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


def test_live_snapshots_are_shared_and_served(site, tmp_path):
    ask, store, _ = site
    run = "20261221-000000-live-abc123"
    store.put(f"runs/{run}/status.json", json.dumps({"state": "running", "fleet": "A", "updated": time.time()}).encode())
    folder, shared = tmp_path / "live", {}
    folder.mkdir()
    for name in ("object.stl", "hangar.stl"):
        (folder / name).write_bytes(b"solid x")
    for n in (1, 2, 3):
        (folder / f"points-{n}.bin").write_bytes(bytes(9 * n))
        (folder / "scene.json").write_text(json.dumps({"snapshot": n, "points_file": f"points-{n}.bin", "live": True}))
        worker.share_live(store, f"runs/{run}/", folder, shared)
        worker.share_live(store, f"runs/{run}/", folder, shared)  # nothing new: nothing sent
    assert store.get(f"runs/{run}/live/points-1.bin") is None  # only the newest two are kept
    base = ask.get(f"/api/runs/{run}").json()["base"]
    assert base == f"/runs/{run}/live/"
    reply = ask.get(base + "scene.json")
    assert reply.status_code == 200 and reply.json()["snapshot"] == 3 and reply.headers["cache-control"] == "no-store"
    assert ask.get(base + "points-3.bin").content == bytes(27)
    for bad in ("points-1.bin", "input.stl", "status.json", "..%2Fstatus.json"):
        assert ask.get(base + bad).status_code == 404
    assert ask.get(f"/runs/{run}/output.ply").status_code == 404  # not finished


def test_only_sample_runs_are_listed_and_stuck_queues_fail(site, monkeypatch):
    ask, store, _ = site
    for run in ("20261220-180040-b787_10-a8a372", "someone-elses-run"):
        store.put(f"runs/{run}/status.json", json.dumps({"state": "done", "updated": time.time()}).encode())
    assert [r["id"] for r in ask.get("/api/runs").json()] == ["20261220-180040-b787_10-a8a372"]
    assert ask.get("/api/runs/someone-elses-run").json()["state"] == "done"
    store.put("runs/queued/status.json", json.dumps({"state": "waiting", "updated": time.time() - web.WAITING_S - 1}).encode())
    assert ask.get("/api/runs/queued").json()["state"] == "failed"
