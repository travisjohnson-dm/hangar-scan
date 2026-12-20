"""The local web app: what it serves, and what it refuses."""

import json
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

from runner import serve


@pytest.fixture
def site(tmp_path, monkeypatch):
    started = []

    class Idle:
        state: dict = {}

        def add(self, name, stl, fleet):
            self.state[name] = "waiting"
            started.append((name, stl, fleet))

    (tmp_path / "runs").mkdir()
    (tmp_path / "secret.txt").write_text("no")
    monkeypatch.setattr(serve, "RUNS", tmp_path / "runs")
    monkeypatch.setattr(serve, "jobs", Idle(), raising=False)
    server = ThreadingHTTPServer(("127.0.0.1", 0), serve.Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def ask(path, data=None, headers=None):
        request = urllib.request.Request(f"http://127.0.0.1:{server.server_port}{path}", data, headers or {})
        try:
            with urllib.request.urlopen(request) as reply:
                return reply.status, reply.read()
        except urllib.error.HTTPError as error:
            return error.code, error.read()

    yield ask, started
    server.shutdown()
    server.server_close()


def test_serves_the_viewer_and_nothing_outside(site):
    ask, _ = site
    assert b"Hangar Scan" in ask("/")[1]
    assert ask("/api/runs") == (200, b"[]")
    for path in ("/runs/../secret.txt", "/runs/%2e%2e/secret.txt", "/../CLAUDE.md", "/runs/", "/models/"):
        assert ask(path)[0] == 404


def test_upload_starts_a_run(site, box_stl):
    ask, started = site
    status, body = ask("/api/runs?fleet=B&name=..%2F..%2Fmy%20part.stl", box_stl.read_bytes(), {"X-Requested-With": "viewer"})
    assert status == 201 and json.loads(body)["state"] == "waiting"
    (name, stl, fleet), = started
    assert fleet == "B" and stl.parent.parent == serve.RUNS and stl.read_bytes() == box_stl.read_bytes()


def test_refuses_bad_uploads(site, box_stl):
    ask, started = site
    good = {"X-Requested-With": "viewer"}
    assert ask("/api/runs?fleet=A&name=x.stl", b"not an stl" * 20, good)[0] == 400
    assert ask("/api/runs?fleet=Z&name=x.stl", box_stl.read_bytes(), good)[0] == 400
    assert ask("/api/runs?fleet=A&name=x.stl", box_stl.read_bytes())[0] == 404  # another site's form
    assert not started and not list(serve.RUNS.iterdir())
