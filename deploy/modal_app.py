"""Modal app: one small always-reachable web server, and a big machine per scan.

    uv run --group deploy modal deploy -m deploy.modal_app
"""

import modal

FOLDERS = ("config", "deploy", "interface", "pipeline", "runner", "sim", "viewer")

image = (
    modal.Image.debian_slim(python_version="3.11")
    .apt_install("libgl1", "libgomp1", "libx11-6", "libegl1")
    .uv_sync(groups=["deploy"], frozen=True)
)
for name in FOLDERS:
    image = image.add_local_dir(name, f"/root/{name}", ignore=["**/__pycache__"])
image = image.add_local_file("assets/hangar.stl", "/root/assets/hangar.stl")

app = modal.App("hangar-scan", image=image, secrets=[modal.Secret.from_name("hangar-scan-r2")])


@app.function(cpu=16, memory=32768, timeout=4 * 3600, max_containers=4, retries=1)
def scan(run: str) -> None:
    from deploy.store import Store
    from deploy.worker import scan as work

    work(Store(), run)


@app.function(min_containers=1, timeout=150)
@modal.concurrent(max_inputs=50)
@modal.asgi_app()
def web():
    from deploy.store import Store
    from deploy.web import create

    return create(Store(), lambda run: scan.spawn(run))
