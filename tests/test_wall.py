"""The wall: pipeline/ must never see the object STL, the simulator, or true poses.

Static checks over the source, plus a runtime check that importing pipeline/
pulls in no sim code. The checker itself is tested against known violations.
"""

import ast
import dataclasses
import inspect
import pkgutil
import re
import subprocess
import sys
from pathlib import Path

import pytest

import interface.messages as messages
import pipeline
from pipeline import hangar_map

ROOT = Path(__file__).resolve().parent.parent

# Allowlist, so a new dependency has to be added here on purpose.
PIPELINE_IMPORTS = set(
    "pipeline interface numpy scipy open3d yaml "
    "abc collections contextlib dataclasses enum functools hashlib heapq itertools json "
    "logging math os pathlib queue time typing warnings".split()
)
MESH_NAMES = re.compile(
    r"^(read_triangle_\w+|load_mesh\w*|trimesh|RaycastingScene|TriangleMesh)$"
)
TRUTH_NAMES = re.compile(r"(^|_)(true|truth|ground_truth|gt)(_|$)", re.I)
DYNAMIC_NAMES = {"__import__", "eval", "exec", "compile", "importlib", "__builtins__"}
FORBIDDEN_TEXT = re.compile(r"\.stl\b|\.obj\b|\.glb\b|assets/samples|b787", re.I)


# The one sanctioned mesh load: the published hangar, which is the robots' map.
HANGAR_MAP = ROOT / "pipeline" / "hangar_map.py"


def violations(source: str, allowed: set[str], hangar_map: bool = False) -> list[str]:
    tree = ast.parse(source)
    found = []
    docstrings = {
        id(node.body[0].value)
        for node in ast.walk(tree)
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef))
        and node.body
        and isinstance(node.body[0], ast.Expr)
    }

    def check_name(name: str, line: int) -> None:
        if MESH_NAMES.match(name) and not hangar_map:
            found.append(f"line {line}: mesh access via {name}")
        if TRUTH_NAMES.search(name):
            found.append(f"line {line}: ground-truth name {name}")
        if name in DYNAMIC_NAMES:
            found.append(f"line {line}: dynamic code via {name}")

    for node in ast.walk(tree):
        line = getattr(node, "lineno", 0)
        if isinstance(node, ast.Import):
            modules = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom):
            # Relative imports stay inside the package at level 1 only.
            modules = [node.module or ""] if node.level == 0 else []
            if node.level > 1:
                found.append(f"line {line}: relative import leaves the package")
        else:
            modules = []
        for module in modules:
            if module.split(".")[0] not in allowed:
                found.append(f"line {line}: import of {module}")
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            for alias in node.names:
                check_name(alias.name.split(".")[-1], line)
        elif isinstance(node, ast.Name):
            check_name(node.id, line)
        elif isinstance(node, ast.Attribute):
            check_name(node.attr, line)
        elif isinstance(node, (ast.arg, ast.keyword)) and node.arg:
            check_name(node.arg, line)
        elif isinstance(node, ast.Constant) and isinstance(node.value, str):
            if id(node) not in docstrings:
                if FORBIDDEN_TEXT.search(node.value) and not (hangar_map and node.value == "hangar.stl"):
                    found.append(f"line {line}: mesh path {node.value!r}")
                check_name(node.value, line)
    return found


def sources(package: str) -> list[Path]:
    return sorted((ROOT / package).rglob("*.py"))


@pytest.mark.parametrize("path", sources("pipeline"), ids=lambda p: str(p.relative_to(ROOT)))
def test_pipeline_is_clean(path):
    assert violations(path.read_text(), PIPELINE_IMPORTS, path == HANGAR_MAP) == []


@pytest.mark.parametrize("path", sources("interface"), ids=lambda p: str(p.relative_to(ROOT)))
def test_interface_is_clean(path):
    assert violations(path.read_text(), PIPELINE_IMPORTS - {"pipeline"}) == []


@pytest.mark.parametrize("path", sources("sim"), ids=lambda p: str(p.relative_to(ROOT)))
def test_sim_does_not_import_pipeline(path):
    """runner/ is the only module allowed to import both sides."""
    for node in ast.walk(ast.parse(path.read_text())):
        names = []
        if isinstance(node, ast.Import):
            names = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom):
            names = [node.module or ""]
        assert not [n for n in names if n.split(".")[0] in ("pipeline", "runner")]


def test_hangar_map_loads_only_the_published_hangar(monkeypatch, tmp_path):
    source = HANGAR_MAP.read_text()
    assert violations(source.replace('"hangar.stl"', '"object.stl"'), PIPELINE_IMPORTS, True)
    assert violations(source, PIPELINE_IMPORTS)  # no other file gets the exception
    assert list(inspect.signature(hangar_map.HangarMap).parameters) == []  # no path to pass in
    other = tmp_path / "other.stl"
    other.write_bytes(b"not the hangar")
    monkeypatch.setattr(hangar_map, "_PATH", other)
    with pytest.raises(ValueError, match="not the published hangar"):
        hangar_map.HangarMap()


def test_messages_carry_no_truth():
    for cls in vars(messages).values():
        if dataclasses.is_dataclass(cls):
            for f in dataclasses.fields(cls):
                assert not re.search(r"true|truth|mesh|geometry|normal|pose", f.name), f.name


def test_importing_pipeline_loads_no_sim_code():
    modules = ["pipeline"] + [
        m.name for m in pkgutil.walk_packages(pipeline.__path__, "pipeline.")
    ]
    code = (
        "import importlib, sys\n"
        "def audit(event, args):\n"
        "    if event == 'open' and str(args[0]).lower().endswith('.stl'):\n"
        "        raise SystemExit(f'opened {args[0]}')\n"
        "sys.addaudithook(audit)\n"
        f"for m in {modules!r}: importlib.import_module(m)\n"
        "bad = [m for m in sys.modules if m.split('.')[0] in ('sim', 'runner', 'trimesh')]\n"
        "sys.exit(f'loaded {bad}' if bad else 0)\n"
    )
    result = subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize(
    "bad",
    [
        "import sim",
        "from sim.scene import Scene",
        "import runner.main",
        "from .. import sim",
        "import trimesh",
        "import importlib",
        "__import__('sim')",
        "exec('import sim')",
        "import open3d as o3d\no3d.io.read_triangle_mesh(path)",
        "from open3d.io import read_triangle_mesh as innocent",
        "getattr(io, 'read_triangle_mesh')(path)",
        "open('assets/samples/b787_10.stl', 'rb')",
        "open('part.STL', 'rb')",
        "x = packet.true_pose",
        "def f(ground_truth_pose): pass",
    ],
)
def test_checker_catches(bad):
    assert violations(bad, PIPELINE_IMPORTS)


def test_checker_accepts_normal_code():
    ok = '"""Never reads an .stl file."""\nimport numpy as np\nx = np.eye(4)\ny = True\n'
    assert violations(ok, PIPELINE_IMPORTS) == []
