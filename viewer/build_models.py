"""Builds the GLB models the viewer shows. Run once; the results are committed.

    uv run python viewer/build_models.py <mujoco_menagerie/boston_dynamics_spot> 

Spot: the real robot's meshes and joints from MuJoCo Menagerie (BSD-3, see
models/SPOT_LICENSE). Scanner and tracker: no openly licensed CAD exists, so they are
modelled here to the published dimensions, with their real moving parts. Crane: the
bridge and trolley are cut out of the published hangar model itself.
Units are metres, z up, each origin at the frame the simulator uses.
"""

import json
import shutil
import struct
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

HERE = Path(__file__).parent
OUT = HERE / "models"
MATERIALS = {  # colour, metalness, roughness
    "yellow": ((0.88, 0.60, 0.09), 0.0, 0.45), "black": ((0.035, 0.037, 0.042), 0.1, 0.55),
    "white": ((0.80, 0.81, 0.82), 0.0, 0.38), "grey": ((0.30, 0.32, 0.35), 0.25, 0.5),
    "steel": ((0.62, 0.64, 0.67), 0.9, 0.32), "chrome": ((0.92, 0.93, 0.95), 1.0, 0.07),
    "glass": ((0.02, 0.035, 0.06), 0.4, 0.06), "red": ((0.72, 0.03, 0.03), 0.0, 0.4),
    "screen": ((0.03, 0.20, 0.32), 0.0, 0.15), "crane": ((0.85, 0.50, 0.05), 0.2, 0.5),
}


class Glb:
    def __init__(self):
        self.nodes, self.meshes, self.views, self.accessors, self.blob = [], [], [], [], b""
        self.materials = list(MATERIALS)

    def _array(self, a, target, kind, component):
        self.blob += b"\0" * (-len(self.blob) % 4)
        self.views.append({"buffer": 0, "byteOffset": len(self.blob), "byteLength": a.nbytes, "target": target})
        entry = {"bufferView": len(self.views) - 1, "componentType": component, "count": len(a), "type": kind}
        if kind == "VEC3":
            entry |= {"min": a.min(0).tolist(), "max": a.max(0).tolist()}
        self.blob += a.tobytes()
        self.accessors.append(entry)
        return len(self.accessors) - 1

    def node(self, name, parts=(), at=(0, 0, 0), parent=None):
        """parts: [(material, (vertices, normals, triangles))]"""
        entry = {"name": name, "translation": [float(x) for x in at]}
        if parts:
            by = {}
            for material, mesh in parts:
                by.setdefault(material, []).append(mesh)
            primitives = []
            for material, meshes in by.items():
                v, n, t = join(meshes)
                primitives.append({"attributes": {"POSITION": self._array(v.astype("<f4"), 34962, "VEC3", 5126),
                                                  "NORMAL": self._array(n.astype("<f4"), 34962, "VEC3", 5126)},
                                   "indices": self._array(t.astype("<u4").ravel(), 34963, "SCALAR", 5125),
                                   "material": self.materials.index(material)})
            self.meshes.append({"name": name, "primitives": primitives})
            entry["mesh"] = len(self.meshes) - 1
        self.nodes.append(entry)
        index = len(self.nodes) - 1
        if parent is not None:
            self.nodes[parent].setdefault("children", []).append(index)
        return index

    def save(self, name):
        children = {c for n in self.nodes for c in n.get("children", [])}
        doc = {"asset": {"version": "2.0"}, "scene": 0,
               "scenes": [{"nodes": [i for i in range(len(self.nodes)) if i not in children]}],
               "nodes": self.nodes, "meshes": self.meshes, "accessors": self.accessors, "bufferViews": self.views,
               "buffers": [{"byteLength": len(self.blob)}],
               "materials": [{"name": m, "doubleSided": True, "pbrMetallicRoughness": {
                   "baseColorFactor": [*c, 1], "metallicFactor": k, "roughnessFactor": r}}
                   for m, (c, k, r) in MATERIALS.items()]}
        text = json.dumps(doc, separators=(",", ":")).encode()
        text += b" " * (-len(text) % 4)
        blob = self.blob + b"\0" * (-len(self.blob) % 4)
        with open(OUT / name, "wb") as f:
            f.write(struct.pack("<4sII", b"glTF", 2, 28 + len(text) + len(blob)))
            f.write(struct.pack("<I4s", len(text), b"JSON") + text + struct.pack("<I4s", len(blob), b"BIN\0") + blob)
        print(name, round((OUT / name).stat().st_size / 1e6, 2), "MB", sum(a["count"] for a in self.accessors if a["type"] == "SCALAR") // 3, "triangles")


def join(meshes):
    v, n, t, k = [], [], [], 0
    for a, b, c in meshes:
        v.append(a), n.append(b), t.append(c + k)
        k += len(a)
    return np.concatenate(v), np.concatenate(n), np.concatenate(t)


def axis_matrix(axis):
    return {"z": np.eye(3), "x": np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0.0]]), "y": np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0.0]])}[axis]


def lathe(profile, at=(0, 0, 0), axis="z", segments=48):
    """Turns a list of (radius, height) about an axis; every step gets its own facet."""
    a = np.linspace(0, 2 * np.pi, segments + 1)
    ring = np.column_stack([np.cos(a), np.sin(a), np.zeros_like(a)])
    out = []
    for (r0, z0), (r1, z1) in zip(profile[:-1], profile[1:]):
        length = np.hypot(r1 - r0, z1 - z0)
        if length < 1e-9:
            continue
        normal = ring * (z1 - z0) / length + [0, 0, (r0 - r1) / length]
        v = np.vstack([ring * r0 + [0, 0, z0], ring * r1 + [0, 0, z1]])
        i, n = np.arange(segments), segments + 1
        t = np.vstack([np.column_stack([i, i + 1, i + n]), np.column_stack([i + 1, i + n + 1, i + n])])
        out.append((v, np.vstack([normal, normal]), t))
    v, n, t = join(out)
    m = axis_matrix(axis)
    return v @ m.T + at, n @ m.T, t


def cylinder(r, h, at=(0, 0, 0), axis="z", edge=0.002, segments=48):
    e = min(edge, r / 3, h / 3)
    return lathe([(0, -h / 2), (r - e, -h / 2), (r, -h / 2 + e), (r, h / 2 - e), (r - e, h / 2), (0, h / 2)], at, axis, segments)


def ball(r, at):
    a = np.linspace(-np.pi / 2, np.pi / 2, 17)
    v, _, t = lathe([(r * np.cos(x), r * np.sin(x)) for x in a], segments=24)
    return v + at, v / np.linalg.norm(v, axis=1)[:, None], t


def box(size, at=(0, 0, 0), r=0.01, n=5):
    """Box with rounded edges."""
    half, inner = np.array(size) / 2, np.array(size) / 2 - min(r, min(size) / 2 - 1e-5)
    r = half[0] - inner[0]
    s = np.r_[-1 - np.linspace(1, 0, n), 1 + np.linspace(0, 1, n)]  # corner bands at each end
    g, h = np.meshgrid(s, s, indexing="ij")
    out = []
    for k in range(3):
        for sign in (-1, 1):
            p = np.zeros((g.size, 3))
            p[:, k], p[:, (k + 1) % 3], p[:, (k + 2) % 3] = sign * 2, g.ravel(), h.ravel()
            # Within a band, march along the corner arc.
            ext = np.clip(np.abs(p) - 1, 0, 1) * np.sign(p)
            normal = ext / np.linalg.norm(ext, axis=1)[:, None]
            v = np.sign(p) * inner + r * normal
            m = len(s)
            i, j = (q.ravel() for q in np.meshgrid(np.arange(m - 1), np.arange(m - 1), indexing="ij"))
            q = i * m + j
            t = np.vstack([np.column_stack([q, q + m, q + 1]), np.column_stack([q + m, q + m + 1, q + 1])])
            out.append((v, normal, t if sign > 0 else t[:, ::-1]))
    v, normal, t = join(out)
    return v + at, normal, t


def strut(a, b, r):
    """Round bar between two points."""
    a, b = np.array(a, float), np.array(b, float)
    z = (b - a) / np.linalg.norm(b - a)
    x = np.cross(z, [0, 0, 1.0] if abs(z[2]) < 0.9 else [1.0, 0, 0])
    x /= np.linalg.norm(x)
    m = np.column_stack([x, np.cross(z, x), z])
    v, n, t = cylinder(r, np.linalg.norm(b - a), segments=20)
    return v @ m.T + (a + b) / 2, n @ m.T, t


def spot(folder: Path):
    def part(name):
        m = o3d.io.read_triangle_mesh(str(folder / "assets" / f"{name}.obj"))
        if not m.has_vertex_normals():
            m.compute_vertex_normals()
        v, n, t = np.asarray(m.vertices), np.asarray(m.vertex_normals), np.asarray(m.triangles)
        # Share corners at the same place that face roughly the same way.
        key = np.hstack([np.round(v, 4), np.round(n * 1.5)])
        _, first, index = np.unique(key, axis=0, return_index=True, return_inverse=True)
        mean = np.column_stack([np.bincount(index.ravel(), n[:, k]) for k in range(3)])
        return v[first], mean / np.maximum(np.linalg.norm(mean, axis=1), 1e-9)[:, None], index.ravel()[t]

    g = Glb()
    body = g.node("body", [("black", part("body_0")), ("yellow", part("body_1"))])
    for leg, side, front in (("fl", 1, 1), ("fr", -1, 1), ("hl", 1, -1), ("hr", -1, -1)):
        full = ("front_" if front > 0 else "rear_") + ("left" if side > 0 else "right")
        hip = g.node(f"{leg}_hx", [("black", part(f"{full}_hip"))], (front * 0.29785, side * 0.055, 0), body)
        upper = g.node(f"{leg}_hy", [("yellow", part(f"{full}_upper_leg_0")), ("black", part(f"{full}_upper_leg_1"))],
                       (0, side * 0.1108, 0), hip)
        g.node(f"{leg}_kn", [("black", part(f"{full}_lower_leg"))], (0.025, 0, -0.32), upper)
    g.save("spot.glb")
    shutil.copy(folder / "LICENSE", OUT / "SPOT_LICENSE")


def spot_payload():
    """Scanner mount, computer and reflector posts, in the robot frame (floor at 0)."""
    g, top = Glb(), 0.554
    parts = [("grey", box((0.62, 0.17, 0.012), (0, 0, top + 0.012), 0.003)),
             ("black", box((0.20, 0.15, 0.06), (-0.22, 0, top + 0.048), 0.008)),
             ("steel", cylinder(0.05, 0.02, (0, 0, top + 0.028))),
             ("black", cylinder(0.038, 0.04, (0, 0, top + 0.056))),
             ("steel", cylinder(0.052, 0.016, (0, 0, 0.64)))]
    for x, y in ((0.45, 0), (-0.45, 0.2), (-0.45, -0.2)):
        parts += [("grey", strut((np.sign(x) * 0.29, y * 0.3, top + 0.012), (x, y, top + 0.012), 0.008)),
                  ("steel", strut((x, y, top + 0.008), (x, y, 0.645), 0.007))]
    g.node("payload", parts)
    g.save("spot_payload.glb")


def scanner():
    """Leica RTC500 envelope, 121 x 240 x 254 mm, origin at the mirror centre."""
    g = Glb()
    base = g.node("base", [("black", lathe([(0, -0.150), (0.052, -0.150), (0.056, -0.146), (0.056, -0.130), (0.048, -0.126), (0, -0.126)]))])
    parts = [("white", box((0.240, 0.121, 0.066), (0, 0, -0.092), 0.016))]
    for s in (-1, 1):
        parts += [("white", box((0.078, 0.121, 0.200), (s * 0.081, 0, 0.004), 0.020)),
                  ("black", box((0.004, 0.092, 0.150), (s * 0.1195, 0, 0.006), 0.0018)),
                  ("red", box((0.079, 0.1225, 0.006), (s * 0.081, 0, -0.052), 0.0028)),
                  ("steel", cylinder(0.030, 0.006, (s * 0.041, 0, 0), "x")),
                  ("glass", cylinder(0.011, 0.006, (s * 0.085, 0.0605, 0.062), "y")),
                  ("black", cylinder(0.015, 0.003, (s * 0.085, 0.0605, 0.062), "y")),
                  ("glass", cylinder(0.011, 0.006, (s * 0.085, -0.0605, 0.062), "y")),
                  ("black", cylinder(0.015, 0.003, (s * 0.085, -0.0605, 0.062), "y"))]
    parts += [("screen", box((0.060, 0.003, 0.040), (0.081, -0.0605, 0.012), 0.0012)),
              ("black", box((0.068, 0.002, 0.048), (0.081, -0.0600, 0.012), 0.0008)),
              ("black", box((0.082, 0.085, 0.010), (0, 0, -0.056), 0.003))]
    head = g.node("head", parts, parent=base)
    mirror = [("black", cylinder(0.026, 0.070, (0, 0, 0), "x")), ("chrome", cylinder(0.020, 0.004, (0, 0, 0.025), "z"))]
    g.node("mirror", mirror, parent=head)
    g.save("scanner.glb")


def tracker():
    """Leica AT960 class tracker on an instrument stand 1.2 m tall, origin at the head."""
    g = Glb()
    stand = [("black", cylinder(0.045, 0.80, (0, 0, -0.66))), ("steel", cylinder(0.034, 0.16, (0, 0, -0.30))),
             ("black", cylinder(0.085, 0.030, (0, 0, -0.235)))]
    for a in np.radians([90, 210, 330]):
        foot = np.array([0.42 * np.cos(a), 0.42 * np.sin(a), -1.17])
        stand += [("black", strut((0, 0, -0.75), foot, 0.018)), ("grey", strut((0, 0, -1.08), foot * [0.75, 0.75, 1] + [0, 0, 0.06], 0.010)),
                  ("black", cylinder(0.045, 0.03, foot + [0, 0, -0.015]))]
    stand += [("white", lathe([(0, -0.222), (0.108, -0.222), (0.115, -0.212), (0.115, -0.150), (0.100, -0.128), (0, -0.128)])),
              ("red", cylinder(0.1165, 0.006, (0, 0, -0.170)))]
    base = g.node("base", stand)
    yaw = g.node("head", [("black", cylinder(0.075, 0.022, (0, 0, -0.120)))] + [
        p for s in (-1, 1) for p in (("white", box((0.170, 0.050, 0.230), (0, s * 0.102, -0.010), 0.022)),
                                     ("black", cylinder(0.045, 0.006, (0, s * 0.129, 0), "y")))]
                 + [("white", box((0.170, 0.250, 0.040), (0, 0, -0.100), 0.016)),
                    ("black", strut((0, -0.085, 0.120), (0, 0.085, 0.120), 0.011))], parent=base)
    g.node("optics", [("grey", box((0.180, 0.140, 0.150), (0, 0, 0), 0.030)), ("black", cylinder(0.046, 0.030, (0.095, 0, 0), "x")),
                      ("glass", cylinder(0.036, 0.034, (0.096, 0, 0), "x")), ("glass", cylinder(0.012, 0.012, (0.090, 0, 0.056), "x")),
                      ("red", box((0.100, 0.1415, 0.006), (-0.01, 0, 0.045), 0.002))], parent=yaw)
    g.save("tracker.glb")


def scan_head():
    """Stabilised head on the hoist hook, origin at the hook link of the simulator."""
    g = Glb()
    parts = [("crane", box((0.20, 0.13, 0.20), (0, 0, 0.30), 0.03)), ("steel", cylinder(0.075, 0.036, (0, 0, 0.36), "y")),
             ("black", cylinder(0.02, 0.15, (0, 0, 0.36), "y")), ("steel", cylinder(0.030, 0.16, (0, 0, 0.14))),
             ("grey", cylinder(0.185, 0.020, (0, 0, 0.065))), ("black", box((0.40, 0.26, 0.16), (0, 0, -0.03), 0.03)),
             ("grey", cylinder(0.185, 0.020, (0, 0, -0.125))), ("steel", cylinder(0.032, 0.12, (0, 0, -0.19))),
             ("grey", cylinder(0.100, 0.018, (0, 0, -0.245))), ("black", cylinder(0.060, 0.045, (0, 0, -0.275)))]
    for s in (-1, 1):  # reaction wheels that hold it still
        parts += [("steel", cylinder(0.100, 0.06, (s * 0.31, 0, -0.03), "x")), ("black", cylinder(0.112, 0.03, (s * 0.31, 0, -0.03), "x")),
                  ("white", cylinder(0.040, 0.075, (s * 0.31, 0, -0.03), "x")), ("steel", strut((s * 0.18, 0, -0.03), (s * 0.29, 0, -0.03), 0.02))]
    for x, y in ((0.45, 0), (-0.30, 0.40), (-0.30, -0.40)):
        u = np.array([x, y]) / np.hypot(x, y)
        parts += [("grey", strut((*u * 0.09, -0.245), (x, y, -0.285), 0.010)), ("steel", cylinder(0.02, 0.012, (x, y, -0.287)))]
    g.node("scan_head", parts)
    g.save("scan_head.glb")


def reflector():
    """1.5 inch spherically mounted reflector in a drift nest."""
    g = Glb()
    g.node("reflector", [("chrome", ball(0.01905, np.zeros(3))), ("black", lathe([(0, -0.030), (0.018, -0.030), (0.018, -0.018), (0.013, -0.012), (0, -0.012)]))])
    g.save("reflector.glb")


def crane():
    """Cut the crane out of the hangar model; the viewer moves these parts."""
    from crane_parts import split  # same rule as the exporter

    m = o3d.io.read_triangle_mesh(str(HERE.parent / "assets" / "hangar.stl"))
    corners = np.asarray(m.vertices)[np.asarray(m.triangles)]
    bridge, trolley = split(corners)
    for name, mask in (("bridge", bridge), ("trolley", trolley)):
        c = corners[mask & (corners[..., 2].min(1) > 20.8)]  # the scan head replaces the old hook
        n = np.cross(c[:, 1] - c[:, 0], c[:, 2] - c[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
        print(name, mask.sum(), c.min((0, 1)).round(2), c.max((0, 1)).round(2))
        g = Glb()
        g.node(name, [("crane" if name == "bridge" else "grey", (c.reshape(-1, 3), np.repeat(n, 3, 0), np.arange(3 * len(c)).reshape(-1, 3)))])
        g.save(f"crane_{name}.glb")


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    sys.path.insert(0, str(HERE))
    spot(Path(sys.argv[1]))
    for make in (spot_payload, scanner, tracker, scan_head, reflector, crane):
        make()
