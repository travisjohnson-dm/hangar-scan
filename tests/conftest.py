import open3d as o3d
import pytest


@pytest.fixture(scope="session")
def box_stl(tmp_path_factory):
    """4 x 4 m box, z from 1 to 3 m, centred over the hangar origin."""
    mesh = o3d.geometry.TriangleMesh.create_box(4, 4, 2)
    mesh.translate((-2, -2, 1))
    mesh.compute_triangle_normals()
    path = tmp_path_factory.mktemp("stl") / "box.stl"
    o3d.io.write_triangle_mesh(str(path), mesh)
    return path
