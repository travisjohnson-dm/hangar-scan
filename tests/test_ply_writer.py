import numpy as np
import open3d as o3d
import pytest

from pipeline.ply_writer import PlyWriter
from sim.scorer import stream_ply


def test_round_trip_in_chunks(tmp_path):
    rng = np.random.default_rng(0)
    chunks = [rng.uniform(-40, 40, (n, 3)).astype(np.float32) for n in (1000, 0, 2345)]
    path = tmp_path / "out.ply"
    with PlyWriter(path) as w:
        for tag, c in enumerate(chunks):
            w.write(c, tag)
    expected = np.concatenate(chunks)

    np.testing.assert_array_equal(np.concatenate(list(stream_ply(path, chunk=700))), expected)
    cloud = o3d.t.io.read_point_cloud(str(path))  # an independent reader agrees
    np.testing.assert_array_equal(cloud.point.positions.numpy(), expected)
    tags = cloud.point["sensor"].numpy().ravel()
    assert (tags[:1000] == 0).all() and (tags[1000:] == 2).all()
    assert not list(tmp_path.glob("*.partial"))


def test_failed_run_leaves_no_output(tmp_path):
    path = tmp_path / "out.ply"
    with pytest.raises(RuntimeError), PlyWriter(path) as w:
        w.write(np.zeros((5, 3)))
        raise RuntimeError
    assert not path.exists()


def test_rejects_bad_input(tmp_path):
    with PlyWriter(tmp_path / "out.ply") as w:
        for bad, tag in [(np.zeros((3, 2)), 0), (np.full((1, 3), np.nan), 0), (np.zeros((1, 3)), 256)]:
            with pytest.raises(ValueError):
                w.write(bad, tag)
