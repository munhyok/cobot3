import numpy as np
import pytest

from berry_shape import make_body_mesh, sample_shape
from qem import point_mesh_distance, qem_simplify


@pytest.fixture(scope="module")
def pair():
    m = make_body_mesh(sample_shape(np.random.default_rng(3)))
    s = qem_simplify(m.points, m.face_vertex_counts, m.face_vertex_indices, m.st, m.normals, target_faces=400)
    return m, s


def test_face_count(pair):
    _, s = pair
    assert 396 <= len(s.face_vertex_counts) <= 400
    assert (s.face_vertex_counts == 3).all()
    assert s.face_vertex_indices.min() >= 0 and s.face_vertex_indices.max() < len(s.points)
    assert len(s.st) == len(s.points) == len(s.normals)


def test_closed_manifold(pair):
    _, s = pair
    # 위치로 합친 정점 기준, 모든 변은 면 2개에 속한다 (구멍·겹침 없음)
    key = {tuple(np.round(p, 7)): i for i, p in enumerate(s.points)}
    w = np.array([key[tuple(np.round(p, 7))] for p in s.points])
    tri = w[s.face_vertex_indices.reshape(-1, 3)]
    e = np.sort(np.concatenate([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]]), axis=1)
    _, cnt = np.unique(e, axis=0, return_counts=True)
    assert (cnt == 2).all()


def test_uv_not_wrapped_or_flipped(pair):
    _, s = pair
    uv = s.st[s.face_vertex_indices.reshape(-1, 3)]
    assert (uv[:, :, 0].max(axis=1) - uv[:, :, 0].min(axis=1)).max() < 0.5  # 이음매를 가로지르는 면 없음
    a = (uv[:, 1, 0] - uv[:, 0, 0]) * (uv[:, 2, 1] - uv[:, 0, 1]) - (uv[:, 2, 0] - uv[:, 0, 0]) * (uv[:, 1, 1] - uv[:, 0, 1])
    assert (np.sign(a[np.abs(a) > 1e-9]) == np.sign(np.median(a))).all()  # UV 접힘 없음


def test_outward_and_close_to_original(pair):
    m, s = pair
    tri = s.points[s.face_vertex_indices.reshape(-1, 3)]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    c = tri.mean(axis=1) - m.points.mean(axis=0)
    assert (np.einsum("ij,ij->i", n, c) > 0).mean() > 0.97  # 바깥을 향함
    d = point_mesh_distance(m.points, s.points, s.face_vertex_indices.reshape(-1, 3))
    assert d.max() < 0.0012, d.max()  # 원본 표면에서 1.2 mm 안
    assert np.isclose(s.points[:, 2].max(), m.points[:, 2].max())  # 끝 극점 보존


def test_deterministic():
    m = make_body_mesh(sample_shape(np.random.default_rng(5)))
    a = qem_simplify(m.points, m.face_vertex_counts, m.face_vertex_indices, m.st, m.normals, target_faces=400)
    b = qem_simplify(m.points, m.face_vertex_counts, m.face_vertex_indices, m.st, m.normals, target_faces=400)
    assert np.array_equal(a.face_vertex_indices, b.face_vertex_indices) and np.allclose(a.points, b.points)
