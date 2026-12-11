import numpy as np

from pedicel import pedicel_mesh


def test_pedicel_endpoints():
    start = np.array([0.0, 0.0, 0.0])
    end = np.array([0.025, 0.0, -0.01])
    end_dir = np.array([0.0, 0.0, -1.0])
    n, n_side = 16, 8
    pts, counts, idx, nrm = pedicel_mesh(start, end, end_dir, radius=0.0013, n=n, n_side=n_side)
    rings = pts.reshape(n, n_side, 3)
    centers = rings.mean(axis=1)
    np.testing.assert_allclose(centers[0], start, atol=1e-7)
    np.testing.assert_allclose(centers[-1], end, atol=1e-7)
    assert len(counts) == (n - 1) * n_side and np.all(counts == 4)
    assert len(idx) == 4 * len(counts) and idx.max() == n * n_side - 1
    r = np.linalg.norm(rings - centers[:, None, :], axis=2)
    np.testing.assert_allclose(r, 0.0013, rtol=1e-4)
    np.testing.assert_allclose(np.linalg.norm(nrm, axis=1), 1.0, atol=1e-5)


def test_pedicel_end_tangent_follows_end_dir():
    start, end = np.zeros(3), np.array([0.02, 0.01, -0.015])
    end_dir = np.array([0.2, 0.0, -1.0])
    end_dir /= np.linalg.norm(end_dir)
    pts, *_ = pedicel_mesh(start, end, end_dir, n=32)
    c = pts.reshape(32, 8, 3).mean(1)
    tan = c[-1] - c[-2]
    tan /= np.linalg.norm(tan)
    assert tan @ end_dir > 0.95


def test_pedicel_sags_below_chord():
    # 끝 방향을 현(chord) 방향으로 두면 처짐(sag)만 남는다 → 가운데가 직선보다 아래
    start, end = np.zeros(3), np.array([0.025, 0.0, -0.01])
    pts, *_ = pedicel_mesh(start, end, end - start, n=17)
    c = pts.reshape(17, 8, 3).mean(1)
    assert c[8][2] < (start[2] + end[2]) / 2 - 1e-4
