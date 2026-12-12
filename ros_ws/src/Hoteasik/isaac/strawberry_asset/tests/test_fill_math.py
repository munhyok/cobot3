import numpy as np
import pytest

from berry_shape import make_body_mesh, sample_shape
from box_math import BoxDims
from fill_math import (BerrySpec, collision_heightmap, decimate_ring_mesh, ellipsoid_bottom_top, ellipsoid_matrix,
                       fill_box, inside_inner, make_clump, make_clump_set, placed_surface_points)

SPECS = [BerrySpec(idx=i, length=L, radius=r) for i, (L, r) in enumerate(
    [(0.031, 0.0158), (0.0345, 0.018), (0.034, 0.0175), (0.028, 0.017), (0.037, 0.0185), (0.0446, 0.019),
     (0.033, 0.016), (0.0423, 0.0185), (0.0375, 0.0175), (0.0358, 0.017), (0.0463, 0.021), (0.0454, 0.0205),
     (0.0444, 0.02), (0.0461, 0.019)])]


@pytest.fixture(scope="module")
def clumps():
    return [make_clump(SPECS, np.random.default_rng([0, k])) for k in range(6)]


def test_decimate_faces():
    m = make_body_mesh(sample_shape(np.random.default_rng(0)))
    lp = decimate_ring_mesh(m.points, m.normals, m.st)
    assert 700 <= len(lp.counts) <= 900
    assert lp.counts.sum() == len(lp.indices)
    assert lp.indices.min() >= 0 and lp.indices.max() < len(lp.points)
    assert len(lp.st) == len(lp.points) == len(lp.normals)
    # 원본 극점·끝 링이 보존돼 길이가 같다
    assert np.isclose(lp.points[:, 2].max(), m.points[:, 2].max())


def test_ellipsoid_bottom_top():
    R = np.eye(3)
    A = ellipsoid_matrix(R, 0.02, 0.03)  # 반지름 0.02, 길이 0.03 (축 = Z)
    zb, zt = ellipsoid_bottom_top(np.array([0.0, 0.0, 0.1]), A, np.array([0.0, 0.05]), np.array([0.0, 0.0]))
    assert np.isclose(zb[0], 0.1 - 0.015) and np.isclose(zt[0], 0.1 + 0.015)
    assert np.isnan(zb[1]) and np.isnan(zt[1])


def test_clump_inside_tile(clumps):
    for c in clumps:
        p = placed_surface_points(c.placed, SPECS)
        assert np.abs(p[:, 0]).max() <= c.tile[0] / 2 + 1e-4
        assert np.abs(p[:, 1]).max() <= c.tile[1] / 2 + 1e-4
        assert p[:, 2].min() >= -1e-4
        assert 8 <= len(c.placed) <= 16


def test_clump_overlap_small(clumps):
    for c in clumps:
        for i, a in enumerate(c.placed):
            pa = placed_surface_points([a], SPECS)
            for j, b in enumerate(c.placed):
                if i == j:
                    continue
                q = np.einsum("ni,ij,nj->n", pa - b.center, b.A, pa - b.center)
                depth = (1 - np.sqrt(np.clip(q, 0, 1))) * SPECS[b.spec_i].radius
                assert depth.max() <= 0.002, (i, j, depth.max())


def test_clump_deterministic():
    a = make_clump(SPECS, np.random.default_rng([0, 3]))
    b = make_clump(SPECS, np.random.default_rng([0, 3]))
    assert all(np.allclose(x.origin, y.origin) and np.allclose(x.rot, y.rot) for x, y in zip(a.placed, b.placed))


# ---------- 상자 채우기 (평균 높이 기준) ----------

TARGETS = (0.020, 0.040, 0.060, 0.080)  # 상자 높이 80 mm 의 25·50·75·100 %


@pytest.fixture(scope="module")
def cset(clumps):
    return make_clump_set(clumps, np.random.default_rng(7))


@pytest.fixture(scope="module")
def fills(cset):
    d = BoxDims()
    return {(t, s): fill_box(cset, d, t, np.random.default_rng([int(t * 1000), s]), specs=SPECS)
            for t in TARGETS for s in range(3)}


def test_sparse_variants(clumps, cset):
    assert len(cset.clumps) == len(clumps) * 4
    for c, f, b in zip(cset.clumps, cset.frac, cset.base):
        n_full = len(clumps[b].placed)
        assert len(c.placed) == max(1, round(n_full * f))
        # 남은 딸기는 원래 뭉치의 딸기 그대로 (위치 동일)
        full_origins = {tuple(np.round(p.origin, 9)) for p in clumps[b].placed}
        assert all(tuple(np.round(p.origin, 9)) in full_origins for p in c.placed)
    # 같은 원본에서 비율이 클수록 딸기가 포함 관계 (평균 높이가 단조 증가)
    for b in range(len(clumps)):
        sets = [{tuple(np.round(p.origin, 9)) for p in cset.clumps[i].placed} for i in cset.options(b)]
        assert all(a <= b_ for a, b_ in zip(sets, sets[1:]))


def test_fill_mean_height(fills):
    for (t, s), f in fills.items():
        assert abs(f.height.mean() - t) <= 0.003, (t, s, f.height.mean())


def test_fill_inside_walls(cset, fills):
    d = BoxDims()
    for f in fills.values():
        p = f.world_points(cset.clumps, SPECS)
        ok = inside_inner(d, p[:, 0], p[:, 1], p[:, 2])
        assert ok.all(), np.count_nonzero(~ok)
        assert p[:, 2].min() >= d.floor_t - 1e-4


def test_collision_matches_top(fills):
    d = BoxDims()
    for f in fills.values():
        xs, ys, Z = collision_heightmap(f, d)
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        top = f.sample_top(X, Y)
        m = np.isfinite(top)
        assert np.abs(Z[m] - top[m]).max() <= 0.004 + 1e-9
        assert (Z >= d.floor_t - 1e-9).all()


def test_fill_deterministic(cset):
    d = BoxDims()
    a = fill_box(cset, d, 0.040, np.random.default_rng([40, 1]), specs=SPECS)
    b = fill_box(cset, d, 0.040, np.random.default_rng([40, 1]), specs=SPECS)
    assert a.items == b.items


# ---------- 림 위 딸기를 빈 곳으로 옮기기 ----------

@pytest.fixture(scope="module")
def settled(cset, fills):
    from fill_math import settle_over_rim
    d = BoxDims()
    return {s: (fills[(0.080, s)], settle_over_rim(fills[(0.080, s)], cset, SPECS, d, np.random.default_rng(s)))
            for s in range(3)}


def test_settle_under_rim(cset, settled):
    d = BoxDims()
    for before, (after, info) in settled.values():
        tops = [b.center[2] + np.sqrt(np.linalg.inv(b.A)[2, 2]) for b in after.all_berries(cset.clumps)]
        assert max(tops) <= d.height + 1e-6
        n_before = len(before.all_berries(cset.clumps))
        assert len(after.all_berries(cset.clumps)) == n_before - info["discarded"]
        assert info["moved"] + info["discarded"] == info["over_rim"] > 0
        assert np.nanmax(after.top_map) <= d.height + 1e-6


def test_settle_inside_and_no_overlap(cset, settled):
    d = BoxDims()
    for _, (after, info) in settled.values():
        p = after.world_points(cset.clumps, SPECS)
        assert inside_inner(d, p[:, 0], p[:, 1], p[:, 2]).all()
        assert p[:, 2].min() >= d.floor_t - 1e-4
        allb = after.all_berries(cset.clumps)
        moved = allb[len(allb) - info["moved"]:]
        for m in moved:
            pm = placed_surface_points([m], SPECS)
            for o in allb:
                if o is m:
                    continue
                q = np.einsum("ni,ij,nj->n", pm - o.center, o.A, pm - o.center)
                depth = (1 - np.sqrt(np.clip(q, 0, 1))) * SPECS[o.spec_i].radius
                assert depth.max() <= 0.003, depth.max()
