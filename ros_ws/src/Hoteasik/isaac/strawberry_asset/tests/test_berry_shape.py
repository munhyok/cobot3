import numpy as np

from berry_shape import (
    SHAPE_CLASS_NAMES,
    class_shape,
    load_shape_classes,
    make_body_mesh,
    profile_radius,
    ripeness_colors,
    sample_shape,
)

EIGHT = {"oblate", "globose", "globose_conic", "conic", "long_conic", "necked", "long_wedge", "short_wedge"}


def _widest_t(s):
    t = np.linspace(0, 1, 2001)
    return t[np.argmax(profile_radius(s, t))]


def test_eight_classes_loaded():
    assert set(SHAPE_CLASS_NAMES) == EIGHT
    for c in load_shape_classes().values():
        assert len(c["t"]) == len(c["r"]) and c["r"][0] == 0 and c["r"][-1] == 0 and max(c["r"]) == 1.0


def test_sample_shape_ranges():
    seen = set()
    for seed in range(200):
        s = sample_shape(np.random.default_rng(seed))
        assert 0.030 - 1e-9 <= max(s.length, 2 * s.radius) <= 0.050 + 1e-9  # 큰 쪽 치수 30–50 mm
        assert s.class_name in EIGHT
        assert 0.9 <= s.warp <= 1.1
        seen.add(s.class_name)
    assert seen == EIGHT


def test_class_aspects_follow_figure():
    a = {n: class_shape(n, 0.04).length / (2 * class_shape(n, 0.04).radius) for n in EIGHT}
    assert a["oblate"] < 0.8  # 가로가 더 넓음
    assert a["oblate"] < a["globose"] < a["conic"] < a["long_conic"]
    assert a["necked"] > 1.6 and a["long_wedge"] > 1.3


def test_necked_has_neck_and_mid_widest():
    s = class_shape("necked", 0.04)
    assert _widest_t(s) > 0.3
    assert profile_radius(s, 0.2) / s.radius < 0.9


def test_wedge_tip_blunter_than_conic():
    w = class_shape("long_wedge", 0.04)
    c = class_shape("long_conic", 0.04)
    assert profile_radius(w, 0.9) / w.radius > profile_radius(c, 0.9) / c.radius


def test_body_frame():
    s = class_shape("conic", 0.040)
    m = make_body_mesh(s)
    assert m.points[:, 2].min() >= -1e-6
    assert abs(m.points[:, 2].max() - s.length) / s.length < 0.02
    r = np.linalg.norm(m.points[:, :2], axis=1).max()
    assert abs(r - s.radius) / s.radius < 0.05


def test_body_uv_seam():
    m = make_body_mesh(class_shape("globose", 0.04))
    assert m.st.min() >= 0.0 and m.st.max() <= 1.0
    u0 = np.where(np.isclose(m.st[:, 0], 0.0))[0]
    u1 = np.where(np.isclose(m.st[:, 0], 1.0))[0]
    assert len(u0) == len(u1) and len(u0) > 0
    u0 = u0[np.argsort(m.st[u0, 1], kind="stable")]
    u1 = u1[np.argsort(m.st[u1, 1], kind="stable")]
    np.testing.assert_allclose(m.points[u0], m.points[u1], atol=1e-9)
    np.testing.assert_allclose(m.normals[u0], m.normals[u1], atol=1e-6)


def test_body_vertex_budget():
    assert 2000 <= len(make_body_mesh(class_shape("conic", 0.04)).points) <= 4000


def test_body_closed_outward():
    m = make_body_mesh(class_shape("long_wedge", 0.04))
    starts = np.concatenate([[0], np.cumsum(m.face_vertex_counts)[:-1]])
    i0, i1, i2 = (m.face_vertex_indices[starts + k] for k in range(3))
    p = m.points.astype(float)
    fn = np.cross(p[i1] - p[i0], p[i2] - p[i0])
    c = (p[i0] + p[i1] + p[i2]) / 3
    out = c.copy()
    out[:, 2] = 0.0
    out[c[:, 2] > 0.97 * p[:, 2].max()] = [0, 0, 1]
    out[c[:, 2] < 0.03 * p[:, 2].max()] = [0, 0, -1]
    assert np.mean(np.sum(fn * out, axis=1) > 0) > 0.95


def test_ripeness_colors_ripe_is_red():
    t = np.linspace(0.2, 0.99, 200)
    col, _ = ripeness_colors(t, np.linspace(0, 6.28, 200), 1.0, 0.0)
    mean = col.mean(axis=0)
    assert mean[0] > 3 * mean[1]


# --- 위에서 본 단면 (큰 딸기일수록 찌그러진 타원) ---
from berry_shape import (  # noqa: E402
    XS_WEIGHT_MAX,
    cross_section,
    load_cross_sections,
    with_cross_section,
)


def _lw(s_vals, phi):
    pts = np.stack([s_vals * np.cos(phi), s_vals * np.sin(phi)], 1)
    c = pts - pts.mean(0)
    ev = np.linalg.svd(c, full_matrices=False)[2]
    p = c @ ev.T
    return np.ptp(p[:, 0]) / np.ptp(p[:, 1])


PHI = np.linspace(0, 2 * np.pi, 720, endpoint=False)


def test_cross_sections_loaded():
    xs = load_cross_sections()
    assert len(xs) == 9
    for x in xs:
        assert 1.7 <= x["lw"] <= 2.7 and len(x["a"]) == len(x["b"]) == 7


def test_full_weight_reproduces_figure_lw():
    x = load_cross_sections()[0]
    s = with_cross_section(class_shape("globose", 0.04), 0, weight=1.0)
    assert abs(_lw(cross_section(s, PHI), PHI) - x["lw"]) < 0.25


def test_half_weight_is_half_flat():
    assert XS_WEIGHT_MAX == 0.5
    for i in range(9):
        s = with_cross_section(class_shape("globose", 0.04), i, weight=XS_WEIGHT_MAX)
        assert 1.3 <= _lw(cross_section(s, PHI), PHI) <= 1.9


def test_cross_section_mean_one_and_rotation_invariant_lw():
    s = with_cross_section(class_shape("conic", 0.04), 3, weight=0.5)
    r = with_cross_section(class_shape("conic", 0.04), 3, weight=0.5, angle=1.0, mirror=True)
    assert abs(cross_section(s, PHI).mean() - 1.0) < 1e-6
    assert abs(_lw(cross_section(s, PHI), PHI) - _lw(cross_section(r, PHI), PHI)) < 0.05


def test_small_round_large_flat():
    small, large = [], []
    for seed in range(300):
        s = sample_shape(np.random.default_rng(seed))
        size = max(s.length, 2 * s.radius)
        lw = _lw(cross_section(s, PHI), PHI)
        (small if size < 0.034 else large if size > 0.047 else []).append(lw)
    assert max(small) < 1.15
    assert np.median(large) > 1.3


def test_mesh_follows_cross_section():
    s = with_cross_section(class_shape("globose", 0.04), 1, weight=0.5)
    m = make_body_mesh(s)
    ring = (np.abs(m.t - 0.5) < 0.012) & (m.st[:, 0] < 1.0)
    r = np.linalg.norm(m.points[ring, :2], axis=1)
    sv = cross_section(s, m.phi[ring])
    np.testing.assert_allclose(r / r.mean(), sv / sv.mean(), atol=0.02)


def test_seam_matches_with_cross_section():
    m = make_body_mesh(with_cross_section(class_shape("conic", 0.04), 2, weight=0.5))
    u0 = np.where(np.isclose(m.st[:, 0], 0.0))[0]
    u1 = np.where(np.isclose(m.st[:, 0], 1.0))[0]
    u0 = u0[np.argsort(m.st[u0, 1], kind="stable")]
    u1 = u1[np.argsort(m.st[u1, 1], kind="stable")]
    np.testing.assert_allclose(m.points[u0], m.points[u1], atol=1e-7)


# --- 팔레트 설정 (색 보정, 2026-12-14) ---
import json  # noqa: E402

import berry_shape as bs  # noqa: E402


def test_default_palette_matches_constants(tmp_path):
    p = bs.load_palette(None)
    assert np.allclose(p["white"], bs.WHITE) and np.allclose(p["deep_red"], bs.DEEP_RED)
    assert np.allclose(bs.load_palette(tmp_path / "없음.json")["green"], bs.GREEN)


def test_ripeness_colors_default_unchanged():
    t = np.linspace(0, 1, 50)
    phi = np.linspace(0, 6, 50)
    for r in (0.1, 0.4, 0.7, 0.97):
        a, wa = bs.ripeness_colors(t, phi, r, 0.3)
        b, wb = bs.ripeness_colors(t, phi, r, 0.3, palette=bs.load_palette(None))
        assert np.allclose(a, b) and np.allclose(wa, wb)


def test_palette_override_changes_white(tmp_path):
    f = tmp_path / "p.json"
    f.write_text(json.dumps({"white": [0.9, 0.7, 0.2]}))
    p = bs.load_palette(f)
    assert np.allclose(p["deep_red"], bs.DEEP_RED)  # 안 적은 키는 기본값
    c, w = bs.ripeness_colors(np.array([0.2]), np.array([0.0]), 0.44, 0.0, palette=p)
    assert np.allclose(c[0], [0.9, 0.7, 0.2], atol=0.02) and w[0] == 0


# --- 실측 분포 (real_dist) 확장 ---
from berry_shape import BerryShape, cross_section, ellipse_xs, real_profile_table  # noqa: E402


def test_default_unchanged():
    s = class_shape("conic", 0.04, warp=1.05)
    got = profile_radius(s, np.array([0.1, 0.4, 0.8]))
    assert np.allclose(got, [0.011802116, 0.018299866, 0.010192323], atol=1e-9)


def _real_profile():
    tg = np.linspace(0.03, 0.97, 30)
    w = 0.40 * np.sqrt(np.clip(1 - ((tg - 0.35) / 0.68) ** 2, 0, None)) + 0.02  # 어깨 넓고 끝 좁은 모양
    return w, tg


def test_real_profile_table_ends():
    t, r = real_profile_table(*_real_profile())
    assert len(t) == 101 and t[0] == 0.0 and t[-1] == 1.0
    assert r[0] == 0.0 and r[-1] == 0.0 and abs(r.max() - 1.0) < 1e-12
    assert np.isfinite(r).all() and (r >= 0).all()


def test_ellipse_xs_widths():
    a, b = ellipse_xs(33.0, 30.0)
    s = BerryShape(length=0.04, radius=0.01, class_name="real", warp=1.0, sun_dir=0.0, xs_a=a, xs_b=b)
    phi = np.linspace(0, 2 * np.pi, 3600, endpoint=False)
    c = cross_section(s, phi)
    assert abs(c.max() / c.min() - 33.0 / 30.0) < 0.011


def test_mesh_dims():
    d1, d2, d3 = 42.0, 32.5, 30.5
    t, r = real_profile_table(*_real_profile())
    a, b = ellipse_xs(d2, d3)
    s = BerryShape(length=d1 / 1000, radius=(d2 + d3) / 4 / 1000, class_name="real", warp=1.0, sun_dir=0.0,
                   xs_a=a, xs_b=b, profile_t=tuple(t), profile_r=tuple(r))
    p = make_body_mesh(s, n_rings=96, n_seg=128).points * 1000
    assert abs(p[:, 2].max() - p[:, 2].min() - d1) < 0.5  # 첫 고리가 t = 1/(n+1) 에서 시작
    assert abs(p[:, 0].max() - p[:, 0].min() - d2) < 0.7, p[:, 0].ptp()
    assert abs(p[:, 1].max() - p[:, 1].min() - d3) < 0.7, p[:, 1].ptp()


def test_ripe_profile_colors_along_axis(tmp_path):
    # 실측 ripe 는 꼭지→끝 10구간 색이 다르다 (꼭지 주황 색상 17.7°, 끝 3.2°). 팔레트 ripe_profile(10×3) 이 있으면
    # 익은 딸기의 빨강을 구간 중심 (b+0.5)/10 에서 보간한 색으로 칠한다. 없으면 예전과 같다.
    prof = np.linspace([0.5, 0.2, 0.05], [0.3, 0.01, 0.01], 10)
    pal = {k: v.tolist() for k, v in bs.load_palette(None).items()}
    pal["ripe_profile"] = prof.tolist()
    p = tmp_path / "pal.json"; p.write_text(json.dumps(pal))
    P = bs.load_palette(p)
    assert np.allclose(P["ripe_profile"], prof)
    t = np.array([0.5, 0.95])
    col, w = bs.ripeness_colors(t, np.zeros(2), 0.93, 0.0, P)
    assert np.all(w > 0.99)
    assert np.allclose(col[0], (prof[4] + prof[5]) / 2, atol=1e-6) and np.allclose(col[1], prof[9], atol=1e-6)
    ref, _ = bs.ripeness_colors(t, np.zeros(2), 0.93, 0.0, bs.load_palette(None))
    assert not np.allclose(col, ref) and "ripe_profile" not in bs.load_palette(None)
