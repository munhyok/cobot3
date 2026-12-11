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
