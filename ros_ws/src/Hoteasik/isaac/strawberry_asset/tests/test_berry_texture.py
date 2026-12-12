import numpy as np

from berry_shape import SHAPE_CLASS_NAMES, class_shape, profile_radius
from berry_texture import (
    ACHENE_T_RANGE,
    ROUGH_FLESH,
    ROUGH_SEED,
    achene_count,
    achene_uv,
    height_to_normal,
    make_textures,
    seed_half_px,
    stamp_ellipses,
)


def _shape(name="conic", length=0.040):
    return class_shape(name, length)


def test_achene_count_40mm():
    # 기준: 40 mm conic 에 175개. 같은 길이라도 모양(굵기)에 따라 면적이 달라 개수가 달라진다.
    assert 165 <= achene_count(_shape("conic")) <= 185
    for name in SHAPE_CLASS_NAMES:
        assert 100 <= achene_count(_shape(name)) <= 250


def test_achene_uv_range():
    s = _shape()
    uv = achene_uv(s, achene_count(s))
    assert uv[:, 1].min() >= ACHENE_T_RANGE[0] and uv[:, 1].max() <= ACHENE_T_RANGE[1]
    assert uv[:, 0].min() >= 0.0 and uv[:, 0].max() < 1.0


def test_achene_uv_uniform_area():
    s = _shape()
    n = achene_count(s)
    uv = achene_uv(s, n)
    # 씨 범위 t 를 면적 4등분하는 경계
    t = np.linspace(*ACHENE_T_RANGE, 4001)
    from berry_shape import meridian_speed
    dA = 2 * np.pi * profile_radius(s, t) * meridian_speed(s, t)
    cdf = np.concatenate([[0], np.cumsum((dA[1:] + dA[:-1]) / 2 * np.diff(t))])
    cdf /= cdf[-1]
    edges = np.interp([0.25, 0.5, 0.75], cdf, t)
    counts = np.histogram(uv[:, 1], bins=np.concatenate([[t[0]], edges, [t[-1]]]))[0]
    assert (counts.max() - counts.min()) <= 0.15 * counts.mean()


def test_achene_pixel_size():
    s = _shape()
    size = 1024
    hu, hv = seed_half_px(s, 0.5, size, length=1.15e-3, width=0.8e-3)
    canvas = np.zeros((size, size))
    stamp_ellipses(canvas, np.array([[0.5, 0.5]]), np.array([[hu, hv]]), np.array([0.0]),
                   lambda d, k: (d < 1.0).astype(float))
    cols = np.where(canvas.max(axis=0) > 0)[0]
    m_per_px_u = 2 * np.pi * profile_radius(s, 0.5) / size
    width_m = len(cols) * m_per_px_u
    assert 0.5e-3 <= width_m <= 1.1e-3


def test_stamp_wraps_seam():
    canvas = np.zeros((64, 64))
    stamp_ellipses(canvas, np.array([[0.999, 0.5]]), np.array([[3.0, 3.0]]), np.array([0.0]),
                   lambda d, k: (d < 1.0).astype(float))
    assert canvas[:, 0].max() > 0
    assert canvas[:, -1].max() > 0


def test_flat_height_gives_flat_normal():
    n = height_to_normal(np.zeros((32, 32)), np.full(32, 1e-4), 1e-4)
    assert n.dtype == np.uint8
    assert np.all(np.abs(n.astype(int) - [128, 128, 255]) <= 1)


def test_roughness_values():
    s = _shape()
    tex = make_textures(s, 1.0, np.random.default_rng(0), size=512)
    uv = achene_uv(s, achene_count(s))
    H, W = tex.roughness.shape
    u, v = uv[len(uv) // 2]
    r, c = int(v * H), int(u * W)
    assert abs(int(tex.roughness[r, c]) - ROUGH_SEED * 255) <= 2
    # 씨가 없는 영역: 거칠기 맵에서 가장 흔한 값
    vals, cnt = np.unique(tex.roughness, return_counts=True)
    assert abs(int(vals[np.argmax(cnt)]) - ROUGH_FLESH * 255) <= 2


def test_textures_deterministic():
    s = _shape()
    a = make_textures(s, 0.9, np.random.default_rng(3), size=256)
    b = make_textures(s, 0.9, np.random.default_rng(3), size=256)
    for x, y in ((a.albedo, b.albedo), (a.normal, b.normal), (a.roughness, b.roughness)):
        assert np.array_equal(x, y)


def test_seed_size_uses_cross_section_stretch():
    from berry_shape import cross_section_stretch, with_cross_section
    s = with_cross_section(class_shape("globose", 0.045), 6, weight=0.5)
    phi = np.linspace(0, 2 * np.pi, 360, endpoint=False)
    st = cross_section_stretch(s, phi)
    p_hi, p_lo = phi[np.argmax(st)], phi[np.argmin(st)]
    hu_hi, _ = seed_half_px(s, 0.5, 1024, 1.15e-3, 0.8e-3, phi=p_hi)
    hu_lo, _ = seed_half_px(s, 0.5, 1024, 1.15e-3, 0.8e-3, phi=p_lo)
    # 늘어난 쪽에서는 같은 씨가 u 방향으로 픽셀 수가 적다 (실제 크기 유지)
    np.testing.assert_allclose(hu_hi / hu_lo, st.min() / st.max(), rtol=1e-6)


def test_height_to_normal_accepts_2d_scale():
    h = np.zeros((16, 16))
    n = height_to_normal(h, np.full((16, 16), 1e-4), 1e-4)
    assert np.all(np.abs(n.astype(int) - [128, 128, 255]) <= 1)
