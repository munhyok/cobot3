import numpy as np

from berry_atlas import build_atlas, downsample_normal, remap_st, slot_of


def _img(seed, size=64):
    return np.random.default_rng(seed).integers(0, 256, (size, size, 3)).astype(np.uint8)


def test_atlas_layout():
    imgs = [np.full((64, 64, 3), 10 * k, np.uint8) for k in range(14)]
    atlas = build_atlas(imgs, tile=32, gutter=2, cols=4)
    assert atlas.shape == (128, 128, 3) and atlas.dtype == np.uint8
    for k in range(14):
        c, r = slot_of(k, 4)
        block = atlas[r * 32:(r + 1) * 32, c * 32:(c + 1) * 32]
        assert (block == 10 * k).all()  # 칸 전체(가장자리 여백 포함) 가 그 딸기 색


def test_remap_st_inside_tile_and_matches_pixel():
    imgs = [_img(k) for k in range(14)]
    tile, g, cols = 32, 2, 4
    atlas = build_atlas(imgs, tile=tile, gutter=g, cols=cols)
    st = np.array([[0.0, 0.0], [1.0, 1.0], [0.5, 0.25]])
    for k in (0, 5, 13):
        st2 = remap_st(st, k, tile=tile, gutter=g, cols=cols, size=atlas.shape[0])
        c, r = slot_of(k, cols)
        u0, u1 = (c * tile + g) / atlas.shape[1], ((c + 1) * tile - g) / atlas.shape[1]
        assert (st2[:, 0] >= u0 - 1e-9).all() and (st2[:, 0] <= u1 + 1e-9).all()
        v_top = 1 - (r * tile + g) / atlas.shape[0]
        v_bot = 1 - ((r + 1) * tile - g) / atlas.shape[0]
        assert (st2[:, 1] <= v_top + 1e-9).all() and (st2[:, 1] >= v_bot - 1e-9).all()
        assert np.isclose(st2[1, 1], v_top) and np.isclose(st2[0, 1], v_bot)  # v=1 → 칸 위쪽


def test_downsample_normal_unit():
    n = np.zeros((64, 64, 3))
    n[..., 2] = 1.0
    n[:, :32, 0] = 0.6
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    img = np.round((n * 0.5 + 0.5) * 255).astype(np.uint8)
    out = downsample_normal(img, 16)
    v = out.astype(float) / 255 * 2 - 1
    assert out.shape == (16, 16, 3)
    assert np.allclose(np.linalg.norm(v, axis=-1), 1.0, atol=0.02)
