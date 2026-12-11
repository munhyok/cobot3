"""crate_segmenter 단독 테스트 (설계 문서 8.5 ②) + hsv 마스크로 높이맵 통합 확인.

합성 장면(synthetic_scene.render_rgb): 파란 상자, 빨간 딸기(밝기 여러 가지), 초록 꼭지, 회색 받침면.
    python3 test/test_crate_segmenter.py      # pytest 없이 실행
    python3 -m pytest test/test_crate_segmenter.py -q
"""

from __future__ import annotations

import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, Path(__file__).resolve().parent):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402

from strawberry_crate.core.camera_model import CameraModel, Intrinsics, look_at  # noqa: E402
from strawberry_crate.core.crate_segmenter import (  # noqa: E402
    CrateSegmenter,
    HsvParams,
    SegmenterError,
    binary_open,
    connected_components,
    crate_opening_mask,
    relabel,
    rgb_to_hsv,
    segmenter_from_config,
)
from strawberry_crate.core.types import CrateGeometry  # noqa: E402
from synthetic_scene import Berry, berry_on, calyx_of, render_rgb  # noqa: E402

CRATE = CrateGeometry(0.570, 0.370, 0.100)
CAM = CameraModel(Intrinsics.from_fov(848, 480, 69.4, 42.5), look_at((0.0, 0.225, 0.6), (0.0, 0.0, 0.0)))
HSV = CrateSegmenter("hsv", CAM, CRATE)
X = (-0.18, -0.09, 0.0, 0.09, 0.18)
Y = (-0.09, 0.0, 0.09)


def _scene(seed: int, n: int = 8, dark: float | None = None):
    """구역 중심 근처에 서로 떨어진 딸기 n개 + 꼭지. dark를 주면 모든 딸기 밝기를 그 값으로."""
    rng = np.random.default_rng(seed)
    cells = rng.choice(15, size=n, replace=False)
    objs = []
    for c in cells:
        x, y = X[c % 5], Y[c // 5]
        d = rng.uniform(0.022, 0.036)
        bright = dark if dark is not None else rng.uniform(0.5, 1.0)
        b = berry_on(x + rng.uniform(-0.015, 0.015), y + rng.uniform(-0.015, 0.015), d,
                     d * rng.uniform(1.0, 1.45), rng.uniform(0, 2 * np.pi), brightness=bright)
        objs += [b, calyx_of(b)]
    return objs


def _iou(a, b):
    return np.logical_and(a, b).sum() / max(np.logical_or(a, b).sum(), 1)


def test_rgb_to_hsv_known_colors():
    rgb = np.array([[[1, 0, 0], [0, 1, 0], [0, 0, 1], [0.5, 0.5, 0.5], [1, 0, 0.2], [0, 0, 0]]], dtype=float)
    h, s, v = rgb_to_hsv(rgb)
    assert np.allclose(h[0, :3], [0, 120, 240]) and abs(h[0, 4] - 348) < 1e-9
    assert np.allclose(s[0], [1, 1, 1, 0, 1, 0]) and np.allclose(v[0], [1, 1, 1, 0.5, 1, 0])
    h8, s8, v8 = rgb_to_hsv((rgb * 255).astype(np.uint8))
    assert np.allclose(h8[0, :3], [0, 120, 240]) and np.allclose(v8[0, 0], 1.0)


def test_connected_components_and_relabel():
    m = np.zeros((8, 10), bool)
    m[1:3, 1:3] = True  # 4픽셀
    m[3, 3] = True  # 대각선으로만 붙음
    m[5:8, 6:10] = True  # 12픽셀
    lab8, n8 = connected_components(m, 8)
    lab4, n4 = connected_components(m, 4)
    assert n8 == 2 and n4 == 3
    assert lab8[1, 1] == lab8[3, 3] == 1 and lab8[6, 7] == 2
    assert connected_components(np.zeros((3, 3), bool))[1] == 0
    big, n = relabel(lab8, min_area=6)
    assert n == 1 and big[6, 7] == 1 and big[1, 1] == 0
    # 꼬불꼬불한 긴 성분도 하나로 (전파 반복 확인)
    snake = np.zeros((21, 21), bool)
    snake[::4, :] = True
    for k, r in enumerate(range(1, 21, 4)):
        snake[r:r + 3, -1 if k % 2 == 0 else 0] = True
    assert connected_components(snake, 4)[1] == 1


def test_binary_open_removes_specks_keeps_blobs():
    m = np.zeros((20, 20), bool)
    m[2:9, 2:9] = True
    m[15, 15] = True
    m[12, 3:10] = True  # 1픽셀 두께 선
    out = binary_open(m, 1)
    assert out[2:9, 2:9].all() and not out[15, 15] and not out[12].any()


def test_crate_opening_mask_contains_floor_and_excludes_outside():
    op = crate_opening_mask(CAM, CRATE)
    # 카메라 쪽 벽(+y) 바로 뒤 바닥(y > 약 0.177)은 벽에 가려 보이지 않으므로 제외
    xs, ys = np.meshgrid(np.linspace(-0.28, 0.28, 15), np.linspace(-0.18, 0.16, 9))
    floor = np.stack([xs, ys, np.zeros_like(xs)], -1)
    u, v, _ = CAM.project(floor)
    ok = CAM.in_image(u, v)
    assert op[np.round(v[ok]).astype(int), np.round(u[ok]).astype(int)].all()
    u2, v2, _ = CAM.project(np.array([0.36, 0.0, -0.01]))  # 상자 밖 받침면
    assert not op[int(np.round(float(v2))), int(np.round(float(u2)))]


def test_hsv_matches_ground_truth():
    for seed in range(3):
        objs = _scene(seed)
        rgb, _, labels = render_rgb(CAM, berries=objs, rng=np.random.default_rng(seed))
        r = HSV.segment(rgb)
        gt = labels > 0
        assert _iou(r.mask, gt) >= 0.85, (seed, _iou(r.mask, gt))
        assert r.n_instances == 8, (seed, r.n_instances)
        assert r.source == "hsv" and r.instances.max() == r.n_instances


def test_hsv_ignores_calyx_and_crate():
    objs = _scene(5)
    rgb, _, labels = render_rgb(CAM, berries=objs, rng=np.random.default_rng(5))
    r = HSV.segment(rgb)
    calyx_px = np.zeros(labels.shape, bool)
    for i, b in enumerate(objs):
        if b.kind == "calyx":
            _, _, single = render_rgb(CAM, berries=[Berry(b.center, b.radii, b.yaw, b.color, "berry")], noise=0)
            calyx_px |= single > 0
    visible_calyx = calyx_px & (labels == 0)
    assert visible_calyx.sum() > 20
    assert r.mask[visible_calyx].mean() < 0.05
    empty = HSV.segment(render_rgb(CAM, rng=np.random.default_rng(6))[0])
    assert empty.n_instances == 0 and not empty.mask.any()


def test_hsv_detects_dark_berries():
    objs = _scene(7, dark=0.375)  # V ≈ 0.3 (그림자 속)
    rgb, _, labels = render_rgb(CAM, berries=objs, rng=np.random.default_rng(7))
    r = HSV.segment(rgb)
    for k in range(1, labels.max() + 1):
        px = labels == k
        if px.sum():
            assert r.mask[px].mean() >= 0.85, (k, r.mask[px].mean())
    assert r.n_instances == 8


def test_hsv_ignores_red_outside_crate_and_specks():
    outside = Berry((0.36, 0.0, 0.010), (0.03, 0.03, 0.02), color=(0.85, 0.05, 0.05), kind="other")
    rgb, _, _ = render_rgb(CAM, berries=[outside], rng=np.random.default_rng(8))
    u, v, _ = CAM.project(np.array(outside.center))
    h, s, _ = rgb_to_hsv(rgb)
    hue = h[int(np.round(float(v))), int(np.round(float(u)))]
    assert hue < 10 or hue > 340  # 영상에는 빨간 물체가 보임
    rng = np.random.default_rng(9)
    ys, xs = rng.integers(100, 400, 40), rng.integers(200, 650, 40)
    rgb[ys, xs] = (0.9, 0.05, 0.05)  # 1픽셀 빨간 잡음
    r = HSV.segment(rgb)
    assert r.n_instances == 0 and not r.mask.any()


def test_gt_semantic_mode():
    objs = _scene(10)
    _, _, labels = render_rgb(CAM, berries=objs, noise=0)
    semantic = np.where(labels > 0, 7, 2)  # 딸기 = 7, 상자 = 2
    seg = CrateSegmenter("gt_semantic", CAM, CRATE, berry_ids=(7,))
    r = seg.segment(semantic=semantic, instance=labels * 13 + 100 * (labels > 0))
    assert np.array_equal(r.mask, labels > 0) and r.n_instances == 8
    assert all(len(np.unique(r.instances[labels == k])) == 1 for k in range(1, labels.max() + 1) if (labels == k).any())
    r2 = seg.segment(semantic=semantic)
    assert np.array_equal(r2.mask, labels > 0) and r2.n_instances == 8


def test_model_mode():
    objs = _scene(11)
    rgb, _, labels = render_rgb(CAM, berries=objs, noise=0)
    seg = CrateSegmenter("model", CAM, CRATE)
    try:
        seg.segment(rgb)
    except SegmenterError:
        pass
    else:
        raise AssertionError("모델 없이 실행됨")
    seg.register_model(lambda img: labels > 0)
    assert seg.segment(rgb).n_instances == 8
    seg.register_model(lambda img: labels * 3)
    r = seg.segment(rgb)
    assert r.n_instances == 8 and r.instances.max() == 8 and np.array_equal(r.mask, labels > 0)


def test_errors_and_config():
    rgb = np.zeros((480, 848, 3))
    bad = [
        lambda: CrateSegmenter("color", CAM, CRATE),
        lambda: HSV.segment(),
        lambda: HSV.segment(np.zeros((10, 10, 3))),
        lambda: CrateSegmenter("gt_semantic", CAM, CRATE).segment(semantic=np.zeros((480, 848))),
        lambda: CrateSegmenter("gt_semantic", CAM, CRATE, berry_ids=(1,)).segment(rgb),
        lambda: HsvParams(red_hue_low=350),
        lambda: HsvParams(min_area=0),
        lambda: connected_components(np.zeros((3, 3), bool), 6),
    ]
    for call in bad:
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("잘못된 입력을 받아들임")
    import yaml
    cfg = yaml.safe_load((PKG_ROOT / "config" / "crate_segmenter.yaml").read_text(encoding="utf-8"))
    seg = segmenter_from_config(cfg, CAM, CRATE)
    assert seg.source == "hsv" and seg.hsv == HsvParams() and seg.berry_ids == ()
    assert segmenter_from_config(dict(cfg, mask_source="gt_semantic"), CAM, CRATE, berry_ids=(4,)).berry_ids == (4,)


def test_height_map_with_hsv_mask_under_d435_noise():
    """hsv 마스크(꼭지·밝기 차이 포함) + D435 노이즈 k = 3 → 구역 높이 ±5 mm (설계 8.2)."""
    import test_height_map as T
    from strawberry_crate.core.depth_filter import spatial_median3, temporal_median
    from strawberry_crate.core.noise_model import apply_noise

    rng = np.random.default_rng(12)
    objs = _scene(12)
    berries = [b for b in objs if b.kind == "berry"]

    def measure(scene_objs):
        rgb, depth, _ = render_rgb(CAM, berries=scene_objs, rng=rng)
        filt = spatial_median3(temporal_median([apply_noise(depth, rng=rng) for _ in range(5)]))
        return CAM.backproject(filt), HSV.segment(rgb).mask

    empty_pts, empty_mask = measure(())
    plane = T.fit_floor_plane(empty_pts, CRATE)
    bias = T.MAPPER.zone_bias(empty_pts, plane, CAM.position, empty_mask)
    pts, mask = measure(objs)
    hm = T.MAPPER.compute(pts, plane, CAM.position, mask, bias)
    centers = np.array([z.center for z in T.GRID.zones])
    expected = np.zeros(len(T.GRID.zones))
    for b in berries:
        zid = int(np.argmin(np.hypot(*(centers - np.array(b.center[:2])).T)))
        expected[zid] = max(expected[zid], b.top)
    assert not hm.unknown.any()
    err = np.abs(hm.zone_height - expected)
    assert err.max() <= 0.005, np.round(err * 1000, 1)


def _run_all() -> int:
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL {name}: {e!r}")
    print(f"\n{len(tests) - failed}/{len(tests)} 통과")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(_run_all())
