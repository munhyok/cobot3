import numpy as np
import pytest

from box_math import (BoxDims, box_body_mesh, collision_slabs, floor_hole_discs, handle_mesh,
                      rounded_rect_ring, vent_mask)


def _components(mask: np.ndarray) -> int:
    """4-연결 성분 수 (True 칸)."""
    seen = np.zeros_like(mask, bool)
    n = 0
    H, W = mask.shape
    for i0, j0 in zip(*np.nonzero(mask)):
        if seen[i0, j0]:
            continue
        n += 1
        stack = [(i0, j0)]
        seen[i0, j0] = True
        while stack:
            i, j = stack.pop()
            for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
                if 0 <= a < H and 0 <= b < W and mask[a, b] and not seen[a, b]:
                    seen[a, b] = True
                    stack.append((a, b))
    return n


def _valid(m):
    assert m.counts.sum() == len(m.indices)
    assert m.indices.min() >= 0 and m.indices.max() < len(m.points)
    assert m.normals.shape == m.points.shape
    assert np.allclose(np.linalg.norm(m.normals, axis=1), 1.0, atol=1e-4)


def test_ring_offset_consistent():
    p0, n0 = rounded_rect_ring(0.2, 0.1, 0.015)
    p1, _ = rounded_rect_ring(0.2 + 0.01, 0.1 + 0.01, 0.015 + 0.01)
    assert p0.shape == p1.shape
    assert np.allclose(p0 + 0.01 * n0, p1, atol=1e-9)
    assert np.allclose(np.abs(p0).max(axis=0), [0.2, 0.1])


def test_vent_mask_counts():
    s = np.arange(-0.2305, 0.231, 0.001)
    z = np.arange(0.0005, 0.072, 0.001)
    S, Z = np.meshgrid(s, z)
    assert _components(vent_mask(S, Z, "long")) == 14  # Y 10 + U 4
    s2 = np.arange(-0.1355, 0.136, 0.001)
    S2, Z2 = np.meshgrid(s2, z)
    assert _components(vent_mask(S2, Z2, "short")) == 3
    assert not vent_mask(S, Z, "long")[Z < 0.010].any()  # 바닥 근처는 막힘


def test_body_bbox():
    d = BoxDims()
    m = box_body_mesh(d)
    _valid(m)
    lo, hi = m.points.min(axis=0), m.points.max(axis=0)
    assert np.allclose(hi, [0.257, 0.162, 0.080], atol=1e-3)
    assert np.allclose(lo, [-0.257, -0.162, 0.0], atol=1e-3)


def test_vent_texture():
    """구멍은 텍스처에 칠한다: Y자 줄기 자리(s=0.13, z=0.025)는 어둡고, 바닥 근처·민무늬 자리는 초록."""
    from box_math import PLAIN_UV, VENT_COLOR, PLASTIC_RGB, texel, vent_texture
    d = BoxDims()
    img = vent_texture(d)
    assert img.dtype == np.uint8 and img.shape == (512, 1024, 3)
    dark = np.array(VENT_COLOR)
    green = np.array(PLASTIC_RGB)
    assert np.abs(texel(img, d, "long", 0.13, 0.025) - dark).max() <= 2
    assert np.abs(texel(img, d, "long", 0.13, 0.005) - green).max() <= 2
    assert np.abs(texel(img, d, "short", 0.0, 0.025) - dark).max() <= 2
    h, w = img.shape[:2]
    u, v = PLAIN_UV
    assert np.abs(img[int((1 - v) * h), int(u * w)].astype(int) - green).max() <= 2


def test_body_has_uv_and_few_faces():
    d = BoxDims()
    m = box_body_mesh(d)
    assert m.st is not None and m.st.shape == (len(m.points), 2)
    assert (m.st >= 0).all() and (m.st <= 1).all()
    assert len(m.counts) < 1500  # 구멍을 뚫지 않아 면이 적다


def test_handles_extent():
    d = BoxDims()
    pts = np.vstack([handle_mesh(d, +1).points, handle_mesh(d, -1).points])
    for side in (+1, -1):
        _valid(handle_mesh(d, side))
    assert np.isclose(np.abs(pts[:, 0]).max(), 0.2625, atol=1e-4)
    assert np.isclose(np.abs(pts[:, 1]).max(), 0.165, atol=1e-4)
    assert pts[:, 2].max() <= 0.080 + 1e-6
    assert (handle_mesh(d, +1).points[:, 0] > 0).all()


def test_floor_holes_and_collision():
    d = BoxDims()
    h = floor_hole_discs(d)
    _valid(h)
    assert np.allclose(h.points[:, 2], d.floor_t + 0.0002)
    slabs = collision_slabs(d)
    assert [s[0] for s in slabs] == ["Floor", "Wall_PosY", "Wall_NegY", "Wall_PosX", "Wall_NegX"]
    floor = slabs[0]
    assert np.allclose(floor[2][:2], [0.455, 0.280])
