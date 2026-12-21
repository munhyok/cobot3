"""수확상자(멀티박스) 형상 — numpy 만 사용.

치수 근거: 제조사 표기 525×330×80 mm, 바닥 455×280 mm. 벽·바닥 두께, 림, 벽 윗단, 손잡이는
제공 Dimensions_and_Assumptions.json 의 추정값 (docs/superpowers/specs/2026-12-12-harvest-box-design.md).
좌표: 원점 = 바닥 중심, Z 위, X = 긴 변, 단위 m.

벽은 둥근 직사각형 둘레를 따라 바닥(455×280) → 윗단(492×302) 으로 벌어진다. 통기구멍(Y자·U자)은
뚫지 않고 텍스처에 짙은 색으로 칠한다 (vent_texture): 직선 벽 한 면 = 사각형 하나 + UV, 면 수가 적다.
텍스처 아틀라스: 긴 벽 영역, 짧은 벽 영역, 나머지 민무늬(림·바닥·모서리 호는 PLAIN_UV 한 점).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class BoxDims:
    length: float = 0.525
    width: float = 0.330
    height: float = 0.080
    floor_x: float = 0.455
    floor_y: float = 0.280
    top_x: float = 0.492
    top_y: float = 0.302
    wall_h: float = 0.072
    wall_t: float = 0.0025
    floor_t: float = 0.003
    rim_w: float = 0.011
    rim_h: float = 0.008
    corner_r: float = 0.015
    handle_len: float = 0.24
    handle_w: float = 0.018
    handle_h: float = 0.013
    tex_px_per_mm: float = 2.0  # 통기구멍 텍스처 해상도


@dataclass
class MeshData:
    points: np.ndarray  # (N,3) float32
    counts: np.ndarray  # (F,) int32
    indices: np.ndarray  # int32
    normals: np.ndarray  # (N,3) float32, 정점별 (면마다 정점을 따로 두어 평면 음영)
    st: np.ndarray | None = None  # (N,2) float32 텍스처 좌표 (있을 때만)


def outer_halfsize(d: BoxDims, z) -> tuple:
    f = np.clip(np.asarray(z, float) / d.wall_h, 0.0, 1.0)
    return d.floor_x / 2 + (d.top_x - d.floor_x) / 2 * f, d.floor_y / 2 + (d.top_y - d.floor_y) / 2 * f


def rounded_rect_ring(hx: float, hy: float, r: float, n_arc: int = 8):
    """반시계 방향 둥근 직사각형 둘레 점 (N,2) 와 바깥 노멀 (N,2). N = 4*(n_arc+1).
    같은 n_arc 이면 (hx+e, hy+e, r+e) 의 점 = 점 + e*노멀 (오프셋이 1:1 대응)."""
    pts, nrm = [], []
    corners = [(1, 1, 0.0), (-1, 1, 0.5 * np.pi), (-1, -1, np.pi), (1, -1, 1.5 * np.pi)]
    for sx, sy, a0 in corners:
        a = a0 + np.linspace(0.0, 0.5 * np.pi, n_arc + 1)
        n = np.stack([np.cos(a), np.sin(a)], axis=1)
        c = np.array([sx * (hx - r), sy * (hy - r)])
        pts.append(c + r * n)
        nrm.append(n)
    return np.vstack(pts), np.vstack(nrm)


# ---------- 통기구멍 마스크 (mm 단위로 설계, 입력은 m) ----------

def _capsule_dist(s, z, x0, z0, z1):
    zc = np.clip(z, z0, z1)
    return np.hypot(s - x0, z - zc)


def _y_vent(s, z, cx):
    stem = _capsule_dist(s, z, cx, 14.0, 40.0) <= 2.5
    leaves = np.zeros_like(stem)
    for side in (-1, 1):
        ang = np.deg2rad(35.0)
        ux, uz = side * np.cos(ang), np.sin(ang)
        dx, dz = s - (cx + side * 6.5), z - 45.0
        a = dx * ux + dz * uz
        b = -dx * uz + dz * ux
        leaves |= (a / 6.0) ** 2 + (b / 2.6) ** 2 <= 1.0
    return stem | leaves


def _u_vent(s, z, cx):
    dist = _capsule_dist(s, z, cx, 56.0, 64.0)
    return (dist >= 2.5) & (dist <= 4.5) & (z <= 64.0)


LONG_GROUP_CENTERS_MM = (-130.0, 130.0)
LONG_PITCH_MM = 36.0
SHORT_CENTERS_MM = (-40.0, 0.0, 40.0)


def vent_mask(s, z, wall: str) -> np.ndarray:
    """True = 뚫린 곳. s: 벽 중심에서의 수평거리 [m], z: 바닥에서 높이 [m]."""
    s = np.asarray(s, float) * 1000.0
    z = np.asarray(z, float) * 1000.0
    m = np.zeros(np.broadcast(s, z).shape, bool)
    if wall == "long":
        for g in LONG_GROUP_CENTERS_MM:
            for k in range(-2, 3):
                cx = g + k * LONG_PITCH_MM
                m |= _y_vent(s, z, cx)
                if k in (-1, 1):
                    m |= _u_vent(s, z, cx)
    elif wall == "short":
        for cx in SHORT_CENTERS_MM:
            m |= _y_vent(s, z, cx)
    else:
        raise ValueError(wall)
    return m


# ---------- 벽 직선 구간 ----------
# 둘레 순서 (rounded_rect_ring): 호(+,+) → 직선 +Y(긴 벽) → 호(-,+) → 직선 -X(짧은 벽)
#   → 호(-,-) → 직선 -Y(긴 벽) → 호(+,-) → 직선 +X(짧은 벽)
SEGMENTS = (("Wall_PosY", "long"), ("Wall_NegX", "short"), ("Wall_NegY", "long"), ("Wall_PosX", "short"))

# 텍스처 (sRGB 8bit)
PLASTIC_RGB = (40, 150, 55)  # 사진의 초록
VENT_COLOR = (6, 32, 10)  # 구멍 자리: 안쪽 그늘처럼 짙은 초록
TEX_SIZE = (1024, 512)  # (가로, 세로) px
REGION_Y0 = {"long": 0, "short": 160}  # 아틀라스에서 각 벽 영역의 맨 위 행
PLAIN_UV = (0.95, 0.05)  # 민무늬 한 점 (아래 오른쪽 구석)


def _straight_ends(d: BoxDims, k: int, z, inset: float):
    """직선 구간 k 의 시작·끝 점 (z 에서, 안쪽으로 inset 만큼)."""
    hx, hy = outer_halfsize(d, z)
    hx, hy = hx - inset, hy - inset
    ax, ay = hx - d.corner_r, hy - d.corner_r
    ends = [((ax, hy), (-ax, hy)), ((-hx, ay), (-hx, -ay)), ((-ax, -hy), (ax, -hy)), ((hx, -ay), (hx, ay))]
    (x0, y0), (x1, y1) = ends[k]
    return np.array([x0, y0, z], float), np.array([x1, y1, z], float)


def _region_px(d: BoxDims, wall: str):
    """벽 영역 크기 (가로 px, 세로 px) — 벽 윗단 직선 길이 × 벽 높이."""
    half_top = (d.top_x if wall == "long" else d.top_y) / 2 - d.corner_r
    k = d.tex_px_per_mm * 1000
    return int(round(2 * half_top * k)), int(round(d.wall_h * k))


def _wall_uv(d: BoxDims, wall: str, f, z):
    """직선 벽의 (f = 둘레 방향 0..1, z) → 아틀라스 st (이미지 위쪽 = v 1)."""
    W, H = TEX_SIZE
    wpx, hpx = _region_px(d, wall)
    row = REGION_Y0[wall] + hpx * (1 - np.asarray(z) / d.wall_h)
    return np.stack([np.asarray(f) * wpx / W, 1 - row / H], axis=-1)


def vent_texture(d: BoxDims = BoxDims(), ss: int = 3) -> np.ndarray:
    """통기구멍을 칠한 아틀라스 (세로, 가로, 3) uint8, 행 0 = 이미지 위쪽. ss×ss 초과표본으로 가장자리를 부드럽게."""
    W, H = TEX_SIZE
    img = np.empty((H, W, 3), float)
    img[:] = PLASTIC_RGB
    for wall in ("long", "short"):
        wpx, hpx = _region_px(d, wall)
        o = (np.arange(ss) + 0.5) / ss
        cols = (np.arange(wpx)[:, None] + o[None, :]).ravel()  # 초과표본 열 좌표
        rows = (np.arange(hpx)[:, None] + o[None, :]).ravel()
        F, R = np.meshgrid(cols / wpx, rows, indexing="xy")
        Z = d.wall_h * (1 - R / hpx)
        hx, hy = outer_halfsize(d, Z)
        half = (hx if wall == "long" else hy) - d.corner_r
        m = vent_mask((2 * F - 1) * half, Z, wall).astype(float)
        cov = m.reshape(hpx, ss, wpx, ss).mean(axis=(1, 3))[..., None]
        y0 = REGION_Y0[wall]
        img[y0:y0 + hpx, :wpx] = (1 - cov) * np.array(PLASTIC_RGB) + cov * np.array(VENT_COLOR)
    return np.clip(np.round(img), 0, 255).astype(np.uint8)


def texel(img: np.ndarray, d: BoxDims, wall: str, s: float, z: float) -> np.ndarray:
    """벽 중심에서 s, 높이 z 자리의 텍스처 색 (검사용)."""
    hx, hy = outer_halfsize(d, z)
    half = (hx if wall == "long" else hy) - d.corner_r
    u, v = _wall_uv(d, wall, (s / half + 1) / 2, z)
    H, W = img.shape[:2]
    return img[min(int((1 - v) * H), H - 1), min(int(u * W), W - 1)].astype(int)


# ---------- 메시 조립 ----------

class _Builder:
    def __init__(self):
        self.pts, self.nrm, self.st, self.counts = [], [], [], []

    def poly(self, p, out, st=None):
        """p: (k,3) 다각형, out: 바깥 방향. 감는 방향을 out 에 맞추고 평면 노멀을 단다. st 없으면 PLAIN_UV."""
        p = np.asarray(p, float)
        st = np.tile(PLAIN_UV, (len(p), 1)) if st is None else np.asarray(st, float)
        n = np.cross(p[1] - p[0], p[2] - p[0])
        if np.linalg.norm(n) < 1e-14:
            n = np.cross(p[2] - p[0], p[3] - p[0]) if len(p) > 3 else n
        if np.dot(n, out) < 0:
            p, st = p[::-1], st[::-1]
            n = -n
        ln = np.linalg.norm(n)
        if ln < 1e-14:
            return
        self.pts.append(p)
        self.st.append(st)
        self.nrm.append(np.tile(n / ln, (len(p), 1)))
        self.counts.append(len(p))

    def strip(self, a, b, out):
        """같은 개수의 닫힌 고리 a, b 사이 사각형 띠. out: (N,3) 또는 (3,)."""
        N = len(a)
        out = np.broadcast_to(out, (N, 3))
        for i in range(N):
            j = (i + 1) % N
            if np.allclose(a[i], a[j]) and np.allclose(b[i], b[j]):
                continue
            self.poly([a[i], a[j], b[j], b[i]], 0.5 * (out[i] + out[j]))

    def mesh(self) -> MeshData:
        pts = np.vstack(self.pts).astype(np.float32)
        return MeshData(points=pts, counts=np.array(self.counts, np.int32),
                        indices=np.arange(len(pts), dtype=np.int32), normals=np.vstack(self.nrm).astype(np.float32),
                        st=np.vstack(self.st).astype(np.float32))


def _ring3(d: BoxDims, z: float, inset: float, n_arc: int):
    hx, hy = outer_halfsize(d, z)
    p, n = rounded_rect_ring(hx - inset, hy - inset, d.corner_r - inset, n_arc)
    return np.column_stack([p, np.full(len(p), z)]), np.column_stack([n, np.zeros(len(p))])


def _add_walls(b: _Builder, d: BoxDims, n_arc: int):
    """벽 바깥·안쪽 면. 모서리 호는 열마다 사각형, 직선 벽은 사각형 하나 + 통기구멍 텍스처 UV."""
    z0, z1 = 0.0, d.wall_h
    for inset, sign in ((0.0, 1.0), (d.wall_t, -1.0)):
        lo, nlo = _ring3(d, z0, inset, n_arc)
        hi, _ = _ring3(d, z1, inset, n_arc)
        for c in range(4):
            for i in range(n_arc):
                a, bb = c * (n_arc + 1) + i, c * (n_arc + 1) + i + 1
                b.poly([lo[a], lo[bb], hi[bb], hi[a]], sign * 0.5 * (nlo[a] + nlo[bb]))
        for k, (_, wall) in enumerate(SEGMENTS):
            a0, a1 = _straight_ends(d, k, z0, inset)
            b0, b1 = _straight_ends(d, k, z1, inset)
            t = a1 - a0
            nout = np.array([t[1], -t[0], 0.0])  # 반시계 둘레의 바깥쪽
            st = _wall_uv(d, wall, np.array([0.0, 1.0, 1.0, 0.0]), np.array([z0, z0, z1, z1]))
            b.poly([a0, a1, b1, b0], sign * nout, st)


def _fan(b: _Builder, ring: np.ndarray, out):
    c = ring.mean(axis=0)
    N = len(ring)
    for i in range(N):
        j = (i + 1) % N
        if np.allclose(ring[i], ring[j]):
            continue
        b.poly([c, ring[i], ring[j]], out)


def box_body_mesh(d: BoxDims = BoxDims(), n_arc: int = 8) -> MeshData:
    b = _Builder()
    _add_walls(b, d, n_arc)
    up = np.array([0.0, 0.0, 1.0])
    # 바닥: 아랫면 = 바깥 고리 z=0, 윗면 = 안쪽 고리 z=floor_t
    bot, _ = _ring3(d, 0.0, 0.0, n_arc)
    top, _ = _ring3(d, d.floor_t, d.wall_t, n_arc)
    _fan(b, bot, -up)
    _fan(b, top, up)
    # 림
    zt, zr = d.wall_h, d.wall_h + d.rim_h
    ring_o, n = _ring3(d, zt, 0.0, n_arc)
    ring_i, _ = _ring3(d, zt, d.wall_t, n_arc)
    ring_R, _ = _ring3(d, zt, -d.rim_w, n_arc)
    lift = np.array([0.0, 0.0, d.rim_h])
    b.strip(ring_o, ring_R, -up)  # 림 아랫면
    b.strip(ring_R, ring_R + lift, n)  # 림 바깥 옆면
    b.strip(ring_i + lift, ring_R + lift, up)  # 림 윗면
    b.strip(ring_i, ring_i + lift, -n)  # 림 안쪽 옆면
    return b.mesh()


FLOOR_HOLES = ((0.0, 0.0), (0.0, 0.09), (0.0, -0.09), (0.15, 0.07), (0.15, -0.07), (-0.15, 0.07), (-0.15, -0.07))


def floor_hole_discs(d: BoxDims = BoxDims(), r: float = 0.003, n: int = 12) -> MeshData:
    """바닥 구멍 표시용 짙은 원판 (실제로 뚫지 않음 — 위에서 보는 모양만)."""
    b = _Builder()
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    z = d.floor_t + 0.0002
    for x, y in FLOOR_HOLES:
        ring = np.column_stack([x + r * np.cos(a), y + r * np.sin(a), np.full(n, z)])
        _fan(b, ring, np.array([0.0, 0.0, 1.0]))
    return b.mesh()


def _add_box(b: _Builder, lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    c = 0.5 * (lo + hi)
    for ax in range(3):
        for s in (-1, 1):
            v = [[lo[i], hi[i]] for i in range(3)]
            fixed = hi[ax] if s > 0 else lo[ax]
            o1, o2 = [i for i in range(3) if i != ax]
            q = []
            for a_, b_ in ((0, 0), (1, 0), (1, 1), (0, 1)):
                p = np.zeros(3)
                p[ax] = fixed
                p[o1] = v[o1][a_]
                p[o2] = v[o2][b_]
                q.append(p)
            out = np.zeros(3)
            out[ax] = s
            b.poly(q, out)


def _span(s: int, a: float, b_: float):
    return (min(s * a, s * b_), max(s * a, s * b_))


def handle_mesh(d: BoxDims = BoxDims(), side: int = 1) -> MeshData:
    """분리형 손잡이 (ㄷ자 틀 + 경첩 클립). side = +1 (+X 쪽) / -1."""
    b = _Builder()
    x_out = d.length / 2
    x_in = x_out - d.handle_w
    zt = d.height
    hl = d.handle_len / 2
    # 손잡이 막대
    x0, x1 = _span(side, x_in, x_out)
    _add_box(b, (x0, -hl, zt - d.handle_h), (x1, hl, zt))
    # 팔 2개 (림 위로 안쪽 연결)
    ax0, ax1 = _span(side, x_in - 0.020, x_in)
    for sy in (-1, 1):
        y0, y1 = _span(sy, hl - d.handle_w, hl)
        _add_box(b, (ax0, y0, zt - 0.006), (ax1, y1, zt))
    # 경첩 클립 (모서리 바깥으로 튀어나옴 — 전체 폭 330 mm)
    cx0, cx1 = _span(side, x_in - 0.008, x_in + 0.008)
    for sy in (-1, 1):
        y0, y1 = _span(sy, d.width / 2 - 0.010, d.width / 2)
        _add_box(b, (cx0, y0, zt - 0.014), (cx1, y1, zt - 0.002))
        y0, y1 = _span(sy, hl, d.width / 2 - 0.010)
        _add_box(b, (cx0, y0, zt - 0.008), (cx1, y1, zt - 0.002))
    return b.mesh()


def collision_slabs(d: BoxDims = BoxDims(), t: float = 0.006) -> list:
    """정적 충돌용 얇은 상자 5개: (이름, 중심(3), 크기(3), 오일러 XYZ 도)."""
    out = [("Floor", np.array([0.0, 0.0, d.floor_t / 2]), np.array([d.floor_x, d.floor_y, d.floor_t]), np.zeros(3))]
    zc = d.wall_h / 2
    hxm, hym = outer_halfsize(d, zc)
    for name, axis, sgn in (("Wall_PosY", 1, 1), ("Wall_NegY", 1, -1), ("Wall_PosX", 0, 1), ("Wall_NegX", 0, -1)):
        if axis == 1:
            run = (d.top_y - d.floor_y) / 2
            ang = np.degrees(np.arctan2(run, d.wall_h))
            slant = np.hypot(run, d.wall_h)
            c = np.array([0.0, sgn * (hym - d.wall_t + t / 2), zc])
            size = np.array([2 * hxm, t, slant])
            rot = np.array([-sgn * ang, 0.0, 0.0])
        else:
            run = (d.top_x - d.floor_x) / 2
            ang = np.degrees(np.arctan2(run, d.wall_h))
            slant = np.hypot(run, d.wall_h)
            c = np.array([sgn * (hxm - d.wall_t + t / 2), 0.0, zc])
            size = np.array([t, 2 * hym, slant])
            rot = np.array([0.0, sgn * ang, 0.0])
        out.append((name, c, size, rot))
    return out
