"""딸기 포기(잎·잎자루·화방 줄기·크라운)용 procedural mesh 기본 도형 (numpy만 사용).

    bezier / polyline_length / point_at_length : 줄기 곡선 계산
    tube_mesh        : 곡선을 따라 원을 쓸어 만든 관 (잎자루, 화방 줄기, 과경)
    leaflet_mesh     : 톱니 가장자리 + 주맥을 따라 V자로 접힌 + 끝이 처진 소엽 1장
    trifoliate_leaf  : 잎자루 끝에 소엽 3장 (딸기 잎 = 3출엽)
    crown_mesh       : 포기 밑동(크라운)
    merge_meshes     : 여러 MeshData 를 하나로 합침 (prim 개수 줄이기 → Isaac 로딩/렌더 부담 감소)
"""

from __future__ import annotations

import numpy as np

from strawberry_mesh import MeshData, vertex_normals

UP = np.array([0.0, 0.0, 1.0])

# 색 (linear RGB 근사)
LEAF_DARK = np.array([0.10, 0.30, 0.07])
LEAF_YOUNG = np.array([0.26, 0.50, 0.13])
LEAF_MIDRIB = np.array([0.42, 0.58, 0.25])
STEM_GREEN = np.array([0.30, 0.46, 0.17])
STEM_RED = np.array([0.48, 0.20, 0.12])  # 딸기 잎자루·화방 줄기 밑동은 붉은 기가 돌기도 함
CROWN_BROWN = np.array([0.30, 0.22, 0.12])


# ---------------------------------------------------------------------------
# 곡선
# ---------------------------------------------------------------------------
def bezier(p0, p1, p2, p3, n: int = 16) -> np.ndarray:
    t = np.linspace(0.0, 1.0, n)[:, None]
    p0, p1, p2, p3 = (np.asarray(p, float) for p in (p0, p1, p2, p3))
    return (1 - t) ** 3 * p0 + 3 * (1 - t) ** 2 * t * p1 + 3 * (1 - t) * t**2 * p2 + t**3 * p3


def polyline_length(pts: np.ndarray) -> float:
    return float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())


def truncate_from_end(pts: np.ndarray, dist: float) -> tuple[np.ndarray, np.ndarray]:
    """곡선 끝에서 dist 만큼 거슬러 올라간 점에서 자름 → (앞부분 곡선, 자른 점)."""
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    acc = 0.0
    for i in range(len(seg) - 1, -1, -1):
        if acc + seg[i] >= dist:
            r = (dist - acc) / seg[i]
            cut = pts[i + 1] + (pts[i] - pts[i + 1]) * r
            return np.vstack([pts[: i + 1], cut]), cut
        acc += seg[i]
    return pts[:1].copy(), pts[0].copy()


def _cross(a, b):
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def _frames(pts: np.ndarray):
    """평행 이동(parallel transport) 프레임 → 꼬임 없는 관. (점마다 np.cross 를 부르면 느려서 직접 계산)"""
    tan = np.gradient(pts, axis=0)
    tan /= np.linalg.norm(tan, axis=1, keepdims=True) + 1e-12
    ref = UP if abs(tan[0] @ UP) < 0.9 else np.array([1.0, 0.0, 0.0])
    n = _cross(tan[0], ref)
    n /= np.linalg.norm(n)
    normals = [n]
    for i in range(1, len(pts)):
        t0, t1 = tan[i - 1], tan[i]
        v = _cross(t0, t1)
        s = float(np.sqrt(v @ v))
        if s > 1e-9:
            v /= s
            c = float(t0 @ t1)
            ang = np.arctan2(s, c)
            ca, sa = np.cos(ang), np.sin(ang)
            n = n * ca + _cross(v, n) * sa + v * (v @ n) * (1 - ca)
        n = n - t1 * (n @ t1)
        n /= np.sqrt(n @ n)
        normals.append(n)
    normals = np.array(normals)
    binormals = np.cross(tan, normals)
    return tan, normals, binormals


# ---------------------------------------------------------------------------
# 병합
# ---------------------------------------------------------------------------
def merge_meshes(meshes: list[MeshData]) -> MeshData:
    meshes = [m for m in meshes if m is not None and len(m.points)]
    pts, cnt, idx, nrm, col = [], [], [], [], []
    off = 0
    for m in meshes:
        pts.append(m.points)
        cnt.append(m.face_vertex_counts)
        idx.append(m.face_vertex_indices + off)
        nrm.append(m.normals if m.normals is not None else vertex_normals(m.points, m.face_vertex_counts, m.face_vertex_indices))
        col.append(m.colors if m.colors is not None else np.full((len(m.points), 3), 0.5, np.float32))
        off += len(m.points)
    return MeshData(
        points=np.vstack(pts).astype(np.float32),
        face_vertex_counts=np.concatenate(cnt).astype(np.int32),
        face_vertex_indices=np.concatenate(idx).astype(np.int32),
        normals=np.vstack(nrm).astype(np.float32),
        colors=np.vstack(col).astype(np.float32),
    )


# ---------------------------------------------------------------------------
# 관 (줄기)
# ---------------------------------------------------------------------------
def tube_mesh(pts: np.ndarray, r0: float, r1: float | None = None, n_side: int = 6, color0=STEM_GREEN, color1=None) -> MeshData:
    """곡선 pts 를 따라 반지름 r0→r1, 색 color0→color1 로 변하는 관 (끝은 열려 있음: 아주 가늘어서 안 보임)."""
    pts = np.asarray(pts, float)
    r1 = r0 if r1 is None else r1
    color1 = color0 if color1 is None else color1
    n = len(pts)
    _, N, B = _frames(pts)
    a = np.linspace(0, 2 * np.pi, n_side, endpoint=False)
    s = np.linspace(0, 1, n)
    rad = (r0 + (r1 - r0) * s)[:, None, None]
    ring = np.cos(a)[None, :, None] * N[:, None, :] + np.sin(a)[None, :, None] * B[:, None, :]
    P = (pts[:, None, :] + rad * ring).reshape(-1, 3)
    i, j = np.meshgrid(np.arange(n - 1), np.arange(n_side), indexing="ij")
    i, j = i.ravel(), j.ravel()
    jn = (j + 1) % n_side
    quads = np.stack([i * n_side + j, i * n_side + jn, (i + 1) * n_side + jn, (i + 1) * n_side + j], axis=1)
    cols = (np.asarray(color0)[None, :] * (1 - s[:, None]) + np.asarray(color1)[None, :] * s[:, None])
    cols = np.repeat(cols, n_side, axis=0)
    counts = np.full(len(quads), 4, np.int32)
    idx = quads.ravel().astype(np.int32)
    return MeshData(P.astype(np.float32), counts, idx, ring.reshape(-1, 3).astype(np.float32), cols.astype(np.float32))


# ---------------------------------------------------------------------------
# 잎
# ---------------------------------------------------------------------------
def leaflet_mesh(rng: np.random.Generator, length: float, width_ratio: float = 0.65, n_u: int = 12, n_v: int = 7, color=LEAF_DARK) -> MeshData:
    """소엽 1장. 로컬 좌표: 밑동 = 원점, 주맥 = +X, 폭 = ±Y, 앞면 노멀 ≈ +Z.

    - 외곽선: 타원형(가운데보다 약간 끝쪽이 넓음) × 톱니(딸기 잎 특유의 굵은 톱니 10~14개)
    - 주맥을 따라 V자로 접힘(fold), 끝으로 갈수록 아래로 처짐(droop), 전체가 살짝 오목(cup)
    """
    W = length * width_ratio / 2
    n_teeth = int(rng.integers(10, 15))
    tooth = rng.uniform(0.06, 0.10)
    fold = rng.uniform(0.10, 0.30)  # 가장자리가 들리는 정도 (폭 대비)
    droop = rng.uniform(0.05, 0.25) * length
    twist = rng.uniform(-0.15, 0.15)

    u = np.linspace(0.0, 1.0, n_u)
    v = np.linspace(-1.0, 1.0, n_v)
    U, V = np.meshgrid(u, v, indexing="ij")
    half = W * np.sin(np.pi * np.clip(U, 0, 1) ** 0.75) ** 0.85  # 밑은 좁고 끝은 둥글게 모아짐
    saw = 1.0 - tooth * ((U * n_teeth) % 1.0) * (U > 0.18)  # 톱니
    half = half * saw
    x = U * length
    y = V * half
    z = fold * np.abs(V) * half - droop * U**2 + twist * V * half * U
    pts = np.stack([x, y, z], axis=-1).reshape(-1, 3)

    i, j = np.meshgrid(np.arange(n_u - 1), np.arange(n_v - 1), indexing="ij")
    i, j = i.ravel(), j.ravel()
    quads = np.stack([i * n_v + j, (i + 1) * n_v + j, (i + 1) * n_v + j + 1, i * n_v + j + 1], axis=1)
    counts = np.full(len(quads), 4, np.int32)
    idx = quads.ravel().astype(np.int32)

    base = np.clip(np.asarray(color) * rng.uniform(0.85, 1.15), 0, 1)
    midrib = np.exp(-((V.ravel() / 0.18) ** 2))  # 주맥 부근 밝게
    edge = np.abs(V.ravel()) ** 3  # 가장자리 약간 어둡게
    cols = base[None, :] * (1 - 0.45 * midrib[:, None]) + LEAF_MIDRIB[None, :] * 0.45 * midrib[:, None]
    cols = cols * (1 - 0.15 * edge[:, None])
    m = MeshData(pts.astype(np.float32), counts, idx, None, np.clip(cols, 0, 1).astype(np.float32))
    m.normals = vertex_normals(m.points, counts, idx)
    return m


def transform_mesh(m: MeshData, R: np.ndarray, t) -> MeshData:
    pts = m.points.astype(float) @ R.T + np.asarray(t, float)
    nrm = None if m.normals is None else (m.normals.astype(float) @ R.T)
    return MeshData(pts.astype(np.float32), m.face_vertex_counts, m.face_vertex_indices,
                    None if nrm is None else nrm.astype(np.float32), m.colors)


def frame_from_heading(heading, pitch: float = 0.0, roll: float = 0.0) -> np.ndarray:
    """로컬 +X 를 수평 방향 heading 으로, pitch(+위) 만큼 들고, 주맥 축 기준 roll 만큼 비튼 회전행렬."""
    h = np.asarray(heading, float)
    h = h - UP * (h @ UP)
    h /= np.linalg.norm(h)
    x = h * np.cos(pitch) + UP * np.sin(pitch)
    y = np.cross(UP, h)
    y /= np.linalg.norm(y)
    z = np.cross(x, y)
    # roll: x 축 기준 회전
    yr = y * np.cos(roll) + z * np.sin(roll)
    zr = np.cross(x, yr)
    return np.stack([x, yr, zr], axis=1)


def trifoliate_leaf(rng: np.random.Generator, attach, heading, pitch: float, size: float, color, res=(12, 7)) -> MeshData:
    """잎자루 끝(attach)에 소엽 3장. 가운데 소엽은 heading, 양쪽은 ±35~55° 벌어짐.
    res = 소엽 격자 (길이 방향, 폭 방향). 해상도를 바꿔도 난수 사용 순서는 같아 모양은 유지된다."""
    parts = []
    spread = np.deg2rad(rng.uniform(35, 55))
    h = np.asarray(heading, float)
    for k, (yaw, scale) in enumerate([(0.0, 1.0), (spread, 0.88), (-spread, 0.88)]):
        c, s = np.cos(yaw), np.sin(yaw)
        hk = np.array([h[0] * c - h[1] * s, h[0] * s + h[1] * c, 0.0])
        # 양쪽 소엽은 바깥쪽으로 약간 기울어짐
        roll = 0.0 if k == 0 else np.sign(yaw) * rng.uniform(0.1, 0.35)
        R = frame_from_heading(hk, pitch + rng.uniform(-0.12, 0.12), roll)
        lf = leaflet_mesh(rng, size * scale * rng.uniform(0.92, 1.08), rng.uniform(0.58, 0.72), n_u=res[0], n_v=res[1], color=color)
        parts.append(transform_mesh(lf, R, attach))
    return merge_meshes(parts)


def crown_mesh(center, radius: float = 0.016, height: float = 0.02) -> MeshData:
    """크라운: 배지 위로 살짝 솟은 짧은 원뿔대."""
    c = np.asarray(center, float)
    pts = np.array([c, c + UP * height])
    return tube_mesh(pts, radius, radius * 0.6, n_side=8, color0=CROWN_BROWN, color1=STEM_GREEN * 0.8)


# ---------------------------------------------------------------------------
# 꽃 / 봉오리
# ---------------------------------------------------------------------------
PETAL_WHITE = np.array([0.96, 0.96, 0.92])
RECEPTACLE_YELLOW = np.array([0.95, 0.78, 0.18])
SEPAL_GREEN = np.array([0.20, 0.42, 0.13])


def frame_from_axis(axis) -> np.ndarray:
    """로컬 +Z 를 axis 로 보내는 회전행렬."""
    z = np.asarray(axis, float)
    z = z / np.linalg.norm(z)
    ref = UP if abs(z @ UP) < 0.95 else np.array([1.0, 0.0, 0.0])
    x = np.cross(ref, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.stack([x, y, z], axis=1)


def _disc(radius: float, n: int, z: float, color, center=(0.0, 0.0), sx: float = 1.0, cup: float = 0.0) -> MeshData:
    """로컬 XY 평면의 (타)원판 팬. cup>0 이면 가장자리가 +Z 로 들림."""
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.stack([center[0] + radius * sx * np.cos(a), center[1] + radius * np.sin(a), np.full(n, z) + cup * radius], axis=1)
    pts = np.vstack([[center[0], center[1], z], ring])
    tri = np.array([[0, 1 + i, 1 + (i + 1) % n] for i in range(n)], np.int32)
    cols = np.tile(np.asarray(color, float), (len(pts), 1))
    m = MeshData(pts.astype(np.float32), np.full(n, 3, np.int32), tri.ravel(), None, cols.astype(np.float32))
    m.normals = vertex_normals(m.points, m.face_vertex_counts, m.face_vertex_indices)
    return m


def flower_mesh(rng: np.random.Generator, center, axis, size: float = 1.0) -> MeshData:
    """핀 꽃: 흰 꽃잎 5장 + 노란 꽃턱(암술·수술 자리) + 뒤쪽 꽃받침. 지름 약 2.5 cm × size."""
    parts = []
    phase = rng.uniform(0, 2 * np.pi)
    for k in range(5):
        a = phase + 2 * np.pi * k / 5
        c = (0.0065 * size * np.cos(a), 0.0065 * size * np.sin(a))
        petal = _disc(0.0055 * size, 10, 0.0, PETAL_WHITE * rng.uniform(0.97, 1.0), center=c, cup=0.25)
        parts.append(petal)
    parts.append(_disc(0.0035 * size, 10, 0.0012, RECEPTACLE_YELLOW, cup=0.5))
    for k in range(5):  # 꽃받침: 꽃잎 사이로 살짝 보임
        a = phase + 2 * np.pi * (k + 0.5) / 5
        c = (0.006 * size * np.cos(a), 0.006 * size * np.sin(a))
        parts.append(_disc(0.0035 * size, 6, -0.0008, SEPAL_GREEN, center=c, sx=0.6))
    return transform_mesh(merge_meshes(parts), frame_from_axis(axis), center)


def bud_mesh(center, axis, frac: float) -> MeshData:
    """꽃봉오리: 꽃받침에 싸인 작은 타원체. frac(0~1)에 따라 커지고 끝에 흰 꽃잎이 비친다."""
    r = 0.0018 + 0.0027 * np.clip(frac, 0, 1)
    n_u, n_v = 8, 10
    u = np.linspace(0, np.pi, n_u)
    v = np.linspace(0, 2 * np.pi, n_v, endpoint=False)
    U, V = np.meshgrid(u, v, indexing="ij")
    pts = np.stack([r * np.sin(U) * np.cos(V), r * np.sin(U) * np.sin(V), 1.3 * r * (1 - np.cos(U))], axis=-1).reshape(-1, 3)
    quads = [[i * n_v + j, i * n_v + (j + 1) % n_v, (i + 1) * n_v + (j + 1) % n_v, (i + 1) * n_v + j] for i in range(n_u - 1) for j in range(n_v)]
    tip = (U.ravel() / np.pi) ** 4 * np.clip(frac * 1.5 - 0.5, 0, 1)  # 개화 직전 끝이 하얗게
    cols = SEPAL_GREEN[None, :] * (1 - tip[:, None]) + PETAL_WHITE[None, :] * tip[:, None]
    m = MeshData(pts.astype(np.float32), np.full(len(quads), 4, np.int32), np.array(quads, np.int32).ravel(), None, cols.astype(np.float32))
    m.normals = vertex_normals(m.points, m.face_vertex_counts, m.face_vertex_indices)
    return transform_mesh(m, frame_from_axis(axis), center)
