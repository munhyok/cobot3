"""상자 속 딸기 채우기 — numpy 만 사용.

1) 저해상도 딸기: make_body_mesh 의 링 격자를 솎아 면 ~800 개로.
2) 뭉치(clump): 정사각 칸 안에 딸기를 눕혀 높이맵 위로 떨어뜨려 쌓는다. 딸기는 타원체
   (반축 r, r, L/2; 축 = 딸기 로컬 Z, 원점 = 꽃받침 쪽 끝) 로 근사한다. 새 딸기의 아랫면이
   현재 높이맵(윗면 포락선) 위에 놓이므로 이미 놓인 딸기와 겹치지 않는다.
3) 상자 채우기: 안쪽 바닥을 3×2 칸으로 나누고, 목표 평균 높이가 될 때까지 층을 쌓는다. 칸마다 뭉치
   종류·회전(0/180°)과 듬성함(원본 / 딸기 25·50·75 % 만 남긴 변형 / 없음)을 고른다. 윗면 높이맵으로
   충돌 메시를 만든다.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from box_math import BoxDims, MeshData, outer_halfsize


# ---------- 1) 저해상도 딸기 ----------

@dataclass
class LowpolyMesh:
    points: np.ndarray
    face_vertex_counts: np.ndarray
    face_vertex_indices: np.ndarray
    normals: np.ndarray
    st: np.ndarray

    @property
    def counts(self):
        return self.face_vertex_counts

    @property
    def indices(self):
        return self.face_vertex_indices


def decimate_ring_mesh(points, normals, st, n_rings: int = 48, n_seg: int = 64,
                       ring_step: int = 2, seg_step: int = 2) -> LowpolyMesh:
    """berry_shape.make_body_mesh 정점 배치(링 n_rings×(n_seg+1) → 위 극 n_col → 끝 극 n_col)를 솎는다."""
    n_col = n_seg + 1
    ri = np.unique(np.r_[np.arange(0, n_rings, ring_step), n_rings - 1])
    cj = np.arange(0, n_seg + 1, seg_step)
    assert cj[-1] == n_seg, "seg_step 은 n_seg 의 약수여야 함"
    sel = np.concatenate([(ri[:, None] * n_col + cj[None, :]).ravel(),
                          n_rings * n_col + cj, n_rings * n_col + n_col + cj])
    nr, nc = len(ri), len(cj)
    ns = nc - 1
    i_top, i_tip = nr * nc, nr * nc + nc

    def vid(i, j):
        return i * nc + j

    counts, idx = [], []
    for j in range(ns):
        counts.append(3)
        idx += [i_top + j, vid(0, j + 1), vid(0, j)]
    for i in range(nr - 1):
        for j in range(ns):
            counts.append(4)
            idx += [vid(i, j), vid(i, j + 1), vid(i + 1, j + 1), vid(i + 1, j)]
    for j in range(ns):
        counts.append(3)
        idx += [vid(nr - 1, j), vid(nr - 1, j + 1), i_tip + j]
    return LowpolyMesh(points=np.asarray(points, np.float32)[sel], face_vertex_counts=np.array(counts, np.int32),
                       face_vertex_indices=np.array(idx, np.int32), normals=np.asarray(normals, np.float32)[sel],
                       st=np.asarray(st, np.float32)[sel])


# ---------- 2) 뭉치 ----------

@dataclass(frozen=True)
class BerrySpec:
    idx: int  # 완숙 딸기 목록에서의 번호
    length: float
    radius: float


@dataclass
class Placed:
    spec_i: int
    origin: np.ndarray  # 딸기 USD 원점(꽃받침 쪽 끝)의 위치
    rot: np.ndarray  # 3×3, 로컬 → 뭉치
    center: np.ndarray  # 타원체 중심
    A: np.ndarray  # 타원체 행렬 (x-c)^T A (x-c) = 1


@dataclass
class Clump:
    placed: list
    top_map: np.ndarray  # (nx,ny) 윗면 z, 딸기 없는 칸 NaN
    bot_map: np.ndarray  # (nx,ny) 아랫면 z
    res: float
    tile: tuple  # (x 폭, y 폭)


def ellipsoid_matrix(R: np.ndarray, radius: float, length: float) -> np.ndarray:
    D = np.diag([1 / radius ** 2, 1 / radius ** 2, 4 / length ** 2])
    return R @ D @ R.T


def ellipsoid_bottom_top(c, A, X, Y):
    """(X, Y) 위치에서 타원체 아랫면·윗면 z. 발자국 밖은 NaN."""
    dx, dy = np.asarray(X) - c[0], np.asarray(Y) - c[1]
    a = A[2, 2]
    b = 2 * (A[0, 2] * dx + A[1, 2] * dy)
    cc = A[0, 0] * dx ** 2 + 2 * A[0, 1] * dx * dy + A[1, 1] * dy ** 2 - 1
    disc = b ** 2 - 4 * a * cc
    with np.errstate(invalid="ignore"):
        sq = np.where(disc >= 0, np.sqrt(np.where(disc >= 0, disc, 0)), np.nan)
    return c[2] + (-b - sq) / (2 * a), c[2] + (-b + sq) / (2 * a)


def _rot_from_axis(axis, roll):
    z = axis / np.linalg.norm(axis)
    ref = np.array([0.0, 0.0, 1.0]) if abs(z[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x = np.cross(ref, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    cr, sr = np.cos(roll), np.sin(roll)
    x, y = cr * x + sr * y, -sr * x + cr * y
    return np.column_stack([x, y, z])


def _unit_sphere(n: int = 160) -> np.ndarray:
    k = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * k / n)
    th = np.pi * (1 + 5 ** 0.5) * k
    return np.column_stack([np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)])


_SPHERE = _unit_sphere()


def placed_surface_points(placed, specs) -> np.ndarray:
    out = []
    for p in placed:
        s = specs[p.spec_i]
        out.append(p.center + (_SPHERE * [s.radius, s.radius, s.length / 2]) @ p.rot.T)
    return np.vstack(out)


def _kernel(A, res):
    """타원체(중심 = 칸 중심) 발자국의 칸 오프셋 (di, dj) 과 상대 아랫면·윗면 높이."""
    ext = np.sqrt(np.diag(np.linalg.inv(A)))
    ki, kj = int(np.ceil(ext[0] / res)), int(np.ceil(ext[1] / res))
    di, dj = np.meshgrid(np.arange(-ki, ki + 1), np.arange(-kj, kj + 1), indexing="ij")
    zb, zt = ellipsoid_bottom_top(np.zeros(3), A, di * res, dj * res)
    m = np.isfinite(zb)
    return di[m], dj[m], zb[m], zt[m], ext


def make_clump(specs, rng: np.random.Generator, tile=(0.148, 0.135), n_berries: int = 16,
               res: float = 0.002, n_yaw: int = 12, tilts_deg=(-15.0, 0.0, 15.0, 45.0, -70.0),
               max_lift: float = 1.6, edge_weight: float = 0.05) -> Clump:
    """직사각 칸(tile = (x 폭, y 폭))에 딸기를 하나씩 떨어뜨린다 (최대 n_berries 개).

    딸기마다 모든 칸 위치 × 방향(yaw n_yaw × tilt) 에서 중심 높이 cz 를 구하고(높이맵의 max-plus 팽창),
    cz + edge_weight × (칸 가장자리까지 남는 거리) 가 가장 작은 자리에 놓는다 — 낮은 곳부터, 가장자리부터
    채워 이웃 뭉치와의 이음매에 빈 줄이 생기지 않는다. 가장 좋은 자리의 cz 가 max_lift × 반지름을 넘으면 그 딸기는 넣지 않는다.
    """
    tile = (float(tile[0]), float(tile[1]))
    nx, ny = int(round(tile[0] / res)), int(round(tile[1] / res))
    xs = -tile[0] / 2 + (np.arange(nx) + 0.5) * res
    ys = -tile[1] / 2 + (np.arange(ny) + 0.5) * res
    H = np.zeros((nx, ny))
    top = np.full((nx, ny), np.nan)
    bot = np.full((nx, ny), np.nan)
    order = rng.permutation(len(specs))
    placed = []
    for k in range(n_berries):
        si = int(order[k % len(order)])
        s = specs[si]
        best = None
        yaw0 = rng.uniform(0, 2 * np.pi)
        for yaw in yaw0 + np.arange(n_yaw) * np.pi / n_yaw:
            for tilt in np.deg2rad(tilts_deg):
                axis = np.array([np.cos(yaw) * np.cos(tilt), np.sin(yaw) * np.cos(tilt), np.sin(tilt)])
                R = _rot_from_axis(axis, rng.uniform(0, 2 * np.pi))
                A = ellipsoid_matrix(R, s.radius, s.length)
                di, dj, zb, zt, ext = _kernel(A, res)
                # 중심 칸 범위: 타원체 반폭이 칸 안에 들고, 발자국 칸이 격자 안에 드는 곳
                ok_i = np.nonzero(np.abs(xs) + ext[0] <= tile[0] / 2)[0]
                ok_j = np.nonzero(np.abs(ys) + ext[1] <= tile[1] / 2)[0]
                if len(ok_i) == 0 or len(ok_j) == 0:
                    continue
                lo_i, hi_i = max(ok_i[0], -di.min()), min(ok_i[-1], nx - 1 - di.max())
                lo_j, hi_j = max(ok_j[0], -dj.min()), min(ok_j[-1], ny - 1 - dj.max())
                if hi_i < lo_i or hi_j < lo_j:
                    continue
                cz = np.full((hi_i - lo_i + 1, hi_j - lo_j + 1), ext[2])
                for a_, b_, z_ in zip(di, dj, zb):
                    np.maximum(cz, H[lo_i + a_:hi_i + 1 + a_, lo_j + b_:hi_j + 1 + b_] - z_, out=cz)
                gap = np.minimum((tile[0] / 2 - ext[0] - np.abs(xs[lo_i:hi_i + 1]))[:, None],
                                 (tile[1] / 2 - ext[1] - np.abs(ys[lo_j:hi_j + 1]))[None, :])
                score = cz + edge_weight * gap
                ii, jj = np.unravel_index(np.argmin(score), score.shape)
                if best is None or score[ii, jj] < best[0]:
                    best = (score[ii, jj], cz[ii, jj], lo_i + ii, lo_j + jj, R, A, di, dj, zb, zt)
        if best is None or best[1] > max_lift * s.radius:
            continue
        _, cz, ci, cj, R, A, di, dj, zb, zt = best
        I, J = ci + di, cj + dj
        H[I, J] = np.maximum(H[I, J], cz + zt)
        top[I, J] = np.fmax(top[I, J], cz + zt)
        bot[I, J] = np.fmin(bot[I, J], cz + zb)
        c = np.array([xs[ci], ys[cj], cz])
        origin = c - R @ np.array([0.0, 0.0, s.length / 2])
        placed.append(Placed(spec_i=si, origin=origin, rot=R, center=c, A=A))
    return Clump(placed=placed, top_map=top, bot_map=bot, res=res, tile=tile)


# ---------- 3) 상자 채우기 ----------

def inner_halfsize(d: BoxDims, z):
    hx, hy = outer_halfsize(d, z)
    return hx - d.wall_t, hy - d.wall_t


def inside_inner(d: BoxDims, x, y, z, tol: float = 1e-4) -> np.ndarray:
    hx, hy = inner_halfsize(d, np.minimum(z, d.wall_h))
    ri = d.corner_r - d.wall_t
    ax, ay = np.abs(x), np.abs(y)
    dx, dy = ax - (hx - ri), ay - (hy - ri)
    in_rect = (ax <= hx + tol) & (ay <= hy + tol)
    corner = (dx > 0) & (dy > 0)
    return in_rect & (~corner | (np.hypot(dx, dy) <= ri + tol))


def _rotz(deg: float) -> np.ndarray:
    a = np.deg2rad(deg)
    return np.array([[np.cos(a), -np.sin(a), 0.0], [np.sin(a), np.cos(a), 0.0], [0.0, 0.0, 1.0]])


@dataclass
class Fill:
    items: list  # (clump_i, x, y, z, yaw_deg)
    top_map: np.ndarray  # 상자 격자 윗면 z, 딸기 없는 칸 NaN
    height: np.ndarray  # 바닥 포함 높이 (빈 칸 = 바닥 윗면)
    xs: np.ndarray
    ys: np.ndarray
    res: float
    berries: list = field(default_factory=list)  # 뭉치 밖 개별 딸기 (상자 좌표 Placed)

    def all_berries(self, clumps) -> list:
        """모든 딸기를 상자 좌표 Placed 로 (뭉치 항목 → 변환, 그다음 개별 딸기)."""
        out = []
        for ci, x, y, z, yaw in self.items:
            out += [_transform(p, yaw, (x, y, z)) for p in clumps[ci].placed]
        return out + list(self.berries)

    def _index(self, X, Y):
        i = np.clip(np.round((np.asarray(X) - self.xs[0]) / self.res).astype(int), 0, len(self.xs) - 1)
        j = np.clip(np.round((np.asarray(Y) - self.ys[0]) / self.res).astype(int), 0, len(self.ys) - 1)
        return i, j

    def sample_top(self, X, Y):
        i, j = self._index(X, Y)
        return self.top_map[i, j]

    def sample_height(self, X, Y):
        i, j = self._index(X, Y)
        return self.height[i, j]

    def world_points(self, clumps, specs) -> np.ndarray:
        return placed_surface_points(self.all_berries(clumps), specs)


def _transform(p: Placed, yaw: float, t) -> Placed:
    Rz = _rotz(yaw)
    t = np.asarray(t, float)
    return Placed(spec_i=p.spec_i, origin=Rz @ p.origin + t, rot=Rz @ p.rot, center=Rz @ p.center + t,
                  A=Rz @ p.A @ Rz.T)


def _clump_map_world(clump: Clump, m: np.ndarray, x, y, yaw, Xw, Yw):
    """뭉치 지도 m 을 (x, y, yaw) 로 놓았을 때 세계 격자 (Xw, Yw) 에서의 값 (가장 가까운 칸)."""
    R = _rotz(-yaw)[:2, :2]
    lx = R[0, 0] * (Xw - x) + R[0, 1] * (Yw - y)
    ly = R[1, 0] * (Xw - x) + R[1, 1] * (Yw - y)
    i = np.floor((lx + clump.tile[0] / 2) / clump.res).astype(int)
    j = np.floor((ly + clump.tile[1] / 2) / clump.res).astype(int)
    ok = (i >= 0) & (i < m.shape[0]) & (j >= 0) & (j < m.shape[1])
    out = np.full(Xw.shape, np.nan)
    out[ok] = m[i[ok], j[ok]]
    return out


YAWS = (0.0, 180.0)  # 직사각 칸이라 180° 만
SPARSE_FRACS = (0.25, 0.5, 0.75)


def clump_maps(placed, tile, res: float = 0.002):
    """놓인 딸기(타원체)로 뭉치 윗면·아랫면 지도를 다시 계산."""
    nx, ny = int(round(tile[0] / res)), int(round(tile[1] / res))
    xs = -tile[0] / 2 + (np.arange(nx) + 0.5) * res
    ys = -tile[1] / 2 + (np.arange(ny) + 0.5) * res
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    top = np.full((nx, ny), np.nan)
    bot = np.full((nx, ny), np.nan)
    for p in placed:
        zb, zt = ellipsoid_bottom_top(p.center, p.A, X, Y)
        top = np.fmax(top, zt)
        bot = np.fmin(bot, zb)
    return top, bot


def removal_order(clump: Clump, rng: np.random.Generator) -> list:
    """딸기를 빼는 순서: 위에 얹힌 딸기 먼저 (남은 딸기가 떠 있지 않게), 그다음 바닥 딸기 무작위."""
    n = len(clump.placed)
    lifted = [i for i, p in enumerate(clump.placed) if p.center[2] > 1.1 * np.sqrt(1 / p.A.diagonal().max())]
    floor = [i for i in range(n) if i not in lifted]
    return [int(i) for i in rng.permutation(lifted)] + [int(i) for i in rng.permutation(floor)]


def sparse_clump(clump: Clump, frac: float, order: list) -> Clump:
    """딸기를 frac 만큼만 남긴 뭉치 (order 앞쪽부터 뺀다 → 같은 order 면 비율이 클수록 딸기가 포함 관계)."""
    n = len(clump.placed)
    keep = max(1, int(round(n * frac)))
    kept = sorted(order[n - keep:])
    placed = [clump.placed[i] for i in kept]
    top, bot = clump_maps(placed, clump.tile, clump.res)
    return Clump(placed=placed, top_map=top, bot_map=bot, res=clump.res, tile=clump.tile)


@dataclass
class ClumpSet:
    clumps: list  # 평평한 목록: 원본 뭉치들 + 듬성한 변형들
    base: list  # 각 항목의 원본 뭉치 번호
    frac: list  # 남긴 비율 (원본 = 1.0)

    def options(self, b: int) -> list:
        """원본 뭉치 b 의 변형 번호들, 남긴 비율 오름차순."""
        idx = [i for i in range(len(self.clumps)) if self.base[i] == b]
        return sorted(idx, key=lambda i: self.frac[i])


def make_clump_set(clumps, rng: np.random.Generator, fracs=SPARSE_FRACS) -> ClumpSet:
    out, base, frac = list(clumps), list(range(len(clumps))), [1.0] * len(clumps)
    for b, c in enumerate(clumps):
        order = removal_order(c, rng)
        for f in fracs:
            out.append(sparse_clump(c, f, order))
            base.append(b)
            frac.append(float(f))
    return ClumpSet(clumps=out, base=base, frac=frac)


def fill_box(cset: ClumpSet, d: BoxDims, target_mean: float, rng: np.random.Generator, grid=(3, 2),
             res: float = 0.002, jitter: float = 0.002, max_push: float = 0.006, base_percentile: float = 90.0,
             stagger=(0.008, 0.005), max_layers: int = 5, tol: float = 0.0015, specs=None) -> Fill:
    """상자 안 표면의 평균 높이(딸기 없는 곳은 바닥 윗면 3 mm 포함)가 target_mean 이 되게 채운다.

    한 층씩 쌓는다. 칸의 선택지 = 없음 / 25·50·75 % 변형 / 원본. 1층은 칸마다 원본 뭉치·회전을 무작위로
    정하고 그 변형들을 쓴다. 윗층은 남길 비율마다 모든 뭉치 × 회전 중 아래층 위에 가장 낮게 놓이는 3개 중
    하나를 쓴다. 모든 칸을 없음에서 시작해, 평균을
    목표에 가장 가깝게 만드는 한 단계 올리기를 반복한다 (가장 덜 찬 칸만 올려 고르게 채움, 더 가까워지지
    않으면 멈춤). 그래도 목표에 못 미치면 다음 층. 윗층은 이음매가 아래층과 겹치지 않게 행마다 x 를 ±stagger[0], 열마다 y 를
    ±stagger[1] 엇갈린다. specs 를 주면 벽 안쪽 검사를 딸기 타원체 표면으로 한다.
    """
    hx, hy = inner_halfsize(d, d.floor_t)
    xs = np.arange(-hx + res / 2, hx, res)
    ys = np.arange(-hy + res / 2, hy, res)
    Xw, Yw = np.meshgrid(xs, ys, indexing="ij")
    height = np.full(Xw.shape, float(d.floor_t))
    top = np.full(Xw.shape, np.nan)
    tx, ty = 2 * hx / grid[0], 2 * hy / grid[1]
    n_base = max(cset.base) + 1
    items = []
    for layer in range(max_layers):
        if height.mean() >= target_mean - tol:
            break
        tiles = []  # 칸마다 선택지 [(item, 높이지도)], 0 번 = 없음
        for gi in range(grid[0]):
            for gj in range(grid[1]):
                x = -hx + (gi + 0.5) * tx + float(rng.uniform(-jitter, jitter))
                y = -hy + (gj + 0.5) * ty + float(rng.uniform(-jitter, jitter))
                if layer > 0:
                    x += stagger[0] * (1 if gj % 2 == 0 else -1)
                    y += stagger[1] * (1 if gi % 2 == 0 else -1)
                opts = [None]
                if layer == 0:
                    b = int(rng.integers(n_base))
                    yaw = float(rng.choice(YAWS))
                    choices = [(ci, yaw, float(d.floor_t)) for ci in cset.options(b)]
                else:
                    # 남길 비율마다: 모든 뭉치 × 회전 중 아래층 위에 가장 낮게 놓이는 3개 중 하나 (골에 맞물림)
                    choices = []
                    for fr in sorted(set(cset.frac)):
                        cand = []
                        for ci in range(len(cset.clumps)):
                            if cset.frac[ci] != fr:
                                continue
                            c = cset.clumps[ci]
                            for yw in YAWS:
                                bmap = _clump_map_world(c, c.bot_map, x, y, yw, Xw, Yw)
                                diff = (height - bmap)[np.isfinite(bmap)]
                                cand.append((float(np.percentile(diff, base_percentile)), ci, yw))
                        cand.sort()
                        z, ci, yw = cand[int(rng.integers(min(3, len(cand))))]
                        choices.append((ci, yw, z))
                for ci, yaw, z in choices:
                    c = cset.clumps[ci]
                    xx, yy = (_push_inside(d, c, specs, x, y, z, yaw, max_push) if specs is not None
                              else (round(x, 6), round(y, 6)))
                    tmap = _clump_map_world(c, c.top_map, xx, yy, yaw, Xw, Yw)
                    opts.append(((ci, xx, yy, round(z, 6), yaw), z + tmap))
                tiles.append(opts)
        choice = [0] * len(tiles)

        def combined(ch):
            h = height.copy()
            for t, k in zip(tiles, ch):
                if k:
                    m = np.isfinite(t[k][1])
                    h[m] = np.maximum(h[m], t[k][1][m])
            return h

        cur = abs(combined(choice).mean() - target_mean)
        while True:
            best = None
            open_ = [ti for ti in range(len(tiles)) if choice[ti] + 1 < len(tiles[ti])]
            low = min((choice[ti] for ti in open_), default=None)
            # 가장 덜 찬 칸부터 올린다 (칸마다 고르게); 그걸로 나아지지 않으면 다른 칸도 본다
            for group in ([ti for ti in open_ if choice[ti] == low], [ti for ti in open_ if choice[ti] != low]):
                for ti in rng.permutation(group) if group else []:
                    ch = list(choice)
                    ch[ti] += 1
                    err = abs(combined(ch).mean() - target_mean)
                    if best is None or err < best[0]:
                        best = (err, ch)
                if best is not None and best[0] < cur:
                    break
            if best is None or best[0] >= cur:
                break
            cur, choice = best
        for t, k in zip(tiles, choice):
            if k:
                item, hm = t[k]
                items.append(item)
                m = np.isfinite(hm)
                top[m] = np.fmax(top[m], hm[m])
        height = combined(choice)  # 목표에 못 미치면 (덜 찬 층이어도) 다음 층으로
    return Fill(items=items, top_map=top, height=height, xs=xs, ys=ys, res=res)


def _push_inside(d, clump, specs, x, y, z, yaw, max_push, step=0.0005):
    p0 = placed_surface_points(clump.placed, specs) @ _rotz(yaw).T + [0.0, 0.0, z]
    dirv = -np.array([x, y]) / max(np.hypot(x, y), 1e-9)
    for k in range(int(max_push / step) + 1):
        xx, yy = x + dirv[0] * k * step, y + dirv[1] * k * step
        if inside_inner(d, p0[:, 0] + xx, p0[:, 1] + yy, p0[:, 2]).all():
            return round(xx, 6), round(yy, 6)
    raise ValueError(f"뭉치를 벽 안쪽으로 넣지 못함 (x={x:.3f}, y={y:.3f})")


def collision_heightmap(fill: Fill, d: BoxDims, cell: float = 0.010):
    """윗면 충돌 높이맵: 격자 정점마다 그 자리 높이 (딸기 없으면 바닥/아래층)."""
    hx, hy = inner_halfsize(d, d.floor_t)
    nx, ny = int(np.ceil(2 * hx / cell)) + 1, int(np.ceil(2 * hy / cell)) + 1
    xs, ys = np.linspace(-hx, hx, nx), np.linspace(-hy, hy, ny)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    return xs, ys, fill.sample_height(X, Y)


def heightmap_mesh(xs, ys, Z) -> MeshData:
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    pts = np.column_stack([X.ravel(), Y.ravel(), Z.ravel()]).astype(np.float32)
    nx, ny = len(xs), len(ys)
    i, j = np.meshgrid(np.arange(nx - 1), np.arange(ny - 1), indexing="ij")
    v = (i * ny + j).ravel()
    quads = np.stack([v, v + ny, v + ny + 1, v + 1], axis=1)  # 위(+Z) 에서 반시계
    nrm = np.zeros_like(pts)
    gx, gy = np.gradient(Z, xs, ys)
    n = np.column_stack([-gx.ravel(), -gy.ravel(), np.ones(Z.size)])
    nrm[:] = n / np.linalg.norm(n, axis=1, keepdims=True)
    return MeshData(points=pts, counts=np.full(len(quads), 4, np.int32), indices=quads.ravel().astype(np.int32),
                    normals=nrm.astype(np.float32))


# ---------- 림 위 딸기를 빈 곳으로 ----------

def _paint(height, top, xs, ys, res, p: Placed):
    """딸기 p 의 윗면을 높이지도에 더한다 (발자국 창만 계산)."""
    ext = np.sqrt(np.diag(np.linalg.inv(p.A)))
    i0 = max(0, int((p.center[0] - ext[0] - xs[0]) / res) - 1)
    i1 = min(len(xs), int((p.center[0] + ext[0] - xs[0]) / res) + 2)
    j0 = max(0, int((p.center[1] - ext[1] - ys[0]) / res) - 1)
    j1 = min(len(ys), int((p.center[1] + ext[1] - ys[0]) / res) + 2)
    if i1 <= i0 or j1 <= j0:
        return
    X, Y = np.meshgrid(xs[i0:i1], ys[j0:j1], indexing="ij")
    _, zt = ellipsoid_bottom_top(p.center, p.A, X, Y)
    m = np.isfinite(zt)
    hs, ts = height[i0:i1, j0:j1], top[i0:i1, j0:j1]
    hs[m] = np.maximum(hs[m], zt[m])
    ts[m] = np.fmax(ts[m], zt[m])


def settle_over_rim(fill: Fill, cset: ClumpSet, specs, d: BoxDims, rng: np.random.Generator, rim: float | None = None,
                    search_res: float = 0.004, n_yaw: int = 8, tilts_deg=(-15.0, 0.0, 15.0, -70.0)):
    """윗면이 림(rim, 기본 상자 높이 80 mm)을 넘는 딸기를 빼서, 남은 딸기 위 빈 곳 중 가장 낮은 자리
    (윗면 ≤ rim, 벽 안쪽)에 다시 떨어뜨린다. 자리가 없으면 뺀다.

    빼는 딸기가 있는 뭉치만 개별 딸기로 풀고 나머지 뭉치는 그대로 둔다. 옮긴 딸기는 berries 끝에 붙는다.
    반환: (새 Fill, {"over_rim", "moved", "discarded", "exploded_clumps"})
    """
    rim = d.height if rim is None else rim

    def top_of(p):
        return p.center[2] + np.sqrt(np.linalg.inv(p.A)[2, 2])

    keep_items, loose, over = [], [], []
    for it in fill.items:
        ci, x, y, z, yaw = it
        pl = [_transform(p, yaw, (x, y, z)) for p in cset.clumps[ci].placed]
        hi = [p for p in pl if top_of(p) > rim]
        if hi:
            loose += [p for p in pl if top_of(p) <= rim]
            over += hi
        else:
            keep_items.append(it)
    for p in fill.berries:
        (over if top_of(p) > rim else loose).append(p)
    exploded = len(fill.items) - len(keep_items)

    xs, ys, res = fill.xs, fill.ys, fill.res
    height = np.full((len(xs), len(ys)), float(d.floor_t))
    top = np.full_like(height, np.nan)
    tmp = Fill(items=keep_items, top_map=top, height=height, xs=xs, ys=ys, res=res, berries=loose)
    for p in tmp.all_berries(cset.clumps):
        _paint(height, top, xs, ys, res, p)

    # 검색은 거친 격자 (고운 격자 칸의 최대값 → 보수적)
    k = int(round(search_res / res))
    nx, ny = len(xs) // k, len(ys) // k
    cx = xs[:nx * k].reshape(nx, k).mean(axis=1)
    cy = ys[:ny * k].reshape(ny, k).mean(axis=1)
    hx, hy = inner_halfsize(d, d.floor_t)
    moved = []
    discarded = 0
    over.sort(key=lambda p: -1.0 / np.sqrt(np.linalg.det(p.A)))  # 큰 딸기부터
    for p in over:
        s = specs[p.spec_i]
        Hc = height[:nx * k, :ny * k].reshape(nx, k, ny, k).max(axis=(1, 3))
        cands = []
        yaw0 = rng.uniform(0, np.pi)
        for yaw in yaw0 + np.arange(n_yaw) * np.pi / n_yaw:
            for tilt in np.deg2rad(tilts_deg):
                axis = np.array([np.cos(yaw) * np.cos(tilt), np.sin(yaw) * np.cos(tilt), np.sin(tilt)])
                R = _rot_from_axis(axis, rng.uniform(0, 2 * np.pi))
                A = ellipsoid_matrix(R, s.radius, s.length)
                di, dj, zb, zt, ext = _kernel(A, search_res)
                ok_i = np.nonzero(np.abs(cx) + ext[0] <= hx - 0.0005)[0]
                ok_j = np.nonzero(np.abs(cy) + ext[1] <= hy - 0.0005)[0]
                if len(ok_i) == 0 or len(ok_j) == 0:
                    continue
                lo_i, hi_i = max(ok_i[0], -di.min()), min(ok_i[-1], nx - 1 - di.max())
                lo_j, hi_j = max(ok_j[0], -dj.min()), min(ok_j[-1], ny - 1 - dj.max())
                if hi_i < lo_i or hi_j < lo_j:
                    continue
                cz = np.full((hi_i - lo_i + 1, hi_j - lo_j + 1), float(d.floor_t) + ext[2])
                for a_, b_, z_ in zip(di, dj, zb):
                    np.maximum(cz, Hc[lo_i + a_:hi_i + 1 + a_, lo_j + b_:hi_j + 1 + b_] - z_, out=cz)
                cz[cz + ext[2] > rim] = np.inf
                order = np.argsort(cz, axis=None)[:5]
                for o in order:
                    ii, jj = np.unravel_index(o, cz.shape)
                    if np.isfinite(cz[ii, jj]):
                        cands.append((float(cz[ii, jj]), cx[lo_i + ii], cy[lo_j + jj], R, A))
        cands.sort(key=lambda c: c[0])
        placed = None
        for cz, x, y, R, A in cands[:40]:
            c = np.array([x, y, cz])
            q = Placed(spec_i=p.spec_i, origin=c - R @ np.array([0.0, 0.0, s.length / 2]), rot=R, center=c, A=A)
            pts = placed_surface_points([q], specs)
            if inside_inner(d, pts[:, 0], pts[:, 1], pts[:, 2]).all():
                placed = q
                break
        if placed is None:
            discarded += 1
            continue
        _paint(height, top, xs, ys, res, placed)
        moved.append(placed)
    out = Fill(items=keep_items, top_map=top, height=height, xs=xs, ys=ys, res=res, berries=loose + moved)
    return out, dict(over_rim=len(over), moved=len(moved), discarded=discarded, exploded_clumps=exploded)
