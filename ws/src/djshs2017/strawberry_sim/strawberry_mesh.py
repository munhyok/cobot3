"""딸기 procedural mesh 생성기 (numpy만 사용, pxr/Isaac Sim 불필요).

좌표계(딸기 로컬):
    z=0   : 꽃받침(calyx)이 붙는 어깨 위치
    -z    : 과실 끝(tip) 방향 (매달렸을 때 아래쪽)

생성 요소
    - 과실 몸체: 회전체 프로파일 r(t) = R * t^p (1-t)^q 에 둘레 방향 굴곡(lobe)과
      저주파 노이즈를 더해 개체마다 모양이 다르게 만든다.
    - 씨(achene): 피보나치 격자로 표면에 고르게 뿌린 뒤, 살짝 들어간 홈 + 노란 점으로 표현.
    - 착색: 딸기는 끝(tip)에서 어깨 쪽으로, 햇빛 받는 면부터 붉어진다.
      ripeness(0~1)로 착색 경계선을 움직이고, 실제 정점 색으로부터 착색률(color_ratio)을 계산해
      ground truth로 쓴다(카메라가 보는 것과 같은 기준).
    - 꽃받침: 7~10장의 꽃받침 조각을 삼각형 팬으로 만든 얇은 mesh.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from functools import lru_cache

import numpy as np

# ---------------------------------------------------------------------------
# 색상 팔레트 (linear RGB 근사)
# ---------------------------------------------------------------------------
GREEN = np.array([0.42, 0.60, 0.22])
WHITE = np.array([0.93, 0.90, 0.74])
LIGHT_RED = np.array([0.93, 0.36, 0.30])
DEEP_RED = np.array([0.68, 0.04, 0.06])
OVERRIPE = np.array([0.40, 0.02, 0.04])
ACHENE_UNRIPE = np.array([0.72, 0.78, 0.30])
ACHENE_RIPE = np.array([0.92, 0.76, 0.22])
CALYX_GREEN = np.array([0.18, 0.42, 0.12])

# 착색 단계 경계 (color_ratio 기준). harvest_utils.classify_stage 와 같은 값 사용.
HARVEST_COLOR_RATIO = 0.80
FRUIT_DENSITY = 950.0  # kg/m³, 생육 목표 중량 → 부피 변환에 쓰는 가정
PHYSICAL_RES = (24, 32)  # 질량 적분 기준. 시각용 detail 에 영향받지 않음
COLLISION_RES = (16, 14)  # 입력 226 정점. PhysX cooking 시 64 정점으로 제한


@dataclass
class FruitShape:
    """과실 형상 파라미터. random_shape()로 개체별 랜덤 생성."""

    radius: float = 0.015  # 최대 반경 [m]
    length: float = 0.035  # 어깨~끝 길이 [m]
    p: float = 0.32  # 어깨 지수 (작을수록 어깨가 넓고 평평)
    q: float = 0.95  # 끝 지수 (클수록 끝이 뾰족)
    lobe_amp: float = 0.04  # 둘레 방향 굴곡 크기
    lobe_k: int = 5  # 굴곡 개수
    lobe_phase: float = 0.0
    noise: list = field(default_factory=list)  # [(amp, k, phase, c)] 저주파 노이즈 항
    achene_density: float = 1.6e5  # 표면적 1m^2 당 씨 개수 (실제 딸기 ~200개/개체)
    sun_dir: float = 0.0  # 햇빛 받는 방향(rad). 이쪽부터 먼저 붉어짐
    source: str = "procedural"
    profile_id: str = ""
    growth_scale: float = 1.0  # 씨 홈도 과실과 같이 축소


def random_shape(rng: np.random.Generator, size_scale: float = 1.0) -> FruitShape:
    """개체 하나의 랜덤 형상. 지름 22~36 mm, 종횡비 1.0~1.45 범위."""
    r = rng.uniform(0.011, 0.018) * size_scale
    aspect = rng.uniform(1.0, 1.45)  # length / diameter
    noise = [
        (rng.uniform(0.0, 0.035), int(k), rng.uniform(0, 2 * np.pi), rng.uniform(0.5, 2.0))
        for k in rng.integers(1, 4, size=3)
    ]
    return FruitShape(
        radius=r,
        length=2 * r * aspect,
        p=rng.uniform(0.25, 0.42),
        q=rng.uniform(0.8, 1.15),
        lobe_amp=rng.uniform(0.0, 0.06),
        lobe_k=int(rng.integers(4, 8)),
        lobe_phase=rng.uniform(0, 2 * np.pi),
        noise=noise,
        sun_dir=rng.uniform(0, 2 * np.pi),
    )


@dataclass
class MeshData:
    points: np.ndarray  # (N,3) float
    face_vertex_counts: np.ndarray  # (F,) int
    face_vertex_indices: np.ndarray  # (sum counts,) int
    normals: np.ndarray | None = None  # (N,3) 정점 노멀
    colors: np.ndarray | None = None  # (N,3) 정점 색
    color_ratio: float = 0.0  # 착색률 (과실만 해당)

    def bbox(self) -> tuple[np.ndarray, np.ndarray]:
        return self.points.min(axis=0), self.points.max(axis=0)


def _smoothstep(e0: float, e1: float, x: np.ndarray) -> np.ndarray:
    t = np.clip((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3 - 2 * t)


def _profile(shape: FruitShape, t: np.ndarray) -> np.ndarray:
    """t∈[0,1] (0=어깨, 1=끝) 에서 정규화 반경."""
    f = t**shape.p * (1.0 - t) ** shape.q
    t_max = shape.p / (shape.p + shape.q)
    f_max = t_max**shape.p * (1.0 - t_max) ** shape.q
    return f / f_max


def _radial_mod(shape: FruitShape, t: np.ndarray, phi: np.ndarray) -> np.ndarray:
    mod = 1.0 + shape.lobe_amp * np.sin(shape.lobe_k * phi + shape.lobe_phase) * np.sin(np.pi * t)
    for amp, k, phase, c in shape.noise:
        mod += amp * np.sin(k * phi + phase) * np.cos(c * np.pi * t)
    # 심한 수정 부족에서도 반경이 음수가 되어 표면이 뒤집히지 않게 한다.
    return np.maximum(mod, 0.12)


def vertex_normals(points: np.ndarray, counts: np.ndarray, indices: np.ndarray) -> np.ndarray:
    """면적 가중 정점 노멀 (벡터화: 다각형을 팬 삼각형으로 분해)."""
    counts = np.asarray(counts)
    indices = np.asarray(indices)
    starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
    tris = []
    for k in range(1, int(counts.max()) - 1):
        s = starts[counts > k + 1]
        tris.append(np.stack([indices[s], indices[s + k], indices[s + k + 1]], axis=1))
    tri = np.vstack(tris)
    p = np.asarray(points, float)
    fn = np.cross(p[tri[:, 1]] - p[tri[:, 0]], p[tri[:, 2]] - p[tri[:, 0]])
    vn = np.zeros_like(p)
    for j in range(3):
        np.add.at(vn, tri[:, j], fn)
    ln = np.linalg.norm(vn, axis=1, keepdims=True)
    ln[ln == 0] = 1.0
    return vn / ln


_vertex_normals = vertex_normals  # 이전 이름 호환


def ripeness_colors(
    t: np.ndarray, phi: np.ndarray, ripeness: float, sun_dir: float
) -> tuple[np.ndarray, np.ndarray]:
    """정점별 (색, 붉은 정도 w∈[0,1]) 반환.

    ripeness 0.00~0.25 : 녹색 → 0.25~0.45 : 백색 → 0.45~0.90 : 끝부터 착색 → 0.95~ : 과숙
    """
    ripeness = float(np.clip(ripeness, 0.0, 1.0))
    # 착색되지 않은 부분의 바탕색 (녹색 → 백색)
    base = GREEN + (WHITE - GREEN) * _smoothstep(0.20, 0.45, np.array(ripeness))
    # 붉은 영역이 덮는 비율 (끝에서부터)
    coverage = float(np.clip((ripeness - 0.45) / 0.45, 0.0, 1.0))
    if coverage <= 0.0:
        w = np.zeros_like(t)
    else:
        # 햇빛 쪽이 먼저 붉어지도록 경계선을 둘레 방향으로 흔든다
        sun = 0.10 * np.cos(phi - sun_dir) * np.sin(np.pi * coverage)
        w = _smoothstep(-0.07, 0.07, t + sun - (1.0 - coverage))
        if coverage >= 1.0:
            w = np.maximum(w, 0.97)
    red = LIGHT_RED + (DEEP_RED - LIGHT_RED) * _smoothstep(0.55, 0.92, np.array(ripeness))
    if ripeness > 0.95:
        red = red + (OVERRIPE - red) * (ripeness - 0.95) / 0.05
    colors = base[None, :] * (1 - w[:, None]) + red[None, :] * w[:, None]
    return colors, w


def make_fruit_mesh(
    shape: FruitShape,
    ripeness: float,
    n_rings: int = 28,
    n_seg: int = 40,
    achenes: bool = True,
) -> MeshData:
    """과실 몸체 mesh. 어깨 극점(z≈0)과 끝 극점(z=-length)을 가진 닫힌 회전체."""
    t = np.linspace(0.0, 1.0, n_rings + 2)[1:-1]  # 극점 제외 링 위치
    phi = np.linspace(0.0, 2 * np.pi, n_seg, endpoint=False)
    T, PHI = np.meshgrid(t, phi, indexing="ij")  # (n_rings, n_seg)
    T = T.ravel()
    PHI = PHI.ravel()

    r = shape.radius * _profile(shape, T)
    r = r * _radial_mod(shape, T, PHI)
    z = -shape.length * T

    pts = np.stack([r * np.cos(PHI), r * np.sin(PHI), z], axis=1)
    top = np.array([[0.0, 0.0, -0.06 * shape.length]])  # 꽃받침 자리는 살짝 오목
    tip = np.array([[0.0, 0.0, -shape.length]])
    points = np.vstack([pts, top, tip])
    i_top = len(points) - 2
    i_tip = len(points) - 1

    counts, idx = [], []

    def vid(i, j):
        return i * n_seg + (j % n_seg)

    # 바깥에서 봤을 때 반시계(CCW) = 바깥 노멀이 되도록 정점 순서를 맞춘다
    for j in range(n_seg):  # 어깨 팬
        counts.append(3)
        idx += [i_top, vid(0, j), vid(0, j + 1)]
    for i in range(n_rings - 1):  # 몸통 quad
        for j in range(n_seg):
            counts.append(4)
            idx += [vid(i, j), vid(i + 1, j), vid(i + 1, j + 1), vid(i, j + 1)]
    for j in range(n_seg):  # 끝 팬
        counts.append(3)
        idx += [i_tip, vid(n_rings - 1, j + 1), vid(n_rings - 1, j)]
    counts = np.array(counts, dtype=np.int32)
    idx = np.array(idx, dtype=np.int32)

    T_all = np.concatenate([T, [0.0, 1.0]])
    PHI_all = np.concatenate([PHI, [0.0, 0.0]])
    colors, w = ripeness_colors(T_all, PHI_all, ripeness, shape.sun_dir)
    normals = _vertex_normals(points, counts, idx)

    if achenes:
        # 표면적 근사 (회전타원체) → 씨 개수
        area = 4 * np.pi * shape.radius * (shape.length / 2) * 0.9
        n_ach = max(40, int(shape.achene_density * area))
        k = np.arange(n_ach)
        a_t = 0.08 + 0.88 * (k + 0.5) / n_ach
        a_phi = (k * np.pi * (3 - np.sqrt(5))) % (2 * np.pi)  # 황금각
        a_r = shape.radius * _profile(shape, a_t) * _radial_mod(shape, a_t, a_phi)
        a_pts = np.stack([a_r * np.cos(a_phi), a_r * np.sin(a_phi), -shape.length * a_t], axis=1)
        d = np.linalg.norm(points[:, None, :] - a_pts[None, :, :], axis=2).min(axis=1)
        spot_r = 0.9 * np.sqrt(area / n_ach) / 2  # 씨 하나가 차지하는 반경의 ~절반
        s = 1.0 - _smoothstep(0.0, spot_r, d)  # 씨 중심 1 → 바깥 0
        s[-2:] = 0.0  # 극점 제외
        dent = min(0.0006 * shape.growth_scale, 0.04 * shape.radius)
        points = points - normals * (dent * s)[:, None]
        normals = _vertex_normals(points, counts, idx)
        ach_col = ACHENE_UNRIPE + (ACHENE_RIPE - ACHENE_UNRIPE) * np.clip(ripeness, 0, 1)
        colors = colors * (1 - 0.85 * s[:, None]) + ach_col[None, :] * (0.85 * s[:, None])

    return MeshData(
        points=points.astype(np.float32),
        face_vertex_counts=counts,
        face_vertex_indices=idx,
        normals=normals.astype(np.float32),
        colors=np.clip(colors, 0, 1).astype(np.float32),
        color_ratio=float(w[:-2].mean()),  # 링 정점(극점 제외)의 평균 붉은 정도 ≈ 면적 비율
    )


def make_calyx_mesh(
    rng: np.random.Generator, fruit_radius: float, n_sepals: int | None = None
) -> MeshData:
    """꽃받침 mesh (z=0 근처, 과실 어깨 위로 펼쳐진 얇은 잎 조각들)."""
    n = int(n_sepals or rng.integers(7, 11))
    reach = fruit_radius * rng.uniform(0.9, 1.3)
    droop = fruit_radius * rng.uniform(0.15, 0.45)  # 바깥쪽으로 갈수록 아래로 처짐
    pts = [[0.0, 0.0, 0.002]]
    counts, idx = [], []
    for k in range(n):
        a = 2 * np.pi * k / n + rng.uniform(-0.15, 0.15)
        half_w = np.pi / n * rng.uniform(0.55, 0.85)
        L = reach * rng.uniform(0.8, 1.15)

        def P(ang, rr):
            return [rr * np.cos(ang), rr * np.sin(ang), -droop * (rr / reach) ** 2]

        base = len(pts)
        pts += [
            P(a - half_w * 0.6, 0.25 * L),  # 왼쪽 밑
            P(a - half_w * 0.5, 0.65 * L),  # 왼쪽 중간
            P(a, L),  # 끝
            P(a + half_w * 0.5, 0.65 * L),  # 오른쪽 중간
            P(a + half_w * 0.6, 0.25 * L),  # 오른쪽 밑
        ]
        for u, v in [(0, 1), (1, 2), (2, 3), (3, 4)]:
            counts.append(3)
            idx += [0, base + u, base + v]
    points = np.array(pts, dtype=np.float32)
    counts = np.array(counts, dtype=np.int32)
    idx = np.array(idx, dtype=np.int32)
    col = CALYX_GREEN * rng.uniform(0.85, 1.15)
    colors = np.tile(np.clip(col, 0, 1), (len(points), 1)).astype(np.float32)
    return MeshData(points, counts, idx, _vertex_normals(points, counts, idx).astype(np.float32), colors)


@dataclass(frozen=True)
class MassProperties:
    volume: float  # m³
    mass: float  # kg
    center: np.ndarray  # local m
    inertia: np.ndarray  # center 기준 3×3 tensor, kg m²


def _positive(value, name):
    if not np.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")


def mesh_mass_properties(mesh: MeshData, density: float = FRUIT_DENSITY) -> MassProperties:
    """닫힌 바깥 방향 메시를 부호 있는 사면체로 적분. 씨/꽃받침/과경 질량은 제외."""
    _positive(density, "density")
    counts, indices = mesh.face_vertex_counts, mesh.face_vertex_indices
    starts = np.r_[0, np.cumsum(counts)[:-1]]
    triangles = []
    for k in range(1, int(counts.max()) - 1):
        selected = starts[counts > k + 1]
        triangles.append(np.stack([indices[selected], indices[selected + k], indices[selected + k + 1]], axis=1))
    points = mesh.points.astype(float)[np.vstack(triangles)]
    a, b, c = points[:, 0], points[:, 1], points[:, 2]
    volumes = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6
    volume = float(volumes.sum())
    _positive(volume, "mesh signed volume")
    sums = points.sum(axis=1)
    center = np.einsum("i,ij->j", volumes, sums) / (4 * volume)
    second = (np.einsum("i,ijk,ijl->kl", volumes, points, points)
              + np.einsum("i,ij,ik->jk", volumes, sums, sums)) / 20
    second_centered = density * (second - volume * np.outer(center, center))
    inertia = np.eye(3) * np.trace(second_centered) - second_centered
    return MassProperties(volume, density * volume, center, (inertia + inertia.T) / 2)


@lru_cache(maxsize=4096)
def _unit_mass_properties(p, q, lobe_amp, lobe_k, lobe_phase, noise):
    _positive(p, "p")
    _positive(q, "q")
    shape = FruitShape(radius=1.0, length=1.0, p=p, q=q, lobe_amp=lobe_amp,
                       lobe_k=lobe_k, lobe_phase=lobe_phase, noise=list(noise))
    return mesh_mass_properties(make_fruit_mesh(shape, 0.0, *PHYSICAL_RES, achenes=False), density=1.0)


def fruit_mass_properties(shape: FruitShape, density: float = FRUIT_DENSITY) -> MassProperties:
    """같은 형상을 단위 반경·길이로 한 번 적분하고 현재 크기로 변환한다."""
    _positive(shape.radius, "radius")
    _positive(shape.length, "length")
    _positive(density, "density")
    unit = _unit_mass_properties(shape.p, shape.q, shape.lobe_amp, shape.lobe_k,
                                 shape.lobe_phase, tuple(tuple(x) for x in shape.noise))
    scale = np.array([shape.radius, shape.radius, shape.length])
    determinant = float(np.prod(scale))
    # I = tr(S)1 - S → S = tr(I)/2 1 - I. 축마다 다른 배율도 반영한다.
    second = np.eye(3) * np.trace(unit.inertia) / 2 - unit.inertia
    second = density * determinant * second * np.outer(scale, scale)
    inertia = np.eye(3) * np.trace(second) - second
    volume = unit.volume * determinant
    return MassProperties(volume, density * volume, unit.center * scale, inertia)


def fruit_mass(shape: FruitShape, density: float = FRUIT_DENSITY) -> float:
    """매끈한 과실 몸체의 실제 프로파일 부피 × 밀도 [kg]."""
    return fruit_mass_properties(shape, density).mass


def make_fruit_collision_mesh(shape: FruitShape) -> MeshData:
    """씨 홈을 뺀 형상별 convex hull 입력. 해상도는 시각용 detail 과 독립."""
    return make_fruit_mesh(shape, 0.0, *COLLISION_RES, achenes=False)


def fruit_bound_radius(shape: FruitShape) -> float:
    """어깨~끝 중점을 중심으로 모든 둘레 굴곡을 포함하는 보수적인 구."""
    radial_limit = shape.radius * (1 + abs(shape.lobe_amp) + sum(abs(term[0]) for term in shape.noise))
    return float(np.hypot(radial_limit, 0.5 * shape.length))
