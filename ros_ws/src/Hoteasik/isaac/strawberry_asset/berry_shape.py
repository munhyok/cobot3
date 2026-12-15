"""딸기 과육 형상 + 익음 착색 (numpy 만 사용).

좌표계 (딸기 로컬, 단위 m)
    원점 : 꽃받침 쪽 끝(어깨) 중심
    +Z   : 꽃받침 → 과실 끝(tip) 방향

출처
    - 모양: 딸기 모양 8분류 그림(oblate, globose, globose conic, conic, long conic, necked, long wedge,
      short wedge)의 윤곽을 잰 반경 표 shape_classes.json (fit_shape_classes.py 로 생성, 출처는 그 파일 참고).
    - 위에서 본 단면: 큰 딸기 단면 예시 그림을 잰 푸리에 계수 cross_sections.json (fit_cross_sections.py).
      크기가 클수록 찌그러짐이 커진다 (큰 1차 과의 대화·기형: Li et al. 2020 Hortic. Res., Purdue 확장 자료).
    - 익음 착색 ripeness_colors, 색 팔레트, 회전체 메시 구성 방식:
      팀원 strawberry_sim/strawberry_mesh.py (브랜치 djshs2017_strawberry-sim, 6f096ed) 에서 이식.
      씨 홈(정점 함몰)은 이식하지 않는다. 씨는 berry_texture.py 의 텍스처로만 표현한다.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np

SHAPE_CLASSES_FILE = Path(__file__).resolve().parent / "shape_classes.json"
CROSS_SECTIONS_FILE = Path(__file__).resolve().parent / "cross_sections.json"

# 색 팔레트 (linear RGB 근사, 팀원 strawberry_mesh.py 값)
GREEN = np.array([0.42, 0.60, 0.22])
WHITE = np.array([0.93, 0.90, 0.74])
LIGHT_RED = np.array([0.93, 0.36, 0.30])
DEEP_RED = np.array([0.68, 0.04, 0.06])
OVERRIPE = np.array([0.40, 0.02, 0.04])
ACHENE_UNRIPE = np.array([0.72, 0.78, 0.30])
ACHENE_RIPE = np.array([0.92, 0.76, 0.22])
# 위 상수가 기본 팔레트. palette.json (color_calib/fit_palette.py 결과) 이 있으면 load_palette 로 덮어쓴다.
_DEFAULT_PALETTE = dict(green=GREEN, white=WHITE, light_red=LIGHT_RED, deep_red=DEEP_RED, overripe=OVERRIPE,
                        achene_unripe=ACHENE_UNRIPE, achene_ripe=ACHENE_RIPE)


def load_palette(path=None) -> dict:
    """팔레트 (linear RGB). path 가 None 이거나 없으면 기본값, 파일에 없는 키도 기본값."""
    pal = {k: np.array(v, float) for k, v in _DEFAULT_PALETTE.items()}
    if path is not None and Path(path).exists():
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        for k in pal:
            if k in data:
                pal[k] = np.array(data[k], float)
        if "ripe_profile" in data:  # 익은 딸기 꼭지→끝 10구간 색 (실측 color_position 으로 맞춤, 없으면 한 색)
            pal["ripe_profile"] = np.array(data["ripe_profile"], float).reshape(-1, 3)
    return pal

TOP_DIMPLE = 0.06  # 꽃받침 자리 오목 깊이 (길이 대비, 팀원 값)


SIZE_RANGE = (0.030, 0.050)  # 큰 쪽 치수(길이 또는 지름) [m]
ASPECT_JITTER = 0.08  # 분류 종횡비에서 ±8 %
WARP_RANGE = (0.9, 1.1)  # r(t^warp): 가장 넓은 위치를 조금 위/아래로
# 단면 찌그러짐 가중치: 그림 단면(가중치 1)에서 원(0) 쪽으로 섞는 비율.
# 큰 딸기 최대 0.5 (사용자 결정 "절반"), 작은 딸기 0.05, 그 사이는 크기에 따라 부드럽게.
XS_WEIGHT_MAX = 0.5
XS_WEIGHT_MIN = 0.05
XS_SIZE_RANGE = (0.035, 0.048)  # 이 크기(큰 쪽 치수) 구간에서 MIN → MAX


@dataclass
class BerryShape:
    length: float  # 꽃받침 쪽 끝 ~ 과실 끝 길이 [m]
    radius: float  # 최대 반경 [m]
    class_name: str  # 모양 분류 (shape_classes.json)
    warp: float  # t 왜곡 지수 (개체 차이)
    sun_dir: float  # 햇빛 받는 방향 [rad]. 이쪽부터 먼저 붉어짐
    xs_a: tuple = ()  # 단면 푸리에 cos 계수 (k = 2..), 가중치·회전 적용 후
    xs_b: tuple = ()  # 단면 푸리에 sin 계수
    profile_t: tuple = ()  # 개체 폭 변화 (실측 분포): t 표. 비어 있으면 class_name 의 분류 표를 쓴다
    profile_r: tuple = ()  # 위 t 에서 반경 / 최대 반경 (최대 1)

    @property
    def profile_id(self) -> str:
        return self.class_name


@dataclass
class BodyMesh:
    points: np.ndarray  # (N,3) float32
    face_vertex_counts: np.ndarray  # (F,) int32
    face_vertex_indices: np.ndarray  # int32
    normals: np.ndarray  # (N,3) float32
    st: np.ndarray  # (N,2) float32, u = phi/2pi, v = t
    t: np.ndarray  # (N,) 자오선 매개변수
    phi: np.ndarray  # (N,) 둘레 각


@lru_cache(maxsize=1)
def load_shape_classes() -> dict:
    data = json.loads(SHAPE_CLASSES_FILE.read_text(encoding="utf-8"))
    if data.get("schema_version") != 1 or not data.get("classes"):
        raise ValueError(f"모양 분류 파일 형식이 다름: {SHAPE_CLASSES_FILE}")
    return data["classes"]


SHAPE_CLASS_NAMES = tuple(load_shape_classes())


@lru_cache(maxsize=16)
def _table(class_name: str) -> tuple[np.ndarray, np.ndarray]:
    c = load_shape_classes()[class_name]
    return np.asarray(c["t"], float), np.asarray(c["r"], float)


def class_shape(class_name: str, length: float, aspect: float | None = None, warp: float = 1.0,
                sun_dir: float = 0.0) -> BerryShape:
    """분류 하나의 딸기. aspect 를 안 주면 그림에서 잰 종횡비(길이 / 최대 지름)."""
    if aspect is None:
        aspect = float(load_shape_classes()[class_name]["aspect"])
    return BerryShape(length=length, radius=length / (2.0 * aspect), class_name=class_name, warp=warp, sun_dir=sun_dir)


def sample_shape(rng: np.random.Generator, size_range=SIZE_RANGE, classes=None) -> BerryShape:
    """분류를 고르고(기본: 8종 균등), 종횡비 ±8 %, 가장 넓은 위치 약간, 큰 쪽 치수 30–50 mm 를 무작위로."""
    names = tuple(classes) if classes else SHAPE_CLASS_NAMES
    name = names[int(rng.integers(len(names)))]
    aspect = float(load_shape_classes()[name]["aspect"]) * float(rng.uniform(1 - ASPECT_JITTER, 1 + ASPECT_JITTER))
    warp = float(rng.uniform(*WARP_RANGE))
    size = float(rng.uniform(*size_range))
    length = size if aspect >= 1.0 else size * aspect  # 납작한 딸기는 지름이 큰 쪽
    base = class_shape(name, length, aspect=aspect, warp=warp, sun_dir=float(rng.uniform(0.0, 2.0 * np.pi)))
    xs_index = int(rng.integers(len(load_cross_sections())))
    return with_cross_section(base, xs_index, weight=xs_weight_for_size(size),
                              angle=float(rng.uniform(0.0, 2.0 * np.pi)), mirror=bool(rng.integers(2)))


@lru_cache(maxsize=1)
def load_cross_sections() -> list:
    data = json.loads(CROSS_SECTIONS_FILE.read_text(encoding="utf-8"))
    if data.get("schema_version") != 1 or not data.get("shapes"):
        raise ValueError(f"단면 파일 형식이 다름: {CROSS_SECTIONS_FILE}")
    return data["shapes"]


def with_cross_section(shape: BerryShape, xs_index: int, weight: float, angle: float = 0.0,
                       mirror: bool = False) -> BerryShape:
    """단면 예시 하나를 weight 만큼 섞고 angle 만큼 돌린(mirror 면 뒤집은) 형상."""
    x = load_cross_sections()[xs_index]
    a = np.asarray(x["a"], float) * weight
    b = np.asarray(x["b"], float) * weight * (-1.0 if mirror else 1.0)
    k = np.arange(2, 2 + len(a))
    # s(φ - angle): 계수 회전
    a2 = a * np.cos(k * angle) - b * np.sin(k * angle)
    b2 = a * np.sin(k * angle) + b * np.cos(k * angle)
    return BerryShape(length=shape.length, radius=shape.radius, class_name=shape.class_name, warp=shape.warp,
                      sun_dir=shape.sun_dir, xs_a=tuple(float(v) for v in a2), xs_b=tuple(float(v) for v in b2),
                      profile_t=shape.profile_t, profile_r=shape.profile_r)


def ellipse_xs(d2: float, d3: float) -> tuple[tuple, tuple]:
    """폭 d2 · 두께 d3 인 타원에 가까운 단면: s(φ) = 1 + e·cos 2φ, e = (d2 − d3)/(d2 + d3).
    평균 반경을 (d2 + d3)/4 로 두면 x 방향 지름 = d2, y 방향 지름 = d3 (imanlab 실측 d2/d3 중앙값 1.06)."""
    return (float((d2 - d3) / (d2 + d3)),), (0.0,)


def real_profile_table(half_w_over_len, t_grid) -> tuple[np.ndarray, np.ndarray]:
    """실측 폭 변화(꼭지→끝 t_grid 에서 평균 반폭/길이) → 101점 (t, r/최대).
    t_grid[0] 앞은 1/4 타원으로 r(0)=0 까지 둥글게 닫고 (fit_shape_classes 와 같은 가정, 꽃받침이 가리는 어깨),
    t_grid[-1] 뒤는 r(1)=0 까지 직선."""
    w = np.asarray(half_w_over_len, float)
    tg = np.asarray(t_grid, float)
    t = np.linspace(0.0, 1.0, 101)
    r = np.interp(t, tg, w)
    t0 = tg[0]
    head = t < t0
    r[head] = w[0] * np.sqrt(np.clip(1.0 - ((t0 - t[head]) / t0) ** 2, 0.0, None))
    tail = t > tg[-1]
    r[tail] = w[-1] * (1.0 - t[tail]) / (1.0 - tg[-1])
    r[0] = r[-1] = 0.0
    return t, r / r.max()


def cross_section(shape: BerryShape, phi: np.ndarray) -> np.ndarray:
    """위에서 본 단면 반경 배율 s(φ) (평균 1). 계수가 없으면 1 (원)."""
    phi = np.asarray(phi, float)
    s = np.ones_like(phi)
    for k, (a, b) in enumerate(zip(shape.xs_a, shape.xs_b), start=2):
        s = s + a * np.cos(k * phi) + b * np.sin(k * phi)
    return np.maximum(s, 0.2)


def cross_section_stretch(shape: BerryShape, phi: np.ndarray) -> np.ndarray:
    """단면 둘레 방향 국소 길이 배율 sqrt(s² + s'²): u 방향 1 픽셀이 원일 때보다 몇 배 긴지."""
    h = 1e-4
    s = cross_section(shape, phi)
    ds = (cross_section(shape, np.asarray(phi) + h) - cross_section(shape, np.asarray(phi) - h)) / (2 * h)
    return np.sqrt(s**2 + ds**2)


def xs_weight_for_size(size: float) -> float:
    return XS_WEIGHT_MIN + (XS_WEIGHT_MAX - XS_WEIGHT_MIN) * float(_smoothstep(*XS_SIZE_RANGE, size))


def profile_radius(shape: BerryShape, t: np.ndarray) -> np.ndarray:
    """t∈[0,1] (0=꽃받침 쪽, 1=끝) 의 평균 반경 [m] (단면 배율 s(φ) 를 곱하기 전)."""
    t = np.clip(np.asarray(t, float), 0.0, 1.0)
    if shape.profile_t:
        return shape.radius * np.interp(t, shape.profile_t, shape.profile_r)
    tt, rr = _table(shape.class_name)
    return shape.radius * np.interp(t**shape.warp, tt, rr) / _warp_max(shape.class_name, shape.warp)


@lru_cache(maxsize=1024)
def _warp_max(class_name: str, warp: float) -> float:
    tt, rr = _table(class_name)
    t = np.linspace(0, 1, 4001)
    return float(np.max(np.interp(t**warp, tt, rr)))


def meridian_speed(shape: BerryShape, t: np.ndarray) -> np.ndarray:
    """|dP/dt| [m]: 자오선 방향으로 t 가 1 변할 때 표면 위 이동 거리."""
    t = np.clip(np.asarray(t, float), 1e-4, 1 - 1e-4)
    h = 1e-5
    dr = (profile_radius(shape, t + h) - profile_radius(shape, t - h)) / (2 * h)
    return np.sqrt(dr**2 + shape.length**2)


def surface_area(shape: BerryShape, n: int = 4000) -> float:
    """근사 표면적: 회전체 면적 × 단면 둘레 배율 평균."""
    t = (np.arange(n) + 0.5) / n
    stretch = float(np.mean(cross_section_stretch(shape, np.linspace(0, 2 * np.pi, 720, endpoint=False))))
    return float(np.sum(2 * np.pi * profile_radius(shape, t) * meridian_speed(shape, t)) / n) * stretch


def _smoothstep(e0: float, e1: float, x) -> np.ndarray:
    x = np.clip((np.asarray(x, float) - e0) / (e1 - e0), 0.0, 1.0)
    return x * x * (3 - 2 * x)


def ripeness_colors(t: np.ndarray, phi: np.ndarray, ripeness: float, sun_dir: float,
                    palette: dict | None = None) -> tuple[np.ndarray, np.ndarray]:
    """(linear RGB 색, 붉은 정도 w) — 팀원 strawberry_mesh.ripeness_colors 이식.

    ripeness 0.00~0.25 : 녹색 → 0.25~0.45 : 백색 → 0.45~0.90 : 끝부터 착색 → 0.95~ : 과숙
    """
    t = np.asarray(t, float)
    phi = np.asarray(phi, float)
    ripeness = float(np.clip(ripeness, 0.0, 1.0))
    P = palette or _DEFAULT_PALETTE
    GREEN, WHITE, LIGHT_RED, DEEP_RED, OVERRIPE = (P["green"], P["white"], P["light_red"], P["deep_red"],
                                                   P["overripe"])
    base = GREEN + (WHITE - GREEN) * _smoothstep(0.20, 0.45, ripeness)
    coverage = float(np.clip((ripeness - 0.45) / 0.45, 0.0, 1.0))
    if coverage <= 0.0:
        w = np.zeros_like(t)
    else:
        sun = 0.10 * np.cos(phi - sun_dir) * np.sin(np.pi * coverage)
        w = _smoothstep(-0.07, 0.07, t + sun - (1.0 - coverage))
        if coverage >= 1.0:
            w = np.maximum(w, 0.97)
    deep = DEEP_RED
    if "ripe_profile" in P:  # 꼭지(t=0)→끝(t=1) 구간 중심 (b+0.5)/n 에서 보간 → (..., 3)
        prof = np.asarray(P["ripe_profile"], float)
        centers = (np.arange(len(prof)) + 0.5) / len(prof)
        deep = np.stack([np.interp(t, centers, prof[:, c]) for c in range(3)], axis=-1)
    red = LIGHT_RED + (deep - LIGHT_RED) * _smoothstep(0.55, 0.92, ripeness)
    if ripeness > 0.95:
        red = red + (OVERRIPE - red) * (ripeness - 0.95) / 0.05
    red = np.broadcast_to(red, t.shape + (3,))
    colors = base * (1 - w[..., None]) + red * w[..., None]
    return colors, w


def _vertex_normals(points: np.ndarray, counts: np.ndarray, indices: np.ndarray) -> np.ndarray:
    """면적 가중 정점 노멀 (팀원 strawberry_mesh.vertex_normals 와 같은 방식)."""
    starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
    tris = []
    for k in range(1, int(counts.max()) - 1):
        s = starts[counts > k + 1]
        tris.append(np.stack([indices[s], indices[s + k], indices[s + k + 1]], axis=1))
    tri = np.vstack(tris)
    fn = np.cross(points[tri[:, 1]] - points[tri[:, 0]], points[tri[:, 2]] - points[tri[:, 0]])
    vn = np.zeros_like(points)
    for j in range(3):
        np.add.at(vn, tri[:, j], fn)
    return vn


def make_body_mesh(shape: BerryShape, n_rings: int = 48, n_seg: int = 64) -> BodyMesh:
    """닫힌 회전체 과육. 이음매(u=0/1) 열과 극점은 UV 를 위해 정점을 복제하고, 노멀은 같은 위치끼리 평균한다."""
    n_col = n_seg + 1
    t_ring = np.linspace(0.0, 1.0, n_rings + 2)[1:-1]
    u_col = np.arange(n_col) / n_seg
    T, U = np.meshgrid(t_ring, u_col, indexing="ij")  # (n_rings, n_col)
    PHI = 2 * np.pi * U
    R = profile_radius(shape, T) * cross_section(shape, PHI)
    ring_pts = np.stack([R * np.cos(PHI), R * np.sin(PHI), shape.length * T], axis=-1).reshape(-1, 3)
    ring_pts[(np.arange(len(ring_pts)) % n_col) == n_seg] = ring_pts[(np.arange(len(ring_pts)) % n_col) == 0]  # 이음매 정확히 일치

    top = np.tile([0.0, 0.0, TOP_DIMPLE * shape.length], (n_col, 1))
    tip = np.tile([0.0, 0.0, shape.length], (n_col, 1))
    points = np.vstack([ring_pts, top, tip])
    i_top = n_rings * n_col
    i_tip = i_top + n_col

    def vid(i, j):
        return i * n_col + j

    counts, idx = [], []
    for j in range(n_seg):  # 어깨 팬 (바깥 = -Z 쪽)
        counts.append(3)
        idx += [i_top + j, vid(0, j + 1), vid(0, j)]
    for i in range(n_rings - 1):
        for j in range(n_seg):
            counts.append(4)
            idx += [vid(i, j), vid(i, j + 1), vid(i + 1, j + 1), vid(i + 1, j)]
    for j in range(n_seg):  # 끝 팬
        counts.append(3)
        idx += [vid(n_rings - 1, j), vid(n_rings - 1, j + 1), i_tip + j]
    counts = np.array(counts, np.int32)
    idx = np.array(idx, np.int32)

    vn = _vertex_normals(points, counts, idx)
    # 같은 위치 정점끼리 노멀 합치기: 이음매 열, 위 극점들, 끝 극점들
    ring_ids = np.arange(n_rings)
    c0, cN = vid(ring_ids, 0), vid(ring_ids, n_seg)
    s = vn[c0] + vn[cN]
    vn[c0] = s
    vn[cN] = s
    vn[i_top:i_top + n_col] = vn[i_top:i_top + n_col].sum(axis=0)
    vn[i_tip:i_tip + n_col] = vn[i_tip:i_tip + n_col].sum(axis=0)
    ln = np.linalg.norm(vn, axis=1, keepdims=True)
    ln[ln == 0] = 1.0
    vn = vn / ln

    t_all = np.concatenate([T.ravel(), np.zeros(n_col), np.ones(n_col)])
    u_all = np.concatenate([U.ravel(), u_col, u_col])
    st = np.stack([u_all, t_all], axis=1)
    return BodyMesh(
        points=points.astype(np.float32),
        face_vertex_counts=counts,
        face_vertex_indices=idx,
        normals=vn.astype(np.float32),
        st=st.astype(np.float32),
        t=t_all.astype(np.float32),
        phi=(2 * np.pi * u_all).astype(np.float32),
    )
