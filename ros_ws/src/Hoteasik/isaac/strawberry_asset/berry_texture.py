"""딸기 과육 텍스처 (색·노멀·거칠기) 생성 — 씨를 형상 굴곡 없이 표현한다 (numpy + Pillow).

텍스처 좌표: 내부 배열은 행 = v (= 자오선 매개변수 t, 0=꽃받침 쪽), 열 = u (= 둘레각/2π).
PNG 로 저장할 때만 위아래를 뒤집어 이미지 위쪽 = v=1 (USD st / OpenGL 규칙) 이 되게 한다.

근거 (REFERENCES.md)
    씨 크기 1.0–1.3 × 0.7–0.9 mm : US PP31774, WUSTL PEB lab guide
    씨 개수 ~150–200 / 과        : PP31774, UC ANR, Strik & Proctor 1988
    씨 분포 (황금각)             : Vogel 1979
    높이 → 노멀                  : Blinn 1978, Mikkelsen 2008
    광택(거칠기)                 : 문헌 수치 없음 → s1/s2 사진과 비교해 시각 보정할 값
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image

from berry_shape import (
    ACHENE_RIPE,
    ACHENE_UNRIPE,
    BerryShape,
    class_shape,
    cross_section_stretch,
    meridian_speed,
    profile_radius,
    ripeness_colors,
    surface_area,
)

ACHENE_LEN = (1.0e-3, 1.3e-3)  # 씨 길이 [m]
ACHENE_WID = (0.7e-3, 0.9e-3)  # 씨 폭 [m]
ACHENE_T_RANGE = (0.08, 0.96)  # 씨를 뿌리는 t 범위 (극점 제외)
ACHENE_COUNT_CLIP = (100, 250)
ACHENE_ANGLE_DEG = 15.0  # 씨 장축이 자오선에서 벗어나는 최대 각
PIT_SCALE = 1.4  # 홈 반경 / 씨 반경
PIT_DEPTH = 0.25e-3  # 홈 깊이 [m]
SEED_BUMP = 0.12e-3  # 씨가 홈 바닥에서 솟은 높이 [m]
SEED_BRIGHTNESS_JITTER = 0.10
ROUGH_FLESH = 0.25  # 과육 거칠기 (낮을수록 반질)
ROUGH_SEED = 0.60  # 씨 거칠기
GAMMA = 2.2


def _reference_area() -> float:
    """기준 딸기(conic 분류, 길이 40 mm)의 표면적."""
    return surface_area(class_shape("conic", 0.040))


ACHENES_PER_M2 = 175.0 / _reference_area()  # 기준 딸기에 175개 (150–200 의 가운데)


@dataclass
class BerryTextures:
    albedo: np.ndarray  # (H,W,3) uint8 sRGB
    normal: np.ndarray  # (H,W,3) uint8 탄젠트 공간
    roughness: np.ndarray  # (H,W) uint8


def achene_count(shape: BerryShape) -> int:
    return int(np.clip(round(ACHENES_PER_M2 * surface_area(shape)), *ACHENE_COUNT_CLIP))


def achene_uv(shape: BerryShape, n: int) -> np.ndarray:
    """Vogel 황금각 배치: k 번째 씨의 t 는 누적 면적 (k+0.5)/n 위치, u 는 황금각 회전."""
    t = np.linspace(*ACHENE_T_RANGE, 4001)
    dA = 2 * np.pi * profile_radius(shape, t) * meridian_speed(shape, t)
    cdf = np.concatenate([[0.0], np.cumsum((dA[1:] + dA[:-1]) / 2 * np.diff(t))])
    cdf /= cdf[-1]
    k = np.arange(n)
    v = np.interp((k + 0.5) / n, cdf, t)
    golden = np.pi * (3 - np.sqrt(5))
    u = (k * golden / (2 * np.pi)) % 1.0
    return np.stack([u, v], axis=1)


def seed_half_px(shape: BerryShape, t: float, size: int, length: float, width: float,
                 phi: float = 0.0) -> tuple[float, float]:
    """씨 하나(길이·폭 [m])의 텍스처상 반지름 (u 방향 px, v 방향 px). 장축 = 자오선(v) 방향.
    u 방향 미터/픽셀은 단면이 찌그러진 만큼(cross_section_stretch) 위치마다 다르다."""
    m_per_px_u = 2 * np.pi * float(profile_radius(shape, t)) * float(cross_section_stretch(shape, phi)) / size
    m_per_px_v = float(meridian_speed(shape, t)) / size
    return (width / 2) / m_per_px_u, (length / 2) / m_per_px_v


def stamp_ellipses(canvas: np.ndarray, uv: np.ndarray, half_px: np.ndarray, angle: np.ndarray,
                   value_fn, combine=np.maximum) -> None:
    """canvas (H,W) 에 타원을 찍는다. u 방향은 감기고(wrap), v 방향은 잘린다.

    value_fn(d, k) : 정규화 거리 d (0=중심, 1=가장자리) → 값. d 가 1 넘는 곳은 무시.
    combine(old, new) : 기존 값과 합치는 방법.
    """
    H, W = canvas.shape[:2]
    for k, ((u, v), (hu, hv), a) in enumerate(zip(uv, half_px, angle)):
        cx, cy = u * W - 0.5, v * H - 0.5
        ext = max(hu, hv) + 1
        cols = np.arange(int(np.floor(cx - ext)), int(np.ceil(cx + ext)) + 1)
        rows = np.arange(max(0, int(np.floor(cy - ext))), min(H, int(np.ceil(cy + ext)) + 1))
        if len(rows) == 0:
            continue
        X, Y = np.meshgrid(cols - cx, rows - cy)
        ca, sa = np.cos(a), np.sin(a)
        xr = ca * X + sa * Y
        yr = -sa * X + ca * Y
        d = np.sqrt((xr / hu) ** 2 + (yr / hv) ** 2)
        inside = d < 1.0
        if not inside.any():
            continue
        cc = cols % W
        patch = canvas[np.ix_(rows, cc)]
        new = np.where(inside, value_fn(d, k), patch)
        canvas[np.ix_(rows, cc)] = np.where(inside, combine(patch, new), patch)


def height_to_normal(height: np.ndarray, m_per_px_u: np.ndarray, m_per_px_v) -> np.ndarray:
    """높이맵 [m] → 탄젠트 공간 노멀 (x=+u, y=+v, z=바깥), uint8. Blinn 1978 유한차분."""
    mu = np.asarray(m_per_px_u, float)
    mu = mu if mu.ndim == 2 else mu.reshape(-1, 1)
    mv = np.asarray(m_per_px_v, float)
    mv = mv.reshape(-1, 1) if mv.ndim else mv
    dhdu = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) / (2 * mu)
    dhdv = np.gradient(height, axis=0) / mv
    n = np.stack([-dhdu, -dhdv, np.ones_like(height)], axis=-1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    return np.clip(np.round((n * 0.5 + 0.5) * 255), 0, 255).astype(np.uint8)


def make_textures(shape: BerryShape, ripeness: float, rng: np.random.Generator, size: int = 1024,
                  palette: dict | None = None) -> BerryTextures:
    """palette: berry_shape.load_palette 결과 (None 이면 기본 팔레트)."""
    H = W = size
    v_rows = (np.arange(H) + 0.5) / H
    u_cols = (np.arange(W) + 0.5) / W
    V, U = np.meshgrid(v_rows, u_cols, indexing="ij")
    base, _ = ripeness_colors(V, 2 * np.pi * U, ripeness, shape.sun_dir, palette)  # (H,W,3) linear

    n = achene_count(shape)
    uv = achene_uv(shape, n)
    lengths = rng.uniform(*ACHENE_LEN, n)
    widths = rng.uniform(*ACHENE_WID, n)
    angles = np.deg2rad(rng.uniform(-ACHENE_ANGLE_DEG, ACHENE_ANGLE_DEG, n))
    bright = 1.0 + rng.uniform(-SEED_BRIGHTNESS_JITTER, SEED_BRIGHTNESS_JITTER, n)
    half = np.array([seed_half_px(shape, t, size, L, Wd, phi=2 * np.pi * u)
                     for (u, t), L, Wd in zip(uv, lengths, widths)])

    def smooth_edge(d, k):
        x = np.clip((d - 0.7) / 0.3, 0.0, 1.0)
        return 1.0 - x * x * (3 - 2 * x)

    seed_w = np.zeros((H, W))
    stamp_ellipses(seed_w, uv, half, angles, smooth_edge)
    seed_b = np.ones((H, W))
    stamp_ellipses(seed_b, uv, half, angles, lambda d, k: np.full_like(d, bright[k]),
                   combine=lambda old, new: new)
    pit = np.zeros((H, W))
    stamp_ellipses(pit, uv, half * PIT_SCALE, angles,
                   lambda d, k: -PIT_DEPTH * (np.cos(np.pi * np.clip(d, 0, 1)) + 1) / 2, combine=np.minimum)
    bump = np.zeros((H, W))
    stamp_ellipses(bump, uv, half, angles, lambda d, k: SEED_BUMP * np.sqrt(np.clip(1 - d * d, 0, 1)))
    height = pit + bump

    a_un, a_ri = (palette["achene_unripe"], palette["achene_ripe"]) if palette else (ACHENE_UNRIPE, ACHENE_RIPE)
    seed_col = a_un + (a_ri - a_un) * float(np.clip(ripeness, 0, 1))
    seed_rgb = seed_col[None, None, :] * seed_b[..., None]
    lin = base * (1 - seed_w[..., None]) + seed_rgb * seed_w[..., None]
    albedo = np.clip(np.round(np.clip(lin, 0, 1) ** (1 / GAMMA) * 255), 0, 255).astype(np.uint8)

    rough = ROUGH_FLESH * (1 - seed_w) + ROUGH_SEED * seed_w
    roughness = np.clip(np.round(rough * 255), 0, 255).astype(np.uint8)

    stretch = cross_section_stretch(shape, 2 * np.pi * u_cols)
    m_per_px_u = (2 * np.pi * profile_radius(shape, v_rows) / W)[:, None] * stretch[None, :]
    m_per_px_v = meridian_speed(shape, v_rows) / H
    normal = height_to_normal(height, np.maximum(m_per_px_u, 1e-7), m_per_px_v)
    return BerryTextures(albedo=albedo, normal=normal, roughness=roughness)


def save_textures(tex: BerryTextures, out_dir: Path, stem: str) -> dict[str, Path]:
    """PNG 3장 저장. 위아래를 뒤집어 이미지 위쪽 = v=1."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = {
        "albedo": out_dir / f"{stem}_albedo.png",
        "normal": out_dir / f"{stem}_normal.png",
        "rough": out_dir / f"{stem}_rough.png",
    }
    Image.fromarray(np.ascontiguousarray(tex.albedo[::-1]), "RGB").save(paths["albedo"])
    Image.fromarray(np.ascontiguousarray(tex.normal[::-1]), "RGB").save(paths["normal"])
    Image.fromarray(np.ascontiguousarray(tex.roughness[::-1]), "L").save(paths["rough"])
    return paths
