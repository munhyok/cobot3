"""테스트용 합성 깊이 영상 (Isaac 없이 이 PC에서 단위 테스트).

상자를 광선과 교차시켜 카메라의 Z 깊이 영상을 만든다.
    - 상자 안쪽 바닥(z = 0), 안쪽 벽 네 면, 테두리 윗면(z = depth), 바깥 벽, 그 아래 받침면(z = base_z)
    - 상자는 crate_seat에서 (dx, dy) 밀리고 yaw만큼 돌 수 있다 (고정 오차 재현)
    - 딸기·팔 등은 타원체(Berry)로 넣는다. 좌표는 상자 기준이라 상자와 함께 움직인다.
    - render는 깊이와 함께 인스턴스 라벨 영상(0 = 상자·배경·딸기 아닌 물체, i+1 = i번째 딸기)을 돌려준다
      (Isaac 정답 분할 gt_semantic 흉내). kind != "berry"인 타원체(꼭지, 팔, 상자 밖 물체)는 가리기만 한다.
    - render_rgb는 같은 장면의 컬러 영상 (깊이에 정렬된 컬러, 0~1 float)

깊이 렌더링에 쓰는 카메라 자세(실제)와 역투영에 쓰는 카메라 자세(가정)를 다르게 주면 장착 오차를 재현할 수 있다.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

import numpy as np

from strawberry_crate.core.camera_model import CameraModel


@dataclass(frozen=True)
class CrateScene:
    inner_x: float = 0.570
    inner_y: float = 0.370
    depth: float = 0.100
    wall_t: float = 0.015  # 벽 두께 (600 × 400 외곽)
    base_z: float = -0.010  # 상자 밖 받침면 높이 (MiR 상판 모듈 등)
    dx: float = 0.0
    dy: float = 0.0
    yaw: float = 0.0  # rad


@dataclass(frozen=True)
class Berry:
    """타원체. center는 상자 기준 (m), radii = (길이 방향, 폭, 높이) 반지름, yaw는 z축 회전 (rad)."""

    center: tuple[float, float, float]
    radii: tuple[float, float, float]
    yaw: float = 0.0
    color: tuple[float, float, float] = (0.80, 0.08, 0.10)  # RGB 0~1
    kind: str = "berry"  # "berry"만 라벨·마스크 정답에 들어감

    @property
    def top(self) -> float:
        return self.center[2] + self.radii[2]


def berry_on(x: float, y: float, diameter: float, length: float | None = None,
             yaw: float = 0.0, z_base: float = 0.0, brightness: float = 1.0) -> Berry:
    """높이 z_base 위에 누운 딸기 (지름 = 높이, 길이 = 누운 방향 크기). brightness < 1이면 어두운 빨강."""
    length = diameter if length is None else length
    color = tuple(float(c) * brightness for c in (0.80, 0.08, 0.10))
    return Berry((x, y, z_base + diameter / 2), (length / 2, diameter / 2, diameter / 2), yaw, color)


def calyx_of(b: Berry, size: float = 0.012) -> Berry:
    """딸기 길이 방향 한쪽 끝에 붙은 초록 꼭지 (얇은 타원체, 딸기 아님)."""
    c, s = np.cos(b.yaw), np.sin(b.yaw)
    x = b.center[0] + c * b.radii[0]
    y = b.center[1] + s * b.radii[0]
    return Berry((x, y, b.center[2]), (0.004, size / 2, size / 2), b.yaw, (0.15, 0.55, 0.12), "calyx")


CRATE_COLOR = (0.12, 0.28, 0.70)  # 파란 상자 (설계 8.5 ①)
BASE_COLOR = (0.50, 0.50, 0.50)  # 상자 밖 받침면·배경


def _ray_ellipsoid(o: np.ndarray, d: np.ndarray, b: Berry) -> np.ndarray:
    """광선 o + t·d가 타원체와 처음 만나는 t (안 만나면 inf)."""
    c, s = np.cos(-b.yaw), np.sin(-b.yaw)
    rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    inv_r = 1.0 / np.asarray(b.radii, dtype=float)
    o2 = (rz @ (o - np.asarray(b.center, dtype=float))) * inv_r
    d2 = (d @ rz.T) * inv_r
    a = np.sum(d2 * d2, axis=-1)
    bb = 2.0 * (d2 @ o2)
    cc = float(o2 @ o2) - 1.0
    disc = bb * bb - 4 * a * cc
    with np.errstate(invalid="ignore"):
        t = (-bb - np.sqrt(disc)) / (2 * a)
    return np.where((disc >= 0) & (t > 1e-6), t, np.inf)


def _to_crate_frame(scene: CrateScene, origin: np.ndarray, dirs: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    c, s = np.cos(-scene.yaw), np.sin(-scene.yaw)
    rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    o = rz @ (origin - np.array([scene.dx, scene.dy, 0.0]))
    return o, dirs @ rz.T


def render_depth(camera: CameraModel, scene: CrateScene | None = None,
                 berries: Sequence[Berry] = ()) -> np.ndarray:
    """camera(실제 자세)로 본 Z 깊이 영상 (H, W) m. 아무것도 안 맞으면 NaN."""
    return render(camera, scene, berries)[0]


def render(camera: CameraModel, scene: CrateScene | None = None,
           berries: Sequence[Berry] = ()) -> tuple[np.ndarray, np.ndarray]:
    """(Z 깊이 (H, W) m, 인스턴스 라벨 (H, W) int). 라벨 0 = 상자·배경·딸기 아닌 물체, i+1 = berries[i]."""
    depth, labels, _ = _render_full(camera, scene, berries)
    return depth, labels


def render_rgb(camera: CameraModel, scene: CrateScene | None = None, berries: Sequence[Berry] = (),
               noise: float = 0.02, rng: np.random.Generator | None = None
               ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(컬러 (H, W, 3) 0~1, Z 깊이, 라벨). 상자 = 파랑(벽은 조금 어둡게), 받침면 = 회색, 타원체 = 제 색."""
    depth, labels, surface = _render_full(camera, scene, berries)
    palette = np.array([BASE_COLOR, CRATE_COLOR, CRATE_COLOR, BASE_COLOR,
                        tuple(0.8 * c for c in CRATE_COLOR), tuple(0.8 * c for c in CRATE_COLOR)]
                       + [b.color for b in berries], dtype=np.float64)
    rgb = palette[surface]
    if noise > 0:
        rng = rng if rng is not None else np.random.default_rng(0)
        rgb = rgb + rng.normal(0.0, noise, rgb.shape)
    return np.clip(rgb, 0.0, 1.0), depth, labels


def _render_full(camera: CameraModel, scene: CrateScene | None,
                 berries: Sequence[Berry]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(깊이, 라벨, 표면 번호). 표면: 0 없음, 1 안쪽 바닥, 2 테두리, 3 받침면, 4 안쪽 벽, 5 바깥 벽, 6+i 타원체 i."""
    scene = scene or CrateScene()
    r = camera.t_seat_cam[:3, :3]
    # 카메라 광선 (z_cam = 1) → crate_seat 방향. 광선 매개변수 t가 곧 Z 깊이다.
    o, d = _to_crate_frame(scene, camera.position, camera.rays @ r.T)
    hx, hy = scene.inner_x / 2, scene.inner_y / 2
    ox_, oy_ = hx + scene.wall_t, hy + scene.wall_t
    best = np.full(d.shape[:2], np.inf)
    surface = np.zeros(d.shape[:2], dtype=np.int32)

    def hit(t: np.ndarray, ok: np.ndarray, code: int) -> None:
        nonlocal best
        good = ok & (t > 1e-6) & (t < best)
        best = np.where(good, t, best)
        surface[good] = code

    with np.errstate(divide="ignore", invalid="ignore"):
        # 수평면: 안쪽 바닥, 테두리 윗면, 받침면
        for z, region in ((0.0, "inner"), (scene.depth, "rim"), (scene.base_z, "outside")):
            t = (z - o[2]) / d[..., 2]
            x, y = o[0] + t * d[..., 0], o[1] + t * d[..., 1]
            inner = (np.abs(x) <= hx) & (np.abs(y) <= hy)
            outer = (np.abs(x) <= ox_) & (np.abs(y) <= oy_)
            ok = {"inner": inner, "rim": outer & ~inner, "outside": ~outer}[region]
            hit(t, ok, {"inner": 1, "rim": 2, "outside": 3}[region])
        # 수직면: 안쪽 벽(높이 0~depth), 바깥 벽(높이 base_z~depth)
        for axis, other in ((0, 1), (1, 0)):
            h_in = (hx, hy)[axis]
            h_out = (ox_, oy_)[axis]
            o_other_in = (hy, hx)[axis]
            o_other_out = (oy_, ox_)[axis]
            for pos, other_half, z0, code in ((h_in, o_other_in, 0.0, 4), (h_out, o_other_out, scene.base_z, 5)):
                for sign in (1, -1):
                    t = (sign * pos - o[axis]) / d[..., axis]
                    q = o[other] + t * d[..., other]
                    z = o[2] + t * d[..., 2]
                    hit(t, (np.abs(q) <= other_half) & (z >= z0) & (z <= scene.depth), code)
        labels = np.zeros(best.shape, dtype=np.int32)
        for i, b in enumerate(berries):
            t = _ray_ellipsoid(o, d, b)
            closer = t < best
            best = np.where(closer, t, best)
            labels[closer] = i + 1 if b.kind == "berry" else 0
            surface[closer] = 6 + i
    best[~np.isfinite(best)] = np.nan
    return best, labels, surface


def add_gaussian_noise(depth: np.ndarray, sigma: float, rng: np.random.Generator) -> np.ndarray:
    """깊이에 정규분포 노이즈 (단순 모델. D435 거리 비례 모델은 noise_model.py)."""
    return depth + rng.normal(0.0, sigma, depth.shape)
