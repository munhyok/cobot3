"""딸기 마스크·인스턴스 (설계 문서 8.4 d, 8.5 ②).

컬러는 깊이에 정렬되어 있으므로(설계 3.2) 마스크 픽셀 = 깊이 픽셀이다. mask_source로 방식을 고른다.

    gt_semantic : Isaac 의미 분할 영상에서 딸기 클래스 id 픽셀 (인스턴스 영상이 있으면 그대로, 없으면 연결 성분)
    hsv         : 빨강 색 문턱값 → 상자 입구 안쪽만 → 3×3 열기 → 작은 연결 성분 제거 (실기 기준선)
    model       : 등록한 분할 함수 (rgb → bool 마스크 또는 인스턴스 라벨). YOLOv8-seg 등은 나중에 연결

모든 방식에서 상자 입구(테두리 안쪽 사각형을 영상에 투영한 사각형) 밖은 버린다.
초록 꼭지는 마스크에 넣지 않는다. 누운 딸기의 꼭지는 딸기 윗면보다 낮아 구역 최댓값에 영향이 없다.
붙어 있는 딸기는 hsv에서 한 인스턴스로 합쳐진다 (연결 성분 근사, 분리는 model 단계).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

from .camera_model import CameraModel
from .height_map import erode_mask
from .types import CrateGeometry

MASK_SOURCES = ("gt_semantic", "hsv", "model")

SegmentModel = Callable[[np.ndarray], np.ndarray]


class SegmenterError(ValueError):
    """잘못된 mask_source, 빠진 입력, 등록되지 않은 모델."""


@dataclass(frozen=True)
class HsvParams:
    """hsv 문턱값 (제안값, Isaac·실기 영상으로 조정)."""

    red_hue_low: float = 10.0  # H < 이 값 (deg)
    red_hue_high: float = 340.0  # 또는 H > 이 값
    min_saturation: float = 0.40
    min_value: float = 0.20
    open_radius: int = 1  # 3×3 열기
    min_area: int = 30  # 이보다 작은 연결 성분은 잡음

    def __post_init__(self) -> None:
        if not 0 <= self.red_hue_low < self.red_hue_high <= 360:
            raise ValueError(f"0 ≤ red_hue_low < red_hue_high ≤ 360: {self.red_hue_low}, {self.red_hue_high}")
        if not (0 <= self.min_saturation <= 1 and 0 <= self.min_value <= 1):
            raise ValueError("min_saturation, min_value는 [0, 1]")
        if self.open_radius < 0 or self.min_area < 1:
            raise ValueError("open_radius는 0 이상, min_area는 1 이상")


@dataclass(frozen=True)
class SegmentResult:
    """mask: (H, W) bool. instances: (H, W) int32, 0 = 딸기 아님, 1..n = 인스턴스 (위쪽 줄부터 번호)."""

    mask: np.ndarray
    instances: np.ndarray
    n_instances: int
    source: str


# ---------------------------------------------------------------------------
# 영상 처리 도구 (numpy만)
# ---------------------------------------------------------------------------
def rgb_to_hsv(rgb: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(H, W, 3) RGB → (H deg 0~360, S 0~1, V 0~1). 정수 영상은 255로 나눈다."""
    a = np.asarray(rgb)
    if a.ndim != 3 or a.shape[-1] != 3:
        raise ValueError(f"컬러 영상은 (H, W, 3)이어야 함: {a.shape}")
    x = a.astype(np.float64) / 255.0 if np.issubdtype(a.dtype, np.integer) else a.astype(np.float64)
    r, g, b = x[..., 0], x[..., 1], x[..., 2]
    v = x.max(axis=-1)
    c = v - x.min(axis=-1)
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.where(v > 0, c / v, 0.0)
        safe = np.where(c > 0, c, 1.0)
        h = np.select([v == r, v == g], [((g - b) / safe) % 6, (b - r) / safe + 2], (r - g) / safe + 4)
    h = np.where(c > 0, h * 60.0, 0.0)
    return h, s, v


def dilate_mask(mask: np.ndarray, radius: int) -> np.ndarray:
    """정사각형 (2r+1)×(2r+1) 팽창."""
    m = np.asarray(mask, dtype=bool)
    if radius <= 0:
        return m.copy()
    k = 2 * radius + 1
    padded = np.pad(m, radius, mode="constant", constant_values=False)
    return sliding_window_view(padded, (k, k)).any(axis=(-1, -2))


def binary_open(mask: np.ndarray, radius: int) -> np.ndarray:
    """열기 = 침식 후 팽창 (radius보다 가는 잡음 제거)."""
    return dilate_mask(erode_mask(mask, radius), radius)


def connected_components(mask: np.ndarray, connectivity: int = 8) -> tuple[np.ndarray, int]:
    """연결 성분 라벨 (0 = 배경, 1..n, 위쪽 줄 첫 픽셀 순서). 최소 번호 전파 + 포인터 점프."""
    if connectivity not in (4, 8):
        raise ValueError(f"connectivity는 4 또는 8: {connectivity}")
    m = np.asarray(mask, dtype=bool)
    out = np.zeros(m.shape, dtype=np.int32)
    if not m.any():
        return out, 0
    ys, xs = np.nonzero(m)
    y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
    mc = m[y0:y1, x0:x1]
    h, w = mc.shape
    big = h * w
    lab = np.where(mc, np.arange(big).reshape(h, w), big)
    if connectivity == 8:
        shifts = [(dy, dx) for dy in (-1, 0, 1) for dx in (-1, 0, 1) if (dy, dx) != (0, 0)]
    else:
        shifts = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    flat_mask = mc.ravel()
    while True:
        padded = np.pad(lab, 1, mode="constant", constant_values=big)
        new = lab.copy()
        for dy, dx in shifts:
            np.minimum(new, padded[1 + dy:1 + dy + h, 1 + dx:1 + dx + w], out=new)
        new = np.where(mc, new, big)
        flat = new.ravel()
        for _ in range(4):  # 포인터 점프: 번호가 가리키는 픽셀의 번호로 건너뛴다
            flat[flat_mask] = flat[flat[flat_mask]]
        new = flat.reshape(h, w)
        if np.array_equal(new, lab):
            break
        lab = new
    roots, inverse = np.unique(lab[mc], return_inverse=True)
    crop = np.zeros((h, w), dtype=np.int32)
    crop[mc] = inverse.astype(np.int32) + 1
    out[y0:y1, x0:x1] = crop
    return out, int(roots.size)


def relabel(labels: np.ndarray, min_area: int = 1) -> tuple[np.ndarray, int]:
    """min_area 미만 인스턴스를 지우고 1..n으로 다시 번호 (번호 순서 유지)."""
    lab = np.asarray(labels)
    ids, counts = np.unique(lab[lab > 0], return_counts=True)
    keep = ids[counts >= min_area]
    lut = np.zeros(int(lab.max(initial=0)) + 1, dtype=np.int32)
    lut[keep] = np.arange(1, keep.size + 1, dtype=np.int32)
    out = np.where(lab > 0, lut[np.clip(lab, 0, None)], 0).astype(np.int32)
    return out, int(keep.size)


def crate_opening_mask(camera: CameraModel, crate: CrateGeometry) -> np.ndarray:
    """테두리 안쪽 사각형(z = depth)을 영상에 투영한 볼록 사각형 안쪽 픽셀 (H, W) bool.

    상자 바깥 위의 카메라는 상자 안(바닥·안쪽 벽·딸기)을 이 입구를 통해서만 본다.
    """
    hx, hy = crate.inner_x / 2, crate.inner_y / 2
    corners = np.array([[hx, hy, crate.depth], [-hx, hy, crate.depth],
                        [-hx, -hy, crate.depth], [hx, -hy, crate.depth]])
    u, v, _ = camera.project(corners)
    if not (np.all(np.isfinite(u)) and np.all(np.isfinite(v))):
        raise SegmenterError("상자 입구 모서리가 카메라 뒤에 있음")
    i = camera.intrinsics
    uu, vv = np.meshgrid(np.arange(i.width, dtype=np.float64), np.arange(i.height, dtype=np.float64))
    cross = []
    for k in range(4):
        ax, ay, bx, by = u[k], v[k], u[(k + 1) % 4], v[(k + 1) % 4]
        cross.append((bx - ax) * (vv - ay) - (by - ay) * (uu - ax))
    cross = np.stack(cross)
    return np.all(cross >= 0, axis=0) | np.all(cross <= 0, axis=0)


# ---------------------------------------------------------------------------
# 분할기
# ---------------------------------------------------------------------------
class CrateSegmenter:
    """한 카메라·상자 종류에 대한 딸기 분할기. 상자 입구 마스크는 카메라 자세마다 계산한다 (set_camera)."""

    def __init__(self, source: str, camera: CameraModel, crate: CrateGeometry,
                 hsv: HsvParams | None = None, berry_ids: tuple[int, ...] = (),
                 model: SegmentModel | None = None) -> None:
        if source not in MASK_SOURCES:
            raise SegmenterError(f"mask_source는 {MASK_SOURCES} 중 하나: {source}")
        self.source = source
        self.hsv = hsv or HsvParams()
        self.berry_ids = tuple(int(i) for i in berry_ids)
        self.model = model
        self.crate = crate
        self.opening = crate_opening_mask(camera, crate)

    def set_camera(self, camera: CameraModel) -> None:
        """카메라 자세가 바뀌면(손목 카메라) 상자 입구 마스크를 다시 계산한다."""
        self.opening = crate_opening_mask(camera, self.crate)

    def register_model(self, model: SegmentModel) -> None:
        self.model = model

    def _check_shape(self, a: np.ndarray, name: str) -> None:
        if a.shape[:2] != self.opening.shape:
            raise SegmenterError(f"{name} 크기 {a.shape[:2]} ≠ 카메라 {self.opening.shape}")

    def segment(self, rgb: np.ndarray | None = None, semantic: np.ndarray | None = None,
                instance: np.ndarray | None = None) -> SegmentResult:
        if self.source == "gt_semantic":
            return self._gt(semantic, instance)
        if rgb is None:
            raise SegmenterError(f"{self.source}에는 컬러 영상이 필요함")
        rgb = np.asarray(rgb)
        self._check_shape(rgb, "컬러 영상")
        if self.source == "hsv":
            return self._hsv(rgb)
        return self._model(rgb)

    def _gt(self, semantic: np.ndarray | None, instance: np.ndarray | None) -> SegmentResult:
        if semantic is None:
            raise SegmenterError("gt_semantic에는 의미 분할 영상이 필요함")
        if not self.berry_ids:
            raise SegmenterError("딸기 클래스 id(berry_ids)가 비어 있음")
        sem = np.asarray(semantic)
        self._check_shape(sem, "의미 분할 영상")
        mask = np.isin(sem, self.berry_ids) & self.opening
        if instance is not None:
            inst = np.asarray(instance)
            self._check_shape(inst, "인스턴스 영상")
            _, inverse = np.unique(inst[mask], return_inverse=True)
            labels = np.zeros(mask.shape, dtype=np.int32)
            labels[mask] = inverse.astype(np.int32) + 1
            labels, n = relabel(labels)
        else:
            labels, n = connected_components(mask)
        return SegmentResult(mask, labels, n, "gt_semantic")

    def _hsv(self, rgb: np.ndarray) -> SegmentResult:
        p = self.hsv
        h, s, v = rgb_to_hsv(rgb)
        red = ((h < p.red_hue_low) | (h > p.red_hue_high)) & (s >= p.min_saturation) & (v >= p.min_value)
        red = binary_open(red & self.opening, p.open_radius)
        labels, _ = connected_components(red)
        labels, n = relabel(labels, p.min_area)
        return SegmentResult(labels > 0, labels, n, "hsv")

    def _model(self, rgb: np.ndarray) -> SegmentResult:
        if self.model is None:
            raise SegmenterError("mask_source=model인데 등록된 분할 모델이 없음 (register_model)")
        out = np.asarray(self.model(rgb))
        self._check_shape(out, "모델 출력")
        if out.dtype == bool:
            labels, n = connected_components(out & self.opening)
        else:
            labels, n = relabel(np.where(self.opening, out, 0))
        return SegmentResult(labels > 0, labels, n, "model")


# ---------------------------------------------------------------------------
# 설정 읽기
# ---------------------------------------------------------------------------
def hsv_params_from_config(cfg: dict[str, Any]) -> HsvParams:
    """config/crate_segmenter.yaml의 hsv: 항목."""
    return HsvParams(
        red_hue_low=float(cfg.get("red_hue_low_deg", 10.0)),
        red_hue_high=float(cfg.get("red_hue_high_deg", 340.0)),
        min_saturation=float(cfg.get("min_saturation", 0.40)),
        min_value=float(cfg.get("min_value", 0.20)),
        open_radius=int(cfg.get("open_radius_px", 1)),
        min_area=int(cfg.get("min_area_px", 30)),
    )


def segmenter_from_config(cfg: dict[str, Any], camera: CameraModel, crate: CrateGeometry,
                          berry_ids: tuple[int, ...] | None = None,
                          model: SegmentModel | None = None) -> CrateSegmenter:
    """crate_segmenter.yaml 전체 내용 → 분할기. berry_ids를 주면(Isaac idToLabels) 설정값 대신 쓴다."""
    ids = tuple(cfg.get("berry_semantic_ids", ())) if berry_ids is None else berry_ids
    return CrateSegmenter(str(cfg.get("mask_source", "hsv")), camera, crate,
                          hsv_params_from_config(cfg.get("hsv", {})), ids, model)
