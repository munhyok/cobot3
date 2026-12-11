"""적재 이중 확인 (설계 문서 8.5 ③, T2).

놓기 직전 측정(T1)과 놓은 뒤 측정(T2)을 비교해 딸기가 어느 구역에 들어갔는지 판정한다.

    깊이 신호     : 구역 높이 증가 Δ = T2 − T1 ≥ rise_threshold(11 mm)인 구역 중 가장 많이 오른 구역
                    (T1·T2 어느 쪽이든 UNKNOWN인 구역은 제외)
    인스턴스 신호 : 새 딸기 픽셀 = T2 마스크 − (T1 마스크를 mask_dilate_px만큼 넓힌 것).
                    연결 성분 중 min_new_pixels 이상인 가장 큰 것의 3D 중앙값 XY가 든 구역
                    (인스턴스 번호를 맞추지 않으므로 기존 딸기에 붙어 한 덩어리가 되어도 잡힌다)

    두 신호                      판정
    둘 다 목표 구역              OCCUPIED
    둘 다 같은 다른 구역         ROLLED (그 구역)
    둘 다 변화 없음              NOT_FOUND → BERRY_DROPPED 절차
    두 신호가 다름               UNCERTAIN → T1 재측정 1회 (resolve), 그래도 UNCERTAIN이면 QUARANTINED
    예외(쌓임): 깊이 = 목표, 새 픽셀 없음, T1에서 목표 구역에 이미 딸기(≥ rise_threshold)
                → OCCUPIED + stacked (딸기 위에 얹히면 위에서 새 픽셀이 거의 안 생김)
    예외(옆자리, I3 추가): 깊이 신호 없음, 인스턴스 = 구역 Z,
                새 픽셀 덩어리 자리의 픽셀별 높이 증가(T2 점 z − T1 점 z) 중앙값 ≥ rise_threshold
                → Z가 목표면 OCCUPIED + side, 아니면 ROLLED (Z)
                (이미 딸기가 있는 구역의 옆 바닥에 놓이면 구역 최고 높이가 안 바뀜. 카메라가 상자에 고정되어
                 T1·T2의 같은 픽셀이 같은 자리를 보므로 픽셀끼리 비교한다. 색만 바뀌고 높이가 그대로면 UNCERTAIN)
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .crate_segmenter import connected_components, dilate_mask
from .error_codes import BERRY_DROPPED, PLACEMENT_UNCERTAIN
from .types import ZoneGrid

OCCUPIED = "OCCUPIED"
ROLLED = "ROLLED"
NOT_FOUND = "NOT_FOUND"
UNCERTAIN = "UNCERTAIN"
QUARANTINED = "QUARANTINED"


@dataclass(frozen=True)
class VerifierParams:
    """설계 8.7 제안값."""

    rise_threshold: float = 0.011  # 적재 판정 높이 증가 (딸기 최소 지름 22 mm의 절반)
    mask_dilate_px: int = 2  # T1 마스크를 넓혀 경계 흔들림을 새 픽셀로 보지 않음
    min_new_pixels: int = 150  # 이보다 작은 새 픽셀 덩어리는 무시 (22 mm 딸기 ≈ 450 px @ 0.55 m)
    allow_stacked: bool = True  # 쌓임 예외 사용
    allow_side: bool = True  # 옆자리 예외 사용 (False면 I3 이전과 같음)
    side_min_valid_px: int = 50  # 옆자리 예외: T1·T2 모두 유효한 새 픽셀이 이보다 적으면 판단하지 않음

    def __post_init__(self) -> None:
        if (not self.rise_threshold > 0 or self.mask_dilate_px < 0 or self.min_new_pixels < 1
                or self.side_min_valid_px < 1):
            raise ValueError("rise_threshold는 양수, mask_dilate_px는 0 이상, min_new_pixels·side_min_valid_px는 1 이상")


@dataclass(frozen=True)
class Observation:
    """한 번의 측정. zone_height: 구역 높이 (NaN = UNKNOWN), mask: (H, W) 딸기 마스크, points: (H, W, 3) crate_seat 점."""

    zone_height: np.ndarray
    mask: np.ndarray
    points: np.ndarray


@dataclass(frozen=True)
class VerifyResult:
    status: str
    zone_id: int | None  # OCCUPIED = 목표, ROLLED = 굴러간 구역, 그 밖 None
    target_zone: int
    depth_zone: int | None
    instance_zone: int | None
    rise: np.ndarray  # 구역별 Δ (m), UNKNOWN 구역 NaN
    new_pixels: int  # 고른 새 픽셀 덩어리 크기
    stacked: bool = False
    side: bool = False  # 옆자리 예외로 확정
    local_rise: float | None = None  # 새 픽셀 자리 높이 증가 중앙값 (m), 계산 안 했으면 None
    error_code: str = ""
    reason: str = ""
    retried: bool = field(default=False)


class PlacementVerifier:
    def __init__(self, grid: ZoneGrid, params: VerifierParams | None = None) -> None:
        self.grid = grid
        self.params = params or VerifierParams()
        self._centers = np.array([z.center for z in grid.zones], dtype=np.float64)

    def zone_of_xy(self, x: float, y: float) -> int:
        """XY가 든 구역 측정 창. 어느 창에도 없으면 가장 가까운 구역 중심."""
        for z in self.grid.zones:
            c = z.cell
            if c.xmin <= x <= c.xmax and c.ymin <= y <= c.ymax:
                return z.id
        return int(np.argmin(np.hypot(self._centers[:, 0] - x, self._centers[:, 1] - y)))

    def depth_signal(self, before: np.ndarray, after: np.ndarray) -> tuple[int | None, np.ndarray]:
        b, a = np.asarray(before, dtype=np.float64), np.asarray(after, dtype=np.float64)
        n = len(self.grid.zones)
        if b.shape != (n,) or a.shape != (n,):
            raise ValueError(f"구역 높이 길이가 구역 수 {n}과 다름: {b.shape}, {a.shape}")
        rise = a - b  # 한쪽이라도 NaN이면 NaN
        ok = np.isfinite(rise) & (rise >= self.params.rise_threshold)
        if not ok.any():
            return None, rise
        return int(np.argmax(np.where(ok, rise, -np.inf))), rise

    def instance_signal(self, before_mask: np.ndarray, after_mask: np.ndarray,
                        after_points: np.ndarray) -> tuple[int | None, int]:
        zone, npx, _ = self._new_blob(before_mask, after_mask, after_points)
        return zone, npx

    def _new_blob(self, before_mask: np.ndarray, after_mask: np.ndarray,
                  after_points: np.ndarray) -> tuple[int | None, int, np.ndarray | None]:
        """인스턴스 신호 + 고른 새 픽셀 덩어리 마스크 (없으면 None)."""
        bm, am = np.asarray(before_mask, dtype=bool), np.asarray(after_mask, dtype=bool)
        pts = np.asarray(after_points, dtype=np.float64)
        if bm.shape != am.shape or pts.shape[:2] != am.shape:
            raise ValueError(f"마스크·점 크기가 다름: {bm.shape}, {am.shape}, {pts.shape}")
        new = am & ~dilate_mask(bm, self.params.mask_dilate_px)
        labels, n = connected_components(new)
        if n == 0:
            return None, 0, None
        counts = np.bincount(labels.ravel(), minlength=n + 1)
        counts[0] = 0
        for k in np.argsort(counts)[::-1]:  # 큰 덩어리부터, 3D 점이 있는 것
            if counts[k] < self.params.min_new_pixels:
                break
            p = pts[labels == k]
            p = p[np.all(np.isfinite(p), axis=1)]
            if len(p):
                x, y = np.median(p[:, 0]), np.median(p[:, 1])
                return self.zone_of_xy(float(x), float(y)), int(counts[k]), labels == k
        return None, int(counts.max()), None

    def local_rise(self, blob: np.ndarray, before_points: np.ndarray, after_points: np.ndarray) -> float | None:
        """새 픽셀 덩어리 자리의 픽셀별 높이 증가(T2 z − T1 z) 중앙값 (m). 유효 픽셀이 부족하면 None."""
        b, a = np.asarray(before_points, dtype=np.float64), np.asarray(after_points, dtype=np.float64)
        if b.shape != a.shape or b.shape[:2] != blob.shape:
            raise ValueError(f"T1·T2 점 크기가 다름: {b.shape}, {a.shape}, 마스크 {blob.shape}")
        d = a[..., 2][blob] - b[..., 2][blob]
        d = d[np.isfinite(d)]
        if len(d) < self.params.side_min_valid_px:
            return None
        return float(np.median(d))

    def verify(self, before: Observation, after: Observation, target_zone: int) -> VerifyResult:
        if not 0 <= target_zone < len(self.grid.zones):
            raise ValueError(f"목표 구역 id 범위 밖: {target_zone}")
        dz, rise = self.depth_signal(before.zone_height, after.zone_height)
        iz, npx, blob = self._new_blob(before.mask, after.mask, after.points)
        common = dict(target_zone=target_zone, depth_zone=dz, instance_zone=iz, rise=rise, new_pixels=npx)
        if dz is not None and dz == iz:
            if dz == target_zone:
                return VerifyResult(OCCUPIED, dz, reason="깊이·인스턴스 모두 목표 구역", **common)
            return VerifyResult(ROLLED, dz, reason=f"깊이·인스턴스 모두 구역 {dz}", **common)
        if dz is None and iz is None:
            return VerifyResult(NOT_FOUND, None, error_code=BERRY_DROPPED, reason="깊이·인스턴스 변화 없음", **common)
        before_target = float(np.asarray(before.zone_height)[target_zone])
        if (self.params.allow_stacked and dz == target_zone and iz is None
                and np.isfinite(before_target) and before_target >= self.params.rise_threshold):
            return VerifyResult(OCCUPIED, dz, stacked=True,
                                reason=f"쌓임: 목표 구역 +{rise[dz] * 1000:.1f} mm, 새 픽셀 없음, T1에 딸기 있음",
                                **common)
        lr = None
        if self.params.allow_side and dz is None and iz is not None and blob is not None:
            lr = self.local_rise(blob, before.points, after.points)
            if lr is not None and lr >= self.params.rise_threshold:
                if iz == target_zone:
                    return VerifyResult(OCCUPIED, iz, side=True, local_rise=lr,
                                        reason=f"옆자리: 구역 최고 높이는 그대로, 새 딸기 자리 +{lr * 1000:.1f} mm",
                                        **common)
                return VerifyResult(ROLLED, iz, side=True, local_rise=lr,
                                    reason=f"옆자리: 구역 {iz}의 기존 딸기 옆, 새 딸기 자리 +{lr * 1000:.1f} mm",
                                    **common)
        extra = "" if lr is None else f", 새 딸기 자리 +{lr * 1000:.1f} mm"
        return VerifyResult(UNCERTAIN, None, local_rise=lr,
                            reason=f"두 신호가 다름: 깊이 {dz}, 인스턴스 {iz}{extra}", **common)


def resolve(first: VerifyResult, second: VerifyResult | None = None) -> VerifyResult:
    """UNCERTAIN이면 재측정 결과(second)로 다시 판정. 재측정도 UNCERTAIN이면 QUARANTINED.

    first가 UNCERTAIN이 아니면 그대로. first가 UNCERTAIN인데 second가 없으면 재측정이 필요하므로 first를 돌려준다.
    """
    if first.status != UNCERTAIN or second is None:
        return first
    if second.status != UNCERTAIN:
        return VerifyResult(**{**second.__dict__, "retried": True})
    return VerifyResult(**{**second.__dict__, "status": QUARANTINED, "zone_id": second.target_zone,
                           "error_code": PLACEMENT_UNCERTAIN, "retried": True,
                           "reason": "재측정 후에도 두 신호가 다름 → 목표 구역 격리. " + second.reason})
