"""적재 확인 (설계 문서 8.5 ③). 2026-12-12: 손목 카메라용으로 단순화.

직전 측정과 이번 측정의 5 mm 높이 격자(상자 좌표)를 비교해, 그 사이에 놓은 딸기가 상자에 들어갔는지와
어느 구역에 있는지 본다. 보통 "딸기를 놓기 전 측정"과 "다음 딸기를 들고 왔을 때 측정"을 비교한다.

    1. 두 격자에서 모두 값이 있는 칸만 비교한다 (손목 카메라는 촬영마다 가려지는 곳이 조금씩 다르다).
       같이 보인 칸이 min_common_ratio 미만이면 UNCERTAIN
    2. 칸 높이가 rise_threshold 이상 오른 칸 = 새 딸기 자리. 그 칸들의 (오른 높이 × 칸 넓이) 합 = 늘어난 부피
    3. 늘어난 부피 < min_rise_volume → NOT_FOUND (BERRY_DROPPED: 놓다가 떨어뜨렸거나 상자 밖으로 나감)
    4. 그 밖에는 오른 칸들의 무게중심이 든 구역 → 목표 구역이면 OCCUPIED, 아니면 ROLLED (굴러간 구역)
       쌓이거나(위로 얹힘) 옆자리에 놓여도 칸 높이는 오르므로 따로 예외를 두지 않는다.

예전 방식(같은 픽셀끼리 비교, 새 딸기 픽셀 덩어리)은 카메라가 상자에 고정되어 있을 때만 맞아서 뺐다.
구역별 개수를 세지 않으므로 ROLLED는 기록용이다 (다음 구역 선택은 측정한 채움 비율이 알아서 반영).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .error_codes import BERRY_DROPPED
from .types import ZoneGrid

OCCUPIED = "OCCUPIED"
ROLLED = "ROLLED"
NOT_FOUND = "NOT_FOUND"
UNCERTAIN = "UNCERTAIN"


@dataclass(frozen=True)
class VerifierParams:
    rise_threshold: float = 0.008  # 칸 높이가 이 이상 오르면 새 딸기 자리로 본다
    min_rise_volume: float = 3.0e-6  # 늘어난 부피 하한 (m³). 지름 22 mm 딸기의 높이맵 부피 약 6 cm³의 절반
    min_common_ratio: float = 0.5  # 두 측정에서 모두 보인 칸 비율 하한

    def __post_init__(self) -> None:
        if not self.rise_threshold > 0 or not self.min_rise_volume > 0 or not 0 < self.min_common_ratio <= 1:
            raise ValueError("rise_threshold·min_rise_volume은 양수, min_common_ratio는 (0, 1]")


@dataclass(frozen=True)
class Observation:
    """한 번의 측정. grid: (ny, nx) 5 mm 높이 격자 (NaN = 모름), origin·bin_size: 칸 (iy, ix) 중심 =
    origin + (ix + ½, iy + ½)·bin_size (HeightMap과 같음), zone_height: 구역 최고 높이."""

    zone_height: np.ndarray
    grid: np.ndarray
    origin: tuple[float, float]
    bin_size: float


@dataclass(frozen=True)
class VerifyResult:
    status: str
    zone_id: int | None  # OCCUPIED = 목표, ROLLED = 굴러간 구역, 그 밖 None
    target_zone: int
    rise_volume: float  # 늘어난 부피 (m³)
    rise_xy: tuple[float, float] | None  # 오른 칸들의 무게중심 (crate_seat)
    common_ratio: float  # 두 측정에서 모두 보인 칸 비율
    rise: np.ndarray  # 구역별 최고 높이 변화 (m), UNKNOWN 구역 NaN (참고용)
    error_code: str = ""
    reason: str = ""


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

    def verify(self, before: Observation, after: Observation, target_zone: int) -> VerifyResult:
        n = len(self.grid.zones)
        if not 0 <= target_zone < n:
            raise ValueError(f"목표 구역 id 범위 밖: {target_zone}")
        gb, ga = np.asarray(before.grid, dtype=np.float64), np.asarray(after.grid, dtype=np.float64)
        if gb.shape != ga.shape or before.origin != after.origin or before.bin_size != after.bin_size:
            raise ValueError("두 측정의 격자가 다름")
        zb, za = np.asarray(before.zone_height, dtype=np.float64), np.asarray(after.zone_height, dtype=np.float64)
        if zb.shape != (n,) or za.shape != (n,):
            raise ValueError(f"구역 높이 길이가 구역 수 {n}과 다름: {zb.shape}, {za.shape}")
        p = self.params
        d = ga - gb  # 한쪽이라도 NaN이면 NaN
        common = np.isfinite(d)
        ratio = float(common.mean())
        base = dict(target_zone=target_zone, common_ratio=ratio, rise=za - zb)
        if ratio < p.min_common_ratio:
            return VerifyResult(UNCERTAIN, None, rise_volume=float("nan"), rise_xy=None,
                                reason=f"두 측정에서 같이 보인 칸 {ratio:.0%} < {p.min_common_ratio:.0%}", **base)
        up = common & (d >= p.rise_threshold)
        w = np.where(up, d, 0.0)
        volume = float(w.sum() * after.bin_size ** 2)
        if volume < p.min_rise_volume:
            return VerifyResult(NOT_FOUND, None, rise_volume=volume, rise_xy=None, error_code=BERRY_DROPPED,
                                reason=f"늘어난 부피 {volume * 1e6:.1f} cm³ < {p.min_rise_volume * 1e6:.1f} cm³", **base)
        iy, ix = np.nonzero(up)
        ww = w[iy, ix]
        x = after.origin[0] + float(((ix + 0.5) * ww).sum() / ww.sum()) * after.bin_size
        y = after.origin[1] + float(((iy + 0.5) * ww).sum() / ww.sum()) * after.bin_size
        zone = self.zone_of_xy(x, y)
        status = OCCUPIED if zone == target_zone else ROLLED
        why = "목표 구역" if status == OCCUPIED else f"구역 {zone}로 굴러감"
        return VerifyResult(status, zone, rise_volume=volume, rise_xy=(x, y),
                            reason=f"{why}: 늘어난 부피 {volume * 1e6:.1f} cm³", **base)
