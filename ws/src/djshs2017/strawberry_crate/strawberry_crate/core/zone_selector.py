"""구역 선택 (설계 문서 9.4). 2026-12-12 사용자 결정으로 규칙 변경: 구역별 개수 대신 측정한 채움 비율을 쓴다.

    ZoneSelector.select       : 구역 최고 높이·평균 높이 → 놓을 구역 (SELECTED / FULL / UNCERTAIN)
    ZoneSelector.select_blind : 측정이 없을 때 채우는 순서대로 돌아가며 놓기

용어
    채움 비율 = 구역 평균 높이 ÷ fill_ref_height (0 = 빈 칸, 1 = 가득). 딸기가 굴러 옆 칸으로 가도 측정값이 따라간다.
    파지 높이 = 놓을 때 패드 중심(줄기를 잡은 곳)의 바닥 기준 높이
              = 구역 최고 높이 + max(grasp_clearance, tool_below_grasp + tool_min_clearance)
              (사용자 결정 30 mm. 니퍼 팁처럼 패드보다 아래로 나온 부분이 있으면 그 끝이 최고 높이보다
               tool_min_clearance 이상 위에 있도록 올린다)

규칙
    0. 림 초과: 어느 구역이든 최고 높이가 상자 깊이(림 윗면) + over_rim_tolerance를 넘으면 상자 가득 참(FULL)
       → 더 놓지 않고 상자 교환 (겹쳐 쌓을 때 눌리지 않게). 격리·예약 구역도 본다
    0b. 상자 채움 비율: 상자 채움 비율(crate_fill)이 crate_full_ratio 이상이면 상자 가득 참(FULL)
       → 림까지 채우지 않고 교환한다 (2026-12-13 사용자 결정: 75 ~ 90 % 찼으면 가득 참으로 보고 움직인다).
       crate_full_ratio = 0이면 이 규칙을 쓰지 않는다
    1. 제외: 격리, 예약 중, UNKNOWN(높이 없음), 가득 참(최고 높이 ≥ zone_full_height 또는 채움 비율 ≥ fill_full_ratio)
    2. 남은 후보 중 채움 비율이 가장 낮은 구역. 차이가 tie_delta_ratio 안이면 채우는 순서가 빠른 구역
    3. 놓는 점은 항상 구역 중심 (딸기가 구르는 것은 허용)
    4. 후보가 없을 때
       - UNKNOWN 또는 예약 중 구역이 있으면 UNCERTAIN (다시 재거나, 계속 안 되면 select_blind)
       - 그 밖에는 FULL = 모든 구역이 가득 참 → 상자 교환
    기준값 (2026-12-13 사용자 결정, 두 층까지): 상자 모델(world/box, 림 77 mm)의 50 % 채움 상자가
    평균 높이 36 mm·최고 77 mm·딸기 약 90개 → fill_ref_height 36 mm, zone_full_height 65 mm.
    그리퍼는 놓을 때 약 10°만 벌리므로(gripper_rg2.yaml) 9 cm 칸 밖으로 나가지 않는다 → 이웃 구역 높이는 보지 않는다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Iterable, Sequence

from .types import ZoneGrid
from .zone_grid import fill_order

# 결과 상태
SELECTED = "SELECTED"
FULL = "FULL"
UNCERTAIN = "UNCERTAIN"

# 제외 이유 (한 구역에 하나, 위에서부터 먼저 걸리는 것)
QUARANTINED = "QUARANTINED"
RESERVED = "RESERVED"
UNKNOWN = "UNKNOWN"
FULL_HEIGHT = "FULL_HEIGHT"  # 최고 높이 기준
FULL_FILL = "FULL_FILL"  # 채움 비율 기준
OVER_RIM = "OVER_RIM"  # 최고 높이가 림 윗면을 넘음 → 상자 전체가 가득 참
CRATE_FILL = "CRATE_FILL"  # 상자 채움 비율이 crate_full_ratio 이상 → 상자 전체가 가득 참

_EPS = 1e-9


@dataclass(frozen=True)
class SelectorParams:
    """구역 선택 파라미터 (config/zone_selector.yaml)."""

    zone_full_height: float = 0.065
    fill_ref_height: float = 0.036
    fill_full_ratio: float = 1.0
    crate_full_ratio: float = 0.0  # 상자 채움 비율이 이 이상이면 상자 가득 참. 0 = 끔
    tie_delta_ratio: float = 0.05
    grasp_clearance: float = 0.030
    tool_below_grasp: float = 0.032
    tool_min_clearance: float = 0.010
    depth_clearance: float = 0.010
    over_rim_tolerance: float = 0.0
    blind_zone_height: float = 0.040
    blind_per_zone: int = 4
    berries_per_zone: int = 6

    def __post_init__(self) -> None:
        for name, value in vars(self).items():
            if value < 0:
                raise ValueError(f"{name}는 0 이상이어야 함: {value}")
        for name in ("zone_full_height", "fill_ref_height", "fill_full_ratio"):
            if not getattr(self, name) > 0:
                raise ValueError(f"{name}는 양수: {getattr(self, name)}")
        if self.crate_full_ratio > 1:
            raise ValueError(f"crate_full_ratio는 0 ~ 1 (0 = 끔): {self.crate_full_ratio}")
        if self.blind_per_zone < 1 or self.berries_per_zone < 1:
            raise ValueError("blind_per_zone, berries_per_zone은 1 이상")

    @property
    def grasp_offset(self) -> float:
        """파지 높이 − 구역 최고 높이."""
        return max(self.grasp_clearance, self.tool_below_grasp + self.tool_min_clearance)

    def grasp_height(self, zone_height: float) -> float:
        """놓을 때 패드 중심의 바닥 기준 높이. 높이를 모르면(NaN) 측정 없이 쌓는 한 층 높이(blind_zone_height)로 본다."""
        h = self.blind_zone_height if math.isnan(zone_height) else max(float(zone_height), 0.0)
        return h + self.grasp_offset

    def fill_ratio(self, mean_height: float) -> float:
        return float("nan") if math.isnan(mean_height) else max(float(mean_height), 0.0) / self.fill_ref_height


def params_from_config(cfg: dict[str, Any] | None) -> SelectorParams:
    """config/zone_selector.yaml 내용 → SelectorParams. 없는 키는 기본값."""
    cfg = cfg or {}
    keys = {
        "zone_full_height": "zone_full_height_m",
        "fill_ref_height": "fill_ref_height_m",
        "fill_full_ratio": "fill_full_ratio",
        "crate_full_ratio": "crate_full_ratio",
        "tie_delta_ratio": "tie_delta_ratio",
        "grasp_clearance": "grasp_clearance_m",
        "tool_below_grasp": "tool_below_grasp_m",
        "tool_min_clearance": "tool_min_clearance_m",
        "depth_clearance": "depth_clearance_m",
        "over_rim_tolerance": "over_rim_tolerance_m",
        "blind_zone_height": "blind_zone_height_m",
    }
    kw: dict[str, Any] = {attr: float(cfg[key]) for attr, key in keys.items() if key in cfg}
    for name in ("blind_per_zone", "berries_per_zone"):
        if name in cfg:
            kw[name] = int(cfg[name])
    return SelectorParams(**kw)


@dataclass(frozen=True)
class SelectionResult:
    """선택 결과. 좌표는 crate_seat (m).

    place_point: (구역 중심 x, y, 구역 최고 높이). ReserveSlot.slot_pose로 넘긴다 (z는 0 미만이면 0).
    grasp_height: 놓을 때 패드 중심 높이 (바닥 기준)
    fill_ratio: 고른 구역의 채움 비율 (blind면 NaN)
    blind: 측정 없이 고른 경우 True
    reasons: 제외된 구역 id → 제외 이유
    candidates: 후보 구역 id (채우는 순서)
    tie_set: 채움 비율 동률 구역 id (채우는 순서)
    """

    status: str
    zone_id: int | None = None
    place_point: tuple[float, float, float] | None = None
    open_axis: str = "x"
    grasp_height: float | None = None
    fill_ratio: float = float("nan")
    blind: bool = False
    reasons: dict[int, str] = field(default_factory=dict)
    candidates: tuple[int, ...] = ()
    tie_set: tuple[int, ...] = ()


class ZoneSelector:
    """한 상자 종류·한 로봇의 구역 선택기."""

    def __init__(self, grid: ZoneGrid, order: Sequence[int], params: SelectorParams | None = None) -> None:
        self.grid = grid
        self.params = params or SelectorParams()
        ids = [z.id for z in grid.zones]
        if sorted(order) != sorted(ids):
            raise ValueError(f"order는 구역 id {ids}의 순열이어야 함: {list(order)}")
        if self.params.zone_full_height > grid.crate.depth - self.params.depth_clearance + _EPS:
            raise ValueError(
                f"zone_full_height {self.params.zone_full_height:.3f} m > 상자 깊이 {grid.crate.depth:.3f} − "
                f"{self.params.depth_clearance:.3f} m"
            )
        self.order = tuple(order)
        self._rank = {zid: i for i, zid in enumerate(self.order)}

    @classmethod
    def for_robot(cls, grid: ZoneGrid, camera_side: int, arm_side: int,
                  params: SelectorParams | None = None, far_column_first: bool = False) -> ZoneSelector:
        """camera_side: 촬영할 때 카메라가 있는 Y 방향 (+1/−1), arm_side: 팔 X 방향 (A = −1, B = +1).

        far_column_first: 상자를 세로로 실었을 때 — 팔에서 먼 열부터 채운다 (zone_grid.fill_order).
        """
        return cls(grid, fill_order(grid, camera_side, arm_side, far_column_first), params)

    @property
    def capacity(self) -> int:
        return len(self.order) * self.params.berries_per_zone

    def _check_ids(self, name: str, ids: Iterable[int]) -> set[int]:
        out = set(ids)
        bad = out - set(self._rank)
        if bad:
            raise ValueError(f"{name}에 없는 구역 id: {sorted(bad)}")
        return out

    def _selected(self, zid: int, h: float, ratio: float, blind: bool, reasons: dict[int, str],
                  candidates: Sequence[int], tie_set: Sequence[int]) -> SelectionResult:
        x, y = self.grid.zones[zid].center
        z = 0.0 if math.isnan(h) else max(h, 0.0)
        return SelectionResult(SELECTED, zid, (x, y, z), self.grid.open_axis, self.params.grasp_height(h), ratio,
                               blind, reasons, tuple(candidates), tuple(tie_set))

    def crate_fill(self, mean_heights: Sequence[float]) -> float:
        """상자 채움 비율 = 구역 채움 비율(0~1로 자름)의 평균. 모르는 구역은 뺀다. 전부 모르면 NaN."""
        r = [min(self.params.fill_ratio(float(m)), 1.0) for m in mean_heights if not math.isnan(float(m))]
        return sum(r) / len(r) if r else float("nan")

    def select(self, zone_heights: Sequence[float], mean_heights: Sequence[float],
               reserved: Iterable[int] = (), quarantined: Iterable[int] = ()) -> SelectionResult:
        """zone_heights[i], mean_heights[i]: 구역 id i의 최고 높이·평균 높이 (m, 모르면 NaN)."""
        n = len(self.grid.zones)
        if len(zone_heights) != n or len(mean_heights) != n:
            raise ValueError(f"높이 배열 길이는 구역 수 {n}과 같아야 함: {len(zone_heights)}, {len(mean_heights)}")
        reserved = self._check_ids("reserved", reserved)
        quarantined = self._check_ids("quarantined", quarantined)
        p = self.params

        rim = self.grid.crate.depth + p.over_rim_tolerance
        over = {zid: OVER_RIM for zid in self.order
                if not math.isnan(float(zone_heights[zid])) and float(zone_heights[zid]) > rim + _EPS}
        if over:
            return SelectionResult(FULL, open_axis=self.grid.open_axis, reasons=over)

        # 0b. 상자 채움 비율 (모르는 구역은 빼고 계산. 전부 모르면 NaN → 걸리지 않는다)
        if p.crate_full_ratio > 0:
            crate_fill = self.crate_fill(mean_heights)
            if not math.isnan(crate_fill) and crate_fill >= p.crate_full_ratio - _EPS:
                return SelectionResult(FULL, open_axis=self.grid.open_axis,
                                       reasons={zid: CRATE_FILL for zid in self.order})

        reasons: dict[int, str] = {}
        candidates: list[int] = []
        ratio: dict[int, float] = {}
        for zid in self.order:
            h = float(zone_heights[zid])
            r = p.fill_ratio(float(mean_heights[zid]))
            if zid in quarantined:
                reasons[zid] = QUARANTINED
            elif zid in reserved:
                reasons[zid] = RESERVED
            elif math.isnan(h) or math.isnan(r):
                reasons[zid] = UNKNOWN
            elif h >= p.zone_full_height - _EPS:
                reasons[zid] = FULL_HEIGHT
            elif r >= p.fill_full_ratio - _EPS:
                reasons[zid] = FULL_FILL
            else:
                candidates.append(zid)
                ratio[zid] = r

        if not candidates:
            pending = any(r in (UNKNOWN, RESERVED) for r in reasons.values())
            return SelectionResult(UNCERTAIN if pending else FULL, open_axis=self.grid.open_axis, reasons=reasons)

        r_min = min(ratio.values())
        tie_set = [z for z in candidates if ratio[z] <= r_min + p.tie_delta_ratio + _EPS]
        chosen = tie_set[0]  # candidates가 채우는 순서이므로 첫 번째가 가장 빠름
        return self._selected(chosen, float(zone_heights[chosen]), ratio[chosen], False, reasons, candidates, tie_set)

    def select_blind(self, loaded: int, reserved: Iterable[int] = (),
                     quarantined: Iterable[int] = ()) -> SelectionResult:
        """측정을 쓸 수 없을 때: 지금까지 놓은 개수(loaded)로 채우는 순서를 돌아가며 고른다.

        높이를 모르므로 파지 높이는 한 층이 찬 높이(blind_zone_height) 기준으로 잡는다.
        상자 전체에 구역 수 × blind_per_zone 개를 넘기면 FULL (측정 없이 더 쌓지 않는다).
        """
        if loaded < 0:
            raise ValueError(f"loaded는 0 이상: {loaded}")
        reserved = self._check_ids("reserved", reserved)
        quarantined = self._check_ids("quarantined", quarantined)
        reasons = {z: QUARANTINED for z in quarantined}
        reasons.update({z: RESERVED for z in reserved - quarantined})
        n = len(self.order)
        if loaded >= n * self.params.blind_per_zone:
            return SelectionResult(FULL, open_axis=self.grid.open_axis, reasons=reasons)
        candidates = [z for z in self.order if z not in reasons]
        if not candidates:
            status = UNCERTAIN if reserved - quarantined else FULL
            return SelectionResult(status, open_axis=self.grid.open_axis, reasons=reasons)
        for k in range(n):
            zid = self.order[(loaded + k) % n]
            if zid not in reasons:
                return self._selected(zid, float("nan"), float("nan"), True, reasons, candidates, (zid,))
        raise AssertionError("도달 불가")
