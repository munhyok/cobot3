"""구역 선택 (설계 문서 9.4).

    ZoneSelector.select : 구역 높이·충돌 창 높이 → 놓을 구역 (SELECTED / FULL / UNCERTAIN)

규칙
    1. 제외: 격리, 예약 중, UNKNOWN(높이 또는 충돌 창 높이 없음), 가득 참(높이 ≥ h_full − 딸기 최대 높이),
       이웃 더미가 너무 높음(충돌 창 최댓값 − 구역 높이 > 허용 초과량)
    2. 남은 후보 중 최저 높이 h_min. h_min + 동률 폭 안의 구역 중 채우는 순서가 가장 빠른 구역
    3. 후보가 없을 때
       - UNKNOWN 또는 예약 중 구역이 있으면 UNCERTAIN (T1 재측정 후 다시 선택)
       - 그 밖에는 FULL (v3 LP25 상자 교환)

허용 초과량 = 매달린 딸기 + 놓는 여유 − 손가락 끝 위치 − 손가락 안전 여유 = 0.060 + 0.030 − 0.0115 − 0.010 = 0.0685 m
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
ZONE_COUNT_FULL = "ZONE_COUNT_FULL"  # 구역당 딸기 개수 상한 (장부가 센 값, I3)
RESERVED = "RESERVED"
UNKNOWN = "UNKNOWN"
FULL_HEIGHT = "FULL_HEIGHT"
NEIGHBOR_TOO_HIGH = "NEIGHBOR_TOO_HIGH"

_EPS = 1e-9


@dataclass(frozen=True)
class SelectorParams:
    """구역 선택 파라미터 (설계 9.4, 9.5).

    h_full: 허용 적재 높이 (확정 0.070 = 2층)
    berry_max_height: 딸기 최대 높이 (strawberry_mesh.random_shape 지름 최대 36 mm)
    tie_delta: 동률 폭
    berry_hang: TCP 아래로 매달린 딸기 바닥까지 (harvest_utils 0.06)
    release_clearance: 놓을 때 딸기 바닥과 구역 높이 사이 여유 (harvest_utils place_height 0.03)
    fingertip_below_tcp: 최대 개방 손가락 끝이 TCP보다 낮은 양 (URDF 계산)
    finger_safety: 손가락 끝과 이웃 더미 사이 안전 여유
    depth_clearance: h_full과 상자 깊이 사이 최소 여유
    """

    h_full: float = 0.070
    berry_max_height: float = 0.036
    tie_delta: float = 0.005
    berry_hang: float = 0.060
    release_clearance: float = 0.030
    fingertip_below_tcp: float = 0.0115
    finger_safety: float = 0.010
    depth_clearance: float = 0.010

    def __post_init__(self) -> None:
        for name, value in vars(self).items():
            if value < 0:
                raise ValueError(f"{name}는 0 이상이어야 함: {value}")
        if self.h_full <= self.berry_max_height:
            raise ValueError(f"h_full({self.h_full})은 딸기 최대 높이({self.berry_max_height})보다 커야 함")

    @property
    def full_threshold(self) -> float:
        """이 높이 이상인 구역은 가득 참 (딸기 하나를 더 올리면 h_full을 넘을 수 있음)."""
        return self.h_full - self.berry_max_height

    @property
    def tcp_offset(self) -> float:
        """놓을 때 TCP 높이 = 구역 높이 + tcp_offset."""
        return self.berry_hang + self.release_clearance

    @property
    def max_neighbor_excess(self) -> float:
        """충돌 창 최댓값 − 구역 높이가 이 값 이하일 때만 고른다."""
        return self.tcp_offset - self.fingertip_below_tcp - self.finger_safety


def params_from_config(cfg: dict[str, Any] | None) -> SelectorParams:
    """config/zone_selector.yaml 내용 → SelectorParams. 없는 키는 기본값."""
    cfg = cfg or {}
    keys = {
        "h_full": "h_full_m",
        "berry_max_height": "berry_max_height_m",
        "tie_delta": "tie_delta_m",
        "berry_hang": "berry_hang_m",
        "release_clearance": "release_clearance_m",
        "fingertip_below_tcp": "fingertip_below_tcp_m",
        "finger_safety": "finger_safety_m",
        "depth_clearance": "depth_clearance_m",
    }
    return SelectorParams(**{attr: float(cfg[key]) for attr, key in keys.items() if key in cfg})


@dataclass(frozen=True)
class SelectionResult:
    """선택 결과. 좌표는 crate_seat (m).

    place_point: (구역 중심 x, y, 구역 높이). ReserveSlot.slot_pose로 넘긴다 (z는 0 미만이면 0).
    tcp_height: 참고값. 팔 쪽에서 구역 높이 + tcp_offset으로 계산한다.
    reasons: 제외된 구역 id → 제외 이유
    candidates: 후보 구역 id (채우는 순서)
    tie_set: 최저 높이 동률 구역 id (채우는 순서)
    """

    status: str
    zone_id: int | None = None
    place_point: tuple[float, float, float] | None = None
    open_axis: str = "x"
    tcp_height: float | None = None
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
        if self.params.h_full > grid.crate.depth - self.params.depth_clearance + _EPS:
            raise ValueError(
                f"h_full {self.params.h_full:.3f} m > 상자 깊이 {grid.crate.depth:.3f} − "
                f"{self.params.depth_clearance:.3f} m (설계 9.5)"
            )
        self.order = tuple(order)
        self._rank = {zid: i for i, zid in enumerate(self.order)}

    @classmethod
    def for_robot(cls, grid: ZoneGrid, camera_side: int, arm_side: int,
                  params: SelectorParams | None = None) -> ZoneSelector:
        """camera_side: 카메라 Y 방향 (+1/−1), arm_side: 팔 X 방향 (A = −1, B = +1)."""
        return cls(grid, fill_order(grid, camera_side, arm_side), params)

    def _check_ids(self, name: str, ids: Iterable[int]) -> set[int]:
        out = set(ids)
        bad = out - set(self._rank)
        if bad:
            raise ValueError(f"{name}에 없는 구역 id: {sorted(bad)}")
        return out

    def select(self, zone_heights: Sequence[float], collision_heights: Sequence[float],
               reserved: Iterable[int] = (), quarantined: Iterable[int] = (),
               capped: Iterable[int] = ()) -> SelectionResult:
        """zone_heights[i], collision_heights[i]: 구역 id i의 높이·충돌 창 최댓값 (m, 모르면 NaN).

        capped: 딸기 개수 상한에 닿은 구역 (장부가 넘김). 높이와 관계없이 제외하고, 다시 재도 풀리지 않으므로
        UNKNOWN·예약 중과 달리 "기다리면 생길 후보"로 보지 않는다.
        """
        n = len(self.grid.zones)
        if len(zone_heights) != n or len(collision_heights) != n:
            raise ValueError(f"높이 배열 길이는 구역 수 {n}과 같아야 함: {len(zone_heights)}, {len(collision_heights)}")
        reserved = self._check_ids("reserved", reserved)
        quarantined = self._check_ids("quarantined", quarantined)
        capped = self._check_ids("capped", capped)
        p = self.params

        reasons: dict[int, str] = {}
        candidates: list[int] = []
        for zid in self.order:
            h = float(zone_heights[zid])
            c = float(collision_heights[zid])
            if zid in quarantined:
                reasons[zid] = QUARANTINED
            elif zid in capped:
                reasons[zid] = ZONE_COUNT_FULL
            elif zid in reserved:
                reasons[zid] = RESERVED
            elif math.isnan(h) or math.isnan(c):
                reasons[zid] = UNKNOWN
            elif h >= p.full_threshold - _EPS:
                reasons[zid] = FULL_HEIGHT
            elif c - h > p.max_neighbor_excess + _EPS:
                reasons[zid] = NEIGHBOR_TOO_HIGH
            else:
                candidates.append(zid)

        open_axis = self.grid.open_axis
        if not candidates:
            pending = any(r in (UNKNOWN, RESERVED) for r in reasons.values())
            return SelectionResult(UNCERTAIN if pending else FULL, open_axis=open_axis, reasons=reasons)

        h_min = min(float(zone_heights[z]) for z in candidates)
        tie_set = tuple(z for z in candidates if float(zone_heights[z]) <= h_min + p.tie_delta + _EPS)
        chosen = tie_set[0]  # candidates가 채우는 순서이므로 첫 번째가 가장 빠름
        h = float(zone_heights[chosen])
        x, y = self.grid.zones[chosen].center
        return SelectionResult(
            status=SELECTED,
            zone_id=chosen,
            place_point=(x, y, max(h, 0.0)),
            open_axis=open_axis,
            tcp_height=max(h, 0.0) + p.tcp_offset,
            reasons=reasons,
            candidates=tuple(candidates),
            tie_set=tie_set,
        )
