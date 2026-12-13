"""공용 데이터 클래스.

모든 길이는 m, 좌표는 `<r>/crate_seat` 기준이다 (원점 = 상자 안쪽 바닥면 중심, X = MiR 길이 방향, Z = 위).
높이맵·측정 결과 타입은 해당 모듈을 만들 때 여기에 추가한다.
"""

from __future__ import annotations

from dataclasses import dataclass


def _require_positive(**values: float) -> None:
    for name, value in values.items():
        if not value > 0:
            raise ValueError(f"{name}는 0보다 커야 함: {value}")


@dataclass(frozen=True)
class CrateGeometry:
    """상자 안쪽 치수.

    inner_x, inner_y: 그리퍼가 내려가는 높이 범위에서 가장 좁은 안쪽 치수 (보통 바닥 안쪽, 설계 9.2)
    depth: 안쪽 깊이
    """

    inner_x: float
    inner_y: float
    depth: float

    def __post_init__(self) -> None:
        _require_positive(inner_x=self.inner_x, inner_y=self.inner_y, depth=self.depth)


@dataclass(frozen=True)
class GripperFootprint:
    """딸기를 놓을 때 벌린 그리퍼(커터 RG2, finger_joint ≈ 0.99 rad)의 평면 반폭 — 상자 안으로 들어가는 부분.

    half_open: 손가락이 벌어지는 방향의 반폭
    half_across: 그와 수직 방향의 반폭
    """

    half_open: float
    half_across: float

    def __post_init__(self) -> None:
        _require_positive(half_open=self.half_open, half_across=self.half_across)

    def half_extents(self, open_axis: str) -> tuple[float, float]:
        """개방 방향이 crate_seat의 open_axis('x' 또는 'y')일 때 (X 반폭, Y 반폭)."""
        if open_axis == "x":
            return self.half_open, self.half_across
        if open_axis == "y":
            return self.half_across, self.half_open
        raise ValueError(f"open_axis는 'x' 또는 'y': {open_axis}")


@dataclass(frozen=True)
class ZoneGridParams:
    """격자 파라미터 (설계 C2, C3, 9.2).

    pitch: 격자 간격 (확정 0.09)
    safety_margin: 그리퍼와 벽 사이 안전 여유
    positioning_error: 팔 ↔ 상자 위치 오차 (crate_pose_provider의 positioning_error_m과 같은 값)
    wall_exclusion: 측정 창에서 벽으로 보고 빼는 폭
    """

    pitch: float = 0.09
    safety_margin: float = 0.005
    positioning_error: float = 0.005
    wall_exclusion: float = 0.010

    def __post_init__(self) -> None:
        _require_positive(pitch=self.pitch)
        for name in ("safety_margin", "positioning_error", "wall_exclusion"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name}는 0 이상이어야 함: {getattr(self, name)}")


@dataclass(frozen=True)
class Rect:
    """축 정렬 사각형 [xmin, xmax] × [ymin, ymax]."""

    xmin: float
    xmax: float
    ymin: float
    ymax: float

    @property
    def width(self) -> float:
        return self.xmax - self.xmin

    @property
    def height(self) -> float:
        return self.ymax - self.ymin

    def contains(self, other: Rect, tol: float = 1e-9) -> bool:
        return (
            other.xmin >= self.xmin - tol
            and other.xmax <= self.xmax + tol
            and other.ymin >= self.ymin - tol
            and other.ymax <= self.ymax + tol
        )

    def overlaps(self, other: Rect, tol: float = 1e-9) -> bool:
        """넓이가 있는 겹침만 True (변이 맞닿는 것은 겹침이 아님)."""
        return (
            min(self.xmax, other.xmax) - max(self.xmin, other.xmin) > tol
            and min(self.ymax, other.ymax) - max(self.ymin, other.ymin) > tol
        )

    def as_list(self) -> list[float]:
        return [self.xmin, self.xmax, self.ymin, self.ymax]

    @classmethod
    def from_list(cls, values: list[float]) -> Rect:
        xmin, xmax, ymin, ymax = (float(v) for v in values)
        return cls(xmin, xmax, ymin, ymax)


@dataclass(frozen=True)
class Zone:
    """구역 하나.

    id: 0부터. 행(−Y → +Y) 우선, 행 안에서 열(−X → +X) 순서. 로봇과 무관한 고정 번호이며
        ReserveSlot.slot_index로 쓴다. 채우는 순서는 zone_grid.fill_order로 로봇별로 계산한다.
    center: 놓는 점 (x, y)
    cell: 측정 창 (격자 칸을 상자 안쪽 − 벽 제외 폭으로 자름)
    collision: 그리퍼 창 (구역 중심에서 놓을 때 벌린 그리퍼 + 안전 여유). 9 cm 칸 안에 들어간다 (참고용)
    """

    id: int
    row: int
    col: int
    center: tuple[float, float]
    cell: Rect
    collision: Rect


@dataclass(frozen=True)
class ZoneGrid:
    """상자 종류별 고정 격자 (설계 9.3)."""

    crate: CrateGeometry
    gripper: GripperFootprint
    params: ZoneGridParams
    open_axis: str  # 그리퍼 개방 방향 ('x' 또는 'y', crate_seat 기준)
    layout: str  # 'odd' = 상자 중심에 칸 가운데, 'even' = 상자 중심에 칸 모서리
    margin: tuple[float, float]  # 벽에서 구역 중심까지 최소 거리 (X, Y)
    slack: tuple[float, float]  # 바깥 구역 중심이 허용 한계까지 남긴 여유 (X, Y)
    zones: tuple[Zone, ...]
    grid_hash: str

    @property
    def n_cols(self) -> int:
        return len({z.col for z in self.zones})

    @property
    def n_rows(self) -> int:
        return len({z.row for z in self.zones})
