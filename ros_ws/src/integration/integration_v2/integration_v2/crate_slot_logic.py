"""상자 슬롯 그리드 및 적재 상태 관리 순수 로직 (ROS 의존 없음)."""

from __future__ import annotations

from typing import Dict, List, Optional, Sequence, Tuple


class CrateSlotManager:
    """상자 슬롯 그리드 및 적재 상태 관리 (ROS 의존 없음, 단위 테스트 가능)."""

    def __init__(
        self,
        crate_center_base_m: Sequence[float] = (0.58, 0.0, 0.02),
        rows: int = 3,
        cols: int = 3,
        spacing_x_m: float = 0.090,
        spacing_y_m: float = 0.075,
        release_height_m: float = 0.055,
        exchange_threshold: int = 3,
    ) -> None:
        self.rows = max(1, int(rows))
        self.cols = max(1, int(cols))
        self.capacity = self.rows * self.cols
        self.exchange_threshold = max(1, min(int(exchange_threshold), self.capacity))
        cx, cy, cz = (float(v) for v in crate_center_base_m)

        # 가까운 열(X 작음) -> 먼 열(X 큼), 좌우 중앙 대칭 순으로 슬롯 생성
        self.slots: List[Tuple[float, float, float]] = []
        for r in range(self.rows):
            dx = (r - 0.5 * (self.rows - 1)) * float(spacing_x_m)
            for c in range(self.cols):
                dy = (c - 0.5 * (self.cols - 1)) * float(spacing_y_m)
                self.slots.append((cx + dx, cy + dy, cz + float(release_height_m)))

        self._occupied: List[bool] = [False] * self.capacity
        self._reserved: Optional[int] = None

    @property
    def count(self) -> int:
        return sum(1 for occ in self._occupied if occ)

    @property
    def is_full(self) -> bool:
        return self.count >= self.exchange_threshold

    @property
    def state(self) -> str:
        if self.count == 0:
            return 'EMPTY'
        if self.is_full:
            return 'FULL'
        return 'ACTIVE'

    def status_dict(self) -> Dict[str, object]:
        return {
            'state': self.state,
            'count': self.count,
            'threshold': self.exchange_threshold,
            'capacity': self.capacity,
            'reserved': self._reserved,
            'full': self.is_full,
        }

    def reserve_next(self) -> Tuple[bool, Dict[str, object]]:
        if self.is_full:
            return False, {**self.status_dict(), 'reason': 'CRATE_FULL'}
        if self._reserved is not None:
            idx = self._reserved
        else:
            idx = next((i for i, occ in enumerate(self._occupied) if not occ), None)
            if idx is None:
                return False, {**self.status_dict(), 'reason': 'NO_FREE_SLOT'}
            self._reserved = idx
        return True, {
            **self.status_dict(),
            'slot_index': idx,
            'xyz_base': [round(v, 4) for v in self.slots[idx]],
        }

    def commit(self) -> Tuple[bool, Dict[str, object]]:
        if self._reserved is None:
            return False, {**self.status_dict(), 'reason': 'NO_RESERVED_SLOT'}
        self._occupied[self._reserved] = True
        committed_idx = self._reserved
        self._reserved = None
        return True, {**self.status_dict(), 'committed_slot': committed_idx}

    def reset(self) -> Dict[str, object]:
        self._occupied = [False] * self.capacity
        self._reserved = None
        return self.status_dict()
