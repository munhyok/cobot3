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


class DualCrateSlotManager:
    """전방(front, +X) / 후방(back, -X) 2대 적재 로봇 상자 슬롯 교대 관리 로직."""

    LOADER_ORDER: Tuple[str, str] = ('front', 'back')

    def __init__(
        self,
        front_center_base_m: Sequence[float] = (0.94, 0.0, 0.06),
        back_center_base_m: Sequence[float] = (-0.94, 0.0, 0.06),
        rows: int = 3,
        cols: int = 3,
        spacing_x_m: float = 0.075,
        spacing_y_m: float = 0.075,
        release_height_m: float = 0.060,
        exchange_threshold: int = 3,
    ) -> None:
        self.managers: Dict[str, CrateSlotManager] = {
            'front': CrateSlotManager(
                crate_center_base_m=front_center_base_m,
                rows=rows, cols=cols, spacing_x_m=spacing_x_m, spacing_y_m=spacing_y_m,
                release_height_m=release_height_m, exchange_threshold=exchange_threshold,
            ),
            'back': CrateSlotManager(
                crate_center_base_m=back_center_base_m,
                rows=rows, cols=cols, spacing_x_m=spacing_x_m, spacing_y_m=spacing_y_m,
                release_height_m=release_height_m, exchange_threshold=exchange_threshold,
            ),
        }
        self.exchanging: Dict[str, bool] = {'front': False, 'back': False}
        self.active_loader: str = 'front'
        self._reserved_loader: Optional[str] = None

    def _is_available(self, loader_id: str) -> bool:
        return (not self.exchanging[loader_id]) and (not self.managers[loader_id].is_full)

    def loader_status(self, loader_id: str) -> Dict[str, object]:
        st = self.managers[loader_id].status_dict()
        st['loader_id'] = loader_id
        st['exchanging'] = self.exchanging[loader_id]
        if self.exchanging[loader_id]:
            st['state'] = 'EXCHANGING'
        return st

    def status_dict(self) -> Dict[str, object]:
        return {
            'active_loader': self.active_loader,
            'front': self.loader_status('front'),
            'back': self.loader_status('back'),
            'all_busy': not any(self._is_available(lid) for lid in self.LOADER_ORDER),
        }

    def mark_exchanging(self, loader_id: str, flag: bool = True) -> Dict[str, object]:
        lid = 'back' if loader_id == 'back' else 'front'
        self.exchanging[lid] = bool(flag)
        if flag and self._reserved_loader == lid:
            self._reserved_loader = None
            self.managers[lid]._reserved = None
        return self.loader_status(lid)

    def reserve_next(self) -> Tuple[bool, Dict[str, object]]:
        # 이미 예약된 슬롯이 있고 해당 로더가 여전히 유효하면 그대로 반환
        if self._reserved_loader is not None and self._is_available(self._reserved_loader):
            lid = self._reserved_loader
            ok, payload = self.managers[lid].reserve_next()
            if ok:
                payload['loader_id'] = lid
                payload['loaders'] = self.status_dict()
                return True, payload

        # 현재 active_loader 우선, 불가하면 반대쪽 로더로 무정지 즉시 전환
        order = (self.active_loader, 'back' if self.active_loader == 'front' else 'front')
        for lid in order:
            if not self._is_available(lid):
                continue
            ok, payload = self.managers[lid].reserve_next()
            if ok:
                self.active_loader = lid
                self._reserved_loader = lid
                payload['loader_id'] = lid
                payload['loaders'] = self.status_dict()
                return True, payload

        return False, {
            'full': True,
            'reason': 'ALL_LOADERS_BUSY',
            'active_loader': self.active_loader,
            'loaders': self.status_dict(),
        }

    def commit(self) -> Tuple[bool, Dict[str, object]]:
        lid = self._reserved_loader or self.active_loader
        ok, payload = self.managers[lid].commit()
        if not ok:
            payload['loader_id'] = lid
            return False, payload
        self._reserved_loader = None
        just_filled = self.managers[lid].is_full
        if just_filled:
            other = 'back' if lid == 'front' else 'front'
            if self._is_available(other):
                self.active_loader = other
        payload['loader_id'] = lid
        payload['loader_just_filled'] = just_filled
        payload['next_active_loader'] = self.active_loader
        payload['loaders'] = self.status_dict()
        return True, payload

    def reset(self, loader_id: Optional[str] = None) -> Dict[str, object]:
        targets = self.LOADER_ORDER if loader_id is None else (('back' if loader_id == 'back' else 'front'),)
        for lid in targets:
            self.managers[lid].reset()
            self.exchanging[lid] = False
            if self._reserved_loader == lid:
                self._reserved_loader = None
        return self.status_dict()
