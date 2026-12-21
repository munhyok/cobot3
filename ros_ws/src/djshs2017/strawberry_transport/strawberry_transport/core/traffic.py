"""구간 예약: 두 로봇이 같은 구간·교차점에 동시에 들어가지 않게 한다 (flowchart LE5, traffic_manager.py · ReservePath.srv 자리).

규칙 (flowchart ⑧ ReservePath):
  - 한 번에 요청한 구간은 전부 얻거나 하나도 얻지 못한다 (일부만 잡고 통로를 막지 않는다).
  - 예약에는 기한(lease)이 있고, 쓰는 동안 갱신(RENEW)한다.
  - 기한이 지나도 로봇이 이미 들어가 있는 구간은 다른 로봇에 넘기지 않는다. 들어가기 전인 예약만 풀린다.
구간 id 와 교차점 id 를 같은 자원으로 다룬다 (도로 지도에서 둘의 id 는 겹치지 않는다).
"""

from __future__ import annotations

from dataclasses import dataclass, field

OK = ""
TRAFFIC_CONFLICT = "TRAFFIC_CONFLICT"
UNKNOWN_SEGMENT = "UNKNOWN_SEGMENT"
NOT_OWNER = "NOT_OWNER"


@dataclass
class Grant:
    success: bool
    error_code: str = OK
    robot_id: str = ""
    segment_ids: tuple = ()
    expires_at: float = 0.0
    conflicts: dict = field(default_factory=dict)  # 못 얻은 구간 → 지금 주인


@dataclass
class _Hold:
    robot_id: str
    expires_at: float
    entered: bool = False


class TrafficManager:
    def __init__(self, segment_ids, lease_s: float = 10.0):
        self._known = set(segment_ids)
        self.lease_s = float(lease_s)
        self._holds: dict = {}
        if self.lease_s <= 0:
            raise ValueError("lease_s 는 0 보다 커야 한다")

    @classmethod
    def for_graph(cls, graph, lease_s: float = 10.0) -> "TrafficManager":
        return cls(list(graph.nodes) + list(graph.edges), lease_s)

    def register(self, segment_ids):
        """예약할 수 있는 구간·교차점을 더한다 (지도에 정지점을 넣어 id 가 늘었을 때)."""
        self._known |= set(segment_ids)

    def _expire(self, now: float):
        for seg in [s for s, h in self._holds.items() if h.expires_at <= now and not h.entered]:
            del self._holds[seg]

    def owner(self, segment_id: str, now: float | None = None) -> str | None:
        if now is not None:
            self._expire(now)
        h = self._holds.get(segment_id)
        return h.robot_id if h else None

    def held_by(self, robot_id: str) -> set:
        return {s for s, h in self._holds.items() if h.robot_id == robot_id}

    def held_by_others(self, robot_id: str, now: float | None = None) -> set:
        if now is not None:
            self._expire(now)
        return {s for s, h in self._holds.items() if h.robot_id != robot_id}

    def stale(self, now: float) -> dict:
        """기한이 지났는데 로봇이 들어가 있어서 풀지 못한 구간 → 주인 (관리자가 봐야 하는 것)."""
        return {s: h.robot_id for s, h in self._holds.items() if h.expires_at <= now and h.entered}

    def reserve(self, robot_id: str, segment_ids, now: float, lease_s: float | None = None, entered: bool = False) -> Grant:
        """구간들을 한꺼번에 예약한다. 이미 내 것이면 기한만 늘린다. entered = 이미 그 위에 있다."""
        segs = tuple(dict.fromkeys(segment_ids))
        unknown = [s for s in segs if s not in self._known]
        if unknown:
            return Grant(False, UNKNOWN_SEGMENT, robot_id, conflicts={s: None for s in unknown})
        self._expire(now)
        conflicts = {s: self._holds[s].robot_id for s in segs if s in self._holds and self._holds[s].robot_id != robot_id}
        if conflicts:
            return Grant(False, TRAFFIC_CONFLICT, robot_id, conflicts=conflicts)
        exp = now + (self.lease_s if lease_s is None else float(lease_s))
        for s in segs:
            old = self._holds.get(s)
            self._holds[s] = _Hold(robot_id, exp, entered or bool(old and old.entered))
        return Grant(True, OK, robot_id, segs, exp)

    def enter(self, robot_id: str, segment_ids) -> bool:
        """로봇이 구간에 들어갔다고 알린다 (이 뒤로는 기한이 지나도 남에게 넘어가지 않는다)."""
        segs = list(segment_ids)
        if any(self.owner(s) != robot_id for s in segs):
            return False
        for s in segs:
            self._holds[s].entered = True
        return True

    def renew(self, robot_id: str, now: float, lease_s: float | None = None) -> Grant:
        """내가 가진 구간 전부의 기한을 늘린다."""
        self._expire(now)
        mine = tuple(sorted(self.held_by(robot_id)))
        if not mine:
            return Grant(False, NOT_OWNER, robot_id)
        exp = now + (self.lease_s if lease_s is None else float(lease_s))
        for s in mine:
            self._holds[s].expires_at = exp
        return Grant(True, OK, robot_id, mine, exp)

    def release(self, robot_id: str, segment_ids=None) -> tuple:
        """구간을 돌려준다 (None = 내 것 전부). 로봇이 그 구간을 벗어난 것을 확인한 뒤에 부른다."""
        segs = self.held_by(robot_id) if segment_ids is None else {s for s in segment_ids if self.owner(s) == robot_id}
        for s in segs:
            del self._holds[s]
        return tuple(sorted(segs))
