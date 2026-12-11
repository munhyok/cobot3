"""높이맵 구역 예약 장부 (설계 문서 7.1 #1·#2, 9.4) — v3 slot_manager의 높이맵판 판단 부분 (ROS 없음).

v3 ReserveSlot.srv 형식은 그대로, 의미만 바꾼다.
    slot_index = 구역 번호, slot_pose = (구역 중심 x, y, 구역 높이) in <r>/crate_seat
    yaw = 그리퍼 개방 방향 (open_axis 'x' → 0, 'y' → π/2): slot_pose의 x축이 손가락이 벌어지는 방향

ZoneBook (상자 하나)
    update_map   : 측정 노드가 낸 높이맵 저장. BASELINE에서 crate_id가 바뀌면 장부 초기화 (예약이 없을 때만)
    mark_stale   : MiR 이동·외부 적재 → 그 시각 이전 높이맵으로는 예약하지 않는다
    reserve      : 신선한 높이맵 + ZoneSelector → 구역 하나 예약 (토큰, 기간)
    renew        : 기간 연장 (만료됐으면 RESERVATION_EXPIRED)
    commit       : OCCUPIED → loaded_count + 1, 실제 들어간 구역의 zone_counts + 1 (actual_zone, −1이면 예약 구역),
                   QUARANTINED → 그 구역 격리 (개수는 세지 않음). 같은 토큰 반복은 수량을 다시 늘리지 않는다
    구역 개수 상한: max_per_zone > 0이면 zone_counts ≥ 상한인 구역은 예약 후보에서 뺀다 (I3: 누운 딸기 한 층은
                   높이 기준 34 mm를 거의 넘지 않아 높이만으로는 CRATE_FULL이 나오지 않음). 0 = 상한 없음
    release      : 예약 삭제 (미사용 확인은 호출 쪽 책임, v3 규칙)
    기간 만료    : 자동으로 풀지 않는다. 계속 제외하고 COMMIT·RELEASE는 받는다 (v3: 만료 = 새 진입 차단)

높이맵이 신선하지 않으면 HEIGHTMAP_STALE (호출 쪽은 T1 PRE_SELECT 후 다시 예약, 설계 6.2)
    없음 / valid=false / uncertain / max_age 초과 / 마지막 COMMIT된 예약 시각 이전 / MiR 이동·외부 적재 이전

RequestCache: request_id 멱등 처리 (같은 id·같은 내용 → 저장된 응답, 다른 내용 → REQUEST_ID_CONFLICT)
"""

from __future__ import annotations

import math
import uuid
from collections import OrderedDict
from dataclasses import dataclass
from typing import Any, Callable, Hashable, Sequence

from .error_codes import HEIGHTMAP_UNCERTAIN
from .types import ZoneGrid
from .zone_selector import FULL, SELECTED, UNCERTAIN, ZoneSelector

# 신규 제안 오류 코드 ⚠ 팀 합의 필요 (설계 7.1 #5)
CRATE_MISMATCH = "CRATE_MISMATCH"
HEIGHTMAP_STALE = "HEIGHTMAP_STALE"
CRATE_FULL = "CRATE_FULL"
ZONE_NOT_ELIGIBLE = "ZONE_NOT_ELIGIBLE"
TOKEN_INVALID = "TOKEN_INVALID"
RESERVATION_EXPIRED = "RESERVATION_EXPIRED"
REQUEST_ID_CONFLICT = "REQUEST_ID_CONFLICT"

OCCUPIED = "OCCUPIED"
QUARANTINED = "QUARANTINED"
FINAL_STATES = (OCCUPIED, QUARANTINED)
QUALITIES = ("OK", "DAMAGED", "UNKNOWN", "")

# 상자 상태 (CrateStatus.status)
EMPTY = "EMPTY"
ACTIVE = "ACTIVE"

BASELINE = "BASELINE"


@dataclass(frozen=True)
class BookParams:
    default_lease: float = 30.0
    max_lease: float = 120.0
    map_max_age: float = 30.0  # crate_measurement.yaml max_age와 같은 값
    max_per_zone: int = 0  # 구역당 COMMIT OCCUPIED 딸기 상한. 0 = 상한 없음 (높이 기준만)

    def __post_init__(self) -> None:
        if self.max_per_zone < 0:
            raise ValueError(f"max_per_zone은 0 이상: {self.max_per_zone}")
        if not 0 < self.default_lease <= self.max_lease:
            raise ValueError(f"0 < default_lease ≤ max_lease 이어야 함: {self.default_lease}, {self.max_lease}")
        if not self.map_max_age > 0:
            raise ValueError(f"map_max_age는 양수: {self.map_max_age}")


@dataclass(frozen=True)
class MapView:
    """CrateHeightMap에서 장부가 쓰는 부분. 높이는 구역 id 순서, 모르면 NaN."""

    stamp: float
    crate_id: str
    reason: str
    valid: bool
    uncertain: bool
    zone_height: tuple[float, ...]
    collision_height: tuple[float, ...]
    unknown: tuple[bool, ...] = ()
    grid_hash: str = ""


@dataclass
class Reservation:
    token: str
    zone_id: int
    task_id: str
    created: float
    expires: float


@dataclass(frozen=True)
class BookStatus:
    crate_id: str
    status: str
    capacity: int
    loaded_count: int
    damaged_count: int
    reserved_count: int
    quarantined_count: int
    eligible_zones: int
    zone_count: int
    version: int


@dataclass(frozen=True)
class BookReply:
    success: bool
    error_code: str = ""
    message: str = ""
    token: str = ""
    zone_id: int = -1
    place_point: tuple[float, float, float] | None = None
    yaw: float = 0.0
    lease_remaining: float = 0.0
    resource_id: str = ""
    status: BookStatus | None = None


class ZoneBook:
    """상자 하나(로봇 하나)의 구역 예약 장부. 시각은 clock() 초 (높이맵 stamp와 같은 시계)."""

    def __init__(self, robot: str, selector: ZoneSelector, clock: Callable[[], float],
                 params: BookParams | None = None, token_factory: Callable[[], str] | None = None) -> None:
        self.robot = robot
        self.selector = selector
        self.grid: ZoneGrid = selector.grid
        self.clock = clock
        self.p = params or BookParams()
        self._token = token_factory or (lambda: uuid.uuid4().hex)
        self.yaw = 0.0 if self.grid.open_axis == "x" else math.pi / 2
        self.crate_id = ""
        self.map: MapView | None = None
        self.stale_before = -math.inf
        self.reservations: dict[str, Reservation] = {}
        self.committed: dict[str, tuple[str, int]] = {}  # token → (final_state, zone_id)
        self.quarantined: set[int] = set()
        self.zone_counts: list[int] = [0] * len(self.grid.zones)  # 구역별 COMMIT OCCUPIED 딸기 수
        self.loaded = 0
        self.damaged = 0
        self.version = 0
        self.warnings: list[str] = []

    # ------------------------------------------------------------------ 상태
    def _bump(self) -> None:
        self.version += 1

    def reset(self, crate_id: str) -> bool:
        """새 상자. 예약이 남아 있으면 초기화하지 않는다 (False)."""
        if self.reservations:
            self.warnings.append(f"{self.robot}: 예약 {len(self.reservations)}개가 남아 있어 상자 {crate_id!r}로 "
                                 f"초기화하지 않음 (COMMIT·RELEASE 먼저)")
            return False
        self.crate_id = crate_id
        self.map = None if (self.map is None or self.map.crate_id != crate_id) else self.map
        self.stale_before = -math.inf
        self.committed.clear()
        self.quarantined.clear()
        self.zone_counts = [0] * len(self.grid.zones)
        self.loaded = self.damaged = 0
        self._bump()
        return True

    def update_map(self, view: MapView) -> None:
        if view.grid_hash and view.grid_hash != self.grid.grid_hash:
            self.warnings.append(f"{self.robot}: 높이맵 grid_hash {view.grid_hash} ≠ 격자 {self.grid.grid_hash} — 무시")
            return
        n = len(self.grid.zones)
        if len(view.zone_height) != n or len(view.collision_height) != n:
            self.warnings.append(f"{self.robot}: 높이맵 구역 수 {len(view.zone_height)} ≠ {n} — 무시")
            return
        if view.reason == BASELINE and view.valid and view.crate_id != self.crate_id:
            if not self.reset(view.crate_id):
                return
        self.map = view
        self._bump()

    def mark_stale(self, t: float | None = None) -> None:
        self.stale_before = max(self.stale_before, self.clock() if t is None else t)
        self._bump()

    def fresh_map(self) -> tuple[MapView | None, str]:
        m = self.map
        if not self.crate_id:
            return None, "T0(BASELINE) 높이맵 없음"
        if m is None or m.crate_id != self.crate_id:
            return None, "이 상자의 높이맵 없음"
        if not m.valid or m.uncertain:
            return None, "최신 높이맵이 무효 또는 불확실"
        age = self.clock() - m.stamp
        if age > self.p.map_max_age:
            return None, f"높이맵이 오래됨 ({age:.1f} s > {self.p.map_max_age:.1f} s)"
        if m.stamp <= self.stale_before:
            return None, "높이맵이 마지막 적재·MiR 이동·외부 적재보다 이전"
        return m, ""

    def _heights(self, m: MapView) -> tuple[list[float], list[float]]:
        h, c = list(m.zone_height), list(m.collision_height)
        for i, unk in enumerate(m.unknown):
            if unk:
                h[i] = c[i] = math.nan
        return h, c

    def _select(self, m: MapView):
        h, c = self._heights(m)
        reserved = {r.zone_id for r in self.reservations.values()}
        return self.selector.select(h, c, reserved=reserved, quarantined=self.quarantined, capped=self.capped()), h

    def capped(self) -> set[int]:
        """딸기 개수 상한에 닿은 구역."""
        m = self.p.max_per_zone
        return {i for i, k in enumerate(self.zone_counts) if k >= m} if m > 0 else set()

    def status(self) -> BookStatus:
        eligible, full = 0, False
        if self.map is not None and self.map.valid and self.map.crate_id == self.crate_id and self.crate_id:
            res, _ = self._select(self.map)
            eligible, full = len(res.candidates), res.status == FULL
        if full:
            state = FULL
        elif self.loaded == 0 and not self.reservations:
            state = EMPTY
        else:
            state = ACTIVE
        n = len(self.grid.zones)
        cap = n * self.p.max_per_zone if self.p.max_per_zone > 0 else n  # 상한이 있으면 딸기 개수 상한
        return BookStatus(self.crate_id, state, cap, self.loaded, self.damaged, len(self.reservations),
                          len(self.quarantined), eligible, n, self.version)

    def _reply(self, ok: bool, code: str = "", message: str = "", **kw: Any) -> BookReply:
        return BookReply(ok, code, message, status=self.status(), **kw)

    def _resource(self, zone_id: int) -> str:
        return f"{self.robot}/{self.crate_id}/zone/{zone_id}"

    def _granted(self, r: Reservation, message: str = "") -> BookReply:
        x, y = self.grid.zones[r.zone_id].center
        h = 0.0
        if self.map is not None:
            v = self.map.zone_height[r.zone_id]
            h = 0.0 if math.isnan(v) else max(float(v), 0.0)
        return self._reply(True, message=message, token=r.token, zone_id=r.zone_id, place_point=(x, y, h),
                           yaw=self.yaw, lease_remaining=max(r.expires - self.clock(), 0.0),
                           resource_id=self._resource(r.zone_id))

    def _lease(self, requested: float) -> float:
        if requested is None or requested <= 0 or math.isnan(requested):
            return self.p.default_lease
        return min(float(requested), self.p.max_lease)

    # ------------------------------------------------------------------ 동작
    def reserve(self, crate_id: str, task_id: str = "", requested_zone: int = -1, lease: float = 0.0) -> BookReply:
        if crate_id != self.crate_id or not crate_id:
            if not self.crate_id:
                return self._reply(False, HEIGHTMAP_STALE, "T0(BASELINE) 높이맵 없음")
            return self._reply(False, CRATE_MISMATCH, f"상자 {crate_id!r} ≠ 지금 상자 {self.crate_id!r}")
        m, why = self.fresh_map()
        if m is None:
            return self._reply(False, HEIGHTMAP_STALE, why)
        res, heights = self._select(m)
        if requested_zone >= 0:
            if requested_zone not in res.candidates:
                why = res.reasons.get(requested_zone, "없는 구역" if requested_zone >= len(self.grid.zones) else "후보 아님")
                return self._reply(False, ZONE_NOT_ELIGIBLE, f"구역 {requested_zone}: {why}")
            zone = requested_zone
        elif res.status == SELECTED:
            zone = int(res.zone_id)
        elif res.status == UNCERTAIN:
            return self._reply(False, HEIGHTMAP_UNCERTAIN, "고를 구역 없음, UNKNOWN·예약 중 구역 있음 → T1 재측정")
        else:
            return self._reply(False, CRATE_FULL, "고를 구역 없음 → 상자 교환")
        now = self.clock()
        r = Reservation(self._token(), zone, task_id, now, now + self._lease(lease))
        self.reservations[r.token] = r
        self._bump()
        return self._granted(r, f"구역 {zone} 높이 {1000 * heights[zone]:.1f} mm")

    def renew(self, token: str, lease: float = 0.0) -> BookReply:
        r = self.reservations.get(token)
        if r is None:
            return self._reply(False, TOKEN_INVALID, "예약 없음 (확정·해제됐거나 다른 상자)")
        now = self.clock()
        if now > r.expires:
            return self._reply(False, RESERVATION_EXPIRED, f"{now - r.expires:.1f} s 전에 만료")
        r.expires = now + self._lease(lease)
        self._bump()
        return self._granted(r)

    def commit(self, token: str, final_state: str, quality: str = "", actual_zone: int = -1) -> BookReply:
        """actual_zone: 딸기가 실제 들어간 구역 (ROLLED면 POST_PLACE detected_zone_index). −1 = 예약 구역."""
        if actual_zone >= len(self.grid.zones) or actual_zone < -1:
            return self._reply(False, ZONE_NOT_ELIGIBLE, f"없는 구역: {actual_zone}")
        if final_state not in FINAL_STATES:
            return self._reply(False, TOKEN_INVALID, f"final_slot_state는 {FINAL_STATES} 중 하나: {final_state!r}")
        if quality not in QUALITIES:
            return self._reply(False, TOKEN_INVALID, f"quality_status는 {QUALITIES[:3]} 중 하나: {quality!r}")
        if token in self.committed:  # 반복 확정: 수량을 다시 늘리지 않는다
            state, zone = self.committed[token]
            if state != final_state:
                return self._reply(False, TOKEN_INVALID, f"이미 {state}로 확정됨")
            return self._reply(True, message="이미 확정됨", token=token, zone_id=zone,
                               resource_id=self._resource(zone))
        r = self.reservations.pop(token, None)
        if r is None:
            return self._reply(False, TOKEN_INVALID, "예약 없음")
        if final_state == OCCUPIED:
            self.loaded += 1
            self.zone_counts[r.zone_id if actual_zone < 0 else actual_zone] += 1
            self.damaged += quality == "DAMAGED"
        else:
            self.quarantined.add(r.zone_id)
        self.committed[token] = (final_state, r.zone_id)
        self.stale_before = max(self.stale_before, r.created)  # 놓기 전에 찍힌 높이맵으로는 다시 예약하지 않는다
        self._bump()
        return self._reply(True, token=token, zone_id=r.zone_id, resource_id=self._resource(r.zone_id))

    def release(self, token: str) -> BookReply:
        r = self.reservations.pop(token, None)
        if r is None:
            why = "이미 확정됨" if token in self.committed else "예약 없음"
            return self._reply(False, TOKEN_INVALID, why)
        self._bump()
        return self._reply(True, token=token, zone_id=r.zone_id, resource_id=self._resource(r.zone_id))

    def expired(self) -> list[Reservation]:
        now = self.clock()
        return [r for r in self.reservations.values() if now > r.expires]


class RequestCache:
    """request_id 멱등 처리. 빈 request_id는 저장하지 않는다."""

    def __init__(self, size: int = 256) -> None:
        self.size = size
        self._d: OrderedDict[str, tuple[Hashable, Any]] = OrderedDict()

    def lookup(self, request_id: str, body: Hashable) -> tuple[bool, Any]:
        """(찾음, 저장된 응답 또는 None). 같은 id에 다른 내용이면 ValueError."""
        if not request_id or request_id not in self._d:
            return False, None
        saved_body, reply = self._d[request_id]
        if saved_body != body:
            raise ValueError(f"request_id {request_id!r}가 다른 내용으로 다시 옴")
        self._d.move_to_end(request_id)
        return True, reply

    def store(self, request_id: str, body: Hashable, reply: Any) -> None:
        if not request_id:
            return
        self._d[request_id] = (body, reply)
        self._d.move_to_end(request_id)
        while len(self._d) > self.size:
            self._d.popitem(last=False)


def book_params_from_config(cfg: dict[str, Any] | None) -> BookParams:
    cfg = cfg or {}
    keys = {"default_lease": "default_lease_sec", "max_lease": "max_lease_sec", "map_max_age": "map_max_age_sec"}
    unknown = set(cfg) - set(keys.values()) - {"request_cache_size", "status_rate_hz", "service_name", "robots",
                                                "max_berries_per_zone"}
    if unknown:
        raise ValueError(f"zone_manager 설정에 모르는 키: {sorted(unknown)}")
    return BookParams(max_per_zone=int(cfg.get("max_berries_per_zone", 0)),
                      **{a: float(cfg[k]) for a, k in keys.items() if k in cfg})


def map_view(stamp: float, crate_id: str, reason: str, valid: bool, uncertain: bool,
             zone_height: Sequence[float], collision_height: Sequence[float],
             zone_state: Sequence[int] = (), grid_hash: str = "") -> MapView:
    """메시지 필드 → MapView. zone_state 1 = UNKNOWN."""
    return MapView(float(stamp), crate_id, reason, bool(valid), bool(uncertain),
                   tuple(float(v) for v in zone_height), tuple(float(v) for v in collision_height),
                   tuple(int(s) == 1 for s in zone_state), grid_hash)

