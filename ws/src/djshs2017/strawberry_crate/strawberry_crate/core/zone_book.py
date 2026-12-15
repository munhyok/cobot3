"""높이맵 구역 예약 장부 (설계 문서 7.1 #1·#2, 9.4) — v3 slot_manager의 높이맵판 판단 부분 (ROS 없음).

v3 ReserveSlot.srv 형식은 그대로, 의미만 바꾼다.
    slot_index = 구역 번호, slot_pose = (구역 중심 x, y, 구역 높이) in <r>/crate_seat
    yaw = 그리퍼 개방 방향 (open_axis 'x' → 0, 'y' → π/2): slot_pose의 x축이 손가락이 벌어지는 방향

ZoneBook (상자 하나)
    update_map   : 측정 노드가 낸 높이맵 저장. BASELINE에서 crate_id가 바뀌면 장부 초기화 (예약이 없을 때만)
    mark_stale   : 외부 적재 등 → 그 시각 이전 높이맵으로는 예약하지 않는다
    reserve      : 신선한 높이맵 + ZoneSelector(채움 비율이 가장 낮은 구역) → 구역 하나 예약 (토큰, 기간)
                   allow_blind=True면 높이맵을 쓸 수 없을 때 채우는 순서대로 돌아가며 예약 (측정 실패 대비)
    renew        : 기간 연장 (만료됐으면 RESERVATION_EXPIRED)
    commit       : OCCUPIED → loaded_count + 1 (상자 전체 개수만 센다. 구역별 개수는 세지 않는다 — 딸기가 굴러도
                   다음 측정의 채움 비율에 그대로 반영되므로), QUARANTINED → 그 구역 격리.
                   같은 토큰 반복은 수량을 다시 늘리지 않는다
    release      : 예약 삭제 (미사용 확인은 호출 쪽 책임, v3 규칙). unreachable=True면 그 구역을 "팔이 닿지 않음"으로
                   표시해 후보에서 뺀다 (strawberry_place가 경로 계획에 실패했을 때). 상자 교환(reset)이나
                   clear_unreachable(정차 위치가 바뀜)에서 풀린다
    기간 만료    : 자동으로 풀지 않는다. 계속 제외하고 COMMIT·RELEASE는 받는다 (v3: 만료 = 새 진입 차단)

높이맵이 신선하지 않으면 HEIGHTMAP_STALE (호출 쪽은 다시 재고 예약, 계속 안 되면 allow_blind)
    없음 / valid=false / uncertain / 마지막 COMMIT된 예약 시각 이전 / mark_stale 이전
    손목 카메라는 딸기를 들고 올 때마다 새로 재므로 "MiR 이동 후 무효", "30초 경과 무효" 규칙은 쓰지 않는다
    (map_max_age > 0으로 주면 나이 제한을 다시 켤 수 있다).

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
NOT_FOUND = "NOT_FOUND"  # MeasureCrate placement_result: 직전에 놓은 딸기가 상자에 없음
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
    map_max_age: float = 0.0  # 높이맵 나이 제한 (s). 0 = 제한 없음 (매번 새로 재므로 기본은 끔)

    def __post_init__(self) -> None:
        if not 0 < self.default_lease <= self.max_lease:
            raise ValueError(f"0 < default_lease ≤ max_lease 이어야 함: {self.default_lease}, {self.max_lease}")
        if self.map_max_age < 0:
            raise ValueError(f"map_max_age는 0 이상: {self.map_max_age}")


@dataclass(frozen=True)
class MapView:
    """CrateHeightMap에서 장부가 쓰는 부분. 높이는 구역 id 순서, 모르면 NaN."""

    stamp: float
    crate_id: str
    reason: str
    valid: bool
    uncertain: bool
    zone_height: tuple[float, ...]  # 구역 최고 높이
    zone_mean_height: tuple[float, ...]  # 구역 평균 높이 (채움 비율의 재료)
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
    fill_ratio: float = float("nan")  # 상자 채움 비율 (구역 채움 비율 평균, 높이맵 없으면 NaN)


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
    grasp_height: float = float("nan")  # 놓을 때 패드 중심 높이 (바닥 기준)
    blind: bool = False  # 측정 없이 고른 구역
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
        self._verified_request = ""
        self._token = token_factory or (lambda: uuid.uuid4().hex)
        self.yaw = 0.0 if self.grid.open_axis == "x" else math.pi / 2
        self.crate_id = ""
        self.map: MapView | None = None
        self.stale_before = -math.inf
        self.reservations: dict[str, Reservation] = {}
        self.committed: dict[str, tuple[str, int]] = {}  # token → (final_state, zone_id)
        self.quarantined: set[int] = set()
        self.blind_tokens: set[str] = set()
        self.unreachable: set[int] = set()  # 이 정차 위치에서 팔이 닿지 않는 구역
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
        self.blind_tokens.clear()
        self.unreachable.clear()
        self.loaded = self.damaged = 0
        self._bump()
        return True

    def update_map(self, view: MapView) -> None:
        if view.grid_hash and view.grid_hash != self.grid.grid_hash:
            self.warnings.append(f"{self.robot}: 높이맵 grid_hash {view.grid_hash} ≠ 격자 {self.grid.grid_hash} — 무시")
            return
        n = len(self.grid.zones)
        if len(view.zone_height) != n or len(view.zone_mean_height) != n:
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
        if self.p.map_max_age > 0 and age > self.p.map_max_age:
            return None, f"높이맵이 오래됨 ({age:.1f} s > {self.p.map_max_age:.1f} s)"
        if m.stamp <= self.stale_before:
            return None, "높이맵이 마지막 적재·외부 적재보다 이전"
        return m, ""

    def _heights(self, m: MapView) -> tuple[list[float], list[float]]:
        h, f = list(m.zone_height), list(m.zone_mean_height)
        for i, unk in enumerate(m.unknown):
            if unk:
                h[i] = f[i] = math.nan
        return h, f

    def _reserved_zones(self) -> set[int]:
        return {r.zone_id for r in self.reservations.values()}

    def _select(self, m: MapView):
        h, f = self._heights(m)
        return self.selector.select(h, f, reserved=self._reserved_zones(), quarantined=self._excluded()), h

    def _excluded(self) -> set[int]:
        """고르지 않는 구역: 격리 + 팔이 닿지 않음. 전부 가득 차거나 제외되면 CRATE_FULL."""
        return self.quarantined | self.unreachable

    def clear_unreachable(self) -> None:
        """정차 위치(팔 ↔ 상자 자세)가 바뀌면 부른다."""
        if self.unreachable:
            self.unreachable.clear()
            self._bump()

    def status(self) -> BookStatus:
        eligible, full, fill = 0, False, math.nan
        if self.map is not None and self.map.valid and self.map.crate_id == self.crate_id and self.crate_id:
            res, _ = self._select(self.map)
            eligible, full = len(res.candidates), res.status == FULL
            fill = self.selector.crate_fill(self._heights(self.map)[1])
        if full:
            state = FULL
        elif self.loaded == 0 and not self.reservations:
            state = EMPTY
        else:
            state = ACTIVE
        return BookStatus(self.crate_id, state, self.selector.capacity, self.loaded, self.damaged,
                          len(self.reservations), len(self.quarantined), eligible, len(self.grid.zones),
                          self.version, fill)

    def _reply(self, ok: bool, code: str = "", message: str = "", **kw: Any) -> BookReply:
        return BookReply(ok, code, message, status=self.status(), **kw)

    def reject(self, code: str, message: str = "") -> BookReply:
        """장부를 건드리지 않는 거절 응답 (노드가 요청 형식 오류를 돌려줄 때)."""
        return self._reply(False, code, message)

    def _resource(self, zone_id: int) -> str:
        return f"{self.robot}/{self.crate_id}/zone/{zone_id}"

    def _granted(self, r: Reservation, message: str = "") -> BookReply:
        x, y = self.grid.zones[r.zone_id].center
        blind = r.token in self.blind_tokens
        v = math.nan
        if self.map is not None and not blind:
            v = float(self.map.zone_height[r.zone_id])
        h = 0.0 if math.isnan(v) else max(v, 0.0)
        return self._reply(True, message=message, token=r.token, zone_id=r.zone_id, place_point=(x, y, h),
                           yaw=self.yaw, lease_remaining=max(r.expires - self.clock(), 0.0),
                           resource_id=self._resource(r.zone_id),
                           grasp_height=self.selector.params.grasp_height(v), blind=blind)

    def _lease(self, requested: float) -> float:
        if requested is None or requested <= 0 or math.isnan(requested):
            return self.p.default_lease
        return min(float(requested), self.p.max_lease)

    # ------------------------------------------------------------------ 동작
    def reserve(self, crate_id: str, task_id: str = "", requested_zone: int = -1, lease: float = 0.0,
                allow_blind: bool = False) -> BookReply:
        if crate_id != self.crate_id or not crate_id:
            if not self.crate_id:
                return self._reply(False, HEIGHTMAP_STALE, "T0(BASELINE) 높이맵 없음")
            return self._reply(False, CRATE_MISMATCH, f"상자 {crate_id!r} ≠ 지금 상자 {self.crate_id!r}")
        m, why = self.fresh_map()
        blind = False
        if m is None:
            if not allow_blind:
                return self._reply(False, HEIGHTMAP_STALE, why)
            res = self.selector.select_blind(self.loaded + len(self.reservations), self._reserved_zones(),
                                             self._excluded())
            blind, note = True, f"측정 없이 순서대로 ({why})"
        else:
            res, heights = self._select(m)
        if requested_zone >= 0:
            if requested_zone not in res.candidates:
                why = res.reasons.get(requested_zone, "없는 구역" if requested_zone >= len(self.grid.zones) else "후보 아님")
                return self._reply(False, ZONE_NOT_ELIGIBLE, f"구역 {requested_zone}: {why}")
            zone = requested_zone
        elif res.status == SELECTED:
            zone = int(res.zone_id)
        elif res.status == UNCERTAIN:
            return self._reply(False, HEIGHTMAP_UNCERTAIN, "고를 구역 없음, UNKNOWN·예약 중 구역 있음 → 다시 측정")
        else:
            return self._reply(False, CRATE_FULL, "모든 구역이 가득 참 → 상자 교환")
        now = self.clock()
        r = Reservation(self._token(), zone, task_id, now, now + self._lease(lease))
        self.reservations[r.token] = r
        if blind:
            self.blind_tokens.add(r.token)
        else:
            note = f"구역 {zone} 최고 높이 {1000 * heights[zone]:.1f} mm"
        self._bump()
        return self._granted(r, note)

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
        """actual_zone: 딸기가 실제 들어간 구역 (기록용. 구역별 개수는 세지 않으므로 장부 계산에는 쓰지 않는다)."""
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
            self.damaged += quality == "DAMAGED"
        else:
            self.quarantined.add(r.zone_id)
        self.committed[token] = (final_state, r.zone_id)
        self.stale_before = max(self.stale_before, r.created)  # 놓기 전에 찍힌 높이맵으로는 다시 예약하지 않는다
        self._bump()
        return self._reply(True, token=token, zone_id=r.zone_id, resource_id=self._resource(r.zone_id))

    def report_missing(self, count: int = 1) -> None:
        """적재 확인에서 딸기가 상자에 없다고 나온 경우(NOT_FOUND): 상자 전체 개수를 되돌린다."""
        self.loaded = max(self.loaded - int(count), 0)
        self._bump()

    def apply_verification(self, request_id: str, crate_id: str, placement_result: str) -> bool:
        """측정에 실려 온 '직전에 놓은 딸기 확인' 결과를 반영한다. NOT_FOUND면 적재 수를 하나 줄인다.

        같은 측정(request_id)이 다시 와도 한 번만 반영한다. 다른 상자의 결과는 무시한다. 돌려주는 값 = 줄였는가.
        """
        if placement_result != NOT_FOUND or crate_id != self.crate_id or not crate_id:
            return False
        if request_id and request_id == self._verified_request:
            return False
        self._verified_request = request_id
        self.report_missing(1)
        return True

    def release(self, token: str, unreachable: bool = False) -> BookReply:
        r = self.reservations.pop(token, None)
        if r is None:
            why = "이미 확정됨" if token in self.committed else "예약 없음"
            return self._reply(False, TOKEN_INVALID, why)
        if unreachable:
            self.unreachable.add(r.zone_id)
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
    unknown = set(cfg) - set(keys.values()) - {"request_cache_size", "status_rate_hz", "service_name", "robots"}
    if unknown:
        raise ValueError(f"zone_manager 설정에 모르는 키: {sorted(unknown)}")
    return BookParams(**{a: float(cfg[k]) for a, k in keys.items() if k in cfg})


def map_view(stamp: float, crate_id: str, reason: str, valid: bool, uncertain: bool,
             zone_height: Sequence[float], zone_mean_height: Sequence[float],
             zone_state: Sequence[int] = (), grid_hash: str = "") -> MapView:
    """메시지 필드 → MapView. zone_state 1 = UNKNOWN."""
    return MapView(float(stamp), crate_id, reason, bool(valid), bool(uncertain),
                   tuple(float(v) for v in zone_height), tuple(float(v) for v in zone_mean_height),
                   tuple(int(s) == 1 for s in zone_state), grid_hash)

