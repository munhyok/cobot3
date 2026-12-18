"""측정 흐름 (설계 문서 5.1, 5.2, 5.4, 6.1) — 측정 노드의 판단 부분. 2026-12-12: 손목 카메라 방식.

ROS 없이 돌도록 프레임·시계·로봇 상태를 함수로 받는다. 노드는 토픽·서비스를 이 함수들에 연결만 한다.

카메라가 팔 손목(D455)에 있으므로 팔이 딸기를 든 채 촬영 자세에 멈춘 뒤에 잰다.
    - 프레임마다 그 순간의 카메라 자세(Frame.t_seat_cam = crate_seat ← 카메라, 팔 관절각 FK로 계산)를 함께 받는다.
      없으면 설정의 공칭 촬영 자세를 쓴다. 한 묶음 안에서 자세가 달라지면(팔이 움직임) CAMERA_INVALID
    - Frame.self_mask(그리퍼·쥔 딸기 픽셀)는 높이맵에서 뺀다
    - "1회 촬영" = 계속 들어오는 영상에서 팔이 멈춰 있는 동안의 5프레임 묶음을 골라 쓰는 것

    CrateMeasurementSession.measure(reason, target_zone)
        1. 사전 조건 대기 (timeout_sec): 팔이 촬영 자세에 정지, MiR 정지, 상자 잠금
           → 시간 초과 시 ARM_CLEARANCE_FAILED / MOTION_LOCKED
        2. 5프레임 묶음마다: 시간 중앙값 → 3×3 중앙값 → 역투영 → 품질 점검 → 마스크 → 구역 높이
           품질: 묶음에 프레임 3장 이상, 프레임 나이 ≤ max_frame_age, 상자 입구 안 유효 깊이 ≥ min_valid_ratio
           → 아니면 CAMERA_INVALID
        3. 안정화: 연속 두 묶음의 구역 높이 차가 모든 구역에서 stable_delta(3 mm) 미만이면 안정.
           stable_window(1 s) 안에 안정되지 않으면 마지막 묶음으로 판정, uncertain + HEIGHTMAP_UNCERTAIN.
           그리퍼·쥔 딸기가 상자를 너무 많이 가린 묶음은 쓰지 않고, 끝까지 그러면 ARM_CLEARANCE_FAILED
        4. 종류별 처리
           BASELINE (T0)  : 빈 상자 점검(floor_plane) + 구역 편향 b_z → READY. 실패 시 CRATE_POSE_INVALID / CAMERA_INVALID
                            (촬영 자세에서 본 바닥 평면을 기준으로 삼으므로 카메라 장착 오차가 여기서 상쇄된다)
           PRE_SELECT (T1): 딸기를 들고 왔을 때. 항상 새로 잰다. target_zone(직전에 놓은 구역)을 주면
                            직전 측정과 비교해 그 딸기의 적재 확인(PlacementVerifier)도 함께 한다
           POST_PLACE (T2): 놓은 직후 확인만 따로 할 때 (상자 교환 전 마지막 딸기 등). target_zone 필수
        성공한 측정은 저장해 다음 비교 기준으로 쓴다. 상자 교환은 T0까지 지운다.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np

from .camera_model import CameraModel
from .crate_segmenter import CrateSegmenter
from .depth_filter import spatial_median3, temporal_median
from .error_codes import (
    ARM_CLEARANCE_FAILED,
    CAMERA_INVALID,
    CRATE_POSE_INVALID,
    HEIGHTMAP_UNCERTAIN,
    MOTION_LOCKED,
)
from .floor_plane import FloorCheckParams, FloorPlane, FloorPlaneError, check_empty_crate, fit_floor_plane
from .height_map import HeightMap, HeightMapper
from .placement_verifier import UNCERTAIN, Observation, PlacementVerifier, VerifyResult
from .types import ZoneGrid

BASELINE = "BASELINE"
PRE_SELECT = "PRE_SELECT"
POST_PLACE = "POST_PLACE"
REASONS = (BASELINE, PRE_SELECT, POST_PLACE)  # MeasureCrate.srv 0, 1, 2


@dataclass(frozen=True)
class MeasureParams:
    """설계 5.2, 8.7 제안값."""

    timeout_sec: float = 3.0  # 사전 조건 대기
    poll_period: float = 0.05
    group_frames: int = 5
    min_valid_frames: int = 3
    stable_delta: float = 0.003
    stable_window: float = 1.0
    max_frame_age: float = 0.5
    min_valid_ratio: float = 0.5  # 상자 입구 안 유효 깊이 비율
    pose_tol_m: float = 0.002  # 한 묶음 안 카메라 위치 차이 허용 (넘으면 팔이 움직인 것)
    pose_tol_deg: float = 0.5  # 한 묶음 안 카메라 방향 차이 허용

    def __post_init__(self) -> None:
        if self.group_frames < self.min_valid_frames or self.min_valid_frames < 1:
            raise ValueError("1 ≤ min_valid_frames ≤ group_frames")
        for name in ("timeout_sec", "poll_period", "stable_delta", "stable_window", "max_frame_age", "pose_tol_m",
                     "pose_tol_deg"):
            if not getattr(self, name) > 0:
                raise ValueError(f"{name}는 양수: {getattr(self, name)}")
        if not 0 < self.min_valid_ratio <= 1:
            raise ValueError("min_valid_ratio는 (0, 1]")


@dataclass(frozen=True)
class Frame:
    """카메라 한 프레임. depth: (H, W) m (정렬된 깊이, NaN·0 = 실패). rgb: (H, W, 3). Isaac이면 semantic/instance.

    t_seat_cam: 이 프레임을 찍은 순간의 카메라 자세 (4×4, crate_seat ← 카메라 광학 프레임). None이면 공칭 촬영 자세
    self_mask: (H, W) 그리퍼·쥔 딸기 픽셀 (True = 높이맵에서 뺌). None이면 높이 기준으로만 뺀다
    """

    stamp: float
    depth: np.ndarray
    rgb: np.ndarray | None = None
    semantic: np.ndarray | None = None
    instance: np.ndarray | None = None
    t_seat_cam: np.ndarray | None = None
    self_mask: np.ndarray | None = None


@dataclass(frozen=True)
class RobotState:
    """mir_stopped·crate_locked: RobotStatus·ConveyorStatus. arm_stopped: 팔이 촬영 자세에 멈춰 있음."""

    mir_stopped: bool
    crate_locked: bool
    arm_stopped: bool = True


@dataclass(frozen=True)
class MeasureResult:
    """MeasureCrate.srv 응답 + CrateHeightMap.msg 내용. success = 측정 자체의 성공 여부."""

    success: bool
    reason: str
    error_code: str = ""
    message: str = ""
    stamp: float = float("nan")
    request_id: str = ""
    crate_id: str = ""
    zone_height: np.ndarray | None = None
    zone_valid_ratio: np.ndarray | None = None
    zone_state: np.ndarray | None = None  # 0 = VALID, 1 = UNKNOWN
    zone_mean_height: np.ndarray | None = None  # 구역 평균 높이 (zone_selector 채움 비율의 재료)
    berry_instance_count: int = 0
    mask_source: str = ""
    valid: bool = False
    uncertain: bool = False
    reused: bool = False
    placement_result: str = ""
    detected_zone_index: int = -1
    rise_volume: float = float("nan")  # 적재 확인: 직전 측정보다 늘어난 부피 (m³)
    verify: VerifyResult | None = None


def observation_of(hm: HeightMap) -> Observation:
    """적재 확인에 쓰는 측정. 그림자 채우기로 채운 칸은 촬영 자세에 따라 달라지므로 실제로 잰 칸만 남긴다."""
    return Observation(hm.zone_height, np.where(hm.measured, hm.grid, np.nan), hm.origin, hm.bin_size)


@dataclass
class _Group:
    hm: HeightMap
    obs: Observation
    n_instances: int
    stamp: float
    plane: FloorPlane | None = None
    points: np.ndarray | None = None
    mask: np.ndarray | None = None
    self_mask: np.ndarray | None = None


@dataclass
class _Stored:
    result: MeasureResult
    obs: Observation
    stamp: float
    invalid: bool = False
    why: str = ""


class _Fail(Exception):
    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code


@dataclass
class _Baseline:
    plane: FloorPlane
    bias: np.ndarray
    stamp: float


@dataclass
class CrateMeasurementSession:
    """로봇 한 대의 상자 측정 상태 (T0 기준 + 최신 높이맵). camera = 공칭 촬영 자세의 카메라."""

    camera: CameraModel
    grid: ZoneGrid
    segmenter: CrateSegmenter
    clock: Callable[[], float]
    sleep: Callable[[float], None]
    get_frame: Callable[[], Frame | None]
    get_state: Callable[[], RobotState]
    params: MeasureParams = field(default_factory=MeasureParams)
    mapper: HeightMapper | None = None
    verifier: PlacementVerifier | None = None
    floor_params: FloorCheckParams = field(default_factory=FloorCheckParams)

    def __post_init__(self) -> None:
        self.mapper = self.mapper or HeightMapper(self.grid)
        self.verifier = self.verifier or PlacementVerifier(self.grid)
        self.baseline: _Baseline | None = None
        self.latest: _Stored | None = None
        self._cam = self.camera  # 가장 최근 묶음을 찍은 카메라 (자세 포함)

    # ------------------------------------------------------------------ 상태
    @property
    def ready(self) -> bool:
        return self.baseline is not None

    def latest_valid(self) -> bool:
        s = self.latest
        return s is not None and not s.invalid and not s.result.uncertain

    def notify_mir_moved(self) -> None:
        self._invalidate("MiR 이동")

    def notify_placement(self) -> None:
        """이 세션의 POST_PLACE가 아닌 다른 적재 (다른 팔, 사람)."""
        self._invalidate("다른 적재")

    def notify_crate_exchanged(self) -> None:
        self.baseline = None
        self.latest = None

    def _invalidate(self, why: str) -> None:
        if self.latest is not None:
            self.latest.invalid, self.latest.why = True, why

    # ------------------------------------------------------------------ 측정 단계
    def _wait_preconditions(self, timeout: float) -> None:
        deadline = self.clock() + timeout
        while True:
            s = self.get_state()
            arm_ok, motion_ok = s.arm_stopped, s.mir_stopped and s.crate_locked
            if arm_ok and motion_ok:
                return
            if self.clock() >= deadline:
                if not arm_ok:
                    raise _Fail(ARM_CLEARANCE_FAILED, f"{timeout:.1f} s 안에 팔이 촬영 자세에 멈추지 않음")
                raise _Fail(MOTION_LOCKED, f"{timeout:.1f} s 안에 MiR 정지·상자 잠금이 확인되지 않음")
            self.sleep(self.params.poll_period)

    def _camera_for(self, frames: list[Frame]) -> CameraModel:
        """묶음을 찍은 카메라. 프레임에 자세가 있으면 그 자세(묶음 안에서 같아야 함), 없으면 공칭 촬영 자세."""
        poses = [np.asarray(f.t_seat_cam, dtype=np.float64) for f in frames if f.t_seat_cam is not None]
        if not poses:
            cam = self.camera
        else:
            if len(poses) != len(frames):
                raise _Fail(CAMERA_INVALID, "카메라 자세가 없는 프레임이 섞여 있음")
            ref = poses[-1]
            p = self.params
            for t in poses[:-1]:
                dpos = float(np.linalg.norm(t[:3, 3] - ref[:3, 3]))
                c = (np.trace(t[:3, :3].T @ ref[:3, :3]) - 1.0) / 2.0
                dang = float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))
                if dpos > p.pose_tol_m or dang > p.pose_tol_deg:
                    raise _Fail(CAMERA_INVALID, f"촬영 중 카메라가 움직임 ({dpos * 1000:.1f} mm, {dang:.2f}°)")
            cam = self._cam if np.array_equal(self._cam.t_seat_cam, ref) else self.camera.with_pose(ref)
        if cam is not self._cam:
            self.segmenter.set_camera(cam)
            self._cam = cam
        return cam

    def _capture(self, plane: FloorPlane | None) -> _Group:
        """5프레임 묶음 하나 → 구역 높이. plane이 None이면(T0) 묶음마다 바닥 평면을 맞춘다."""
        p = self.params
        frames = [f for f in (self.get_frame() for _ in range(p.group_frames)) if f is not None]
        now = self.clock()
        fresh = [f for f in frames if now - f.stamp <= p.max_frame_age]
        if len(fresh) < p.min_valid_frames:
            raise _Fail(CAMERA_INVALID, f"최신 프레임 {len(fresh)}장 < {p.min_valid_frames} (끊김 또는 지연)")
        cam = self._camera_for(fresh)
        depth = spatial_median3(temporal_median([f.depth for f in fresh], p.min_valid_frames))
        ratio = float(np.isfinite(depth[self.segmenter.opening]).mean())
        if ratio < p.min_valid_ratio:
            raise _Fail(CAMERA_INVALID, f"상자 입구 안 유효 깊이 {ratio:.0%} < {p.min_valid_ratio:.0%}")
        points = cam.backproject(depth)
        last = fresh[-1]
        seg = self.segmenter.segment(rgb=last.rgb, semantic=last.semantic, instance=last.instance)
        if plane is None:
            try:
                plane = fit_floor_plane(points, self.grid.crate, self.floor_params)
            except FloorPlaneError as e:
                raise _Fail(e.code, str(e)) from e
        bias = None if self.baseline is None else self.baseline.bias
        hm = self.mapper.compute(points, plane, cam.position, seg.mask, bias, last.self_mask)
        return _Group(hm, self._obs(hm), seg.n_instances, last.stamp, plane, points, seg.mask, last.self_mask)

    @staticmethod
    def _obs(hm: HeightMap) -> Observation:
        return observation_of(hm)

    @staticmethod
    def _same(a: HeightMap, b: HeightMap, delta: float) -> bool:
        ha, hb = a.zone_height, b.zone_height
        if not np.array_equal(np.isnan(ha), np.isnan(hb)):
            return False
        both = np.isfinite(ha) & np.isfinite(hb)
        return bool(np.all(np.abs(ha[both] - hb[both]) < delta))

    def _stable_group(self, plane: FloorPlane | None) -> tuple[_Group, bool]:
        """(사용할 묶음, 안정 여부). 팔이 보이는 묶음은 건너뛴다."""
        p = self.params
        start = self.clock()
        prev: _Group | None = None
        last_clean: _Group | None = None
        while True:
            g = self._capture(plane)
            if not g.hm.valid:  # 그리퍼·쥔 딸기가 상자를 너무 많이 가림
                prev = None
            else:
                if prev is not None and self._same(prev.hm, g.hm, p.stable_delta):
                    return g, True
                prev = last_clean = g
            if self.clock() - start >= p.stable_window:
                if last_clean is None:
                    raise _Fail(ARM_CLEARANCE_FAILED, "안정화 시간 내내 그리퍼·쥔 딸기가 상자를 가림")
                return last_clean, False

    def _result(self, reason: str, g: _Group, stable: bool, request_id: str, crate_id: str,
                **extra: Any) -> MeasureResult:
        hm = g.hm
        fields: dict[str, Any] = dict(
            success=True, reason=reason, error_code="" if stable else HEIGHTMAP_UNCERTAIN,
            message="ok" if stable else f"{self.params.stable_window:.1f} s 안에 안정되지 않음 → 마지막 묶음으로 판정",
            stamp=g.stamp, request_id=request_id, crate_id=crate_id,
            zone_height=hm.zone_height.copy(), zone_valid_ratio=hm.zone_coverage.copy(),
            zone_state=hm.unknown.astype(np.uint8), zone_mean_height=hm.zone_mean_height.copy(),
            berry_instance_count=g.n_instances, mask_source=self.segmenter.source,
            valid=True, uncertain=not stable)
        fields.update(extra)
        return MeasureResult(**fields)

    def _store(self, result: MeasureResult, obs: Observation) -> None:
        self.latest = _Stored(result, obs, result.stamp)

    # ------------------------------------------------------------------ 요청 처리
    def measure(self, reason: str, target_zone: int = -1, timeout_sec: float | None = None,
                request_id: str = "", crate_id: str = "") -> MeasureResult:
        if reason not in REASONS:
            raise ValueError(f"reason은 {REASONS} 중 하나: {reason}")
        if reason == POST_PLACE and not 0 <= target_zone < len(self.grid.zones):
            raise ValueError(f"POST_PLACE에는 구역 id가 필요함: {target_zone}")
        if reason != BASELINE and not self.ready:
            return MeasureResult(False, reason, CRATE_POSE_INVALID, "T0 기준 측정(BASELINE) 전 → READY 아님",
                                 request_id=request_id, crate_id=crate_id)
        try:
            self._wait_preconditions(self.params.timeout_sec if timeout_sec is None else timeout_sec)
            if reason == BASELINE:
                return self._baseline(request_id, crate_id)
            return self._measure(reason, target_zone, request_id, crate_id)
        except _Fail as e:
            if reason == POST_PLACE:  # 적재는 이미 일어났으므로 저장된 높이맵은 더 이상 맞지 않음
                self._invalidate("적재 후 측정 실패")
            return MeasureResult(False, reason, e.code, str(e), stamp=self.clock(),
                                 request_id=request_id, crate_id=crate_id)

    def _baseline(self, request_id: str, crate_id: str) -> MeasureResult:
        self.baseline = None
        self.latest = None
        g, stable = self._stable_group(None)
        cam_pos = self._cam.position
        check = check_empty_crate(g.points, self.grid.crate, self.floor_params, cam_pos)
        if not check.ok:
            raise _Fail(check.error_code, f"T0 빈 상자 점검 실패: {check.message}")
        bias = self.mapper.zone_bias(g.points, check.plane, cam_pos, g.mask)
        if np.isnan(bias).any():
            raise _Fail(CAMERA_INVALID, f"T0 구역 커버리지 부족: 구역 {np.flatnonzero(np.isnan(bias)).tolist()}")
        self.baseline = _Baseline(check.plane, bias, g.stamp)
        hm = self.mapper.compute(g.points, check.plane, cam_pos, g.mask, bias, g.self_mask)
        g = _Group(hm, self._obs(hm), g.n_instances, g.stamp, check.plane)
        r = self._result(BASELINE, g, stable, request_id, crate_id)
        self._store(r, g.obs)
        return r

    def _measure(self, reason: str, target: int, request_id: str, crate_id: str) -> MeasureResult:
        """새로 재고, target ≥ 0이면 직전 측정과 비교해 그 사이에 놓은 딸기를 확인한다."""
        before = self.latest.obs if self.latest_valid() else None
        why = "" if before is not None else (self.latest.why if self.latest and self.latest.why else "없음")
        g, stable = self._stable_group(self.baseline.plane)
        if target < 0:
            r = self._result(reason, g, stable, request_id, crate_id)
        elif before is None:
            r = self._result(reason, g, stable, request_id, crate_id, placement_result=UNCERTAIN,
                             message=f"비교 기준(직전 측정) 무효({why}) → 적재 판정 불가")
        else:
            v = self.verifier.verify(before, g.obs, target)
            r = self._result(reason, g, stable, request_id, crate_id, placement_result=v.status,
                             detected_zone_index=-1 if v.zone_id is None else v.zone_id,
                             rise_volume=v.rise_volume, verify=v)
            if v.error_code and stable:
                r = MeasureResult(**{**r.__dict__, "error_code": v.error_code, "message": v.reason})
        self._store(r, g.obs)
        return r


def measure_params_from_config(cfg: dict[str, Any]) -> MeasureParams:
    """config/crate_measurement.yaml 내용 → MeasureParams (없는 항목은 기본값)."""
    defaults = MeasureParams()
    unknown = set(cfg) - set(MeasureParams.__dataclass_fields__)
    if unknown:
        raise ValueError(f"알 수 없는 설정 항목: {sorted(unknown)}")
    return MeasureParams(**{k: type(getattr(defaults, k))(v) for k, v in cfg.items()})
