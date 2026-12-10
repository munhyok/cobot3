"""로봇 A (MiR250 + 듀얼 토트 컨베이어 상단 모듈) 와 수거 스테이션 — 플로우 11·12단계.

이 파일은 세 부분으로 나뉜다.
  1) 순수 계산 (numpy, pxr 불필요): 치수·도달 거리·도킹 오차 허용·교환 순서 결정
  2) USD 빌더 (pxr): 로봇 A, 수거 스테이션, 상자를 씬에 만든다 (usd-core 로도 동작)
  3) Isaac Sim 런타임 헬퍼: 레인 구동(표면 속도), 상자 잠금, 스크립트 이송
     ※ 3)은 Isaac Sim 이 없는 환경에서 작성했다. Isaac 안에서 아직 실행해 보지 않았다.

좌표계 (로봇 A 로컬): +X = 로봇 앞(수확 로봇 쪽), +Y = 왼쪽, +Z = 위, 원점 = 바닥 위 차체 중심.

치수 근거
  - MiR250 차체 800 × 580 × 300 mm, 가반하중 250 kg (MiR 공식 사양서)
  - VL 마커 도킹 정밀도 ±3 mm (X, Y), ±0.5° (MiR 공식 사양서)
  - OliRobot Dual Tote Conveyor 는 실제 MiR Go 제품이지만 치수가 공개되어 있지 않다.
    아래 모듈 높이·레인 폭·상자 크기는 개념값이며, 견적을 받으면 RobotAConfig 만 바꾸면 된다.

레인 배치: "종방향 레인 2줄을 좌우로" (LANE_LAYOUT = "longitudinal")
  두 레인의 앞쪽 끝이 수확 암에서 같은 거리에 놓여, 어느 레인의 상자든 암이 채울 수 있다.
  상자는 로봇 앞/뒤 끝으로 배출되므로 MiR 의 정면 도킹과도 맞는다.
"""

from __future__ import annotations

import enum
from dataclasses import dataclass, field

import numpy as np


# ===========================================================================
# 1) 순수 계산
# ===========================================================================
@dataclass
class RobotAConfig:
    base_len: float = 0.80  # MiR250 차체
    base_wid: float = 0.58
    base_h: float = 0.30
    module_h: float = 0.20  # 상단 컨베이어 모듈 높이 (개념값)
    module_wid: float = 0.62  # 상단 모듈 전체 폭. 580 보다 넓으면 MiR 와 협의가 필요한 크기
    crate: tuple = (0.40, 0.26, 0.10)  # 상자 (길이 X, 폭 Y, 높이). 영상 가정값은 400×280
    crate_rest_x: float = 0.20  # 레인 위 상자 대기 위치 (+X 끝 = 수확 암 쪽)
    belt_speed: float = 0.25  # [m/s]
    guide_chamfer: float = 0.015  # 스테이션 입구 가이드 깔때기 폭 (한쪽)

    @property
    def lane_width(self) -> float:
        return self.module_wid / 2

    @property
    def lane_y(self) -> dict:
        return {"A": +self.lane_width / 2, "B": -self.lane_width / 2}

    @property
    def lane_z(self) -> float:
        """레인(롤러) 윗면 높이."""
        return self.base_h + self.module_h

    @property
    def side_clearance(self) -> float:
        """상자와 레인 가이드 사이 여유 (한쪽)."""
        return (self.lane_width - self.crate[1]) / 2


@dataclass
class Formation:
    """통로 안 일렬(tandem) 대형: [수확 로봇] → 간격 → [로봇 A]. 통로 폭 때문에 나란히는 불가."""

    harvester_rear_to_arm: float = 0.15  # 수확 로봇 뒤끝 ~ 암 베이스 중심 (수평)
    gap: float = 0.10  # 두 로봇 사이 간격
    arm_base_z: float = 0.75  # 암 베이스 높이 (리프트로 조정)
    tool_len: float = 0.18  # 플랜지 ~ TCP (아래를 볼 때 플랜지가 TCP 위로 이만큼)
    fruit_hang: float = 0.06  # TCP(과경) ~ 과실 끝
    place_height: float = 0.03


def reach_check(cfg: RobotAConfig, f: Formation, arm_reach: float, slots_local=None) -> dict:
    """레인별로 상자 슬롯을 놓을 때 필요한 플랜지 도달 거리 (최대값)와 여유.

    slots_local: 상자 바닥 중심 기준 슬롯 좌표 (N,3). None 이면 상자 네 모서리 근처 + 중심.
    """
    if slots_local is None:
        lx, ly = cfg.crate[0] / 2 - 0.03, cfg.crate[1] / 2 - 0.03
        slots_local = np.array([[0, 0, 0], [lx, ly, 0], [lx, -ly, 0], [-lx, ly, 0], [-lx, -ly, 0]])
    slots_local = np.asarray(slots_local, float)
    # 로봇 A 원점에서 본 암 베이스 위치
    arm = np.array([cfg.base_len / 2 + f.gap + f.harvester_rear_to_arm, 0.0, f.arm_base_z])
    out = {}
    for lane, y in cfg.lane_y.items():
        floor = np.array([cfg.crate_rest_x, y, cfg.lane_z])
        tcp = floor + slots_local + np.array([0, 0, f.fruit_hang + f.place_height])
        flange = tcp + np.array([0, 0, f.tool_len])
        d = np.linalg.norm(flange - arm, axis=1)
        out[lane] = {"max_dist": float(d.max()), "margin": float(arm_reach - d.max()), "ok": bool(d.max() < 0.9 * arm_reach)}
    return out


def aisle_check(cfg: RobotAConfig, aisle_clear_low: float, lowest_fruit_z: float, margin: float = 0.10) -> dict:
    """통로 폭과 높이 간섭.

    aisle_clear_low: 상자 윗면 높이 이하에서 통로의 실제 폭 (기둥 사이)
    lowest_fruit_z : 가장 낮게 매달린 딸기 끝 높이
    """
    top = cfg.lane_z + cfg.crate[2]
    width = max(cfg.base_wid, cfg.module_wid)
    return {
        "robot_top_z": top,
        "height_ok": bool(top + margin < lowest_fruit_z),
        "side_margin": (aisle_clear_low - width) / 2,
        "width_ok": bool((aisle_clear_low - width) / 2 > margin),
        "can_spin_in_place": bool(np.hypot(cfg.base_len, width) + 2 * 0.05 < aisle_clear_low),
    }


def transfer_alignment(cfg: RobotAConfig, dx: float, dy: float, dyaw_deg: float, transfer_len: float = 0.9) -> dict:
    """도킹 오차가 있을 때 상자가 스테이션 가이드에 걸리지 않고 넘어가는지.

    상자는 로봇 레인 가이드를 따라 움직이므로, 스테이션 입구에서의 횡방향 어긋남은
    dy + (상자가 진행한 거리) × tan(yaw). 입구 깔때기(chamfer)가 받아줄 수 있는 범위 안이면 OK.
    dx(진행 방향 오차)는 레인 사이 틈으로 나타난다 → 롤러 지름의 절반보다 작아야 걸리지 않는다.
    """
    lateral = abs(dy) + transfer_len * np.tan(np.deg2rad(abs(dyaw_deg)))
    capture = cfg.side_clearance + cfg.guide_chamfer
    gap_ok = abs(dx) < 0.02  # 롤러 지름 ~50 mm 가정 → 틈 20 mm 까지
    return {"lateral": float(lateral), "capture": float(capture), "ok": bool(lateral < capture and gap_ok)}


def docking_error_samples(rng: np.random.Generator, n: int, xy_mm: float = 3.0, yaw_deg: float = 0.5) -> np.ndarray:
    """VL 마커 사양(±3 mm, ±0.5°)을 3σ 로 보고 정규분포 샘플. (dx, dy, dyaw_deg)"""
    return np.stack(
        [rng.normal(0, xy_mm / 3e3, n), rng.normal(0, xy_mm / 3e3, n), rng.normal(0, yaw_deg / 3, n)], axis=1
    )


# --- 상자 교환 순서 -------------------------------------------------------
class LaneState(str, enum.Enum):
    NONE = "none"  # 상자 없음
    EMPTY = "empty"  # 빈 상자 (채울 준비)
    FILLING = "filling"
    FULL = "full"


class RobotAState(str, enum.Enum):
    FOLLOW = "follow"  # 수확 로봇 뒤를 따라다님 (11단계 적재 대상)
    GO_STATION = "go_station"
    DOCK = "dock"
    TRANSFER = "transfer"  # 12단계: 가득 찬 상자 배출 + 빈 상자 수령
    UNDOCK = "undock"
    RETURN = "return"


TRANSITIONS = {
    RobotAState.FOLLOW: {"crate_full": RobotAState.GO_STATION},
    RobotAState.GO_STATION: {"arrived": RobotAState.DOCK},
    RobotAState.DOCK: {"docked": RobotAState.TRANSFER, "dock_failed": RobotAState.DOCK},
    RobotAState.TRANSFER: {"transfer_done": RobotAState.UNDOCK, "jam": RobotAState.TRANSFER},
    RobotAState.UNDOCK: {"undocked": RobotAState.RETURN},
    RobotAState.RETURN: {"rejoined": RobotAState.FOLLOW},
}


def next_state(state: RobotAState, event: str) -> RobotAState:
    try:
        return TRANSITIONS[state][event]
    except KeyError:
        raise ValueError(f"{state.value} 상태에서 '{event}' 이벤트는 허용되지 않음") from None


def plan_exchange(lanes: dict) -> list[dict]:
    """도킹 후 레인/스테이션 벨트 명령 순서.

    영상과 같은 1:1 교환 (방향만 반대):
      가득 찬 상자 레인 → 스테이션 쪽으로 배출 (로봇 레인 "out", 마주 보는 스테이션 벨트 "in")
      비어 있는 레인    ← 스테이션이 빈 상자 공급 (스테이션 벨트 "out", 로봇 레인 "in")
    두 레인은 독립 구동이라 동시에 해도 되지만, 첫 구현은 영상처럼 순서대로 (디버깅 쉬움).
    다음 사이클에는 빈 상자를 받은 레인이 채움 레인이 된다 (두 레인 모두 암이 닿으므로 문제없음).
    """
    full = [k for k, v in lanes.items() if v == LaneState.FULL]
    vacant = [k for k, v in lanes.items() if v == LaneState.NONE]
    if not full:
        raise ValueError("배출할 가득 찬 상자가 없음")
    steps = [
        {"lane": lane, "robot_belt": "out", "station_belt": "in", "expect": "crate_left_robot"} for lane in full
    ]
    # 1:1 교환: 빈 상자는 하나만 받는다. 원래 비어 있던 레인이 있으면 그쪽, 없으면 방금 비운 레인으로
    receive = vacant[0] if vacant else full[0]
    steps.append({"lane": receive, "robot_belt": "in", "station_belt": "out", "expect": "crate_on_robot"})
    return steps


# ===========================================================================
# 2) USD 빌더
# ===========================================================================
SURFACE_VEL_API = "PhysxSurfaceVelocityAPI"
# Isaac Sim Conveyor Belt Utility 가 쓰는 표면 속도 속성. 설치된 버전에서 이름을 한 번 확인할 것.
SV_ENABLED = "physxSurfaceVelocity:surfaceVelocityEnabled"
SV_VELOCITY = "physxSurfaceVelocity:surfaceVelocity"
SV_LOCAL = "physxSurfaceVelocity:surfaceVelocityLocalSpace"


def _usd():
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics

    return Gf, Sdf, UsdGeom, UsdPhysics


def _box(stage, path, center, size, color, collider=True):
    Gf, _, UsdGeom, UsdPhysics = _usd()
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    c.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if collider:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c


def _kinematic_body(stage, path, pos, yaw_deg=0.0):
    Gf, _, UsdGeom, UsdPhysics = _usd()
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    x.AddRotateZOp().Set(float(yaw_deg))
    UsdPhysics.RigidBodyAPI.Apply(x.GetPrim()).CreateKinematicEnabledAttr(True)
    return x


def _belt(stage, path, pos, yaw_deg, length, width, z_top, color=(0.85, 0.85, 0.82)):
    """표면 속도로 구동되는 벨트 = 키네마틱 강체 + 얇은 박스 충돌체. 속도는 로컬 X 방향."""
    _, Sdf, _, _ = _usd()
    from pxr import Gf

    body = _kinematic_body(stage, path, pos, yaw_deg)
    _box(stage, f"{path}/Surface", (0, 0, z_top - 0.01), (length, width, 0.02), color)
    p = body.GetPrim()
    p.AddAppliedSchema(SURFACE_VEL_API)
    p.CreateAttribute(SV_ENABLED, Sdf.ValueTypeNames.Bool).Set(False)
    p.CreateAttribute(SV_VELOCITY, Sdf.ValueTypeNames.Vector3f).Set(Gf.Vec3f(0, 0, 0))
    p.CreateAttribute(SV_LOCAL, Sdf.ValueTypeNames.Bool).Set(True)
    return body


def build_crate(stage, path, pos, cfg: RobotAConfig, yaw_deg=0.0, color=(0.15, 0.45, 0.30), mass=0.6):
    """동적 강체 상자 (위가 열린 5면). pos = 바닥 아랫면 중심."""
    _, _, UsdGeom, UsdPhysics = _usd()
    from pxr import Gf

    sx, sy, sz = cfg.crate
    w = 0.006
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    x.AddRotateZOp().Set(float(yaw_deg))
    UsdPhysics.RigidBodyAPI.Apply(x.GetPrim()).CreateKinematicEnabledAttr(False)
    UsdPhysics.MassAPI.Apply(x.GetPrim()).CreateMassAttr(mass)
    _box(stage, f"{path}/Floor", (0, 0, w / 2), (sx, sy, w), color)
    _box(stage, f"{path}/WallXp", (sx / 2 - w / 2, 0, sz / 2), (w, sy, sz), color)
    _box(stage, f"{path}/WallXn", (-sx / 2 + w / 2, 0, sz / 2), (w, sy, sz), color)
    _box(stage, f"{path}/WallYp", (0, sy / 2 - w / 2, sz / 2), (sx, w, sz), color)
    _box(stage, f"{path}/WallYn", (0, -sy / 2 + w / 2, sz / 2), (sx, w, sz), color)
    return x


def build_robot_a(stage, root: str, pos, yaw_deg: float, cfg: RobotAConfig, lanes: dict) -> dict:
    """로봇 A.

    구조 (중첩 강체를 피하려고 모두 형제 prim):
      root/Chassis   키네마틱 강체: MiR250 차체 + 모듈 프레임 + 레인 가이드
      root/Lane_A    키네마틱 강체 + 표면 속도 (A 레인 롤러면)
      root/Lane_B    〃
      root/Crate_A   동적 강체 상자 (lanes 에 따라 생성)
      root/Lock_A    FixedJoint Chassis↔Crate_A : 주행 중 고정(스토퍼 역할), 이송 직전에 해제
    Phase 1 에서는 Chassis/Lane_* 를 매 스텝 같은 자세로 옮겨 주행을 흉내낸다 (move_robot_a).
    """
    Gf, _, UsdGeom, UsdPhysics = _usd()
    UsdGeom.Xform.Define(stage, root)
    yaw = np.deg2rad(yaw_deg)
    R = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    pos = np.asarray(pos, float)

    chassis = _kinematic_body(stage, f"{root}/Chassis", pos, yaw_deg)
    _box(stage, f"{root}/Chassis/MiR250", (0, 0, cfg.base_h / 2), (cfg.base_len, cfg.base_wid, cfg.base_h), (0.22, 0.24, 0.27))
    _box(stage, f"{root}/Chassis/ModuleFrame", (0, 0, cfg.base_h + (cfg.module_h - 0.03) / 2), (cfg.base_len, cfg.module_wid, cfg.module_h - 0.03), (0.45, 0.47, 0.50))
    guide_h = 0.04
    for i, gy in enumerate([cfg.module_wid / 2, 0.0, -cfg.module_wid / 2]):
        _box(stage, f"{root}/Chassis/Guide_{i}", (0, gy, cfg.lane_z + guide_h / 2), (cfg.base_len, 0.008, guide_h), (0.9, 0.5, 0.1))
    UsdGeom.Xform.Define(stage, f"{root}/Chassis/Dock")  # 도킹 기준점 (로봇 앞끝 중심)
    UsdGeom.Xformable(stage.GetPrimAtPath(f"{root}/Chassis/Dock")).AddTranslateOp().Set(Gf.Vec3d(cfg.base_len / 2, 0, 0))

    info = {"root": root, "chassis": f"{root}/Chassis", "lanes": {}}
    for lane, y in cfg.lane_y.items():
        lane_pos = pos + R @ np.array([0, y, 0])
        _belt(stage, f"{root}/Lane_{lane}", lane_pos, yaw_deg, cfg.base_len, cfg.lane_width - 0.012, cfg.lane_z)
        entry = {"belt": f"{root}/Lane_{lane}", "state": LaneState(lanes.get(lane, LaneState.NONE)).value}
        if LaneState(lanes.get(lane, LaneState.NONE)) != LaneState.NONE:
            cpos = pos + R @ np.array([cfg.crate_rest_x, y, cfg.lane_z])
            build_crate(stage, f"{root}/Crate_{lane}", cpos, cfg, yaw_deg)
            lock = UsdPhysics.FixedJoint.Define(stage, f"{root}/Lock_{lane}")
            lock.CreateBody0Rel().SetTargets([chassis.GetPath()])
            lock.CreateBody1Rel().SetTargets([f"{root}/Crate_{lane}"])
            lock.CreateLocalPos0Attr(Gf.Vec3f(cfg.crate_rest_x, y, cfg.lane_z))
            lock.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
            lock.CreateJointEnabledAttr(True)
            entry.update(crate=f"{root}/Crate_{lane}", lock=f"{root}/Lock_{lane}")
        info["lanes"][lane] = entry
    return info


def build_station(stage, root: str, dock_pos, dock_yaw_deg: float, cfg: RobotAConfig, n_empty: int = 3) -> dict:
    """수거 스테이션: 로봇 A 레인과 같은 높이·같은 간격의 벨트 2줄 + 입구 깔때기 가이드 + 빈 상자 재고.

    dock_pos/dock_yaw: 로봇 A 가 도킹했을 때 로봇 앞끝 중심(Dock) 의 목표 자세.
    벨트 로컬 +X = 로봇에서 멀어지는 방향 (in = +X 로 당김, out = -X 로 밀어줌).
    """
    _, _, UsdGeom, _ = _usd()
    UsdGeom.Xform.Define(stage, root)
    yaw = np.deg2rad(dock_yaw_deg)
    R = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    dock = np.asarray(dock_pos, float)
    belt_len = 1.6
    gap = 0.01  # 로봇 레인 끝과 스테이션 벨트 사이 틈
    info = {"root": root, "dock_pos": dock.tolist(), "dock_yaw_deg": dock_yaw_deg, "belts": {}, "empties": []}
    _box(stage, f"{root}/Frame", dock + R @ np.array([gap + belt_len / 2, 0, (cfg.lane_z - 0.03) / 2]), (belt_len, cfg.module_wid, cfg.lane_z - 0.03), (0.6, 0.62, 0.65))
    # 깔때기 가이드: 입구에서 chamfer 만큼 벌어진 판 (단순화: 바깥으로 밀린 짧은 가이드 + 안쪽 긴 가이드)
    for i, gy in enumerate([cfg.module_wid / 2, 0.0, -cfg.module_wid / 2]):
        _box(stage, f"{root}/Guide_{i}", dock + R @ np.array([gap + 0.1 + belt_len / 2, gy, cfg.lane_z + 0.02]), (belt_len - 0.2, 0.008, 0.04), (0.9, 0.5, 0.1))
    _box(stage, f"{root}/EndStop", dock + R @ np.array([gap + belt_len + 0.01, 0, cfg.lane_z + 0.03]), (0.02, cfg.module_wid, 0.06), (0.8, 0.1, 0.1))
    for lane, y in cfg.lane_y.items():
        bpos = dock + R @ np.array([gap + belt_len / 2, y, 0])
        _belt(stage, f"{root}/Belt_{lane}", bpos, dock_yaw_deg, belt_len, cfg.lane_width - 0.012, cfg.lane_z)
        info["belts"][lane] = f"{root}/Belt_{lane}"
    # 빈 상자 재고: B 벨트 끝 쪽에 일렬 (스테이션이 B 쪽에서 공급한다고 가정. 양방향이면 A 쪽에도)
    for k in range(n_empty):
        x = gap + belt_len - 0.05 - cfg.crate[0] / 2 - k * (cfg.crate[0] + 0.02)
        if x - cfg.crate[0] / 2 < gap + 0.05:
            break
        p = f"{root}/EmptyCrate_{k}"
        build_crate(stage, p, dock + R @ np.array([x, cfg.lane_y["B"], cfg.lane_z]), cfg, dock_yaw_deg, color=(0.55, 0.55, 0.55))
        info["empties"].append(p)
    return info


def build_demo_stage(out_path: str, cfg: RobotAConfig | None = None) -> dict:
    """스테이션 앞에 도킹 직전인 로봇 A (A 레인 = 가득 찬 상자, B 레인 = 비어 있음)."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    cfg = cfg or RobotAConfig()
    stage = Usd.Stage.CreateNew(out_path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    _box(stage, "/World/Ground", (0, 0, -0.01), (8, 6, 0.02), (0.7, 0.7, 0.68))

    station = build_station(stage, "/World/Station", (1.0, 0.0, 0.0), 0.0, cfg)
    # 로봇 A: 앞끝(Dock)이 스테이션 도킹점에 오도록 → 차체 중심 = dock - base_len/2
    robot = build_robot_a(stage, "/World/RobotA", (1.0 - cfg.base_len / 2, 0.0, 0.0), 0.0, cfg, {"A": LaneState.FULL, "B": LaneState.NONE})
    stage.GetRootLayer().Save()
    return {"robot": robot, "station": station}


# ===========================================================================
# 3) Isaac Sim 런타임 헬퍼 (Isaac 안에서만 import 해서 쓴다. 미검증)
# ===========================================================================
@dataclass
class IsaacConveyorRuntime:
    """world.step() 루프 안에서 쓰는 레인/벨트/상자 제어.

    method="surface": 표면 속도(물리)로 상자를 굴린다 → 사실적. 버전에 따라 GPU/headless 에서 충돌체가
                      무시되는 보고가 있으니 먼저 GUI 에서 확인.
    method="scripted": 상자를 잠시 키네마틱으로 바꿔 벨트 속도로 직접 옮긴다 → 항상 동작, 1차 권장.
    """

    world: object
    stage: object
    cfg: RobotAConfig = field(default_factory=RobotAConfig)
    method: str = "scripted"

    def set_belt(self, belt_path: str, direction: int):
        """direction: +1 = 로컬 +X, -1 = 로컬 -X, 0 = 정지."""
        from pxr import Gf

        p = self.stage.GetPrimAtPath(belt_path)
        p.GetAttribute(SV_ENABLED).Set(direction != 0)
        p.GetAttribute(SV_VELOCITY).Set(Gf.Vec3f(direction * self.cfg.belt_speed, 0, 0))

    def lock(self, lock_path: str, enabled: bool):
        self.stage.GetPrimAtPath(lock_path).GetAttribute("physics:jointEnabled").Set(enabled)

    def move_robot_a(self, info: dict, pos, yaw_deg: float):
        """Phase 1 주행: 차체와 레인 키네마틱 강체를 같은 자세로 옮긴다."""
        try:
            from isaacsim.core.prims import SingleRigidPrim
        except ImportError:
            from omni.isaac.core.prims import RigidPrim as SingleRigidPrim
        yaw = np.deg2rad(yaw_deg)
        q = np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
        R = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
        SingleRigidPrim(info["chassis"]).set_world_pose(position=np.asarray(pos), orientation=q)
        for lane, y in self.cfg.lane_y.items():
            SingleRigidPrim(info["lanes"][lane]["belt"]).set_world_pose(position=np.asarray(pos) + R @ [0, y, 0], orientation=q)

    def scripted_transfer(self, crate_path: str, start_xyz, end_xyz, settle_s: float = 0.5):
        """상자를 start → end 로 벨트 속도에 맞춰 이동 후 물리로 되돌린다."""
        try:
            from isaacsim.core.prims import SingleRigidPrim
        except ImportError:
            from omni.isaac.core.prims import RigidPrim as SingleRigidPrim
        crate = SingleRigidPrim(crate_path)
        prim = self.stage.GetPrimAtPath(crate_path)
        _, q = crate.get_world_pose()
        prim.GetAttribute("physics:kinematicEnabled").Set(True)
        a, b = np.asarray(start_xyz, float), np.asarray(end_xyz, float)
        dt = self.world.get_physics_dt()
        n = max(1, int(np.linalg.norm(b - a) / self.cfg.belt_speed / dt))
        for i in range(1, n + 1):
            crate.set_world_pose(position=a + (b - a) * i / n, orientation=q)
            self.world.step(render=True)
        prim.GetAttribute("physics:kinematicEnabled").Set(False)
        for _ in range(int(settle_s / dt)):
            self.world.step(render=True)


if __name__ == "__main__":
    import argparse
    import json
    import os

    ap = argparse.ArgumentParser(description="로봇 A + 수거 스테이션 테스트 씬 생성")
    ap.add_argument("--out", default="out/robot_a_station.usd")
    a = ap.parse_args()
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    info = build_demo_stage(a.out)
    with open(os.path.splitext(a.out)[0] + "_info.json", "w", encoding="utf-8") as f:
        json.dump(info, f, ensure_ascii=False, indent=1)
    print(f"[robot_a_conveyor] {a.out} 생성")
