"""적재 로봇 A(전방)·B(후방) (MiR250 + 단일 레인 컨베이어, 상자 가로 1개) 와 수거 스테이션 — 플로우 11·12단계.

설계 이미지 기준 대형 (통로 양 끝이 모두 출구):

    진행 방향 →
    [로봇 B: 후방 적재] — gap — [수확 로봇 H: Nova Carter + 암] — gap — [로봇 A: 전방 적재]
         ← B 는 뒤쪽 끝으로 나감                                       A 는 앞쪽 끝으로 나감 →

  - 암은 Nova Carter 가운데에 있다. 앞뒤 로봇 위 상자 중 한 개를 '채우는 상자(active)'로 정해 채우고,
    가득 차면 그 로봇만 교환하러 나간다. 그동안 암은 다른 로봇의 상자를 채운다 → 수확 로봇 대기 없음.
  - 상자는 로봇마다 1개, **가로**(긴 변 400 mm 가 로봇 좌우 방향)로 싣고, 수확 로봇 쪽 끝에 둔다.
    듀얼 레인(상자 400 mm 가 진행 방향)이면 먼 슬롯까지 0.82~0.90 m 로 M0609(0.90 m) 한계라서 바꿨다.
  - 전방/후방은 고정된 ±X 가 아니라 **진행 방향 기준**이다. 지그재그로 다음 통로에 들어가도 앞서 가던
    로봇이 계속 앞(A)이고, 바뀌는 건 월드 방향뿐이다.

이 파일은 세 부분으로 나뉜다.
  1) 순수 계산 (numpy, pxr 불필요): 치수·도달 거리·도킹 오차·교환 순서·채울 상자 선택·교환 경로/시간
  2) USD 빌더 (pxr): 적재 로봇, 수거 스테이션, 상자, 대형 데모 씬 (usd-core 로도 동작)
  3) Isaac Sim 런타임 헬퍼: 레인 구동(표면 속도), 상자 잠금, 스크립트 이송
     ※ 3)은 Isaac Sim 이 없는 환경에서 작성했다. Isaac 안에서 아직 실행해 보지 않았다.

차체는 두 가지 (build_robot_a 의 mir_usd 인자)
  - mir_usd=None : 키네마틱 상자 차체 (Phase 1, move_robot_a 로 매 스텝 자세 지정)
  - mir_usd=경로 : MiR250 articulation (DFKI URDF → mir250_asset.py 로 만든 USD). 바퀴로 주행 (Phase 2,
                   formation_drive.py). 상단 모듈은 FixedJoint(Mount)로 MiR base_link 에 붙는다.

좌표계 (적재 로봇 로컬): +X = 진행 방향(로봇은 항상 진행 방향을 보고 선다), +Y = 왼쪽, +Z = 위,
원점 = 바닥 위 차체 중심. 대형 계산 좌표계: 원점 = 수확 로봇 중심, +X = 진행 방향.

치수 근거
  - MiR250 차체 800 × 580 × 300 mm, 가반하중 250 kg, VL 마커 도킹 ±3 mm, ±0.5° (MiR 공식 사양서)
  - Nova Carter 725 × 500 × 556 mm (NVIDIA Isaac 문서)
  - OliRobot 컨베이어 모듈은 실제 MiR Go 제품이지만 치수가 공개되어 있지 않다. 모듈 높이·레인 폭은
    개념값이며, 견적을 받으면 RobotAConfig 만 바꾸면 된다.
"""

from __future__ import annotations

import _paths  # noqa: F401  (world / machine / common 폴더를 import 경로에 추가)
import enum
from dataclasses import dataclass, field

import numpy as np
from scene_paths import project_path, relative_asset_path


# ===========================================================================
# 1) 순수 계산
# ===========================================================================
class Role(str, enum.Enum):
    FRONT = "A"  # 전방 적재 로봇 A: 수확 로봇 앞, 진행 방향 끝으로 나감
    REAR = "B"  # 후방 적재 로봇 B: 수확 로봇 뒤, 진행 반대 방향 끝으로 나감

    @property
    def sign(self) -> int:
        """대형 좌표계(+X = 진행 방향)에서 로봇이 놓이는 쪽."""
        return +1 if self is Role.FRONT else -1


@dataclass
class RobotAConfig:
    """적재 로봇 1대 (A·B 공통). 이름은 기존 코드 호환을 위해 RobotAConfig 그대로 둔다."""

    base_len: float = 0.80  # MiR250 차체
    base_wid: float = 0.58
    base_h: float = 0.30
    module_h: float = 0.20  # 상단 컨베이어 모듈 높이 (개념값)
    module_wid: float = 0.58  # 상단 모듈 폭 = MiR 폭 (밖으로 튀어나오지 않음)
    lane_width: float = 0.44  # 단일 레인 가이드 사이 폭 (상자 400 + 양쪽 20 mm)
    crate: tuple = (0.26, 0.40, 0.10)  # 상자 (로봇 X 방향, 로봇 Y 방향, 높이) → 가로 적재
    crate_end_margin: float = 0.01  # 상자 ~ 수확 로봇 쪽 차체 끝 (스토퍼 두께)
    belt_speed: float = 0.25  # [m/s]
    guide_chamfer: float = 0.015  # 스테이션 입구 가이드 깔때기 폭 (한쪽)
    module_mass: float = 20.0  # [kg] 상단 컨베이어 모듈 (개념값, MiR 모드에서만 씀)

    @property
    def lane_z(self) -> float:
        """레인(롤러) 윗면 높이."""
        return self.base_h + self.module_h

    @property
    def side_clearance(self) -> float:
        """상자와 레인 가이드 사이 여유 (한쪽)."""
        return (self.lane_width - self.crate[1]) / 2

    def crate_rest_x(self, role: Role) -> float:
        """레인 위 상자 대기 위치 (로봇 로컬 X). 수확 로봇 쪽 끝: A 는 뒤끝(-X), B 는 앞끝(+X)."""
        return -role.sign * (self.base_len / 2 - self.crate[0] / 2 - self.crate_end_margin)


@dataclass
class Formation:
    """통로 안 일렬 대형 [B] — gap — [H] — gap — [A]. 통로 폭 때문에 나란히는 불가."""

    harvester_len: float = 0.725  # Nova Carter 길이
    arm_x: float = 0.0  # 수확 로봇 중심 ~ 암 베이스 (진행 방향 +). 설계 이미지: 가운데
    gap: float = 0.10  # 로봇 사이 간격
    arm_base_z: float = 0.56  # 암 베이스 높이 (Nova Carter 윗면 0.556 m 에 직접 장착)
    tool_len: float = 0.18  # 플랜지 ~ TCP (아래를 볼 때 플랜지가 TCP 위로 이만큼)
    fruit_hang: float = 0.06  # TCP(과경) ~ 과실 끝
    place_height: float = 0.03
    max_support_z: float = 0.032  # 2층째 딸기를 놓을 때 받침면 높이 (crate_fill_monitor h_max - 지름)

    def robot_center_x(self, role: Role, cfg: RobotAConfig) -> float:
        """대형 좌표계에서 적재 로봇 차체 중심 X."""
        return role.sign * (self.harvester_len / 2 + self.gap + cfg.base_len / 2)


def crate_center(cfg: RobotAConfig, f: Formation, role: Role) -> np.ndarray:
    """대형 좌표계에서 상자 바닥 중심."""
    return np.array([f.robot_center_x(role, cfg) + cfg.crate_rest_x(role), 0.0, cfg.lane_z])


def reach_check(cfg: RobotAConfig, f: Formation, arm_reach: float, points_local=None) -> dict:
    """로봇 A·B 상자 안에 놓을 때 필요한 플랜지 도달 거리 (최대값)와 여유.

    points_local: 상자 바닥 중심 기준 놓을 점 (N,3), 로봇 축 방향. None 이면 놓을 수 있는 영역
    (벽에서 딸기 반지름 16 mm + 간격 10 mm + 벽 두께 10 mm) 의 네 모서리·중심 × 1층/2층 받침 높이.
    판정: 최대 거리 < 0.9 × 도달 거리 (자세 여유).
    """
    if points_local is None:
        m = 0.036
        lx, ly = cfg.crate[0] / 2 - m, cfg.crate[1] / 2 - m
        xy = [[0, 0], [lx, ly], [lx, -ly], [-lx, ly], [-lx, -ly]]
        points_local = np.array([[x, y, z] for x, y in xy for z in (0.0, f.max_support_z)])
    pts = np.asarray(points_local, float)
    arm = np.array([f.arm_x, 0.0, f.arm_base_z])
    out = {}
    for role in Role:
        tcp = crate_center(cfg, f, role) + pts + np.array([0, 0, f.fruit_hang + f.place_height])
        flange = tcp + np.array([0, 0, f.tool_len])
        d = np.linalg.norm(flange - arm, axis=1)
        out[role.value] = {"max_dist": float(d.max()), "margin": float(arm_reach - d.max()), "ok": bool(d.max() < 0.9 * arm_reach)}
    return out


def aisle_check(cfg: RobotAConfig, aisle_clear_low: float, lowest_fruit_z: float, margin: float = 0.10) -> dict:
    """통로 폭과 높이 간섭.

    aisle_clear_low: 상자 윗면 높이 이하에서 통로의 실제 폭 (기둥 사이)
    lowest_fruit_z : 가장 낮게 매달린 딸기 끝 높이
    """
    top = cfg.lane_z + cfg.crate[2]
    width = max(cfg.base_wid, cfg.module_wid, cfg.crate[1])
    return {
        "robot_top_z": top,
        "height_ok": bool(top + margin < lowest_fruit_z),
        "side_margin": (aisle_clear_low - width) / 2,
        "width_ok": bool((aisle_clear_low - width) / 2 > margin),
        "can_spin_in_place": bool(np.hypot(cfg.base_len, width) + 2 * 0.05 < aisle_clear_low),
        "lane_fits_module": bool(cfg.lane_width + 2 * 0.01 <= cfg.module_wid),
    }


def transfer_alignment(cfg: RobotAConfig, dx: float, dy: float, dyaw_deg: float, transfer_len: float = 1.2) -> dict:
    """도킹 오차가 있을 때 상자가 스테이션 가이드에 걸리지 않고 넘어가는지.

    상자는 로봇 레인 가이드를 따라 움직이므로, 스테이션 입구에서의 횡방향 어긋남은
    dy + (상자가 진행한 거리) × tan(yaw). 입구 깔때기(chamfer)가 받아줄 수 있는 범위 안이면 OK.
    transfer_len 기본 1.2 m = 상자가 레인 반대쪽 끝에서 출발하는 경우(차체 0.8 + 스테이션 진입 0.4).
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


# --- 상자 상태 / 로봇 상태 ------------------------------------------------
class CrateState(str, enum.Enum):
    NONE = "none"  # 상자 없음 (교환하러 나감)
    EMPTY = "empty"  # 빈 상자 (채울 준비)
    FILLING = "filling"
    FULL = "full"


LaneState = CrateState  # 이전 이름 호환


class RobotAState(str, enum.Enum):
    FOLLOW = "follow"  # 대형 유지 (A: 수확 로봇 앞, B: 뒤). 11단계 적재 대상
    GO_STATION = "go_station"  # 자기 쪽 통로 끝으로 나가 스테이션으로
    DOCK = "dock"
    TRANSFER = "transfer"  # 12단계: 가득 찬 상자 배출 + 빈 상자 수령
    UNDOCK = "undock"
    RETURN = "return"  # 자기 쪽 통로 끝으로 다시 들어와 대형 위치로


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


def choose_active(crates: dict, current: Role | None = None) -> Role | None:
    """암이 채울 상자(로봇) 선택. crates: {Role: CrateState} — 대형에 있는 로봇만 넣는다.

    ① 지금 채우던 상자가 아직 FILLING/EMPTY 면 그대로 ② 아니면 FILLING 인 다른 상자
    ③ 없으면 EMPTY 인 상자 (A 우선: B 쪽은 이미 수확한 구간이라 B 가 늦게 나가도 되므로
       A 를 먼저 채워 교환 순서를 번갈아 가게 한다) ④ 없으면 None → 수확 로봇 대기.
    """
    usable = (CrateState.FILLING, CrateState.EMPTY)
    if current is not None and crates.get(current) in usable:
        return current
    for want in (CrateState.FILLING, CrateState.EMPTY):
        for role in (Role.FRONT, Role.REAR):
            if crates.get(role) == want:
                return role
    return None


def plan_exchange(crate: CrateState) -> list[dict]:
    """도킹 후 단일 레인 교환 순서 (스테이션 도킹점 1곳, 양방향 벨트 + 옆 밀기 장치).

      1. 로봇 레인 out + 스테이션 벨트 in  → 가득 찬 상자가 스테이션 벨트로
      2. 옆 밀기(collect)                  → 가득 찬 상자를 수거 컨베이어로 밀어냄, 벨트 비움
      3. 옆 공급(supply)                   → 빈 상자 재고에서 1개를 벨트로
      4. 스테이션 벨트 out + 로봇 레인 in  → 빈 상자가 로봇으로
    2·3 은 스테이션 내부 동작이라 로봇은 도킹한 채 기다린다. 대안(도킹점 2곳: 내려놓는 곳 / 받는 곳)은
    재도킹 20~30 s 가 더 들지만 벨트가 단방향이어도 된다.
    """
    if CrateState(crate) != CrateState.FULL:
        raise ValueError("배출할 가득 찬 상자가 없음")
    return [
        {"robot_belt": "out", "station_belt": "in", "side": None, "expect": "crate_on_station"},
        {"robot_belt": "stop", "station_belt": "stop", "side": "collect", "expect": "station_belt_clear"},
        {"robot_belt": "stop", "station_belt": "stop", "side": "supply", "expect": "empty_on_station"},
        {"robot_belt": "in", "station_belt": "out", "side": None, "expect": "crate_on_robot"},
    ]


# --- 교환 경로 / 시간 -------------------------------------------------------
def exit_distance(role: Role, progress: float, aisle_len: float) -> float:
    """대형 위치(통로 시작에서 진행한 거리)에서 그 로봇이 나가는 통로 끝까지의 거리."""
    return aisle_len - progress if role is Role.FRONT else progress


def exchange_trip(
    role: Role,
    progress: float,
    aisle_len: float,
    station_at_exit: bool,
    speed: float = 0.5,
    approach: float = 3.0,
    aisle_pitch: float = 1.3,
    dock_s: float = 25.0,
    transfer_s: float = 20.0,
) -> dict:
    """한 번 교환하러 갔다 오는 거리·시간.

    station_at_exit=True : 나간 쪽 끝에 스테이션이 있음 → 나가서 도킹하고 같은 길로 돌아옴
    station_at_exit=False: 반대쪽 끝에만 스테이션 → 옆 빈 통로로 통로 길이만큼 돌아서 갔다가 같은 길로
                           되돌아와 원래 끝으로 다시 들어옴 (자기 쪽 끝으로 들어와야 대형 순서가 유지됨)
    transfer_s: 단일 레인 교환 4단계 (out 1.2 m + 옆 밀기 + 공급 + in 1.2 m @0.25 m/s)
    """
    d_exit = exit_distance(role, progress, aisle_len)
    one_way = d_exit + approach
    if not station_at_exit:
        one_way += 2 * aisle_pitch + aisle_len  # 옆 통로로 넘어가 반대쪽 끝까지
    dist = 2 * one_way
    return {"distance_m": dist, "time_s": dist / speed + dock_s + transfer_s, "detour": not station_at_exit}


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


def _rot(yaw_deg):
    yaw = np.deg2rad(yaw_deg)
    return np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])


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
    """동적 강체 상자 (위가 열린 5면). pos = 바닥 아랫면 중심. 크기 = cfg.crate (로컬 X, Y, Z)."""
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


def _find_base_link(stage, mir_root: str) -> str:
    """MiR USD 안의 차체 강체. 이름이 base_link 인 강체, 없으면 첫 강체."""
    from pxr import Usd, UsdPhysics

    bodies = [p for p in Usd.PrimRange(stage.GetPrimAtPath(mir_root)) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if not bodies:
        raise RuntimeError(f"{mir_root} 안에 강체가 없음 (MiR USD 경로를 확인)")
    return str(next((p for p in bodies if p.GetName() == "base_link"), bodies[0]).GetPath())


def _filter_pairs(prim, targets):
    """prim 과 targets(강체·articulation) 사이 충돌을 끈다."""
    from pxr import Sdf, UsdPhysics

    rel = UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel()
    for t in targets:
        rel.AddTarget(Sdf.Path(str(t)))


def _add_mir(stage, root: str, pos, yaw_deg: float, mir_usd: str, body_center_x: float) -> dict:
    """MiR250 USD 를 root/MiR 로 reference. pos = 차체 중심(바닥). base_link 원점은 구동 바퀴 축이라 그만큼 옮긴다."""
    from pxr import Gf, UsdGeom

    R = _rot(yaw_deg)
    base_pos = np.asarray(pos, float) - R @ np.array([body_center_x, 0.0, 0.0])
    mir = UsdGeom.Xform.Define(stage, f"{root}/MiR")
    mir.GetPrim().GetReferences().AddReference(str(mir_usd))
    mir.ClearXformOpOrder()  # 에셋 루트에 자세가 있어도 여기서 덮어씀
    mir.AddTranslateOp().Set(Gf.Vec3d(*map(float, base_pos)))
    mir.AddRotateZOp().Set(float(yaw_deg))
    stage.Load(mir.GetPath())  # stage 가 LoadNone 이어도 로봇은 전부 로드
    return {"mir": f"{root}/MiR", "base_link": _find_base_link(stage, f"{root}/MiR")}


def build_robot_a(
    stage,
    root: str,
    pos,
    yaw_deg: float,
    cfg: RobotAConfig,
    role: Role,
    crate: CrateState,
    mir_usd: str | None = None,
    mir_body_center_x: float = -0.004485,
) -> dict:
    """적재 로봇 1대 (A 또는 B). pos = 차체 중심(바닥 높이), yaw_deg = 진행 방향.

    구조 (중첩 강체를 피하려고 모두 형제 prim):
      root/Chassis  상자 차체 모드: 키네마틱 강체 = MiR250 상자 + 모듈 프레임 + 레인 가이드 2장 + 스토퍼 + Dock 기준점들
                    MiR 모드     : 동적 강체 = 모듈 프레임 + 가이드 + 스토퍼 + Dock 기준점 (MiR 차체는 root/MiR)
      root/MiR      (MiR 모드) MiR250 articulation reference. 구동 바퀴 left/right_wheel_joint
      root/Mount    (MiR 모드) FixedJoint MiR base_link ↔ Chassis. articulation 밖 관절(excludeFromArticulation)
      root/Lane     키네마틱 강체 + 표면 속도 (단일 레인 롤러면, 로컬 X 방향). MiR 모드에서는 매 스텝
                    IsaacConveyorRuntime.sync_lane() 으로 Chassis 자세를 따라간다
      root/Crate    동적 강체 상자, 가로 (crate 가 NONE 이 아니면 생성), 수확 로봇 쪽 끝에 대기
      root/Lock     FixedJoint Chassis↔Crate : 주행 중 고정, 이송 직전에 해제
    Dock_Front / Dock_Rear: 차체 앞끝·뒤끝 중심. 스테이션에는 나간 쪽 끝이 아니라 정면(Dock_Front)으로 댄다.
    mir_body_center_x: MiR base_link 원점 → 차체 메시 중심 X (mir250_asset.MIR250.body_center_x)
    """
    Gf, _, UsdGeom, UsdPhysics = _usd()
    role = Role(role)
    UsdGeom.Xform.Define(stage, root)
    R = _rot(yaw_deg)
    pos = np.asarray(pos, float)
    info = {"root": root, "role": role.value, "chassis": f"{root}/Chassis", "lane": f"{root}/Lane",
            "crate_state": CrateState(crate).value, "base": "box" if mir_usd is None else "mir250"}

    chassis = _kinematic_body(stage, f"{root}/Chassis", pos, yaw_deg)
    body_color = (0.22, 0.24, 0.27) if role is Role.FRONT else (0.27, 0.22, 0.24)
    if mir_usd is None:
        _box(stage, f"{root}/Chassis/MiR250", (0, 0, cfg.base_h / 2), (cfg.base_len, cfg.base_wid, cfg.base_h), body_color)
    else:
        # 모듈은 MiR 에 관절로 붙어 같이 움직이는 동적 강체 (키네마틱이면 바퀴 주행을 따라가지 못함)
        chassis.GetPrim().GetAttribute("physics:kinematicEnabled").Set(False)
        UsdPhysics.MassAPI.Apply(chassis.GetPrim()).CreateMassAttr(cfg.module_mass)
        info.update(_add_mir(stage, root, pos, yaw_deg, mir_usd, mir_body_center_x))
        mount = UsdPhysics.FixedJoint.Define(stage, f"{root}/Mount")
        mount.CreateBody0Rel().SetTargets([info["base_link"]])
        mount.CreateBody1Rel().SetTargets([chassis.GetPath()])
        mount.CreateLocalPos0Attr(Gf.Vec3f(float(mir_body_center_x), 0, 0))
        mount.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        mount.CreateExcludeFromArticulationAttr(True)
        info["mount"] = f"{root}/Mount"
    _box(stage, f"{root}/Chassis/ModuleFrame", (0, 0, cfg.base_h + (cfg.module_h - 0.03) / 2), (cfg.base_len, cfg.module_wid, cfg.module_h - 0.03), (0.45, 0.47, 0.50))
    guide_h = 0.04
    for i, gy in enumerate([cfg.lane_width / 2 + 0.004, -cfg.lane_width / 2 - 0.004]):
        _box(stage, f"{root}/Chassis/Guide_{i}", (0, gy, cfg.lane_z + guide_h / 2), (cfg.base_len, 0.008, guide_h), (0.9, 0.5, 0.1))
    # 스토퍼: 수확 로봇 쪽 끝 (상자가 그쪽 끝에 기대어 대기)
    sx = -role.sign * (cfg.base_len / 2 - cfg.crate_end_margin / 2)
    _box(stage, f"{root}/Chassis/Stopper", (sx, 0, cfg.lane_z + 0.015), (cfg.crate_end_margin, cfg.lane_width, 0.03), (0.8, 0.1, 0.1))
    for name, dx in (("Dock_Front", +cfg.base_len / 2), ("Dock_Rear", -cfg.base_len / 2)):
        UsdGeom.Xform.Define(stage, f"{root}/Chassis/{name}")
        UsdGeom.Xformable(stage.GetPrimAtPath(f"{root}/Chassis/{name}")).AddTranslateOp().Set(Gf.Vec3d(dx, 0, 0))

    lane = _belt(stage, f"{root}/Lane", pos, yaw_deg, cfg.base_len, cfg.lane_width - 0.004, cfg.lane_z)
    if mir_usd is not None:
        # 레인 윗면 바로 아래가 모듈 프레임, MiR 레이저 덮개가 차체 윗면보다 7 mm 높다 → 붙어 있는 부품끼리 충돌 끔
        _filter_pairs(chassis.GetPrim(), [info["mir"]])
        _filter_pairs(lane.GetPrim(), [info["mir"], chassis.GetPath()])
    if CrateState(crate) != CrateState.NONE:
        rest = np.array([cfg.crate_rest_x(role), 0.0, cfg.lane_z])
        build_crate(stage, f"{root}/Crate", pos + R @ rest, cfg, yaw_deg)
        lock = UsdPhysics.FixedJoint.Define(stage, f"{root}/Lock")
        lock.CreateBody0Rel().SetTargets([chassis.GetPath()])
        lock.CreateBody1Rel().SetTargets([f"{root}/Crate"])
        lock.CreateLocalPos0Attr(Gf.Vec3f(*map(float, rest)))
        lock.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        lock.CreateJointEnabledAttr(True)
        lock.CreateExcludeFromArticulationAttr(True)  # 런타임에 끄고 켜므로 articulation 에 들어가면 안 됨
        info.update(crate=f"{root}/Crate", lock=f"{root}/Lock")
    return info


def build_station(stage, root: str, dock_pos, dock_yaw_deg: float, cfg: RobotAConfig, n_empty: int = 3) -> dict:
    """수거 스테이션: 로봇 레인과 같은 높이의 양방향 벨트 1줄 + 입구 깔때기 + 옆 밀기 장치 + 수거·공급 영역.

    dock_pos/dock_yaw: 적재 로봇이 도킹했을 때 로봇 앞끝 중심(Dock_Front) 의 목표 자세.
    벨트 로컬 +X = 로봇에서 멀어지는 방향 (in = +X 로 당김, out = -X 로 밀어줌).
    벨트 안쪽 끝(교환 위치) 옆으로 +Y 쪽 = 수거(Collect), -Y 쪽 = 빈 상자 공급(Supply).
    """
    _, _, UsdGeom, _ = _usd()
    UsdGeom.Xform.Define(stage, root)
    R = _rot(dock_yaw_deg)
    dock = np.asarray(dock_pos, float)
    belt_len = 0.9
    gap = 0.01  # 로봇 레인 끝과 스테이션 벨트 사이 틈
    swap_x = gap + belt_len - 0.03 - cfg.crate[0] / 2  # 교환 위치 (상자 중심)
    side_y = cfg.crate[1] + 0.10  # 교환 위치 ~ 수거/공급 영역 중심 (옆으로)
    info = {"root": root, "dock_pos": dock.tolist(), "dock_yaw_deg": dock_yaw_deg, "belt": f"{root}/Belt", "empties": []}
    info["swap_pos"] = (dock + R @ np.array([swap_x, 0, cfg.lane_z])).tolist()
    info["collect_pos"] = (dock + R @ np.array([swap_x, side_y, cfg.lane_z])).tolist()
    info["supply_pos"] = (dock + R @ np.array([swap_x, -side_y, cfg.lane_z])).tolist()

    frame_w = cfg.lane_width + 2 * side_y
    _box(stage, f"{root}/Frame", dock + R @ np.array([gap + belt_len / 2, 0, (cfg.lane_z - 0.03) / 2]), (belt_len, frame_w, cfg.lane_z - 0.03), (0.6, 0.62, 0.65))
    # 입구 가이드 (교환 위치 앞까지만. 교환 위치 옆은 밀기 장치가 지나가야 하므로 비움)
    glen = swap_x - cfg.crate[0] / 2 - gap - 0.02
    for i, gy in enumerate([cfg.lane_width / 2 + 0.004, -cfg.lane_width / 2 - 0.004]):
        _box(stage, f"{root}/Guide_{i}", dock + R @ np.array([gap + 0.02 + glen / 2, gy, cfg.lane_z + 0.02]), (glen, 0.008, 0.04), (0.9, 0.5, 0.1))
    _box(stage, f"{root}/EndStop", dock + R @ np.array([gap + belt_len + 0.01, 0, cfg.lane_z + 0.03]), (0.02, frame_w, 0.06), (0.8, 0.1, 0.1))
    _box(stage, f"{root}/Pusher", dock + R @ np.array([swap_x, -cfg.lane_width / 2 - 0.03, cfg.lane_z + 0.04]), (cfg.crate[0], 0.02, 0.06), (0.2, 0.4, 0.8), collider=False)
    _belt(stage, f"{root}/Belt", dock + R @ np.array([gap + belt_len / 2, 0, 0]), dock_yaw_deg, belt_len, cfg.lane_width - 0.004, cfg.lane_z)
    # 빈 상자 재고: 공급 영역에 쌓음 (스택 높이 = 상자 높이 + 1 cm 씩)
    for k in range(n_empty):
        p = f"{root}/EmptyCrate_{k}"
        build_crate(stage, p, np.array(info["supply_pos"]) + np.array([0, 0, k * (cfg.crate[2] + 0.01)]), cfg, dock_yaw_deg, color=(0.55, 0.55, 0.55))
        info["empties"].append(p)
    return info


def build_demo_stage(out_path: str, cfg: RobotAConfig | None = None, f: Formation | None = None,
                     mir_usd: str | None = None) -> dict:
    """데모 씬 두 가지를 한 스테이지에. mir_usd 를 주면 적재 로봇 차체가 MiR250 articulation.

    /World/Station + /World/RobotA : 로봇 A 가 가득 찬 상자로 스테이션에 도킹한 상태 (12단계 교환 확인용)
    /World/Formation : 통로 안 대형 [RobotB(채우는 중)] — [Harvester 자리표시] — (A 는 교환하러 나감)
    """
    import os

    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    cfg = cfg or RobotAConfig()
    f = f or Formation()
    out_path = str(project_path(out_path))
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    stage = Usd.Stage.CreateNew(out_path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    _box(stage, "/World/Ground", (0, 0, -0.01), (10, 8, 0.02), (0.7, 0.7, 0.68))

    station = build_station(stage, "/World/Station", (1.5, 0.0, 0.0), 0.0, cfg)
    # 로봇 A: 앞끝(Dock_Front)이 스테이션 도킹점에 오도록 → 차체 중심 = dock - base_len/2
    if mir_usd is not None:  # reference 는 씬 파일 기준 상대 경로로 (폴더째 옮겨도 열리게)
        mir_usd = relative_asset_path(mir_usd, out_path)
    robot_a = build_robot_a(stage, "/World/RobotA", (1.5 - cfg.base_len / 2, 0.0, 0.0), 0.0, cfg, Role.FRONT, CrateState.FULL,
                            mir_usd=mir_usd)

    # 대형: 수확 로봇 중심 (-2, -2), 진행 방향 +X
    hx, hy = -2.0, -2.0
    UsdGeom.Xform.Define(stage, "/World/Formation")
    _box(stage, "/World/Formation/Harvester", (hx, hy, 0.556 / 2), (f.harvester_len, 0.50, 0.556), (0.3, 0.5, 0.3))
    _box(stage, "/World/Formation/ArmBase", (hx + f.arm_x, hy, f.arm_base_z + 0.05), (0.12, 0.12, 0.10), (0.9, 0.9, 0.9), collider=False)
    robot_b = build_robot_a(stage, "/World/Formation/RobotB", (hx + f.robot_center_x(Role.REAR, cfg), hy, 0.0), 0.0, cfg,
                            Role.REAR, CrateState.FILLING, mir_usd=mir_usd)
    stage.GetRootLayer().Save()
    return {"robot_a": robot_a, "robot_b": robot_b, "station": station, "harvester_xy": [hx, hy]}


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
        """Phase 1 주행: 차체와 레인 키네마틱 강체를 같은 자세로 옮긴다 (로봇 A·B 공통). 상자 차체 모드 전용."""
        if info.get("base") == "mir250":
            raise ValueError("MiR 모드는 바퀴로 주행한다 (formation_drive.py). 레인은 sync_lane() 으로 따라가게 할 것")
        try:
            from isaacsim.core.prims import SingleRigidPrim
        except ImportError:
            from omni.isaac.core.prims import RigidPrim as SingleRigidPrim
        yaw = np.deg2rad(yaw_deg)
        q = np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
        SingleRigidPrim(info["chassis"]).set_world_pose(position=np.asarray(pos), orientation=q)
        SingleRigidPrim(info["lane"]).set_world_pose(position=np.asarray(pos), orientation=q)

    def sync_lane(self, info: dict):
        """MiR 모드: 키네마틱 레인을 Chassis(MiR 에 붙은 모듈) 자세로 옮긴다. world.step() 마다 한 번."""
        try:
            from isaacsim.core.prims import SingleRigidPrim
        except ImportError:
            from omni.isaac.core.prims import RigidPrim as SingleRigidPrim
        cache = self.__dict__.setdefault("_prims", {})
        for key in ("chassis", "lane"):
            if info[key] not in cache:
                cache[info[key]] = SingleRigidPrim(info[key])
        p, q = cache[info["chassis"]].get_world_pose()
        cache[info["lane"]].set_world_pose(position=p, orientation=q)

    def scripted_transfer(self, crate_path: str, start_xyz, end_xyz, settle_s: float = 0.5):
        """상자를 start → end 로 벨트 속도에 맞춰 이동 후 물리로 되돌린다 (옆 밀기·공급에도 같이 쓴다)."""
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

    ap = argparse.ArgumentParser(description="적재 로봇 A·B + 수거 스테이션 테스트 씬 생성")
    ap.add_argument("--out", default="out/robot_a_station.usd")
    ap.add_argument("--mir", action="store_true", help="차체를 MiR250 articulation 으로 (out/mir250.usd 가 없으면 생성)")
    ap.add_argument("--mir-usd", default=None, help="MiR250 USD 경로 (기본: mir250_asset.DEFAULT_USD)")
    a = ap.parse_args()
    a.out = str(project_path(a.out))
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    mir = None
    if a.mir or a.mir_usd:
        from mir250_asset import DEFAULT_USD, ensure_usd

        mir = a.mir_usd or str(ensure_usd(DEFAULT_USD))
    info = build_demo_stage(a.out, mir_usd=mir)
    with open(os.path.splitext(a.out)[0] + "_info.json", "w", encoding="utf-8") as fp:
        json.dump(info, fp, ensure_ascii=False, indent=1)
    print(f"[robot_a_conveyor] {a.out} 생성")
