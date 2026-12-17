"""Isaac Lab 씬: M0609 + 최종 그리퍼 (고정 베이스) + 목표 체인 1개 + 장애물 체인 K개 + 베드 판 1개.

MiR250·아웃리거 없음. 체인 USD 는 envs/berry_chain.py --build 로 만든 RL/assets/berry_chain_*.usd 를
환경마다 무작위로 고른다 (MultiUsdFileCfg, replicate_physics=False). 위치·기울기 랜덤화는 환경(Task 9) 리셋에서 한다.
Isaac Lab 2.3 계열 (Isaac Sim 5.1.0) 기준. RL/ 과 RL/deps 가 sys.path 에 있어야 한다 (학습 스크립트가 넣는다).
"""
from __future__ import annotations

from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils import configclass

from hrl_harvest.config import load_config
from strawberry_harvest.m0609_kinematics import (  # deps/ 복사본 (순수 numpy)
    ARM_JOINTS,
    DEFAULT_WARM_START_RAD,
    GRIPPER_JOINT,
    PAD_JOINTS,
)

RL_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = RL_DIR.parents[2]
ROBOT_USD = REPO_DIR / "isaac_ws" / "isaacpjt" / "M0609" / "robot" / "m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd"
ASSETS_DIR = RL_DIR / "assets"

# 배치 (로봇 base_link 기준, m) — 제안값. 베드 앞면이 로봇 +X 쪽, 딸기는 베드 앞 가장자리에서 매달린다.
BED_SIZE = (0.30, 1.00, 0.05)           # (x 폭, y 길이, z 두께)
BED_TOP_Z = 0.45                         # Substrate 윗면 높이 (0.4557 m)에 맞춤
BED_FRONT_X = 0.65                       # 실제 프로젝트 1.30m 통로 기준 로봇 중심↔베드 작업 거리 (0.65 m)
CHAIN_ANCHOR = (BED_FRONT_X - 0.09, 0.0, BED_TOP_Z)  # 최대 기울기(35°) 체인도 벽(x=0.65)과 겹치지 않도록 벽 앞 9 cm에 고정
OBSTACLE_SPACING_Y = 0.04                # 장애물 체인 y 간격 기준 (주차 시 2.5배, 실제 배치는 리셋에서)
# 쓰지 않는 장애물 체인을 치워 두는 곳: 지면 위(고정점 높이 = 베드 윗면), 로봇 뒤쪽(-X) 팔 도달 범위(~0.9 m) 밖.
# 지면(PhysX 반공간) 아래에 두면 링크·과실이 지면을 파고들어 스폰·주차 때 튄다. 환경 간격(env_spacing)은 이 거리보다 넉넉히 (Task 9).
PARKED_X = -1.5
PARKED_Z = BED_TOP_Z
# TODO(verify-isaaclab): 고정 루트 체인을 리셋에서 옮기는 것(고정 베이스 아티큘레이션에 write_root_pose_to_sim)이
#   실제로 고정점을 옮기는지 Task 9 에서 확인


def chain_usd_paths(assets_dir: Path = ASSETS_DIR) -> list[str]:
    paths = sorted(Path(assets_dir).glob("berry_chain_[0-9][0-9][0-9].usd"))
    if not paths:
        raise FileNotFoundError(
            f"체인 USD 가 없습니다: {assets_dir}/berry_chain_*.usd — 먼저 envs/berry_chain.py --build 를 실행하세요 (README)."
        )
    return [str(p) for p in paths]


def chain_cfg(prim_name: str, pos: tuple, usd_paths: list[str]) -> ArticulationCfg:
    """체인 1개. 스프링 강성·감쇠는 USD 값(드라이브)을 그대로 쓴다 (stiffness/damping=None)."""
    return ArticulationCfg(
        prim_path=f"{{ENV_REGEX_NS}}/{prim_name}",
        spawn=sim_utils.MultiUsdFileCfg(  # TODO(verify-isaaclab): 2.3 의 MultiUsdFileCfg 인자 (usd_path 리스트, random_choice)
            usd_path=usd_paths,
            random_choice=True,
            activate_contact_sensors=False,
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=32,
                solver_velocity_iteration_count=4,
                fix_root_link=True,  # TODO(verify-isaaclab): 루트 링크(anchor)를 스폰 위치에서 월드에 고정하는지
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(pos=pos, joint_pos={"joint_.*": 0.0}),
        actuators={
            # TODO(verify-isaaclab): stiffness/damping=None 이면 USD 드라이브 값을 쓰는지 (단위 deg->rad 변환 포함)
            "stem": ImplicitActuatorCfg(joint_names_expr=["joint_[0-9]+"], stiffness=None, damping=None),
        },
    )


ROBOT_CFG = ArticulationCfg(
    prim_path="{ENV_REGEX_NS}/Robot",
    spawn=sim_utils.UsdFileCfg(
        usd_path=str(ROBOT_USD),
        activate_contact_sensors=True,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True, max_depenetration_velocity=1.0),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            solver_position_iteration_count=16,
            solver_velocity_iteration_count=1,
            fix_root_link=True,  # TODO(verify-isaaclab): 2.3 에서 fix_root_link 지원·USD 에 이미 고정 조인트가 있을 때 동작
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.0),
        joint_pos={
            **{j: float(q) for j, q in zip(ARM_JOINTS, DEFAULT_WARM_START_RAD)},
            GRIPPER_JOINT: 0.0,
        },
    ),
    actuators={
        # 이득은 제안값. TODO(verify-isaaclab): 로봇 USD 의 드라이브 값과 비교해 조정
        "arm": ImplicitActuatorCfg(joint_names_expr=list(ARM_JOINTS), stiffness=800.0, damping=80.0),
        "gripper": ImplicitActuatorCfg(joint_names_expr=[GRIPPER_JOINT], stiffness=200.0, damping=20.0),
        # 스펀지 prismatic 패드: USD 드라이브 값 사용
        "pads": ImplicitActuatorCfg(joint_names_expr=list(PAD_JOINTS), stiffness=None, damping=None),
        # TODO(verify-isaaclab): 니퍼 mimic 조인트 등 위에 없는 조인트가 있으면 경고/오류 여부 확인
    },
)


@configclass
class HarvestSceneCfg(InteractiveSceneCfg):
    """목표 체인 1개 + 장애물 체인 obs_obstacles_k 개 (obstacle_0..K-1, __post_init__ 에서 추가)."""

    replicate_physics: bool = False  # 환경마다 다른 체인 USD 를 쓰므로 필요

    ground = AssetBaseCfg(
        prim_path="/World/ground",
        spawn=sim_utils.GroundPlaneCfg(),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, -0.5543)),
    )
    light = AssetBaseCfg(
        prim_path="/World/light", spawn=sim_utils.DomeLightCfg(intensity=2000.0, color=(0.9, 0.9, 0.9))
    )
    mir250_base = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/MiR250",
        spawn=sim_utils.UsdFileCfg(usd_path=str(ASSETS_DIR / "mir250_pedestal.usd")),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, -0.5543)),
    )
    robot: ArticulationCfg = ROBOT_CFG
    bed = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Bed",
        spawn=sim_utils.CuboidCfg(
            size=(BED_SIZE[0], BED_SIZE[1], BED_TOP_Z + 0.5543),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.75, 0.75, 0.75)),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(
            pos=(BED_FRONT_X + 0.5 * BED_SIZE[0], 0.0, 0.5 * (BED_TOP_Z - 0.5543))
        ),
    )
    target_chain: ArticulationCfg | None = None

    def __post_init__(self):
        # TODO(verify-isaaclab): configclass 인스턴스에 동적으로 붙인 속성을 InteractiveScene 이 엔티티로 읽는지
        usd = chain_usd_paths()
        k = load_config().obs_obstacles_k
        self.target_chain = chain_cfg("TargetChain", CHAIN_ANCHOR, usd)
        for i in range(k):
            pos = (PARKED_X, OBSTACLE_SPACING_Y * 2.5 * (i - 0.5 * (k - 1)), PARKED_Z)  # 주차 위치 (지면 위)
            setattr(self, f"obstacle_{i}", chain_cfg(f"Obstacle_{i}", pos, usd))
