"""[L9 심화 미션] 뷰포트에서 타겟 따라가기

실행: isaac_python L9_follow_target_taewon.py
"""

from pathlib import Path

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. Isaac 모듈 import (앱을 켠 뒤에)
# ============================================================
import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.objects import VisualCuboid
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.utils.rotations import euler_angles_to_quat
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver

BASE_DIR = Path(__file__).resolve().parents[1]
ROBOT_USD = BASE_DIR / "robot" / "m0609_rg2_d455.usd"
URDF_PATH = BASE_DIR / "robot" / "m0609_rg2.urdf"
DESCRIPTION_PATH = BASE_DIR / "descriptor" / "m0609_robot_description.yaml"

ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
TCP_FRAME = "gripper_center"
HOME_DEG = [0, 0, 90, 0, 90, 0]
DOWN_ORIENT = euler_angles_to_quat(np.radians([180, 0, 0]))

ik_solver = LulaKinematicsSolver(
    robot_description_path=str(DESCRIPTION_PATH),
    urdf_path=str(URDF_PATH),
)
HOME_TCP_POS, _ = ik_solver.compute_forward_kinematics(TCP_FRAME, np.radians(HOME_DEG))


# ------------------------------------------------------------
# (가) Task: 바닥 + M0609(그리퍼 열림) + 빨간 타겟(VisualCuboid)
# ------------------------------------------------------------
class FollowTargetTask(BaseTask):
    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        scene.add_default_ground_plane()

        add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
        gripper = ParallelGripper(
            end_effector_prim_path="/World/m0609_rg2_d455/gripper_body",
            joint_prim_names=["finger_joint"],
            joint_opened_positions=np.array([0.0]),
            joint_closed_positions=np.array([1.0]),
            use_mimic_joints=True,
        )
        self._robot = scene.add(
            SingleManipulator(
                prim_path="/World/m0609_rg2_d455",
                name="m0609",
                end_effector_prim_path="/World/m0609_rg2_d455/gripper_body",
                gripper=gripper,
            )
        )
        self._target = scene.add(
            VisualCuboid(
                prim_path="/World/Target",
                name="target",
                position=HOME_TCP_POS,
                orientation=DOWN_ORIENT,
                size=0.04,
                color=np.array([1.0, 0.0, 0.0]),
            )
        )
        self._task_objects[self._robot.name] = self._robot
        self._task_objects[self._target.name] = self._target

    def post_reset(self):
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, np.radians(HOME_DEG)):
            home[self._robot.get_dof_index(name)] = angle
        self._robot.set_joint_positions(home)
        self._robot.gripper.set_joint_positions(self._robot.gripper.joint_opened_positions)
        self._target.set_world_pose(position=HOME_TCP_POS, orientation=DOWN_ORIENT)

    def get_observations(self):
        target_pos, target_orient = self._target.get_world_pose()
        return {
            self._robot.name: {"joint_positions": self._robot.get_joint_positions()},
            self._target.name: {"position": target_pos, "orientation": target_orient},
        }

    def get_params(self):
        return {
            "robot_name": {"value": self._robot.name},
            "target_name": {"value": self._target.name},
        }


# ------------------------------------------------------------
# (나) Controller: 매 프레임 IK 계산 + 팔 형태 유지 + 도달 불가 시 대기
# ------------------------------------------------------------
class FollowTargetController(BaseController):
    def __init__(self, name, arm_indices):
        super().__init__(name)
        self._arm_indices = arm_indices
        self.reset()

    def reset(self):
        self._last_action = ArticulationAction(
            joint_positions=np.radians(HOME_DEG),
            joint_indices=self._arm_indices,
        )
        self.following = True

    @staticmethod
    def _is_valid_posture(joints_rad: np.ndarray) -> bool:
        # 홈 자세(90-90)와 같은 팔 형태 유지: joint_3(팔꿈치), joint_5(손목)가 양수 방향 유지
        deg = np.degrees(joints_rad)
        return deg[2] > 5.0 and deg[4] > 5.0

    def forward(self, current_arm, target_pos, target_orient):
        # 1) 현재 자세 근처에서 IK 계산
        joints, success = ik_solver.compute_inverse_kinematics(
            TCP_FRAME,
            target_pos,
            target_orient,
            warm_start=current_arm,
        )

        # 2) 실패했거나 팔 형태가 뒤집혔으면 홈 자세 기준으로 다시 계산해 형태 유지
        if not success or not self._is_valid_posture(joints):
            home_joints, home_ok = ik_solver.compute_inverse_kinematics(
                TCP_FRAME,
                target_pos,
                target_orient,
                warm_start=np.radians(HOME_DEG),
            )
            if home_ok and self._is_valid_posture(home_joints):
                joints, success = home_joints, True
            elif not home_ok:
                success = False

        if success and self._is_valid_posture(joints):
            self.following = True
            self._last_action = ArticulationAction(
                joint_positions=joints,
                joint_indices=self._arm_indices,
            )
        else:
            # 쓸 답이 없으면 마지막 명령 유지 (그 자리에서 기다림)
            self.following = False

        return self._last_action


# ------------------------------------------------------------
# (다) 등록과 준비
# ------------------------------------------------------------
world = World(
    stage_units_in_meters=1.0,
    physics_dt=1.0 / 120.0,
    rendering_dt=1.0 / 60.0,
)
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

task = FollowTargetTask(name="follow_target")
world.add_task(task)
world.reset()

params = task.get_params()
robot_name = params["robot_name"]["value"]
target_name = params["target_name"]["value"]

robot = world.scene.get_object(robot_name)
arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
controller = FollowTargetController("follow_controller", arm_indices=arm)

# ============================================================
# 3. 메인 루프
# ============================================================
reset_needed = False
prev_following = None

while simulation_app.is_running():
    world.step(render=True)

    if world.is_stopped() and not reset_needed:
        reset_needed = True

    if world.is_playing():
        if reset_needed:
            world.reset()
            controller.reset()
            prev_following = None
            reset_needed = False
            print("reset 완료: 처음부터 다시 시작")

        observations = world.get_observations()
        current_arm = observations[robot_name]["joint_positions"][arm]
        target_pos = observations[target_name]["position"]
        target_orient = observations[target_name]["orientation"]

        action = controller.forward(current_arm, target_pos, target_orient)
        robot.apply_action(action)

        if controller.following != prev_following:
            state_str = "따라감" if controller.following else "기다림 (IK 해 없음 / 자세 한계)"
            print(
                f"시각 {world.current_time:5.2f} s | 상태: {state_str} "
                f"| 타겟 ({target_pos[0]:.2f}, {target_pos[1]:.2f}, {target_pos[2]:.2f})"
            )
            prev_following = controller.following

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
