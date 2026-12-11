"""[L9 심화 미션] 타겟 따라가기: 빨간 타겟을 움직이고 돌리면 로봇 TCP 가 실시간으로 따라간다

실행: isaac_python L9_ik.py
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
from isaacsim.core.utils.rotations import rot_matrix_to_quat
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver

# 파일 경로
M0609_DIR = Path(__file__).resolve().parents[1]
ROBOT_USD = f"{M0609_DIR}/robot/m0609_rg2_d455.usd"
URDF_PATH = f"{M0609_DIR}/robot/m0609_rg2.urdf"
DESCRIPTION_PATH = f"{M0609_DIR}/descriptor/m0609_robot_description.yaml"

# 로봇 / 타겟 설정
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = [0, 0, 90, 0, 90, 0]
HOME_RAD = np.radians(HOME_DEG)
TCP_FRAME = "gripper_center"
TARGET_SIZE = 0.04  # 한 변 4 cm

# IK 계산기 및 홈 자세 TCP 위치·자세 계산 (홈 자세에서 그리퍼가 아래를 향함)
ik_solver = LulaKinematicsSolver(
    robot_description_path=DESCRIPTION_PATH,
    urdf_path=URDF_PATH,
)
HOME_TCP, _home_rot = ik_solver.compute_forward_kinematics(TCP_FRAME, HOME_RAD)
DOWN_ORIENT = rot_matrix_to_quat(_home_rot)


# ============================================================
# (가) Task: 바닥 + M0609(+RG2 그리퍼 열림) + 빨간 타겟
# ============================================================
class FollowTargetTask(BaseTask):
    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        scene.add_default_ground_plane()

        add_reference_to_stage(usd_path=ROBOT_USD, prim_path="/World/m0609_rg2_d455")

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
                position=HOME_TCP,
                orientation=DOWN_ORIENT,
                size=TARGET_SIZE,
                color=np.array([1.0, 0.0, 0.0]),
            )
        )

        self._task_objects[self._robot.name] = self._robot
        self._task_objects[self._target.name] = self._target

    def post_reset(self):
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, HOME_RAD):
            home[self._robot.get_dof_index(name)] = angle
        self._robot.set_joint_positions(home)
        self._robot.gripper.set_joint_positions(self._robot.gripper.joint_opened_positions)
        self._target.set_world_pose(position=HOME_TCP, orientation=DOWN_ORIENT)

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


# ============================================================
# (나) Controller: 매 프레임 IK 로 타겟 추적 + 팔 형태 유지
# ============================================================
class FollowTargetController(BaseController):
    def __init__(self, name, arm_indices):
        super().__init__(name)
        self._arm_indices = arm_indices
        self.reset()

    def reset(self):
        self._last_joints = HOME_RAD.copy()
        self.tracking = True  # 따라가는 중인지 (쓸 답이 있었는지)

    def _is_valid_pose(self, joints):
        """홈 자세(joint_3, joint_5 가 90 deg)와 같은 팔 형태(양수)를 유지하는지 확인"""
        return (joints[2] > 0.0) and (joints[4] > 0.0)

    def forward(self, current_arm, target_pos, target_orient):
        joints, success = ik_solver.compute_inverse_kinematics(
            TCP_FRAME,
            target_pos,
            target_orient,
            warm_start=current_arm,
        )

        if success and self._is_valid_pose(joints):
            self._last_joints = joints.copy()
            self.tracking = True
        else:
            self.tracking = False

        return ArticulationAction(
            joint_positions=self._last_joints,
            joint_indices=self._arm_indices,
        )


# ============================================================
# (다) 등록과 준비
# ============================================================
world = World(stage_units_in_meters=1.0)
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

task = FollowTargetTask(name="follow_target_env")
world.add_task(task)
world.reset()

params = task.get_params()
robot_name = params["robot_name"]["value"]
target_name = params["target_name"]["value"]
robot = world.scene.get_object(robot_name)
arm = [robot.get_dof_index(name) for name in ARM_JOINTS]

controller = FollowTargetController("follow_target_controller", arm_indices=arm)

# ============================================================
# 3. 메인 루프
# ============================================================
reset_needed = False
last_tracking = None
while simulation_app.is_running():
    world.step(render=True)

    if world.is_stopped() and not reset_needed:
        reset_needed = True
    if world.is_playing():
        if reset_needed:
            world.reset()
            controller.reset()
            last_tracking = None
            reset_needed = False
            print("reset 완료: 처음부터 다시 시작")

        observations = world.get_observations()
        current_arm = observations[robot_name]["joint_positions"][arm]
        target_pos = observations[target_name]["position"]
        target_orient = observations[target_name]["orientation"]

        action = controller.forward(current_arm, target_pos, target_orient)
        robot.apply_action(action)

        if controller.tracking != last_tracking:
            status = "따라감" if controller.tracking else "기다림"
            print(f"시각 {world.current_time:5.2f} s | {status} | 타겟 x {target_pos[0]:5.2f} y {target_pos[1]:5.2f} z {target_pos[2]:5.2f} m")
            last_tracking = controller.tracking

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
