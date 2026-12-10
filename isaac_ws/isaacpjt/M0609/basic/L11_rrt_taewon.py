"""[L11 연습 문제] RRT 로 고정 장애물(벽) 피하며 pick and place

실행: isaac_python L11_rrt_taewon.py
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
import lula
import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.utils.rotations import euler_angles_to_quat
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.robot_motion.motion_generation import (
    LulaCSpaceTrajectoryGenerator,
    LulaKinematicsSolver,
    LulaTaskSpaceTrajectoryGenerator,
    RRT,
)
from isaacsim.robot_motion.motion_generation.lula.utils import get_pose3

BASE_DIR = Path(__file__).resolve().parents[1]
ROBOT_USD = BASE_DIR / "robot" / "m0609_rg2_d455.usd"
URDF_PATH = BASE_DIR / "robot" / "m0609_rg2.urdf"
DESCRIPTION_PATH = BASE_DIR / "descriptor" / "m0609_robot_description.yaml"
RRT_CONFIG_PATH = BASE_DIR / "descriptor" / "m0609_rrt_planner.yaml"

ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
TCP_FRAME = "gripper_center"
HOME_DEG = [0, 0, 90, 0, 90, 0]

WALL_POS = np.array([0.60, 0.00, 0.125])
WALL_SCALE = np.array([0.30, 0.04, 0.25])  # [앞뒤, 두께, 높이]
PICK_POS = np.array([0.45, 0.20, 0.02575])
PLACE_POS = np.array([0.45, -0.25, 0.02575])
CUBE_SIZE = 0.0515
ABOVE_Z = 0.200
GRASP_Z = 0.041
DOWN_ORIENT = euler_angles_to_quat(np.radians([180, 0, 0]))

DT = 1.0 / 60.0
SPEED_SCALE = 0.3
TOLERANCE_DEG = 1.0
GRIPPER_FRAMES = 60

# ------------------------------------------------------------
# 계산기 준비: IK, 직선(Task-Space) Trajectory, C-Space Trajectory, RRT
# ------------------------------------------------------------
ik_solver = LulaKinematicsSolver(
    robot_description_path=str(DESCRIPTION_PATH),
    urdf_path=str(URDF_PATH),
)
ts_gen = LulaTaskSpaceTrajectoryGenerator(
    robot_description_path=str(DESCRIPTION_PATH),
    urdf_path=str(URDF_PATH),
)
ts_gen.set_c_space_velocity_limits(np.array(ts_gen.get_c_space_velocity_limits()) * SPEED_SCALE)
ts_gen.set_c_space_acceleration_limits(np.array(ts_gen.get_c_space_acceleration_limits()) * SPEED_SCALE)

cs_gen = LulaCSpaceTrajectoryGenerator(
    robot_description_path=str(DESCRIPTION_PATH),
    urdf_path=str(URDF_PATH),
)
cs_gen.set_c_space_velocity_limits(np.array(cs_gen.get_c_space_velocity_limits()) * SPEED_SCALE)
cs_gen.set_c_space_acceleration_limits(np.array(cs_gen.get_c_space_acceleration_limits()) * SPEED_SCALE)

rrt = RRT(
    robot_description_path=str(DESCRIPTION_PATH),
    urdf_path=str(URDF_PATH),
    rrt_config_path=str(RRT_CONFIG_PATH),
)


def solve_ik_deg(label: str, pos: np.ndarray) -> np.ndarray:
    joints_rad, success = ik_solver.compute_inverse_kinematics(
        TCP_FRAME, pos, DOWN_ORIENT, warm_start=np.radians(HOME_DEG)
    )
    if not success:
        raise RuntimeError(f"IK 해 없음 ({label}): {pos}")
    deg = np.degrees(joints_rad)
    print(
        f"IK | {label} | 목표 x {pos[0]:.2f} y {pos[1]:5.2f} z {pos[2]:.3f} m "
        f"-> joint_1 ~ 6 {np.round(deg).astype(int).tolist()} deg"
    )
    return deg


def make_linear_trajectory(label: str, start_pos: np.ndarray, end_pos: np.ndarray, start_deg: np.ndarray):
    line = lula.create_task_space_path_spec(get_pose3(start_pos, rot_quat=DOWN_ORIENT))
    line.add_linear_path(get_pose3(end_pos, rot_quat=DOWN_ORIENT))

    path = lula.create_composite_path_spec(np.radians(start_deg))
    path.add_task_space_path_spec(line, lula.CompositePathSpec.TransitionMode.SKIP)

    trajectory = ts_gen.compute_task_space_trajectory_from_path_spec(path, TCP_FRAME)
    if trajectory is None:
        raise RuntimeError(f"직선 trajectory 생성 실패 ({label})")

    times = np.append(np.arange(trajectory.start_time, trajectory.end_time, DT), trajectory.end_time)
    joint_list, velocity_list = [], []
    for t in times:
        j, v = trajectory.get_joint_targets(t)
        joint_list.append(j)
        velocity_list.append(v)

    print(f"직선 | {label} | 관절값 {len(joint_list)} 개 ({trajectory.end_time:.2f} s)")
    return joint_list, velocity_list


def make_rrt_trajectory(label: str, start_deg: np.ndarray, end_deg: np.ndarray):
    rrt.update_world()
    waypoints = rrt.compute_path(np.radians(start_deg), np.radians(end_deg))
    if waypoints is None:
        raise RuntimeError(f"RRT 경로를 찾지 못했다 ({label})")

    trajectory = cs_gen.compute_c_space_trajectory(waypoints)
    if trajectory is None:
        raise RuntimeError(f"C-Space trajectory 생성 실패 ({label})")

    times = np.append(np.arange(trajectory.start_time, trajectory.end_time, DT), trajectory.end_time)
    joint_list, velocity_list = [], []
    for t in times:
        j, v = trajectory.get_joint_targets(t)
        joint_list.append(j)
        velocity_list.append(v)

    print(
        f"RRT | {label} | 경로점 {len(waypoints)} 개 -> 관절값 {len(joint_list)} 개 ({trajectory.end_time:.2f} s)"
    )
    return joint_list, velocity_list


# ------------------------------------------------------------
# (가) Task: 바닥 + M0609 + 벽(FixedCuboid) + 큐브
# ------------------------------------------------------------
class PickWallEnvTask(BaseTask):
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
        self._wall = scene.add(
            FixedCuboid(
                prim_path="/World/Wall",
                name="wall",
                position=WALL_POS,
                scale=WALL_SCALE,
                size=1.0,
                color=np.array([0.6, 0.6, 0.6]),
            )
        )
        self._cube = scene.add(
            DynamicCuboid(
                prim_path="/World/Cube",
                name="cube",
                position=PICK_POS,
                scale=np.array([CUBE_SIZE] * 3),
                size=1.0,
                color=np.array([0.0, 0.0, 1.0]),
            )
        )
        self._task_objects[self._robot.name] = self._robot
        self._task_objects[self._wall.name] = self._wall
        self._task_objects[self._cube.name] = self._cube

    def post_reset(self):
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, np.radians(HOME_DEG)):
            home[self._robot.get_dof_index(name)] = angle
        self._robot.set_joint_positions(home)
        self._robot.gripper.set_joint_positions(self._robot.gripper.joint_opened_positions)

    def get_observations(self):
        return {
            self._robot.name: {"joint_positions": self._robot.get_joint_positions()},
            self._cube.name: {"position": self._cube.get_world_pose()[0]},
        }

    def get_params(self):
        return {
            "robot_name": {"value": self._robot.name},
            "cube_name": {"value": self._cube.name},
            "wall_name": {"value": self._wall.name},
        }


# ------------------------------------------------------------
# (나) Controller: arm / traj / rrt / gripper 단계 처리
# ------------------------------------------------------------
class StepController(BaseController):
    def __init__(self, name, gripper, arm_indices, steps):
        super().__init__(name)
        self._gripper = gripper
        self._arm_indices = arm_indices
        self._steps = steps
        self.reset()

    def reset(self):
        self.step = 0
        self._step_frames = 0

    def is_done(self):
        return self.step >= len(self._steps)

    def forward(self, current_arm):
        if self.is_done():
            return None
        _, kind, value = self._steps[self.step]

        if kind == "arm":
            action = ArticulationAction(
                joint_positions=np.radians(value),
                joint_indices=self._arm_indices,
            )
            finished = np.max(np.abs(np.degrees(current_arm) - value)) < TOLERANCE_DEG
        elif kind in ("traj", "rrt"):
            joint_list, velocity_list = value
            idx = min(self._step_frames, len(joint_list) - 1)
            action = ArticulationAction(
                joint_positions=joint_list[idx],
                joint_velocities=velocity_list[idx],
                joint_indices=self._arm_indices,
            )
            self._step_frames += 1
            finished = self._step_frames >= len(joint_list)
        else:
            action = self._gripper.forward(action=value)
            self._step_frames += 1
            finished = self._step_frames >= GRIPPER_FRAMES

        if finished:
            self.step += 1
            self._step_frames = 0
        return action


# ------------------------------------------------------------
# (다) 등록과 준비 및 경로 계획
# ------------------------------------------------------------
world = World(
    stage_units_in_meters=1.0,
    physics_dt=1.0 / 120.0,
    rendering_dt=DT,
)
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

task = PickWallEnvTask(name="pick_wall_env")
world.add_task(task)
world.reset()

params = task.get_params()
robot_name = params["robot_name"]["value"]
cube_name = params["cube_name"]["value"]
wall_name = params["wall_name"]["value"]

robot = world.scene.get_object(robot_name)
wall = world.scene.get_object(wall_name)
arm = [robot.get_dof_index(name) for name in ARM_JOINTS]

rrt.add_obstacle(wall)

PICK_ABOVE_POS = np.array([PICK_POS[0], PICK_POS[1], ABOVE_Z])
PICK_GRASP_POS = np.array([PICK_POS[0], PICK_POS[1], GRASP_Z])
PLACE_ABOVE_POS = np.array([PLACE_POS[0], PLACE_POS[1], ABOVE_Z])
PLACE_GRASP_POS = np.array([PLACE_POS[0], PLACE_POS[1], GRASP_Z])

PICK_ABOVE_DEG = solve_ik_deg("큐브 위", PICK_ABOVE_POS)
PLACE_ABOVE_DEG = solve_ik_deg("놓을 위치 위", PLACE_ABOVE_POS)

TRAJ_DOWN_PICK = make_linear_trajectory("내려가기", PICK_ABOVE_POS, PICK_GRASP_POS, PICK_ABOVE_DEG)
PICK_GRASP_DEG = np.degrees(TRAJ_DOWN_PICK[0][-1])
TRAJ_UP_PICK = make_linear_trajectory("들어 올리기", PICK_GRASP_POS, PICK_ABOVE_POS, PICK_GRASP_DEG)

RRT_TRANSFER = make_rrt_trajectory("옆으로 옮기기", PICK_ABOVE_DEG, PLACE_ABOVE_DEG)

TRAJ_DOWN_PLACE = make_linear_trajectory("내려놓기", PLACE_ABOVE_POS, PLACE_GRASP_POS, PLACE_ABOVE_DEG)
PLACE_GRASP_DEG = np.degrees(TRAJ_DOWN_PLACE[0][-1])
TRAJ_UP_PLACE = make_linear_trajectory("올라가기", PLACE_GRASP_POS, PLACE_ABOVE_POS, PLACE_GRASP_DEG)

STEPS = [
    ("큐브 위로", "arm", PICK_ABOVE_DEG),
    ("내려가기", "traj", TRAJ_DOWN_PICK),
    ("그리퍼 닫기", "gripper", "close"),
    ("들어 올리기", "traj", TRAJ_UP_PICK),
    ("옆으로 옮기기", "rrt", RRT_TRANSFER),
    ("내려놓기", "traj", TRAJ_DOWN_PLACE),
    ("그리퍼 열기", "gripper", "open"),
    ("올라가기", "traj", TRAJ_UP_PLACE),
]

controller = StepController("step_controller", gripper=robot.gripper, arm_indices=arm, steps=STEPS)

# ============================================================
# 3. 메인 루프
# ============================================================
reset_needed = False
last_step = 0

while simulation_app.is_running():
    world.step(render=True)

    if world.is_stopped() and not reset_needed:
        reset_needed = True

    if world.is_playing():
        if reset_needed:
            world.reset()
            controller.reset()
            last_step = 0
            reset_needed = False
            print("reset 완료: 처음부터 다시 시작")

        observations = world.get_observations()
        current_arm = observations[robot_name]["joint_positions"][arm]
        action = controller.forward(current_arm)
        if action is not None:
            robot.apply_action(action)

        if controller.step != last_step:
            tcp_pos, _ = ik_solver.compute_forward_kinematics(TCP_FRAME, current_arm)
            finger = observations[robot_name]["joint_positions"][robot.get_dof_index("finger_joint")]
            cx, cy, cz = observations[cube_name]["position"]
            deg_str = np.round(np.degrees(current_arm)).astype(int).tolist()
            print(
                f"시각 {world.current_time:5.2f} s | {STEPS[last_step][0]} 끝 "
                f"| TCP x {tcp_pos[0]:.2f} y {tcp_pos[1]:5.2f} z {tcp_pos[2]:.3f} m "
                f"-> joint_1 ~ 6 {deg_str} deg | 그리퍼 {finger:.2f} rad "
                f"| 큐브 x {cx:5.2f} y {cy:5.2f} z {cz:.3f} m"
            )
            last_step = controller.step
            if controller.is_done():
                print("모든 단계 완료")

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
