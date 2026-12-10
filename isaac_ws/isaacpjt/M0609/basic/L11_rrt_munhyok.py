"""[L11 연습] 벽을 넘어 옮기는 pick and place (IK + 직선 Trajectory + RRT)

실행: isaac_python L11_rrt_munhyok.py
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
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.robot_motion.motion_generation import (
    LulaCSpaceTrajectoryGenerator,
    LulaKinematicsSolver,
    LulaTaskSpaceTrajectoryGenerator,
)
from isaacsim.robot_motion.motion_generation.lula import RRT
from isaacsim.robot_motion.motion_generation.lula.utils import get_pose3
from isaacsim.util.debug_draw import _debug_draw

# 파일 경로
M0609_DIR = Path(__file__).resolve().parents[1]
ROBOT_USD = f"{M0609_DIR}/robot/m0609_rg2_d455.usd"
URDF_PATH = f"{M0609_DIR}/robot/m0609_rg2.urdf"
DESCRIPTION_PATH = f"{M0609_DIR}/descriptor/m0609_robot_description.yaml"
RRT_CONFIG_PATH = f"{M0609_DIR}/descriptor/m0609_rrt_config.yaml"

# 로봇 / 환경 파라미터
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = [0, 0, 90, 0, 90, 0]
TCP_FRAME = "gripper_center"
DOWN_ORIENT = euler_angles_to_quat(np.radians([180, 0, 0]))  # 그리퍼가 바닥을 향하는 자세

CUBE_SIZE = 0.0515
PICK_XY = (0.45, 0.20)
PLACE_XY = (0.45, -0.25)
CUBE_POSITION = np.array([PICK_XY[0], PICK_XY[1], CUBE_SIZE / 2.0])
ABOVE_Z = 0.350
GRASP_Z = 0.041

WALL_POS = np.array([0.60, 0.00, 0.125])
WALL_SIZE = np.array([0.30, 0.04, 0.25])  # [앞뒤, 두께, 높이]

SPEED_SCALE = 0.3
DT = 1.0 / 60.0
TOLERANCE_DEG = 1.0
GRIPPER_FRAMES = 60

# 그리기 (선/점)
draw = _debug_draw.acquire_debug_draw_interface()
PLAN_COLOR = (0.0, 0.8, 0.0, 1.0)
PLAN_WIDTH = 3
WAYPOINT_COLOR = (1.0, 0.8, 0.0, 1.0)
WAYPOINT_SIZE = 14
ACTUAL_COLOR = (1.0, 0.0, 0.0, 1.0)
ACTUAL_SIZE = 8
DRAW_EVERY = 3


# ============================================================
# (가) 계산기 준비: IK, 직선 Trajectory, RRT, C-Space Trajectory
# ============================================================
ik_solver = LulaKinematicsSolver(
    robot_description_path=DESCRIPTION_PATH,
    urdf_path=URDF_PATH,
)
task_gen = LulaTaskSpaceTrajectoryGenerator(
    robot_description_path=DESCRIPTION_PATH,
    urdf_path=URDF_PATH,
)
cspace_gen = LulaCSpaceTrajectoryGenerator(
    robot_description_path=DESCRIPTION_PATH,
    urdf_path=URDF_PATH,
)
rrt = RRT(
    robot_description_path=DESCRIPTION_PATH,
    urdf_path=URDF_PATH,
    rrt_config_path=RRT_CONFIG_PATH,
    end_effector_frame_name=TCP_FRAME,
)

for gen in (task_gen, cspace_gen):
    vel_lim = np.array(gen.get_c_space_velocity_limits())
    acc_lim = np.array(gen.get_c_space_acceleration_limits())
    gen.set_c_space_velocity_limits(vel_lim * SPEED_SCALE)
    gen.set_c_space_acceleration_limits(acc_lim * SPEED_SCALE)


def tcp_of(joints):
    tcp, _ = ik_solver.compute_forward_kinematics(TCP_FRAME, joints)
    return tcp


def solve_ik(label, pos):
    joints, success = ik_solver.compute_inverse_kinematics(
        TCP_FRAME,
        np.array(pos),
        DOWN_ORIENT,
        warm_start=np.radians(HOME_DEG),
    )
    assert success, f"IK 해 없음: {label} ({pos})"
    deg = np.degrees(joints)
    x, y, z = pos
    print(f"IK | {label} | 목표 x {x:.2f} y {y:5.2f} z {z:.3f} m -> joint_1 ~ 6 {np.round(deg).astype(int)} deg")
    return deg


def sample_trajectory(trajectory):
    times = np.arange(trajectory.start_time, trajectory.end_time, DT)
    times = np.append(times, trajectory.end_time)
    joint_list = []
    velocity_list = []
    for t in times:
        joints, velocities = trajectory.get_joint_targets(t)
        joint_list.append(joints)
        velocity_list.append(velocities)
    return times, joint_list, velocity_list


def draw_trajectory(joint_list, waypoints=None):
    points = [tuple(tcp_of(j)) for j in joint_list]
    if len(points) >= 2:
        draw.draw_lines(points[:-1], points[1:], [PLAN_COLOR] * (len(points) - 1), [PLAN_WIDTH] * (len(points) - 1))
    if waypoints is not None:
        wp_pts = [tuple(tcp_of(j)) for j in waypoints]
        draw.draw_points(wp_pts, [WAYPOINT_COLOR] * len(wp_pts), [WAYPOINT_SIZE] * len(wp_pts))


PICK_ABOVE_DEG = solve_ik("큐브 위", [PICK_XY[0], PICK_XY[1], ABOVE_Z])
PLACE_ABOVE_DEG = solve_ik("놓을 위치 위", [PLACE_XY[0], PLACE_XY[1], ABOVE_Z])

# 단계 목록: (이름, 종류, 값)
#   "arm"     : 목표 관절각 (deg)
#   "linear"  : 목표 TCP 위치 [x, y, z] (m) - 직선 trajectory
#   "rrt"     : 목표 관절각 (deg) - 벽을 피하는 RRT + C-space trajectory
#   "gripper" : "open" / "close"
STEPS = [
    ("큐브 위로", "arm", PICK_ABOVE_DEG),
    ("내려가기", "linear", np.array([PICK_XY[0], PICK_XY[1], GRASP_Z])),
    ("그리퍼 닫기", "gripper", "close"),
    ("들어 올리기", "linear", np.array([PICK_XY[0], PICK_XY[1], ABOVE_Z])),
    ("옆으로 옮기기", "rrt", PLACE_ABOVE_DEG),
    ("내려놓기", "linear", np.array([PLACE_XY[0], PLACE_XY[1], GRASP_Z])),
    ("그리퍼 열기", "gripper", "open"),
    ("올라가기", "linear", np.array([PLACE_XY[0], PLACE_XY[1], ABOVE_Z])),
]


# ============================================================
# (나) Task: 바닥 + 로봇 + 그리퍼 + 큐브 + 벽
# ============================================================
class WallPickEnvTask(BaseTask):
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

        self._cube = scene.add(
            DynamicCuboid(
                prim_path="/World/Cube",
                name="cube",
                position=CUBE_POSITION,
                scale=np.array([CUBE_SIZE] * 3),
                size=1.0,
                color=np.array([0.0, 0.0, 1.0]),
            )
        )

        self._wall = scene.add(
            FixedCuboid(
                prim_path="/World/Wall",
                name="wall",
                position=WALL_POS,
                scale=WALL_SIZE,
                size=1.0,
                color=np.array([0.6, 0.6, 0.6]),
            )
        )

        self._task_objects[self._robot.name] = self._robot
        self._task_objects[self._cube.name] = self._cube
        self._task_objects[self._wall.name] = self._wall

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


# ============================================================
# (다) Controller: arm / linear / rrt / gripper 단계 진행
# ============================================================
class WallPickController(BaseController):
    def __init__(self, name, gripper, arm_indices, wall):
        super().__init__(name)
        self._gripper = gripper
        self._arm_indices = arm_indices
        self._wall = wall
        self.reset()

    def reset(self):
        self.step = 0
        self._step_frames = 0
        self._joint_list = None
        self._velocity_list = None
        self._traj_idx = 0

    def is_done(self):
        return self.step >= len(STEPS)

    def _plan_linear(self, name, current_arm, target_pos):
        start_tcp, start_rot = ik_solver.compute_forward_kinematics(TCP_FRAME, current_arm)
        line = lula.create_task_space_path_spec(get_pose3(start_tcp, rot_mat=start_rot))
        line.add_linear_path(get_pose3(target_pos, rot_quat=DOWN_ORIENT))
        path = lula.create_composite_path_spec(current_arm)
        path.add_task_space_path_spec(line, lula.CompositePathSpec.TransitionMode.SKIP)

        trajectory = task_gen.compute_task_space_trajectory_from_path_spec(path, TCP_FRAME)
        if trajectory is None:
            raise RuntimeError(f"직선 trajectory 실패: {name}")
        times, joint_list, velocity_list = sample_trajectory(trajectory)
        print(f"직선 | {name} | 관절값 {len(joint_list)} 개 ({times[-1]:.2f} s)")
        draw_trajectory(joint_list)
        return joint_list, velocity_list

    def _plan_rrt(self, name, current_arm, goal_deg):
        rrt.reset()
        rrt.add_obstacle(self._wall, static=True)
        rrt.update_world()
        rrt.set_cspace_target(np.radians(goal_deg))
        waypoints = rrt.compute_path(current_arm, np.array([]))
        if waypoints is None:
            raise RuntimeError(f"RRT 경로 탐색 실패: {name}")
        trajectory = cspace_gen.compute_c_space_trajectory(waypoints)
        if trajectory is None:
            raise RuntimeError(f"RRT trajectory 생성 실패: {name}")
        times, joint_list, velocity_list = sample_trajectory(trajectory)
        print(f"RRT | {name} | 경로점 {len(waypoints)} 개 -> 관절값 {len(joint_list)} 개 ({times[-1]:.2f} s)")
        draw_trajectory(joint_list, waypoints=waypoints)
        return joint_list, velocity_list

    def forward(self, current_arm):
        if self.is_done():
            return None

        name, kind, value = STEPS[self.step]
        self._step_frames += 1

        if kind == "arm":
            action = ArticulationAction(
                joint_positions=np.radians(value),
                joint_indices=self._arm_indices,
            )
            finished = np.max(np.abs(np.degrees(current_arm) - value)) < TOLERANCE_DEG

        elif kind == "gripper":
            action = self._gripper.forward(action=value)
            finished = self._step_frames >= GRIPPER_FRAMES

        elif kind in ("linear", "rrt"):
            if self._joint_list is None:
                if kind == "linear":
                    self._joint_list, self._velocity_list = self._plan_linear(name, current_arm, value)
                else:
                    self._joint_list, self._velocity_list = self._plan_rrt(name, current_arm, value)
                self._traj_idx = 0

            idx = self._traj_idx
            action = ArticulationAction(
                joint_positions=self._joint_list[idx],
                joint_velocities=self._velocity_list[idx],
                joint_indices=self._arm_indices,
            )
            if idx % DRAW_EVERY == 0:
                draw.draw_points([tuple(tcp_of(current_arm))], [ACTUAL_COLOR], [ACTUAL_SIZE])

            self._traj_idx += 1
            finished = self._traj_idx >= len(self._joint_list)

        if finished:
            self.step += 1
            self._step_frames = 0
            self._joint_list = None
            self._velocity_list = None
            self._traj_idx = 0

        return action


# ============================================================
# (라) 등록과 준비
# ============================================================
world = World(
    stage_units_in_meters=1.0,
    physics_dt=1.0 / 120.0,
    rendering_dt=DT,
)
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
set_camera_view(eye=np.array([1.2, -1.1, 0.8]), target=np.array([0.4, 0.0, 0.2]))

task = WallPickEnvTask(name="wall_pick_env")
world.add_task(task)
world.reset()

params = task.get_params()
robot_name = params["robot_name"]["value"]
cube_name = params["cube_name"]["value"]
wall_name = params["wall_name"]["value"]
robot = world.scene.get_object(robot_name)
wall = world.scene.get_object(wall_name)
arm = [robot.get_dof_index(name) for name in ARM_JOINTS]

controller = WallPickController(
    "wall_pick_controller",
    gripper=robot.gripper,
    arm_indices=arm,
    wall=wall,
)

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
            draw.clear_points()
            draw.clear_lines()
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
            tcp = tcp_of(current_arm)
            print(
                f"시각 {world.current_time:5.2f} s | {STEPS[last_step][0]} 끝"
                f" | TCP x {tcp[0]:.2f} y {tcp[1]:5.2f} z {tcp[2]:.3f} m"
                f" -> joint_1 ~ 6 {np.round(np.degrees(current_arm)).astype(int)} deg"
            )
            last_step = controller.step
            if controller.is_done():
                print("모든 단계 완료")

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
