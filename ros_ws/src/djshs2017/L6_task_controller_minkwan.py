"""[L6 연습] 큐브를 바라보는 로봇

실행: isaac_python L6_task_controller_quiz.py
"""

from pathlib import Path

# ============================================================
# 1. 앱 시작
# ============================================================

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. Isaac 모듈 import
# ============================================================

import numpy as np
import omni.kit.commands

from isaacsim.core.api import World
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

# [추가] 큐브 생성에 필요한 모듈
from isaacsim.core.api.objects import DynamicCuboid


ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"

ARM_JOINTS = [
    "joint_1",
    "joint_2",
    "joint_3",
    "joint_4",
    "joint_5",
    "joint_6"
]

HOME_DEG = [0, 0, 90, 0, 90, 0]

# [추가] 큐브 초기 설정
CUBE_POSITION = np.array([0.45, 0.2, 0.026])
CUBE_SIZE = 0.0515
CUBE_COLOR = np.array([0.0, 0.0, 1.0])


# ============================================================
# (가) Task: 환경 구성 및 관측
# ============================================================

class RobotEnvTask(BaseTask):

    def set_up_scene(self, scene):
        super().set_up_scene(scene)

        # 바닥 생성
        scene.add_default_ground_plane()

        # 로봇 USD 불러오기
        add_reference_to_stage(
            usd_path=str(ROBOT_USD),
            prim_path="/World/m0609_rg2_d455"
        )

        self._robot = scene.add(
            SingleArticulation(
                prim_path="/World/m0609_rg2_d455",
                name="m0609"
            )
        )

        # 파란 큐브 생성
        self._cube = scene.add(
            DynamicCuboid(
                prim_path="/World/blue_cube",
                name="blue_cube",
                position=CUBE_POSITION,
                size=CUBE_SIZE,
                color=CUBE_COLOR
            )
        )

        # Task에 물체 등록
        self._task_objects[self._robot.name] = self._robot
        self._task_objects[self._cube.name] = self._cube


    def post_reset(self):

        # 로봇 홈 자세 설정
        home = np.zeros(self._robot.num_dof)

        for name, angle in zip(
            ARM_JOINTS, np.radians(HOME_DEG)
        ):
            home[self._robot.get_dof_index(name)] = angle

        self._robot.set_joint_positions(home)

        # 큐브 초기 위치 및 상태 복원
        self._cube.set_world_pose(
            position=CUBE_POSITION,
            orientation=np.array([1.0, 0.0, 0.0, 0.0])
        )

        self._cube.set_linear_velocity(np.zeros(3))
        self._cube.set_angular_velocity(np.zeros(3))


    def get_observations(self):

        # 큐브의 실제 위치와 방향 읽기
        cube_position, cube_orientation = (
            self._cube.get_world_pose()
        )

        return {
            self._robot.name: {
                "joint_positions":
                    self._robot.get_joint_positions()
            },

            self._cube.name: {
                "position": cube_position
            }
        }


    def get_params(self):

        # 로봇과 큐브 이름 반환
        return {
            "robot_name": {
                "value": self._robot.name
            },

            "cube_name": {
                "value": self._cube.name
            }
        }


# ============================================================
# (나) Controller: 큐브 방향 계산 및 명령 생성
# ============================================================

# SwingController -> LookAtController

class LookAtController(BaseController):

    def __init__(self, name, arm_indices):

        super().__init__(name)

        self._arm_indices = arm_indices

        self.reset()


    def reset(self):

        self.goal_deg = 0.0


    def forward(self, cube_position):

        # 1. 큐브의 x, y 좌표 가져오기
        x = cube_position[0]
        y = cube_position[1]

        # 2. 큐브 방향 각도 계산 (rad)
        goal_rad = np.arctan2(y, x)

        # 출력용 degree 저장
        self.goal_deg = np.degrees(goal_rad)

        # 3. 홈 자세에서 joint_1만 변경
        goal_arm = np.radians(HOME_DEG)

        goal_arm[0] = goal_rad

        # 4. 팔 관절 6개에 대한 명령 반환
        return ArticulationAction(
            joint_positions=goal_arm,
            joint_indices=self._arm_indices
        )


# ============================================================
# (다) 등록과 준비
# ============================================================

world = World(stage_units_in_meters=1.0)

omni.kit.commands.execute(
    "SetLightingMenuModeCommand",
    lighting_mode="Default"
)

task = RobotEnvTask(name="robot_env")

world.add_task(task)

world.reset()


# 로봇과 큐브 이름 가져오기
params = task.get_params()

robot_name = params["robot_name"]["value"]

cube_name = params["cube_name"]["value"]


# 로봇 객체 가져오기
robot = world.scene.get_object(robot_name)

arm = [
    robot.get_dof_index(name)
    for name in ARM_JOINTS
]


# 새로운 Controller 생성
controller = LookAtController(
    "look_at_controller",
    arm_indices=arm
)


# ============================================================
# 3. 메인 루프
# ============================================================

reset_needed = False

# 프레임 카운터
frame = 0

while simulation_app.is_running():

    world.step(render=True)

    # 1. Stop 상태 감지
    if world.is_stopped() and not reset_needed:
        reset_needed = True

    if world.is_playing():

        # 2. Stop 이후 다시 Play
        if reset_needed:

            world.reset()
            controller.reset()

            frame = 0
            reset_needed = False

            print("reset 완료: 처음부터 다시 시작")

        # 3. 관측 (Task)
        observations = world.get_observations()

        current_arm = (
            observations[robot_name]["joint_positions"][arm]
        )

        cube_position = (
            observations[cube_name]["position"]
        )

        # 4. 목표 관절 계산 (Controller)
        action = controller.forward(cube_position)

        # 5. 로봇에게 명령 전달
        robot.apply_action(action)

        frame += 1

        # 6. 60프레임마다 현재 상태 출력
        if frame % 60 == 0:

            joint_1_deg = np.degrees(current_arm[0])

            print(
                f"{frame} 프레임 | "
                f"큐브 x {cube_position[0]:.2f} "
                f"y {cube_position[1]:.2f} m | "
                f"joint_1 {joint_1_deg:.1f} deg"
            )


# ============================================================
# 4. 종료
# ============================================================

simulation_app.close()