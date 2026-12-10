"""[L6 예제] Task 와 Controller 로 코드 나누기 (큐브 방향 추종)

실행: isaac_python L6_task_controller.py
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
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = [0, 0, 90, 0, 90, 0]

CUBE_NAME = "blue_cube"
CUBE_PRIM_PATH = "/World/blue_cube"
CUBE_POSITION = np.array([0.45, 0.2, 0.026])
CUBE_SIZE = 0.0515
CUBE_COLOR = np.array([0.0, 0.0, 1.0])
PRINT_INTERVAL_FRAMES = 60


# ------------------------------------------------------------
# (가) Task: 로봇이 놓인 환경 (장면 + 시작 자세 + 관측값)
#      BaseTask 의 함수를 덮어써서 채운다. 직접 부르지 않아도 World 가 정해진 때에 불러 준다
# ------------------------------------------------------------
class RobotEnvTask(BaseTask):
    """장면(바닥 + M0609 + 파란 큐브)을 만들고, 시작 자세를 맞추고, 관측값을 돌려준다"""

    # 언제: 첫 world.reset() 때 한 번
    # 할 일: 장면에 물체 추가
    def set_up_scene(self, scene):
        super().set_up_scene(scene)  # 부모 것을 먼저 (self.scene 을 저장한다)
        scene.add_default_ground_plane()
        add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
        self._robot = scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
        self._task_objects[self._robot.name] = self._robot  # 이 Task 에 속한 물체로 등록

        self._cube = scene.add(
            DynamicCuboid(
                prim_path=CUBE_PRIM_PATH,
                name=CUBE_NAME,
                position=CUBE_POSITION,
                scale=np.array([CUBE_SIZE, CUBE_SIZE, CUBE_SIZE]),
                color=CUBE_COLOR,
            )
        )
        self._task_objects[self._cube.name] = self._cube

    # 언제: 매 world.reset() 끝에 (Stop -> Play 때도)
    # 할 일: 시작 자세 맞추기 (홈 자세로 순간이동)
    def post_reset(self):
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, np.radians(HOME_DEG)):
            home[self._robot.get_dof_index(name)] = angle
        self._robot.set_joint_positions(home)

    # 언제: world.get_observations() 를 부를 때
    # 돌려줄 값: {물체 이름: {값 이름: 값}}
    def get_observations(self):
        cube_position, _ = self._cube.get_world_pose()
        return {
            self._robot.name: {"joint_positions": self._robot.get_joint_positions()},
            self._cube.name: {"position": cube_position},
        }

    # 언제: 메인 루프가 물체 이름을 알아낼 때 (task.get_params())
    # 돌려줄 값: {파라미터 이름: {"value": 값}}
    def get_params(self):
        return {
            "robot_name": {"value": self._robot.name},
            "cube_name": {"value": self._cube.name},
        }


# ------------------------------------------------------------
# (나) Controller: 관측값을 받아 명령(ArticulationAction)을 계산한다
#      forward() 는 반드시 구현해야 한다. 기억하는 상태가 있으면 reset() 에서 비운다
# ------------------------------------------------------------
class LookAtCubeController(BaseController):
    """로봇에서 본 큐브 방향 각도로 joint_1 을 돌리고, 나머지는 홈각도 그대로 유지한다"""

    def __init__(self, name, arm_indices):
        super().__init__(name)
        self._arm_indices = arm_indices  # 명령을 보낼 관절이 관절 배열의 몇 번째인지 (팔 6개)
        self.reset()

    # 언제: 처음 만들 때, 그리고 메인 루프가 world.reset() 할 때
    # 할 일: 기억하는 상태를 처음 값으로
    def reset(self):
        self.target_joint_1_rad = 0.0

    # 언제: 매 프레임 메인 루프가 부른다
    # 받는 값: 큐브 위치 [x, y, z] (m) / 돌려줄 값: ArticulationAction
    def forward(self, cube_position):
        # 1) 로봇 베이스 원점 기준 XY 평면에서 큐브 방향 각도 계산 (rad)
        self.target_joint_1_rad = float(np.arctan2(cube_position[1], cube_position[0]))
        # 2) 목표 자세: 홈 자세에서 joint_1 만 큐브 방향 각도로 설정
        goal_arm = np.radians(HOME_DEG).astype(np.float64)
        goal_arm[0] = self.target_joint_1_rad
        # 3) 명령 (팔 관절 6개에만)
        return ArticulationAction(joint_positions=goal_arm, joint_indices=self._arm_indices)


# ------------------------------------------------------------
# (다) 등록과 준비: Task 를 World 에 등록하고 reset, 이름으로 물체를 찾아 Controller 를 만든다
# ------------------------------------------------------------
world = World(stage_units_in_meters=1.0)
# 조명: 화면 위 Lighting 메뉴에서 "Default" 를 고른 것과 같다
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
task = RobotEnvTask(name="robot_env")
world.add_task(task)
world.reset()  # 여기서 task.set_up_scene() -> task.post_reset() 이 불린다

robot_name = task.get_params()["robot_name"]["value"]  # 이름은 Task 에게 물어본다
cube_name = task.get_params()["cube_name"]["value"]
robot = world.scene.get_object(robot_name)
arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
controller = LookAtCubeController("look_at_cube_controller", arm_indices=arm)

# ============================================================
# 3. 메인 루프 (창이 열려 있는 동안 한 프레임씩 진행)
# ============================================================
reset_needed = False
frame_count = 0
while simulation_app.is_running():
    world.step(render=True)

    # 1) Stop 을 감지해 둔다
    if world.is_stopped() and not reset_needed:
        reset_needed = True
    if world.is_playing():
        # 2) Stop 다음 첫 Play 프레임: 장면과 컨트롤러를 함께 처음으로
        if reset_needed:
            world.reset()       # 장면: task.post_reset() 으로 홈 자세
            controller.reset()  # 컨트롤러가 기억하는 상태도 처음으로
            frame_count = 0
            reset_needed = False
            print("reset 완료: 처음부터 다시 시작")
        # 3) 관측 (Task)
        observations = world.get_observations()
        cube_position = observations[cube_name]["position"]
        current_arm = observations[robot_name]["joint_positions"][arm]
        # 4) 계산 (Controller)
        action = controller.forward(cube_position)
        # 5) 명령
        robot.apply_action(action)

        frame_count += 1
        if frame_count % PRINT_INTERVAL_FRAMES == 0:
            joint_1_deg = np.degrees(current_arm[0])
            print(
                f"[{frame_count:4d}f | {world.current_time:5.2f}s] "
                f"cube_pos=({cube_position[0]:.4f}, {cube_position[1]:.4f}, {cube_position[2]:.4f}) | "
                f"joint_1={joint_1_deg:6.2f} deg"
            )

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
