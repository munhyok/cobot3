"""[L6 예제] Task 와 Controller 로 코드 나누기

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
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.api.objects import VisualCuboid

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = [0, 0, 90, 0, 90, 0]


# ------------------------------------------------------------
# (가) Task: 로봇이 놓인 환경 (장면 + 시작 자세 + 관측값)
#      BaseTask 의 함수를 덮어써서 채운다. 직접 부르지 않아도 World 가 정해진 때에 불러 준다
# ------------------------------------------------------------
class RobotEnvTask(BaseTask):
    """장면(바닥 + M0609 + 파란 큐브)을 만들고, 시작 자세를 맞추고, 관측값을 돌려준다"""

    def set_up_scene(self, scene):
        super().set_up_scene(scene)  # 부모 것을 먼저 (self.scene 을 저장한다)
        scene.add_default_ground_plane()
        add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
        self._robot = scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
        self._cube = scene.add(
            VisualCuboid(
                prim_path="/World/BlueCube",
                name="blue_cube",
                position=np.array([0.45, 0.2, 0.026]),
                size=0.0515,
                color=np.array([0.0, 0.0, 1.0]),
            )
        )
        self._task_objects[self._robot.name] = self._robot  # 이 Task 에 속한 물체로 등록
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
        cube_pos, _ = self._cube.get_world_pose()
        return {
            self._robot.name: {"joint_positions": self._robot.get_joint_positions()},
            self._cube.name: {"position": cube_pos},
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
class LookAtController(BaseController):
    """원점에서 본 큐브 방향 각도로 joint_1 만 돌린다 (나머지는 홈 자세)"""

    def __init__(self, name, arm_indices):
        super().__init__(name)
        self._arm_indices = arm_indices  # 명령을 보낼 관절이 관절 배열의 몇 번째인지 (팔 6개)

    def reset(self):
        pass

    # 언제: 매 프레임 메인 루프가 부른다
    # 받는 값: 큐브 위치 [x, y, z] / 돌려줄 값: ArticulationAction
    def forward(self, cube_pos):
        # 1) 로봇(원점)에서 본 큐브 방향 각도 (rad)
        yaw = np.arctan2(cube_pos[1], cube_pos[0])
        # 2) 목표 자세: 홈 자세에서 joint_1 만 yaw
        goal_arm = np.radians(HOME_DEG)
        goal_arm[0] = yaw
        # 3) 명령 (팔 관절 6개에만)
        return ArticulationAction(joint_positions=goal_arm, joint_indices=self._arm_indices)


# ------------------------------------------------------------
# (다) 등록과 준비: Task 를 World 에 등록하고 reset, 이름으로 로봇을 찾아 Controller 를 만든다
# ------------------------------------------------------------
world = World(stage_units_in_meters=1.0)
# 조명: 화면 위 Lighting 메뉴에서 "Default" 를 고른 것과 같다
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
task = RobotEnvTask(name="robot_env")
world.add_task(task)
world.reset()  # 여기서 task.set_up_scene() -> task.post_reset() 이 불린다

params = task.get_params()
robot_name = params["robot_name"]["value"]  # 이름은 Task 에게 물어본다
cube_name = params["cube_name"]["value"]
robot = world.scene.get_object(robot_name)
arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
controller = LookAtController("look_at_controller", arm_indices=arm)

# ============================================================
# 3. 메인 루프 (창이 열려 있는 동안 한 프레임씩 진행)
# ============================================================
frame = 0
reset_needed = False
while simulation_app.is_running():
    world.step(render=True)

    # 1) Stop 을 감지해 둔다
    if world.is_stopped() and not reset_needed:
        reset_needed = True
    if world.is_playing():
        # 2) Stop 다음 첫 Play 프레임: 장면과 컨트롤러를 함께 처음으로
        if reset_needed:
            world.reset()       # 장면: task.post_reset() 으로 홈 자세
            controller.reset()  # 컨트롤러도 처음으로
            frame = 0
            reset_needed = False
            print("reset 완료: 처음부터 다시 시작")
        frame += 1
        # 3) 관측 (Task)
        observations = world.get_observations()
        current_arm = observations[robot_name]["joint_positions"][arm]
        cube_pos = observations[cube_name]["position"]
        # 4) 계산 (Controller)
        action = controller.forward(cube_pos)
        # 5) 명령
        robot.apply_action(action)

        if frame % 60 == 0:
            print(f"{frame} 프레임 | 큐브 x {cube_pos[0]:5.2f} y {cube_pos[1]:5.2f} m | joint_1 {np.degrees(current_arm[0]):6.1f} deg")

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
