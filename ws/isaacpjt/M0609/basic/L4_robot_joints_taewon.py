"""[L4 연습 문제] 고개 젓는 로봇

실행: isaac_python L4_robot_joints.py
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
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
robot = world.scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
world.reset()

arm = [robot.get_dof_index(f"joint_{i}") for i in range(1, 7)]
finger = robot.get_dof_index("finger_joint")

# 홈 자세로 순간이동: [0, 0, 90, 0, 90, 0] deg, 그리퍼 열림
start = np.zeros(robot.num_dof)
start[arm] = np.radians([0, 0, 90, 0, 90, 0])
start[finger] = 0.0
robot.set_joint_positions(start)


def send_target(deg: int, grip: float):
    target = start.copy()
    target[arm] = np.radians([deg, 0, 90, 0, 90, 0])
    target[finger] = grip
    robot.apply_action(ArticulationAction(joint_positions=target))


# ============================================================
# 3. 메인 루프: 좌(-45 deg, 닫기) <-> 우(45 deg, 열기) 왕복
# ============================================================
MOVE_FRAME = 100
TOLERANCE_DEG = 1.0

frame = 0
target_deg = -45
grip = 0.9  # 왼쪽(-45 deg)은 닫기

while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    if frame == MOVE_FRAME:
        send_target(target_deg, grip)

    if frame >= MOVE_FRAME:
        q = robot.get_joint_positions()
        cur_deg = np.degrees(q[arm[0]])

        if abs(cur_deg - target_deg) < TOLERANCE_DEG:
            print(f"{frame} 프레임 | joint_1 {cur_deg:6.1f} deg, {target_deg} deg 도착")

            # 도착 확인 후 반대 방향으로 목표 전환
            if target_deg == -45:
                target_deg, grip = 45, 0.0   # 오른쪽: 그리퍼 열기
            else:
                target_deg, grip = -45, 0.9  # 왼쪽: 그리퍼 닫기

            send_target(target_deg, grip)

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()