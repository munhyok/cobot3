"""[L5 연습 문제] Stop -> Play 에도 처음부터 다시 시작하는 로봇

실행: isaac_python L5_main_loop_quiz.py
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

# 홈 자세 배열: [0, 0, 90, 0, 90, 0] deg, 그리퍼 열림
start = np.zeros(robot.num_dof)
start[arm] = np.radians([0, 0, 90, 0, 90, 0])
start[finger] = 0.0


def send_target(deg: int, grip_val: float):
    target = start.copy()
    target[arm] = np.radians([deg, 0, 90, 0, 90, 0])
    target[finger] = grip_val
    robot.apply_action(ArticulationAction(joint_positions=target))


# 처음 실행 시 홈 자세 + 첫 목표(-45 deg, 그리퍼 닫기) 설정
target_deg = -45
grip = 0.9
robot.set_joint_positions(start)
send_target(target_deg, grip)

# ============================================================
# 3. 메인 루프 (Play / Pause / Stop 처리)
# ============================================================
TOLERANCE_DEG = 1.0
reset_needed = False

while simulation_app.is_running():
    world.step(render=True)

    # 1) Stop 을 감지해 둔다
    if world.is_stopped() and not reset_needed:
        reset_needed = True

    # 2) Play 중일 때만 관측·계산·명령 수행
    if world.is_playing():
        if reset_needed:
            world.reset()                     # 장면 및 시각 초기화
            robot.set_joint_positions(start)  # 홈 자세로 복귀
            target_deg = -45                  # 내 변수 초기화
            grip = 0.9
            send_target(target_deg, grip)     # 첫 목표 재전송
            reset_needed = False
            print("reset 완료: 홈 자세에서 처음부터 다시 시작")

        # 3) 관측
        q = robot.get_joint_positions()
        cur_deg = np.degrees(q[arm[0]])

        # 4) 도착 판정 및 다음 목표 명령
        if abs(cur_deg - target_deg) < TOLERANCE_DEG:
            print(f"시각 {world.current_time:5.2f} s | joint_1 {cur_deg:6.1f} deg, {target_deg} deg 도착")

            if target_deg == -45:
                target_deg, grip = 45, 0.0
            else:
                target_deg, grip = -45, 0.9

            send_target(target_deg, grip)

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()