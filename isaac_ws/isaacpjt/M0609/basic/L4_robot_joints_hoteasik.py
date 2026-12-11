"""[L4 예제] M0609 로봇 불러오기와 관절 제어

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

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"  # isaacpjt/M0609/robot

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
# 조명: 화면 위 Lighting 메뉴에서 "Default" 를 고른 것과 같다
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

# (가) 로봇 USD 참조: 파일의 기본 prim(로봇)을 /World/m0609_rg2_d455 에 넣는다
add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
robot = world.scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
world.reset()  # reset 후에 관절 정보를 읽을 수 있다

# (나) 관절 정보
print("관절 개수:", robot.num_dof)
for index, name in enumerate(robot.dof_names):
    print(f"  {index:2d} {name}")
arm = [robot.get_dof_index(f"joint_{i}") for i in range(1, 7)]
finger = robot.get_dof_index("finger_joint")
print("arm (팔 관절 6개가 관절 배열의 몇 번째인지):", arm)
print("finger (그리퍼가 관절 배열의 몇 번째인지):", finger)

# (다) 순간이동: joint_1 45 deg, 그리퍼 열기
start = np.zeros(robot.num_dof)
start[arm] = np.radians([45, 0, 90, 0, 90, 0])  # 팔
start[finger] = 0.0                             # 그리퍼 열기 (0.0 rad)
print("순간이동 명령 start (관절 12개, rad):", np.round(start, 3).tolist())
robot.set_joint_positions(start)
q = robot.get_joint_positions()
print(f"순간이동 후 | joint_1 {np.degrees(q[arm[0]]):6.1f} deg | 그리퍼 {abs(q[finger]):.2f} rad")

# 자세 지정 
target1 = start.copy()
target1[arm] = np.radians([-45, 0, 90, 0, 90, 0])  # 팔
target1[finger] = 0.0                              # 그리퍼 열기 (0.0 rad)

target2 = start.copy()  # start 자세로 복귀


def is_reached(current_q: np.ndarray, goal_q: np.ndarray, tol_rad: float = 0.02) -> bool:
    return bool(np.all(np.abs(current_q - goal_q) <= tol_rad))


# ============================================================
# 3. 메인 루프 (창이 열려 있는 동안 한 프레임씩 진행)
# ============================================================
MOVE_FRAME = 100  # 이 프레임에 최초 target1 모터 목표를 보낸다

# phase:
#   "wait_start" -> MOVE_FRAME 대기
#   "to_target1" -> target1 이동 중
#   "to_start"   -> start 복귀 중
phase = "wait_start"
cmd_frame = None

frame = 0
while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    if phase == "wait_start" and frame == MOVE_FRAME:
        
        print(f" 모터 목표 명령 target1:", np.round(target1, 3).tolist())
        robot.apply_action(ArticulationAction(joint_positions=target1)) # 명령 보내기
        cmd_frame = frame
        phase = "to_target1"

    elif phase == "to_target1":
        q = robot.get_joint_positions()
        if is_reached(q, target1):
            elapsed = frame - cmd_frame
            print(
                f" target1 도착 | 경과 {elapsed} 프레임 (현재 {frame} 프레임) | "
                f"joint_1 {np.degrees(q[arm[0]]):6.1f} deg | 그리퍼 {abs(q[finger]):.2f} rad"
            )
            print(f" 모터 목표 명령 start 복귀:", np.round(target2, 3).tolist())
            robot.apply_action(ArticulationAction(joint_positions=target2)) # 명령 보내기
            cmd_frame = frame
            phase = "to_start"

    elif phase == "to_start":
        q = robot.get_joint_positions()
        if is_reached(q, target2):
            elapsed = frame - cmd_frame
            print(
                f"start 복귀 완료 | 경과 {elapsed} 프레임 (현재 {frame} 프레임) | "
                f"joint_1 {np.degrees(q[arm[0]]):6.1f} deg | 그리퍼 {abs(q[finger]):.2f} rad"
            )
            print(f" 모터 목표 명령 target1:", np.round(target1, 3).tolist())
            robot.apply_action(ArticulationAction(joint_positions=target1)) # 명령 보내기
            cmd_frame = frame
            phase = "to_target1"


# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()