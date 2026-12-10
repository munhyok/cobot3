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

# (다) 순간이동: 홈 자세 (joint_1 0 deg, 그리퍼 열기)
start = np.zeros(robot.num_dof)
start[arm] = np.radians([0, 0, 90, 0, 90, 0])  # 팔 (홈 자세)
start[finger] = 0.0                            # 그리퍼 열기 (0.0 rad)


def send_goal(deg):
    target = start.copy()
    target[arm] = np.radians([deg, 0, 90, 0, 90, 0])  # 팔
    target[finger] = 0.9 if deg < 0 else 0.0          # 왼쪽(-45): 닫기, 오른쪽(45): 열기
    robot.apply_action(ArticulationAction(joint_positions=target))


# 처음 시작: 홈 자세로 세팅 후 바로 -45 deg 출발
TOLERANCE_DEG = 1.0
target_deg = -45
robot.set_joint_positions(start)
send_goal(target_deg)


# ============================================================
# 3. 메인 루프 (창이 열려 있는 동안 한 프레임씩 진행)
# ============================================================
reset_needed = False
while simulation_app.is_running():
    world.step(render=True)

    # 1) Stop 을 감지해 둔다 (Stop 중에는 로봇 물리 API 호출 금지)
    if world.is_stopped() and not reset_needed:
        reset_needed = True
        print("Stop 감지: 다음 Play 때 reset 한다")

    # 2) Play 중일 때만 제어 (Pause/Stop 중에는 물리도 내 코드도 멈춘다)
    if world.is_playing():
        if reset_needed:  # Stop 다음 첫 Play 프레임: 먼저 reset 후 바로 시작
            world.reset()
            robot.set_joint_positions(start)
            target_deg = -45
            send_goal(target_deg)
            reset_needed = False
            print("reset 완료: 홈 자세에서 처음부터 다시 시작")

        q = robot.get_joint_positions()
        deg = np.degrees(q[arm[0]])
        if abs(deg - target_deg) < TOLERANCE_DEG:
            print(f"시각 {world.current_time:5.2f} s | joint_1 {deg:6.1f} deg, {target_deg} deg 도착")
            target_deg = -target_deg  # -45 <-> 45 전환
            send_goal(target_deg)

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
