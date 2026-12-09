"""[L2 예제] World 와 프레임 시간

실행: isaac_python L2_world_time.py   (창을 닫으면 종료)
"""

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
from isaacsim.core.api.objects import DynamicCuboid

RENDERING_DT = 1.0 / 60.0  # 한 프레임의 시간 (초)

# 장면 구성: World 생성 -> 물체 추가 -> reset
world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=RENDERING_DT)
world.scene.add_default_ground_plane()
# 조명: 화면 위 Lighting 메뉴에서 "Default" 를 고른 것과 같다
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
cube = world.scene.add(
    DynamicCuboid(prim_path="/World/Cube", name="cube", position=np.array([0.0, 0.0, 1.0]), size=0.1)
)
world.reset()  # 물체를 다 넣은 뒤 한 번: 물리를 시작할 준비

# ============================================================
# 3. 메인 루프 (창이 열려 있는 동안 한 프레임씩 진행)
# ============================================================
frame = 0


frame_two_sec = int(2.0/ RENDERING_DT)
print(f"2초는 {frame_two_sec} 프레임")

while simulation_app.is_running():
    world.step(render=True)  # 한 프레임(1/60 초) 진행. 이 안에서 큐브가 중력으로 떨어진다
    frame += 1
    if frame % 30 == 0 and frame <= 180:  # 처음 180 프레임 동안 30 프레임마다 출력
        height = cube.get_world_pose()[0][2]
        #print(f"프레임 {frame:3d} | 시간 {frame * RENDERING_DT:.2f} 초 | 큐브 높이 {height:.3f} m")

    if frame == frame_two_sec:
        cur_height = cube.get_world_pose()[0][2]
        print(f"{frame} 프레임 ({frame * RENDERING_DT:.1f} 초): 큐브 높이 {cur_height:.3f} m")
    
        # 월드 초기화 시 큐브가 초기 등록 위치(1.0 m)로 리셋
        print(f'reset 전 큐브 높이 {cur_height:.3f} m')
        world.reset()
        h_after = cube.get_world_pose()[0][2]
        print(f"reset 후 큐브 높이 {h_after:.3f} m")

        

   
    if frame == 180:
        current_pos = cube.get_world_pose()[0]
        print(f"옮긴 뒤 60 프레임: 큐브 위치 [ {current_pos[0]:.3f} {current_pos[1]:.3f} {current_pos[2]:.3f} ]")
        #break

    if frame == 300:
        # 큐브 위치를 [0.3, 0, 1.0]으로 변경
        target_pos = np.array([0.3, 0.0, 1.0])
        cube.set_world_pose(position=target_pos)
        print("큐브를 (0.3, 0, 1.0) 으로 옮김")

    if frame == 360:
        pos_360 = cube.get_world_pose()[0]
        print(f"옮긴 뒤 60 프레임: 큐브 위치 [ {pos_360[0]:.3f} {pos_360[1]:.3f} {pos_360[2]:.3f} ]")
        break

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
