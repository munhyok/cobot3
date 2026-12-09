"""[L3 예제] 장면 객체: 추가, 조회, 이동

실행: isaac_python L3_scene_objects.py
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
from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid, VisualCuboid, DynamicCone, VisualCone
from isaacsim.core.utils.rotations import euler_angles_to_quat, quat_to_euler_angles

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()

# 조명: 화면 위 Lighting 메뉴에서 "Default" 를 고른 것과 같다
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

# # 1) 떨어지는 파란 큐브 (5 cm)
# world.scene.add(
#     DynamicCuboid(
#         prim_path="/World/Blue", name="blue", position=np.array([0.0, 0.0, 1.0]),
#         scale=np.array([0.05, 0.05, 0.05]), size=1.0, color=np.array([0, 0, 1.0]),
#     )
# )
# # 2) 움직이지 않는 회색 벽 (30 x 3 x 30 cm)
# world.scene.add(
#     FixedCuboid(
#         prim_path="/World/Wall", name="wall", position=np.array([0.5, 0.0, 0.15]),
#         scale=np.array([0.3, 0.03, 0.3]), size=1.0, color=np.array([0.5, 0.5, 0.5]),
#     )
# )
# # 3) 보이기만 하는 빨간 타겟 (파란 큐브 둘레를 돌며 벽을 그대로 통과)
# red = world.scene.add(
#     VisualCuboid(
#         prim_path="/World/Red", name="red", position=np.array([0.5, 0.0, 0.15]),
#         size=0.05, color=np.array([1.0, 0, 0]),
#     )
# )

init_orientation = euler_angles_to_quat(np.array([60.0, 0.0, 0.0]), degrees=True)

red_cone = world.scene.add(
    DynamicCone(
        prim_path="/World/red_cone",
        name="red_cone",
        position=np.array([0.4, 0.0, 0.5]),
        radius=0.05,
        height=0.15,
        color=np.array([1.0, 0.0, 0.0]),
        orientation=init_orientation,
    )
)

yellow_cone = world.scene.add(
    VisualCone(
        prim_path="/World/yellow_cone",
        name="yellow_cone",
        position=np.array([0.4, 0.0, 0.8]),
        radius=0.05,
        height=0.15,
        color=np.array([1.0, 1.0, 0.0]),
    )
)

world.reset()

# ============================================================
# 3. 메인 루프 (창이 열려 있는 동안 한 프레임씩 진행)
# ============================================================
frame = 0
while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    red_pos, red_ori = red_cone.get_world_pose()

    # yellow_cone을 red보다 0.3m 높은 z 위치에서 동일한 회전으로 동기화
    yellow_cone.set_world_pose(
        position=np.array([red_pos[0], red_pos[1], red_pos[2] + 0.3]),
        orientation=red_ori,
    )

    if frame % 60 == 0:
        print(f"프레임 {frame:3d} | red 위치: {np.round(red_pos, 3)} | yellow 위치: {np.round(yellow_cone.get_world_pose()[0], 3)}")

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
