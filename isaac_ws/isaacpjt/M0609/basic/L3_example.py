"""[L3 연습 문제] 장면 객체: 추가, 조회, 이동

실행: isaac_python L3_scene_objects.py   (창을 닫으면 종료)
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
from isaacsim.core.api.objects import DynamicCone, VisualCone
from isaacsim.core.utils.rotations import euler_angles_to_quat, quat_to_euler_angles

RENDERING_DT = 1.0 / 60.0

# 장면 구성
world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=RENDERING_DT)
world.scene.add_default_ground_plane()
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

# [연습 문제 1] 원뿔 두 개 추가
# red: DynamicCone (물리 O, 충돌 O), x축으로 60도 기울임
red_init_quat = euler_angles_to_quat(np.array([60.0, 0.0, 0.0]), deg"""

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp
rees=True)
world.scene.add(
    DynamicCone(
        prim_path="/World/RedCone",
        name="red",
        position=np.array([0.4, 0.0, 0.5]),
        orientation=red_init_quat,
        radius=0.05,
        height=0.15,
        color=np.array([1.0, 0.0, 0.0]),
    )
)

# yellow: VisualCone (물리 X, 충돌 X), 같은 크기, 노란색
world.scene.add(
    VisualCone(
        prim_path="/World/YellowCone",
        name="yellow",
        position=np.array([0.4, 0.0, 0.8]),
        radius=0.05,
        height=0.15,
        color=np.array([1.0, 1.0, 0.0]),
    )
)

world.reset()

# 이름으로 객체 조회
red = world.scene.get_object("red")
yellow = world.scene.get_object("yellow")

# ============================================================
# 3. 메인 루프
# ============================================================
frame = 0
while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    # [연습 문제 2] 매 프레임 yellow 가 red 보다 0.3 m 위에서 같은 자세를 따라 함
    red_pos, red_quat = red.get_world_pose()
    yellow.set_world_pose(
        position=red_pos + np.array([0.0, 0.0, 0.3]),
        orientation=red_quat,
    )

    # [연습 문제 3] 60프레임(1초)마다 red 의 위치와 각도(deg) 출력
    if frame % 60 == 0:
        euler_deg = quat_to_euler_angles(red_quat, degrees=True)
        print(
            f"{frame:4d} 프레임 ({frame * RENDERING_DT:4.1f} 초) | "
            f"위치: {np.round(red_pos, 3)} m | 각도(deg): {np.round(euler_deg, 1)}"
        )

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()