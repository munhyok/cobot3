"""[L3 예제] RedCone을 YellowCone이 매 프레임 0.3m 위에서 따라가는 장면

실행:
    isaac_python L3_scene_objects_follow.py

동작:
    - Blue 큐브: 중력에 의해 낙하
    - Wall: 고정
    - RedCone: 물리 객체(DynamicCone)
    - YellowCone: RedCone의 위치보다 Z축으로 0.3m 위를 매 프레임 추적
    - Red 타겟: 기존 예제처럼 타원 궤도로 이동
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
from isaacsim.core.api.objects import (
    DynamicCuboid,
    FixedCuboid,
    VisualCuboid,
    DynamicCone,
    VisualCone,
)
from isaacsim.core.utils.rotations import (
    euler_angles_to_quat,
    quat_to_euler_angles,
)


# ============================================================
# 3. 월드 생성
# ============================================================
world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()

omni.kit.commands.execute(
    "SetLightingMenuModeCommand",
    lighting_mode="Default",
)

# ============================================================
# 4. 장면 객체 생성
# ============================================================


# 4-3. 물리적으로 움직이는 빨간 원뿔
redcone = world.scene.add(
    DynamicCone(
        prim_path="/World/RedCone",
        name="redcone",
        position=np.array([0.4, 0.0, 0.5]),
        orientation=euler_angles_to_quat(
            np.array([60.0, 0.0, 0.0]),
            degrees=True,
        ),
        radius=0.05,
        height=0.15,
        color=np.array([1.0, 0.0, 0.0]),
    )
)

# 4-4. 빨간 원뿔을 추적하는 노란 원뿔
yellowcone = world.scene.add(
    VisualCone(
        prim_path="/World/YellowCone",
        name="yellowcone",
        position=np.array([0.4, 0.0, 0.8]),
        orientation=euler_angles_to_quat(
            np.array([60.0, 0.0, 0.0]),
            degrees=True,
        ),
        radius=0.05,
        height=0.15,
        color=np.array([1.0, 1.0, 0.0]),
    )
)

# 월드 초기화
world.reset()

# ============================================================
# 5. 메인 루프
# ============================================================
frame = 0
FOLLOW_HEIGHT = 0.3  # RedCone과 YellowCone 사이의 Z축 거리(m)

try:
    while simulation_app.is_running():
        # 물리 시뮬레이션을 한 프레임 진행
        world.step(render=True)
        frame += 1

        # ----------------------------------------------------
        # YellowCone이 RedCone을 매 프레임 추적
        # ----------------------------------------------------
        red_position, red_orientation = redcone.get_world_pose()

        # X, Y는 RedCone과 같게 하고 Z만 0.3m 높게 설정
        yellow_position = red_position + np.array(
            [0.0, 0.0, FOLLOW_HEIGHT]
        )

        # YellowCone의 위치와 회전을 RedCone에 맞춰 갱신
        yellowcone.set_world_pose(
            position=yellow_position,
            orientation=red_orientation,
        )


        # ----------------------------------------------------
        # 60프레임마다 위치 확인
        # ----------------------------------------------------
        if frame % 60 == 0:
            yellow_position_check, _ = yellowcone.get_world_pose()

            print(
                f"{frame} 프레임 | "
                f"RedCone: {np.round(red_position, 3)} | "
                f"YellowCone: {np.round(yellow_position_check, 3)} | "
                f"높이 차이: "
                f"{yellow_position_check[2] - red_position[2]:.3f}m"
            )

finally:
    # 창을 닫거나 실행이 종료될 때 앱 정리
    simulation_app.close()
