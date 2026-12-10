# A. Isaac Sim 스크립트 양식 (SimulationApp 사용 파일)


## 순서 규칙 (가장 중요)
1. `from isaacsim import SimulationApp` → `simulation_app = SimulationApp({...})` **가장 먼저**
2. 그다음 `omni.*`, `isaacsim.*`, `pxr` import (앱이 켜진 뒤에만 import 가능)
3. ROS 2를 쓰면 `enable_extension("isaacsim.ros2.bridge")` → `simulation_app.update()`
4. **그다음에** `rclpy`와 메시지 타입 import (Isaac Sim 안에 들어 있는 rclpy를 쓴다)
5. 앱 시작 뒤 import에는 `# noqa: E402`를 붙여도 된다.
6. Isaac Sim 4.5 이상의 `isaacsim.*` 모듈 이름을 쓴다. 예전 `omni.isaac.*` 이름은 새 코드에서 쓰지 않는다.

## 시뮬레이션 루프 규칙
- 루프 안에서 `rclpy.spin()` 금지 (멈춤). `rclpy.spin_once(node, timeout_sec=0.0)`를 `world.step()`마다 한 번 부른다.
- ROS 콜백에서는 값만 저장하고, 실제 prim·로봇 조작은 루프 안에서 한다.
- 정지 → 재생 시 `world.reset()` 처리.
- 종료 시 `node.destroy_node()` → `rclpy.shutdown()` → `simulation_app.close()` 순서로 정리.
- ROS 쪽이 시뮬레이션 시간을 쓰려면 Isaac Sim에서 `/clock`을 발행하고, ROS 노드는 `use_sim_time:=true`.

## 템플릿
```python
"""M0609 관절 명령 구독 데모: joint_command 토픽을 받아 로봇을 움직인다.

실행: ~/isaacsim/python.sh L8_joint_command_<사용자명>.py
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
import numpy as np  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402

# ============================================================
# 3. ROS 2 브리지 켜고 rclpy import (Isaac Sim 내장 rclpy)
# ============================================================
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402

# ============================================================
# 4. 상수
# ============================================================
ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"
ROBOT_PRIM_PATH = "/World/M0609"
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = [0, 0, 90, 0, 90, 0]
JOINT_COMMAND_TOPIC = "joint_command"
QOS_DEPTH = 10


# ============================================================
# 5. ROS 2 노드
# ============================================================
class JointCommandSubscriber(Node):
    """joint_command 토픽을 받아 최신 목표 관절값을 저장한다."""

    def __init__(self):
        super().__init__("joint_command_subscriber")
        self._target_rad = np.radians(HOME_DEG)
        self.create_subscription(JointState, JOINT_COMMAND_TOPIC, self._on_command, QOS_DEPTH)

    def _on_command(self, msg: JointState) -> None:
        # 콜백에서는 값만 저장한다. 로봇 조작은 시뮬레이션 루프에서.
        self._target_rad = np.array(msg.position[: len(ARM_JOINTS)])

    @property
    def target_rad(self) -> np.ndarray:
        return self._target_rad


# ============================================================
# 6. main
# ============================================================
def main() -> None:
    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path=ROBOT_PRIM_PATH)
    robot = world.scene.add(SingleArticulation(prim_path=ROBOT_PRIM_PATH, name="m0609"))
    world.reset()

    rclpy.init()
    node = JointCommandSubscriber()
    try:
        while simulation_app.is_running():
            world.step(render=True)
            rclpy.spin_once(node, timeout_sec=0.0)
            if world.is_playing():
                robot.apply_action(ArticulationAction(joint_positions=node.target_rad))
    finally:
        node.destroy_node()
        rclpy.shutdown()
        simulation_app.close()


if __name__ == "__main__":
    main()
```
