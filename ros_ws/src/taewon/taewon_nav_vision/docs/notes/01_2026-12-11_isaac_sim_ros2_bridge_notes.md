# Isaac Sim 내부 ROS 2 노드 구현 가이드 (내일 작업용)

> **문서 구분**: 특이사항 (`notes`)  
> **작성일**: 2026-12-11  
> **관련 개발기록**: [개발기록 01](../dev_log/01_2026-12-11_dev_log.md)

- **작성일**: 2026-12-11
- **목적**: `sim_scene_1m.usd` 기반 1단계 초기화(`/sim/ready`) 및 Isaac Sim ↔ ROS 2 브리지 Python Standalone 스크립트 구현 기준 정리
- **참고 규칙**: `docs/code/code-style-prompt.md` (Type A: Isaac Sim 스크립트)

---

## 1. Isaac Sim + ROS 2 구현 방법 2가지

1. **OmniGraph (GUI Action Graph) 방식** *(현재 `sim_scene_1m.usd` 방식)*
   - Isaac Sim GUI에서 노드를 연결해 `/odom`, `/cmd_vel`, `/camera/...`, `/joint_command`를 발행·구독.
   - 빠른 연결에는 유리하지만 조건 분기·초기화 대기·Git 코드 관리가 어려움.
2. **Python Standalone 스크립트 방식 (`~/isaacsim/python.sh 파일.py`, 권장)**
   - Python 코드 한 파일 안에서 **Isaac Sim 시뮬레이션 스텝**과 **`rclpy` ROS 2 노드**를 동시에 실행.
   - 씬 자동 로드, M0609 홈 포즈 고정, 1~2초 안정화 대기 후 `/sim/ready` 발행 등 1단계 제어에 적합.

---

## 2. Python Standalone 스크립트 5단계 큰 틀

```text
[1] SimulationApp 먼저 생성 (rclpy, omni.* import 보다 반드시 먼저!)
       ↓
[2] enable_extension("isaacsim.ros2.bridge") 활성화 → 그 다음에 import rclpy
       ↓
[3] USD 씬 로드(sim_scene_1m.usd) + World / 로봇 핸들 초기화 + world.reset()
       ↓
[4] rclpy.init() + ROS 2 Node 생성 (Pub/Sub/Service 등록, 예: /sim/ready)
       ↓
[5] 메인 루프: while simulation_app.is_running():
       ├─ world.step(render=True)               # 물리 + 렌더링 1스텝
       └─ rclpy.spin_once(node, timeout_sec=0)  # 블로킹 없이 ROS 콜백 처리
```

> **주의**: 루프 안에서 `rclpy.spin(node)`를 호출하면 시뮬레이션이 멈추므로 반드시 `rclpy.spin_once(node, timeout_sec=0.0)`을 사용합니다.

---

## 3. 바로 시작할 수 있는 기본 템플릿 (Type A 양식)

```python
"""
Isaac Sim 1단계 시뮬레이션 시작 및 ROS 2 브리지 노드 템플릿.

실행: ~/isaacsim/python.sh <스크립트_경로>.py
"""

from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

from isaacsim.core.api import World
from isaacsim.core.utils.extensions import enable_extension
import omni.usd

enable_extension("isaacsim.ros2.bridge")

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

# ============================================================
# 1. 상수
# ============================================================
SCENE_USD = Path(__file__).resolve().parents[2] / "ros_ws" / "src" / "taewon" / "taewon_nav_vision" / "sim_scene_1m.usd"
STABILIZE_STEPS = 60  # 약 1~2초 안정화 대기


# ============================================================
# 2. ROS 2 노드 클래스
# ============================================================
class SimBridgeNode(Node):
    """시뮬레이션 준비 상태(/sim/ready)와 기본 ROS 2 인터페이스를 관리한다."""

    def __init__(self) -> None:
        super().__init__("sim_bridge_node")
        self._ready_pub = self.create_publisher(Bool, "sim/ready", 10)

    def publish_ready(self, ready: bool) -> None:
        """시뮬레이션 초기화 완료 신호를 발행한다."""
        self._ready_pub.publish(Bool(data=ready))


# ============================================================
# 3. 메인 루프
# ============================================================
def main() -> None:
    """USD 씬 로드 후 시뮬레이션 스텝과 ROS 2 콜백을 병행 실행한다."""
    omni.usd.get_context().open_stage(str(SCENE_USD))
    world = World(stage_units_in_meters=1.0)
    world.reset()

    rclpy.init()
    node = SimBridgeNode()
    step_count = 0
    ready_sent = False

    try:
        while simulation_app.is_running():
            world.step(render=True)
            step_count += 1
            if not ready_sent and step_count >= STABILIZE_STEPS:
                node.publish_ready(True)
                ready_sent = True
            rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        simulation_app.close()


if __name__ == "__main__":
    main()
```

---

## 4. 내일 작업 시 체크포인트

1. **터미널 환경 분리 (Python 3.11 vs 3.12 충돌 방지)**
   - Isaac Sim 실행 터미널에서는 **`source /opt/ros/jazzy/setup.bash`를 하지 말고**, 아래 환경변수만 설정 후 `~/isaacsim/python.sh`로 실행:
     ```bash
     export ROS_DISTRO=jazzy
     export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
     export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/home/rokey/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib
     ~/isaacsim/python.sh <스크립트>.py
     ```
2. **코드 스타일 (Type A)**: `isaac_ws/isaacpjt/...`에 저장, 큰따옴표(`"`), 한 줄 최대 120자, SI 단위(`m`, `rad`, `s`).
3. **역할 분리**: Isaac Sim 스크립트는 **씬 로드 + `/sim/ready` + 센서/구동 브리지**만 담당하고, 주행·구역판정·탐지 로직은 기존 `taewon_nav_vision` 패키지에서 수행.
