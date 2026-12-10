# 코드 양식 통일 프롬프트 (Isaac Sim 5.1 + ROS 2 Jazzy)

이 문서는 두 가지로 쓴다.
1. **규칙 문서**: 팀원이 코드를 쓸 때 참고하는 양식
2. **AI 프롬프트**: 맨 아래 `프롬프트` 블록을 복사해서 Claude·ChatGPT 등에 코드와 함께 붙여 넣으면, 이 양식에 맞게 코드를 고쳐 준다

## 근거로 삼은 공식 양식

| 출처 | 적용 대상 | 핵심 |
|---|---|---|
| PEP 8 / PEP 257 | 모든 Python 코드 | 이름 규칙, docstring |
| ROS 2 Code Style (`ament_flake8`, `ament_pep257`) | ROS 2 패키지(`ws/src`) 노드 | 한 줄 99자, 작은따옴표 `'`, import 순서 |
| Isaac Sim 공식 standalone 예제 (`~/isaacsim/standalone_examples/api/isaacsim.ros2.bridge/*.py`) | Isaac Sim에서 `python.sh`로 실행하는 스크립트 | `SimulationApp` 먼저 → `enable_extension("isaacsim.ros2.bridge")` → `rclpy` import, 큰따옴표 `"`, 한 줄 120자(black) |
| REP-103 / REP-105 | 좌표·단위·TF | SI 단위(m, rad, s), x 앞·y 왼쪽·z 위, `map`→`odom`→`base_link` |

> Isaac Sim 쪽은 NVIDIA 공식 코드 양식(black 120자, 큰따옴표), ROS 2 쪽은 ROS 공식 린터(ament_flake8) 양식을 따른다.
> 두 양식이 다르므로 **파일 종류에 따라 나눠서** 적용한다.

---

## 1. 파일 종류 구분

| 종류 | 위치 예시 | 실행 방법 | 따옴표 | 한 줄 최대 |
|---|---|---|---|---|
| **A. Isaac Sim 스크립트** (ROS 2 브리지 포함) | `ws/isaacpjt/**` | `~/isaacsim/python.sh 파일.py` | `"` | 120자 |
| **B. ROS 2 노드** (Isaac Sim 밖에서 실행) | `ws/src/<패키지>/**` | `ros2 run` / `ros2 launch` | `'` | 99자 |

- 한 파일 안에서 `SimulationApp`과 `rclpy`를 같이 쓰면 **A**로 본다.
- 파일 이름: `snake_case.py`. 과제 파일은 `L<번호>_<기능>_<사용자명>.py` (예: `L7_gripper_steps_hoteasik.py`). 파일 이름에 공백 금지.

---

## 2. 공통 규칙 (A·B 모두)

### 이름
| 대상 | 규칙 | 예 |
|---|---|---|
| 변수·함수·메서드 | `snake_case` | `get_cube_pose()` |
| 클래스 | `PascalCase` | `PickPlaceController` |
| 상수 (모듈 맨 위) | `UPPER_SNAKE_CASE` | `ARM_JOINTS`, `CUBE_SIZE` |
| 내부용 | 앞에 `_` | `self._step_index` |
| ROS 노드 이름 | `snake_case` | `'color_detector'` |
| 토픽·서비스·액션 | `snake_case`, **앞에 `/` 붙이지 않음** (namespace 적용 가능하게) | `'joint_command'`, `'color_id'` |
| prim 경로 | `/World/<PascalCase>` | `/World/M0609`, `/World/Cube` |

### 단위와 좌표 (REP-103)
- 코드 내부 계산은 **m, rad, s**. 사람이 읽기 쉬운 도(deg)를 쓸 때는 상수 이름 끝에 `_DEG`를 붙이고, 사용할 때 `np.radians()`로 바꾼다.
- 단위가 있는 상수에는 주석으로 단위를 적는다: `CUBE_SIZE = 0.0515  # m`
- 좌표계: x 앞, y 왼쪽, z 위. TF 프레임: `map` → `odom` → `base_link` (REP-105).

### 파일 구조
1. 모듈 docstring (무엇을 하는지 + `실행:` 명령)
2. import
3. 상수
4. 함수 / 클래스
5. `main()` 과 `if __name__ == "__main__":`

### 주석과 docstring
- 모듈·클래스·공개 함수에는 docstring(`"""..."""`)을 단다. 한국어 가능.
- 큰 구역은 아래 구분선을 쓴다(팀 기존 양식).
  ```python
  # ============================================================
  # 1. 구역 이름
  # ============================================================
  ```
- 매직 넘버 금지: 숫자는 이름 있는 상수로 뺀다.
- 주석은 "무엇"보다 "왜"를 쓴다.

### 그 밖
- 들여쓰기 공백 4칸, 탭 금지.
- `from x import *` 금지.
- `print` 대신 ROS 노드에서는 `self.get_logger().info()`, Isaac Sim 스크립트에서는 `carb.log_info()` 또는 `print` 허용.
- 경로는 하드코딩하지 않고 `Path(__file__).resolve()` 기준 상대 경로를 쓴다.

---

## 3. A. Isaac Sim 스크립트 양식

### 순서 규칙 (가장 중요)
1. `from isaacsim import SimulationApp` → `simulation_app = SimulationApp({...})` **가장 먼저**
2. 그다음 `omni.*`, `isaacsim.*`, `pxr` import (앱이 켜진 뒤에만 import 가능)
3. ROS 2를 쓰면 `enable_extension("isaacsim.ros2.bridge")` → `simulation_app.update()`
4. **그다음에** `rclpy`와 메시지 타입 import (Isaac Sim 안에 들어 있는 rclpy를 쓴다)
5. 앱 시작 뒤 import에는 `# noqa: E402`를 붙여도 된다.
6. Isaac Sim 4.5 이상의 `isaacsim.*` 모듈 이름을 쓴다. 예전 `omni.isaac.*` 이름은 새 코드에서 쓰지 않는다.

### 시뮬레이션 루프 규칙
- 루프 안에서 `rclpy.spin()` 금지 (멈춤). `rclpy.spin_once(node, timeout_sec=0.0)`를 `world.step()`마다 한 번 부른다.
- ROS 콜백에서는 값만 저장하고, 실제 prim·로봇 조작은 루프 안에서 한다.
- 정지 → 재생 시 `world.reset()` 처리.
- 종료 시 `node.destroy_node()` → `rclpy.shutdown()` → `simulation_app.close()` 순서로 정리.
- ROS 쪽이 시뮬레이션 시간을 쓰려면 Isaac Sim에서 `/clock`을 발행하고, ROS 노드는 `use_sim_time:=true`.

### 템플릿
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

---

## 4. B. ROS 2 노드 양식 (Isaac Sim 밖)

- `ament_flake8` 기준: 한 줄 99자, 작은따옴표 `'`, import 순서는 google 스타일: 표준 라이브러리 → 서드파티(ROS 포함: `cv2`, `numpy`, `rclpy`, `*_msgs`) → 우리 패키지. 묶음 사이 빈 줄, 묶음 안은 모듈 이름 알파벳 순.
- 노드는 `Node`를 상속한 클래스 하나 + `main(args=None)` 함수.
- 토픽 이름·주기·임계값 등 바뀔 수 있는 값은 `declare_parameter()`로 받는다.
- 종료는 `try / except KeyboardInterrupt / finally`로 정리.
- 시뮬레이션과 연동할 때는 `use_sim_time` 파라미터를 켜고 실행한다.

### 템플릿
```python
"""카메라 이미지에서 큐브 색을 찾아 color_id 토픽으로 발행한다.

실행: ros2 run <패키지> color_detector --ros-args -p use_sim_time:=true
"""

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32

QOS_DEPTH = 10
COLOR_NONE = 0


class ColorDetector(Node):
    """rgb 이미지를 받아 HSV 범위로 색 ID를 판별한다."""

    def __init__(self):
        super().__init__('color_detector')
        self.declare_parameter('image_topic', 'rgb')
        self.declare_parameter('min_area_px', 500)

        image_topic = self.get_parameter('image_topic').value
        self._min_area_px = self.get_parameter('min_area_px').value
        self._bridge = CvBridge()

        self.create_subscription(Image, image_topic, self._on_image, QOS_DEPTH)
        self._color_pub = self.create_publisher(Int32, 'color_id', QOS_DEPTH)

    def _on_image(self, msg: Image) -> None:
        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        color_id = self._detect(frame)
        self._color_pub.publish(Int32(data=color_id))

    def _detect(self, frame: np.ndarray) -> int:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        # ... 색 판별 ...
        return COLOR_NONE


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
```

---

## 5. 프롬프트 (복사해서 사용)

아래 블록 전체를 복사한 뒤, 맨 끝 `[여기에 코드 붙여넣기]` 자리에 코드를 넣어 AI에게 보낸다.

````text
너는 Isaac Sim 5.1 + ROS 2 Jazzy 프로젝트의 코드 리뷰어다.
아래 코드를 팀 양식에 맞게 고쳐라. 동작(로직, 값, 순서)은 바꾸지 말고 양식만 맞춘다.
동작을 바꿔야만 고칠 수 있는 문제(버그, 루프 안 rclpy.spin 등)는 고치지 말고 마지막에 "확인 필요" 목록으로 알려라.

[1단계: 파일 종류 판별]
- SimulationApp 을 쓰면 "A. Isaac Sim 스크립트": 큰따옴표 ", 한 줄 120자 이하.
- SimulationApp 없이 rclpy 노드만 있으면 "B. ROS 2 노드": 작은따옴표 ', 한 줄 99자 이하 (ament_flake8).

[2단계: 공통 규칙]
- PEP 8: 변수/함수 snake_case, 클래스 PascalCase, 상수 UPPER_SNAKE_CASE, 내부용은 앞에 _.
- 들여쓰기 공백 4칸. from x import * 금지.
- 파일 구조: 모듈 docstring("무엇을 하는지" + "실행: ..." 줄) → import → 상수 → 함수/클래스 → main() → if __name__ == "__main__":
- 모듈, 클래스, 공개 함수에 docstring. 한국어로 짧게.
- 큰 구역은 아래 구분선으로 나누고 번호를 붙인다.
  # ============================================================
  # 1. 구역 이름
  # ============================================================
- 매직 넘버는 이름 있는 상수로 뺀다. 단위가 있으면 주석에 단위(m, rad, s, deg, px)를 적는다.
- 내부 계산은 SI 단위(m, rad, s). 도 단위 상수는 이름 끝에 _DEG, 사용할 때 np.radians().
- 좌표계 REP-103 (x 앞, y 왼쪽, z 위), TF 프레임 REP-105 (map → odom → base_link).
- ROS 노드 이름과 토픽/서비스/액션 이름은 snake_case, 토픽 이름 앞에 / 를 붙이지 않는다.
- 토픽 이름, QoS depth 같은 값은 상수 또는 파라미터로 뺀다.
- 파일 경로는 Path(__file__).resolve() 기준 상대 경로.
- 타입 힌트는 함수 인자와 반환값에 단다.

[3단계: A. Isaac Sim 스크립트 추가 규칙]
- import 순서를 반드시 지킨다:
  1) from isaacsim import SimulationApp → simulation_app = SimulationApp({...}) 를 가장 먼저
  2) omni.*, isaacsim.*, pxr, numpy 등 import (필요하면 # noqa: E402)
  3) ROS 2 사용 시 enable_extension("isaacsim.ros2.bridge") → simulation_app.update()
  4) 그다음 rclpy 와 메시지 타입 import (Isaac Sim 내장 rclpy)
- isaacsim.* 모듈 이름을 쓴다. omni.isaac.* 예전 이름이 있으면 isaacsim.* 로 바꾸고 바꾼 목록을 알려라.
- prim 경로는 /World/<PascalCase> 형식, 상수로 뺀다.
- ROS 콜백은 값만 저장하고, 로봇/prim 조작은 시뮬레이션 루프에서 한다.
- 루프에서는 world.step(render=True) 다음 rclpy.spin_once(node, timeout_sec=0.0).
- 종료 정리는 try/finally 에서 node.destroy_node() → rclpy.shutdown() → simulation_app.close().

[4단계: B. ROS 2 노드 추가 규칙]
- import 순서는 ament_flake8 의 google 스타일: 표준 라이브러리 → 서드파티(cv2, numpy, rclpy, *_msgs 모두 포함) → 우리 패키지. 묶음 사이 빈 줄, 묶음 안은 모듈 이름 알파벳 순.
- Node 를 상속한 클래스 + main(args=None) 함수.
- 바뀔 수 있는 값(토픽 이름, 임계값, 주기)은 declare_parameter() 로 받는다.
- 로그는 print 대신 self.get_logger().info()/warn()/error().
- main 은 rclpy.init(args=args) → try: rclpy.spin(node) / except KeyboardInterrupt: pass / finally: node.destroy_node(); rclpy.try_shutdown().

[출력 형식]
1. 판별한 파일 종류 (A 또는 B) 한 줄
2. 고친 전체 코드 (코드 블록 하나)
3. 바꾼 점 목록 (짧게, 항목별)
4. 확인 필요 목록 (동작에 영향이 있어 고치지 않은 것. 없으면 "없음")

[코드]
[여기에 코드 붙여넣기]
````
