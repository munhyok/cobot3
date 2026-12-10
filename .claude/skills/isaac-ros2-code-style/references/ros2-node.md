# B. ROS 2 노드 양식 (Isaac Sim 밖에서 실행)


- `ament_flake8` 기준: 한 줄 99자, 작은따옴표 `'`, import 순서는 google 스타일: 표준 라이브러리 → 서드파티(ROS 포함: `cv2`, `numpy`, `rclpy`, `*_msgs`) → 우리 패키지. 묶음 사이 빈 줄, 묶음 안은 모듈 이름 알파벳 순.
- 노드는 `Node`를 상속한 클래스 하나 + `main(args=None)` 함수.
- 토픽 이름·주기·임계값 등 바뀔 수 있는 값은 `declare_parameter()`로 받는다.
- 종료는 `try / except KeyboardInterrupt / finally`로 정리.
- 시뮬레이션과 연동할 때는 `use_sim_time` 파라미터를 켜고 실행한다.

## 템플릿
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
