"""Isaac 깊이 노이즈 주입 노드 (설계 문서 8.6, Isaac 전용). 로봇마다 하나, 네임스페이스 /robot_a 또는 /robot_b.

Isaac 깊이에는 노이즈가 없으므로, 측정 노드가 실기와 같은 토픽·같은 코드로 D435 수준 깊이를 받게 한다.

    구독  <camera_ns>/aligned_depth_to_color/image_raw_clean   (Isaac이 이 이름으로 발행하게 바꾼다)
    발행  <camera_ns>/aligned_depth_to_color/image_raw         (헤더·encoding 그대로)
    camera_ns 기본값 = /camera (수확 로봇 손목 D455, 한 대뿐이므로 이 노드도 하나만 띄운다).
    가짜 카메라처럼 로봇마다 카메라가 따로 있으면 camera_ns:=crate_cam (네임스페이스 기준 상대 이름).
    처리  m로 변환 → core.noise_model.apply_noise (경계 튐 → 거리 비례 노이즈 → 누락) → 같은 encoding으로 다시

파라미터 (실행 중 변경 가능 — 강건성 시험 DV10에서 k를 키워 본다)
    enabled (true), k (3.0), dropout (0.01), flying_ratio (0.5), edge_jump (0.020),
    seed (-1 = 매번 다름, 0 이상 = 재현), depth_scale (16UC1 입력 단위, 0.001)

실행 예:
    ros2 run strawberry_crate depth_noise_injector --ros-args -r __ns:=/robot_a -p k:=5.0
    ros2 param set /robot_a/depth_noise_injector k 8.0
"""

from __future__ import annotations

import threading

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from ..core.noise_model import D435NoiseParams, apply_noise
from ..frame_io import depth_to_m, encode_depth

_NOISE_KEYS = ("k", "dropout", "flying_ratio", "edge_jump")


class DepthNoiseInjector(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("depth_noise_injector", **kwargs)
        defaults = D435NoiseParams()
        any_number = ParameterDescriptor(dynamic_typing=True)  # k:=5 처럼 정수로 줘도 받게
        self.declare_parameter("enabled", True)
        for key in _NOISE_KEYS:
            self.declare_parameter(key, float(getattr(defaults, key)), any_number)
        self.declare_parameter("seed", -1)
        self.declare_parameter("depth_scale", 0.001, any_number)
        self._lock = threading.Lock()
        self._apply({p.name: p.value for p in self.get_parameters(
            ["enabled", "seed", "depth_scale", *_NOISE_KEYS])})
        self.add_on_set_parameters_callback(self._on_params)
        q = qos_profile_sensor_data
        cam_ns = str(self.declare_parameter("camera_ns", "/camera").value).rstrip("/")
        self.pub = self.create_publisher(Image, f"{cam_ns}/aligned_depth_to_color/image_raw", q)
        self.create_subscription(Image, f"{cam_ns}/aligned_depth_to_color/image_raw_clean", self._on_depth, q)
        self.n_frames = 0
        self.get_logger().info(f"깊이 노이즈 주입: {self._describe()}")

    # -------------------------------------------------------------- 파라미터
    def _apply(self, values: dict) -> None:
        """values는 바뀐 것만 담아도 된다. 잘못된 값이면 ValueError (아무것도 바꾸지 않음)."""
        cur = {k: getattr(self, "_noise", D435NoiseParams()).__dict__[k] for k in _NOISE_KEYS}
        cur.update({k: float(v) for k, v in values.items() if k in _NOISE_KEYS})
        noise = D435NoiseParams(**cur)  # 범위 검사
        if "depth_scale" in values and not float(values["depth_scale"]) > 0:
            raise ValueError("depth_scale은 양수")
        with self._lock:
            self._noise = noise
            if "enabled" in values:
                self._enabled = bool(values["enabled"])
            if "depth_scale" in values:
                self._depth_scale = float(values["depth_scale"])
            if "seed" in values:
                seed = int(values["seed"])
                self._rng = np.random.default_rng(seed if seed >= 0 else None)

    def _on_params(self, params) -> SetParametersResult:
        try:
            self._apply({p.name: p.value for p in params})
        except (ValueError, TypeError) as e:
            return SetParametersResult(successful=False, reason=str(e))
        self.get_logger().info(f"파라미터 변경: {self._describe()}")
        return SetParametersResult(successful=True)

    def _describe(self) -> str:
        n = self._noise
        return (f"enabled={self._enabled}, k={n.k}, dropout={n.dropout}, flying_ratio={n.flying_ratio}, "
                f"edge_jump={n.edge_jump} m")

    # -------------------------------------------------------------- 영상
    def _on_depth(self, msg: Image) -> None:
        with self._lock:
            enabled, noise, rng, scale = self._enabled, self._noise, self._rng, self._depth_scale
        if not enabled:
            self.pub.publish(msg)
            return
        try:
            d = depth_to_m(msg.encoding, msg.height, msg.width, msg.step, msg.data, scale, bool(msg.is_bigendian))
            step, data = encode_depth(apply_noise(d, noise, rng), msg.encoding, scale)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        out = Image(header=msg.header, height=msg.height, width=msg.width, encoding=msg.encoding,
                    is_bigendian=0, step=step, data=data)
        self.pub.publish(out)
        self.n_frames += 1


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DepthNoiseInjector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
