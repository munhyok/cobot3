#!/usr/bin/env python3
"""가짜 상자 카메라 노드 — Isaac 없이 crate_height_mapper를 시험한다.

합성 장면(test/synthetic_scene.py)을 D435 노이즈(core/noise_model.py)와 함께 실제 토픽 이름으로 발행한다.
    crate_cam/color/image_raw (rgb8), crate_cam/aligned_depth_to_color/image_raw (16UC1 mm 또는 32FC1),
    crate_cam/color/camera_info, mir_stopped, crate_locked (항상 True)
    TF(static) <robot>/crate_seat → <robot>/fake_camera_optical_frame  공칭 촬영 자세 (publish_camera_tf, 기본 true).
        측정 노드를 camera_pose_source:=tf, camera_frame:=<robot>/fake_camera_optical_frame 으로 띄우면 이 자세를 읽는다
노이즈 주입 노드와 함께 쓸 때: -p add_noise:=false -p depth_topic:=crate_cam/aligned_depth_to_color/image_raw_clean
장면 바꾸기: fake_scene 토픽(std_msgs/String)에 딸기를 둘 구역 id를 쉼표로 ("" = 빈 상자, "2,12,7")

    python3 scripts/fake_crate_camera.py --ros-args -r __ns:=/robot_a
    ros2 topic pub --once /robot_a/fake_scene std_msgs/msg/String "{data: '2,12'}"
"""

from __future__ import annotations

import sys
import threading
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, PKG_ROOT / "test"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster  # noqa: E402

from strawberry_crate.core.euler import matrix_to_quat  # noqa: E402
from strawberry_crate.core.noise_model import apply_noise  # noqa: E402
from strawberry_crate.crate_setup import load_crate_setup  # noqa: E402
from synthetic_scene import CrateScene, berry_on, calyx_of, render_rgb  # noqa: E402


def berries_for(zone_ids, grid):
    """구역마다 크기·방향이 조금씩 다른 딸기 + 꼭지 (같은 구역 id면 항상 같은 딸기)."""
    objs = []
    for z in zone_ids:
        x, y = grid.zones[z].center
        d = 0.024 + 0.003 * (z % 4)
        b = berry_on(x, y, d, d * 1.25, 0.7 * z, brightness=0.6 + 0.1 * (z % 4))
        objs += [b, calyx_of(b)]
    return tuple(objs)


class FakeCrateCamera(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("fake_crate_camera", **kwargs)
        robot = self.declare_parameter("robot", self.get_namespace().strip("/") or "robot_a").value
        fps = float(self.declare_parameter("fps", 15.0).value)
        self.encoding = self.declare_parameter("depth_encoding", "16UC1").value
        seed = int(self.declare_parameter("seed", 0).value)
        self.add_noise = bool(self.declare_parameter("add_noise", True).value)
        depth_topic = self.declare_parameter("depth_topic", "crate_cam/aligned_depth_to_color/image_raw").value
        self.setup = load_crate_setup(PKG_ROOT / "config", robot)
        self.camera = self.setup.camera()
        c = self.setup.crate  # 설정의 상자 치수로 그린다 (CrateScene 기본값은 예전 600 × 400 상자)
        self.scene = CrateScene(inner_x=c.inner_x, inner_y=c.inner_y, depth=c.depth)
        self.frame = f"{robot}/fake_camera_optical_frame"
        self.tf_static = None
        if bool(self.declare_parameter("publish_camera_tf", True).value):
            t = np.asarray(self.camera.t_seat_cam, dtype=float)
            tf = TransformStamped()
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id, tf.child_frame_id = f"{robot}/crate_seat", self.frame
            tr, q = tf.transform.translation, tf.transform.rotation
            tr.x, tr.y, tr.z = (float(v) for v in t[:3, 3])
            q.x, q.y, q.z, q.w = (float(v) for v in matrix_to_quat(t[:3, :3]))
            self.tf_static = StaticTransformBroadcaster(self)
            self.tf_static.sendTransform(tf)
        self.rng = np.random.default_rng(seed)
        self._lock = threading.Lock()
        self._cache: dict = {}
        self.zones: tuple[int, ...] = ()
        q = qos_profile_sensor_data
        self.pub_color = self.create_publisher(Image, "crate_cam/color/image_raw", q)
        self.pub_depth = self.create_publisher(Image, depth_topic, q)
        self.pub_info = self.create_publisher(CameraInfo, "crate_cam/color/camera_info", q)
        self.pub_status = [self.create_publisher(Bool, n, 10) for n in ("mir_stopped", "crate_locked")]
        self.create_subscription(String, "fake_scene", self._on_scene, 10)
        self.create_timer(1.0 / fps, self._tick)
        self.create_timer(0.2, self._status)

    def set_zones(self, zones) -> None:
        with self._lock:
            self.zones = tuple(int(z) for z in zones)

    def _on_scene(self, msg: String) -> None:
        self.set_zones([z for z in msg.data.replace(" ", "").split(",") if z])
        self.get_logger().info(f"장면: 구역 {list(self.zones)}에 딸기")

    def _render(self, zones):
        if zones not in self._cache:
            rgb, depth, _ = render_rgb(self.camera, self.scene, berries_for(zones, self.setup.grid),
                                       rng=np.random.default_rng(len(self._cache)))
            self._cache[zones] = ((rgb * 255).round().astype(np.uint8), depth)
        return self._cache[zones]

    def _status(self) -> None:
        for p in self.pub_status:
            p.publish(Bool(data=True))

    def _tick(self) -> None:
        with self._lock:
            zones = self.zones
        rgb, depth = self._render(zones)
        d = apply_noise(depth, rng=self.rng) if self.add_noise else depth
        stamp = self.get_clock().now().to_msg()
        h, w = d.shape
        frame = self.frame

        color = Image(height=h, width=w, encoding="rgb8", step=w * 3, data=rgb.tobytes())
        if self.encoding == "16UC1":
            raw = np.nan_to_num(d * 1000.0, nan=0.0).round().clip(0, 65535).astype("<u2")
            dep = Image(height=h, width=w, encoding="16UC1", step=w * 2, data=raw.tobytes())
        else:
            dep = Image(height=h, width=w, encoding="32FC1", step=w * 4, data=d.astype("<f4").tobytes())
        i = self.camera.intrinsics
        info = CameraInfo(height=h, width=w, distortion_model="plumb_bob", d=[0.0] * 5,
                          k=[i.fx, 0.0, i.cx, 0.0, i.fy, i.cy, 0.0, 0.0, 1.0])
        for m in (color, dep, info):
            m.header.stamp, m.header.frame_id = stamp, frame
        self.pub_color.publish(color)
        self.pub_depth.publish(dep)
        self.pub_info.publish(info)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FakeCrateCamera()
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
