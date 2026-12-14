"""팔 기준 상자 위치 노드 (설계 문서 4.1, 4.3, 4.4). 수확 로봇 쪽에서 하나만 띄우고 A·B를 함께 계산한다.

판단은 core.crate_pose.CratePoseEstimator가 하고, 이 노드는 ROS 연결만 한다.

구독
    /sim/ground_truth/<arm_robot>/pose     geometry_msgs/PoseStamped (frame_id = map)   Isaac 전용
    /sim/ground_truth/<r>/pose             geometry_msgs/PoseStamped (frame_id = map)   r = robot_a, robot_b
    /<r>/motion_locked                     std_msgs/Bool   ⚠ SetMotionLock 정의 전 임시
발행 (rate_hz)
    /<r>/crate_pose_in_arm                 geometry_msgs/PoseStamped (frame_id = m0609_base)  유효할 때만
    /<r>/crate_pose_status                 std_msgs/String  "" = 정상, 아니면 "TF_INVALID: 이유"
    TF  <arm_frame> → <r>/crate_seat       유효할 때만 (publish_tf, 기본 true). 측정 노드가 손목 카메라 자세
                                           (<r>/crate_seat ← 카메라)를 TF로 읽을 수 있게 한다

실행 예:
    ros2 run strawberry_crate crate_pose_provider
    ros2 run strawberry_crate crate_pose_provider --ros-args -p source:=ground_truth_noisy
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import yaml
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

from ..core.crate_pose import CratePoseEstimator, pose_config
from ..core.euler import fill_pose_msg, pose_msg_to_matrix


def _default_config() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return str(Path(get_package_share_directory("strawberry_crate")) / "config" / "crate_pose.yaml")
    except Exception:  # noqa: BLE001  (소스 폴더에서 바로 실행)
        return str(Path(__file__).resolve().parents[2] / "config" / "crate_pose.yaml")


def _stamp(s) -> float:
    return s.sec + s.nanosec * 1e-9


def _matrix(msg: PoseStamped) -> np.ndarray:
    return pose_msg_to_matrix(msg.pose)


class CratePoseProvider(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("crate_pose_provider", **kwargs)
        path = self.declare_parameter("config_file", _default_config()).value
        cfg = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        robots = list(self.declare_parameter("robots", ["robot_a", "robot_b"]).value)
        source = self.declare_parameter("source", str(cfg.get("source", "ground_truth"))).value
        arm_robot = self.declare_parameter("arm_robot", str(cfg.get("arm_robot", "harvest"))).value
        self.arm_frame = self.declare_parameter("arm_frame", str(cfg.get("arm_frame", "m0609_base"))).value
        rate = float(self.declare_parameter("rate_hz", float(cfg.get("rate_hz", 10.0))).value)
        seed_override = int(self.declare_parameter("seed", -2).value)  # -2 = 설정 파일 값
        self.tf_pub = TransformBroadcaster(self) if bool(self.declare_parameter("publish_tf", True).value) else None

        self.est: dict[str, CratePoseEstimator] = {}
        self.pub_pose, self.pub_status = {}, {}
        for i, r in enumerate(robots):
            _, params, t_arm, t_seat, seed = pose_config(cfg, r)
            seed = seed if seed_override == -2 else seed_override
            rng = np.random.default_rng(None if seed < 0 else seed + i)
            self.est[r] = CratePoseEstimator(t_arm, t_seat, source, params, rng)  # source 오류는 여기서 ValueError
            self.create_subscription(PoseStamped, f"/sim/ground_truth/{r}/pose",
                                     lambda m, k=r: self._on_mir(k, m), qos_profile_sensor_data)
            self.create_subscription(Bool, f"/{r}/motion_locked",
                                     lambda m, k=r: setattr(self.est[k], "locked", bool(m.data)), 10)
            self.pub_pose[r] = self.create_publisher(PoseStamped, f"/{r}/crate_pose_in_arm", 10)
            self.pub_status[r] = self.create_publisher(String, f"/{r}/crate_pose_status", 10)
        self.create_subscription(PoseStamped, f"/sim/ground_truth/{arm_robot}/pose", self._on_harvest,
                                 qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self._tick)
        self._last_reason: dict[str, str] = {}
        self.get_logger().info(f"source={source}, 팔 = {arm_robot} ({self.arm_frame}), 상자 = {robots}, {rate:.0f} Hz")

    def _check_frame(self, msg: PoseStamped) -> bool:
        if msg.header.frame_id not in ("map", "/map", "world"):
            self.get_logger().warn(f"정답 위치 frame_id가 map이 아님: {msg.header.frame_id}", throttle_duration_sec=10.0)
            return False
        return True

    def _on_harvest(self, msg: PoseStamped) -> None:
        if self._check_frame(msg):
            t, m = _stamp(msg.header.stamp), _matrix(msg)
            for est in self.est.values():
                est.update_harvest(t, m)

    def _on_mir(self, robot: str, msg: PoseStamped) -> None:
        if self._check_frame(msg):
            self.est[robot].update_mir(_stamp(msg.header.stamp), _matrix(msg))

    def _tick(self) -> None:
        now_msg = self.get_clock().now().to_msg()
        now = _stamp(now_msg)
        for r, est in self.est.items():
            res = est.compute(now)
            status = "" if res.ok else f"{res.error_code}: {res.reason}"
            self.pub_status[r].publish(String(data=status))
            if self._last_reason.get(r) != status:
                if res.ok:
                    self.get_logger().info(f"{r}: 상자 위치 유효 (offset {res.offset})")
                else:
                    self.get_logger().warn(f"{r}: {status}")
                self._last_reason[r] = status
            if not res.ok:
                continue
            out = PoseStamped()
            out.header.stamp, out.header.frame_id = now_msg, self.arm_frame
            fill_pose_msg(out.pose, res.t_arm_seat)
            self.pub_pose[r].publish(out)
            if self.tf_pub is not None:
                tf = TransformStamped()
                tf.header.stamp, tf.header.frame_id, tf.child_frame_id = now_msg, self.arm_frame, f"{r}/crate_seat"
                p, t = out.pose.position, tf.transform.translation
                t.x, t.y, t.z = p.x, p.y, p.z
                tf.transform.rotation = out.pose.orientation
                self.tf_pub.sendTransform(tf)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CratePoseProvider()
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
