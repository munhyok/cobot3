"""Single-point /joint_command arbiter & state monitor for M0609 RG2 Cutter (Isaac Sim ROS2 bridge).

Merges arm joint targets (/adapter/arm_joint_target) and gripper target (/adapter/gripper_joint_target)
into a single name-based sensor_msgs/JointState on /joint_command so arm and gripper nodes never
overwrite each other. Also publishes software holding status (/adapter/gripper_holding) using
finger_joint closure and prismatic sponge pad compression.
"""

from __future__ import annotations

import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64

from strawberry_harvest.m0609_kinematics import ARM_JOINTS, GRIPPER_JOINT, PAD_JOINTS


class RobotControlAdapter(Node):
    def __init__(self) -> None:
        super().__init__("robot_control_adapter")

        self.declare_parameter("control_hz", 60.0)
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("joint_command_topic", "/joint_command")
        self.declare_parameter("cut_angle_threshold_rad", 1.130)
        self.declare_parameter("pad_compression_threshold_m", 0.0005)

        control_hz = float(self.get_parameter("control_hz").value)
        js_topic = str(self.get_parameter("joint_states_topic").value)
        jc_topic = str(self.get_parameter("joint_command_topic").value)
        self._cut_angle_thresh = float(self.get_parameter("cut_angle_threshold_rad").value)
        self._pad_comp_thresh = float(self.get_parameter("pad_compression_threshold_m").value)

        self._lock = threading.Lock()
        self._arm_target: list[float] | None = None
        self._gripper_target: float | None = None
        self._latest_state: dict[str, float] = {}
        self._command_active = False

        self._pub_joint_cmd = self.create_publisher(JointState, jc_topic, 10)
        self._pub_holding = self.create_publisher(Bool, "/adapter/gripper_holding", 10)

        self.create_subscription(JointState, js_topic, self._on_joint_states, 10)
        self.create_subscription(JointState, "/adapter/arm_joint_target", self._on_arm_target, 10)
        self.create_subscription(Float64, "/adapter/gripper_joint_target", self._on_gripper_target, 10)

        self.create_timer(1.0 / max(control_hz, 1.0), self._on_control_tick)
        self.get_logger().info(
            f"robot_control_adapter ready (sub={js_topic}, pub={jc_topic}, hz={control_hz:.1f})"
        )

    def _on_joint_states(self, msg: JointState) -> None:
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._latest_state[name] = float(pos)

            # Seed initial targets from current robot state so startup never jerks
            if self._arm_target is None and all(j in self._latest_state for j in ARM_JOINTS):
                self._arm_target = [self._latest_state[j] for j in ARM_JOINTS]
            if self._gripper_target is None and GRIPPER_JOINT in self._latest_state:
                self._gripper_target = self._latest_state[GRIPPER_JOINT]

            finger_pos = self._latest_state.get(GRIPPER_JOINT, 0.0)
            pad_comp = sum(abs(self._latest_state.get(p, 0.0)) for p in PAD_JOINTS)
            has_pads = all(p in self._latest_state for p in PAD_JOINTS)

        holding = (finger_pos >= self._cut_angle_thresh) and (
            (pad_comp >= self._pad_comp_thresh) if has_pads else True
        )
        self._pub_holding.publish(Bool(data=holding))

    def _on_arm_target(self, msg: JointState) -> None:
        with self._lock:
            if self._arm_target is None:
                self._arm_target = [0.0] * 6
            name_to_pos = dict(zip(msg.name, msg.position))
            if msg.name:
                for idx, jname in enumerate(ARM_JOINTS):
                    if jname in name_to_pos:
                        self._arm_target[idx] = float(name_to_pos[jname])
            elif len(msg.position) >= 6:
                self._arm_target = [float(v) for v in msg.position[:6]]
            self._command_active = True

    def _on_gripper_target(self, msg: Float64) -> None:
        with self._lock:
            self._gripper_target = float(msg.data)
            self._command_active = True

    def _on_control_tick(self) -> None:
        with self._lock:
            if not self._command_active or self._arm_target is None or self._gripper_target is None:
                return
            positions = [*self._arm_target, self._gripper_target]

        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = [*ARM_JOINTS, GRIPPER_JOINT]
        cmd.position = positions
        self._pub_joint_cmd.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotControlAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
