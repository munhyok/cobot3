"""Gripper & cutter control server (/gripper/cut_and_shake) for prismatic_nipper + dynamic_split.

Implements the validated 2-stage cutting profile from harvest_test:
  1. Pre-grasp: smooth ramp to 1.06 rad + 0.20 s settle (damps stem sway)
  2. Cut:       smooth ramp 1.06 -> 1.165 rad + 0.30 s hold (compresses sponge pads and
                crosses cut_angle=1.130 rad to trigger Isaac Sim DynamicSplitCutter)
  3. Shake:     optional gentle wrist oscillation (MODE_SHAKE_ONLY or shake_count > 0)
"""

from __future__ import annotations

import math
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from strawberry_harvest_msgs.srv import GripCutShake

from strawberry_harvest.m0609_kinematics import ARM_JOINTS, GRIPPER_JOINT


class GripperCutterCtrl(Node):
    def __init__(self) -> None:
        super().__init__("gripper_cutter_ctrl")

        self.declare_parameter("control_hz", 60.0)
        self.declare_parameter("approach_finger_rad", 0.90)
        self.declare_parameter("pregrasp_finger_rad", 1.06)
        self.declare_parameter("pregrasp_duration_sec", 0.75)
        self.declare_parameter("pregrasp_settle_sec", 0.20)
        self.declare_parameter("cut_finger_rad", 1.165)
        self.declare_parameter("cut_duration_sec", 0.75)
        self.declare_parameter("cut_hold_sec", 0.30)
        self.declare_parameter("release_finger_rad", 0.0)
        self.declare_parameter("shake_amp_rad", 0.04)
        self.declare_parameter("shake_cycle_sec", 0.35)

        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._current_finger_rad: float = 0.0
        self._current_arm_rad: list[float] | None = None

        self._pub_gripper = self.create_publisher(Float64, "/adapter/gripper_joint_target", 10)
        self._pub_arm = self.create_publisher(JointState, "/adapter/arm_joint_target", 10)

        self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, 10, callback_group=self._cb_group
        )
        self.create_subscription(
            Float64, "/gripper/target_rad", self._on_direct_target, 10, callback_group=self._cb_group
        )
        self.create_service(
            GripCutShake, "/gripper/cut_and_shake", self._handle_cut_and_shake, callback_group=self._cb_group
        )

        self.get_logger().info("gripper_cutter_ctrl ready (service=/gripper/cut_and_shake)")

    def _on_joint_states(self, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))
        with self._lock:
            if GRIPPER_JOINT in name_to_pos:
                self._current_finger_rad = float(name_to_pos[GRIPPER_JOINT])
            if all(j in name_to_pos for j in ARM_JOINTS):
                self._current_arm_rad = [float(name_to_pos[j]) for j in ARM_JOINTS]

    def _on_direct_target(self, msg: Float64) -> None:
        self._pub_gripper.publish(Float64(data=float(msg.data)))

    def _sleep_sim(self, duration_sec: float) -> None:
        if duration_sec <= 0.0:
            return
        start_ns = self.get_clock().now().nanoseconds
        target_ns = start_ns + int(duration_sec * 1e9)
        while rclpy.ok() and self.get_clock().now().nanoseconds < target_ns:
            time.sleep(0.005)

    def _ramp_finger(self, start_rad: float, end_rad: float, duration_sec: float) -> None:
        hz = float(self.get_parameter("control_hz").value)
        steps = max(1, int(round(duration_sec * hz)))
        dt = duration_sec / float(steps)
        for i in range(1, steps + 1):
            frac = i / float(steps)
            val = start_rad * (1.0 - frac) + end_rad * frac
            self._pub_gripper.publish(Float64(data=val))
            self._sleep_sim(dt)

    def _perform_shake(self, shake_count: int) -> None:
        if shake_count <= 0:
            return
        with self._lock:
            base_arm = list(self._current_arm_rad) if self._current_arm_rad is not None else None
        if base_arm is None:
            return

        hz = float(self.get_parameter("control_hz").value)
        amp = float(self.get_parameter("shake_amp_rad").value)
        cycle_sec = float(self.get_parameter("shake_cycle_sec").value)
        total_sec = cycle_sec * float(shake_count)
        steps = max(1, int(round(total_sec * hz)))
        dt = total_sec / float(steps)

        for i in range(1, steps + 1):
            t = i * dt
            offset = amp * math.sin(2.0 * math.pi * (t / cycle_sec))
            cmd_q = list(base_arm)
            cmd_q[4] = base_arm[4] + offset  # gentle joint_5 pitch wiggle
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(ARM_JOINTS)
            msg.position = cmd_q
            self._pub_arm.publish(msg)
            self._sleep_sim(dt)

        # Return exactly to base_arm
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ARM_JOINTS)
        msg.position = base_arm
        self._pub_arm.publish(msg)

    def _handle_cut_and_shake(
        self, request: GripCutShake.Request, response: GripCutShake.Response
    ) -> GripCutShake.Response:
        pregrasp_rad = float(self.get_parameter("pregrasp_finger_rad").value)
        pregrasp_dur = float(self.get_parameter("pregrasp_duration_sec").value)
        pregrasp_settle = float(self.get_parameter("pregrasp_settle_sec").value)
        cut_rad = float(self.get_parameter("cut_finger_rad").value)
        cut_dur = float(self.get_parameter("cut_duration_sec").value)
        cut_hold = float(self.get_parameter("cut_hold_sec").value)

        with self._lock:
            start_rad = self._current_finger_rad

        if request.mode == GripCutShake.Request.MODE_GRIP_CUT_SHAKE:
            self.get_logger().info(
                f"[GripCutShake] Stage 1 Pre-grasp: {start_rad:.3f} -> {pregrasp_rad:.3f} rad ({pregrasp_dur:.2f}s) + settle {pregrasp_settle:.2f}s"
            )
            self._ramp_finger(start_rad, pregrasp_rad, pregrasp_dur)
            self._sleep_sim(pregrasp_settle)

            self.get_logger().info(
                f"[GripCutShake] Stage 2 Shear Cut: {pregrasp_rad:.3f} -> {cut_rad:.3f} rad ({cut_dur:.2f}s) + hold {cut_hold:.2f}s"
            )
            self._ramp_finger(pregrasp_rad, cut_rad, cut_dur)
            self._sleep_sim(cut_hold)

            if request.shake_count > 0:
                self.get_logger().info(f"[GripCutShake] Gentle shake x{request.shake_count}")
                self._perform_shake(int(request.shake_count))

            response.success = True
            response.message = f"Pre-grasp({pregrasp_rad:.2f}) -> Cut({cut_rad:.3f}) completed"
            return response

        if request.mode == GripCutShake.Request.MODE_SHAKE_ONLY:
            shakes = max(1, int(request.shake_count))
            self.get_logger().info(f"[GripCutShake] MODE_SHAKE_ONLY x{shakes} (keeping cut_rad={cut_rad:.3f})")
            self._pub_gripper.publish(Float64(data=cut_rad))
            self._perform_shake(shakes)
            response.success = True
            response.message = f"Shake-only x{shakes} completed"
            return response

        response.success = False
        response.message = f"Unknown GripCutShake mode: {request.mode}"
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GripperCutterCtrl()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
