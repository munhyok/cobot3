"""Harvest motion Action server (/motion/harvest_stem) for Step 1 ROS2 integration.

Executes the validated prismatic_nipper + dynamic_split sequence:
  1. Set approach aperture (0.90 rad for half-cone nipper cluster parting)
  2. Move smoothly to Pre-approach (10 cm back along approach axis)
  3. Straight-line Cartesian approach to grasp target (11 waypoints, 1 cm spacing)
  4. Call /gripper/cut_and_shake (Stage 1 pre-grasp 1.06 rad + 0.2s -> Stage 2 cut 1.165 rad)
  5. Straight-line horizontal retreat (8 cm back while keeping 1.165 rad grip)

Also provides /motion/run_unit_test (std_srvs/srv/Trigger) so Step 1 can be tested directly
against `harvest_test/run_ros2_test.sh --sponge prismatic_nipper --cut-mode dynamic_split --ros2-manual`.
"""

from __future__ import annotations

import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger
from strawberry_harvest_msgs.action import HarvestStem
from strawberry_harvest_msgs.srv import GripCutShake

from strawberry_harvest.m0609_kinematics import (
    ARM_JOINTS,
    DEFAULT_APPROACH_QUAT_XYZW,
    GRIPPER_JOINT,
    M0609Kinematics,
    build_horizontal_approach_quat,
)
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat


class StrawberryMotionNode(Node):
    def __init__(self) -> None:
        super().__init__("strawberry_motion_node")

        self.declare_parameter("control_hz", 60.0)
        self.declare_parameter("approach_finger_rad", 0.90)
        self.declare_parameter("cut_finger_rad", 1.165)
        self.declare_parameter("cut_angle_threshold_rad", 1.130)
        self.declare_parameter("pre_approach_dist_m", 0.10)
        self.declare_parameter("retreat_dist_m", 0.08)
        self.declare_parameter("grasp_z_offset_m", 0.0)
        self.declare_parameter("grasp_forward_offset_m", 0.0)
        self.declare_parameter("cartesian_steps", 10)
        self.declare_parameter("move_to_pre_duration_sec", 2.6)
        self.declare_parameter("pre_approach_max_speed_deg_s", 15.0)
        self.declare_parameter("approach_duration_sec", 1.8)
        self.declare_parameter("retreat_duration_sec", 1.6)
        self.declare_parameter("cut_retry_max", 1)
        self.declare_parameter("cut_retry_depth_m", 0.012)
        self.declare_parameter("cut_confirm_wait_sec", 0.30)
        self.declare_parameter("wall_contact_open_drop_rad", 0.04)
        self.declare_parameter("wall_flush_retract_step_m", 0.002)
        self.declare_parameter("wall_flush_retract_max_m", 0.022)
        self.declare_parameter("unit_test_target_xyz", [0.46, 0.00, 0.36])
        self.declare_parameter("unit_test_carry_xyz", [0.36, -0.22, 0.44])
        self.declare_parameter("unit_test_include_carry_release", False)

        self._cb_group = ReentrantCallbackGroup()
        self._kin = M0609Kinematics()
        self._lock = threading.Lock()
        self._current_arm_rad: np.ndarray | None = None
        self._current_finger_rad: float | None = None
        self._gripper_holding: bool = False
        self._cut_feedback_enabled: bool = False
        self._cut_event_seq: int = 0
        self._last_cut_detail: str = ""

        self._pub_arm = self.create_publisher(JointState, "/adapter/arm_joint_target", 10)
        self._pub_gripper = self.create_publisher(Float64, "/adapter/gripper_joint_target", 10)

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, 10, callback_group=self._cb_group
        )
        self.create_subscription(
            Bool, "/adapter/gripper_holding", self._on_holding, 10, callback_group=self._cb_group
        )
        self.create_subscription(
            Bool, "/sim/cut_feedback_enabled", self._on_cut_feedback_enabled, latched, callback_group=self._cb_group
        )
        self.create_subscription(
            String, "/sim/cut_event", self._on_cut_event, 10, callback_group=self._cb_group
        )

        self._cut_client = self.create_client(
            GripCutShake, "/gripper/cut_and_shake", callback_group=self._cb_group
        )

        self._action_server = ActionServer(
            self,
            HarvestStem,
            "/motion/harvest_stem",
            execute_callback=self._execute_harvest_goal,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self._cb_group,
        )

        self.create_service(
            Trigger, "/motion/run_unit_test", self._handle_unit_test, callback_group=self._cb_group
        )

        self.get_logger().info(
            "strawberry_motion_node ready (action=/motion/harvest_stem, trigger=/motion/run_unit_test)"
        )

    def _on_joint_states(self, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))
        with self._lock:
            if all(j in name_to_pos for j in ARM_JOINTS):
                self._current_arm_rad = np.array([float(name_to_pos[j]) for j in ARM_JOINTS], dtype=float)
            if GRIPPER_JOINT in name_to_pos:
                self._current_finger_rad = float(name_to_pos[GRIPPER_JOINT])

    def _get_finger_rad(self) -> float | None:
        with self._lock:
            return self._current_finger_rad

    def _on_holding(self, msg: Bool) -> None:
        with self._lock:
            self._gripper_holding = bool(msg.data)

    def _on_cut_feedback_enabled(self, msg: Bool) -> None:
        with self._lock:
            prev = self._cut_feedback_enabled
            self._cut_feedback_enabled = bool(msg.data)
        if bool(msg.data) and not prev:
            self.get_logger().info("[Harvest] 절단 감지 피드백 연동 활성화 (/sim/cut_event)")

    def _on_cut_event(self, msg: String) -> None:
        with self._lock:
            self._cut_event_seq += 1
            self._last_cut_detail = str(msg.data)

    def _wait_cut_confirmed(self, seq_before: int, wait_sec: float) -> bool:
        """시뮬레이터 절단 센서(/sim/cut_event)가 활성이면 실제 절단 이벤트 수신 여부를 확인한다."""
        with self._lock:
            if not self._cut_feedback_enabled:
                return True
            if self._cut_event_seq > seq_before:
                return True
        deadline = time.monotonic() + max(0.05, float(wait_sec))
        while rclpy.ok() and time.monotonic() < deadline:
            with self._lock:
                if self._cut_event_seq > seq_before:
                    return True
            time.sleep(0.01)
        return False

    def _on_goal(self, _goal_request: HarvestStem.Goal) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _sleep_sim(self, duration_sec: float) -> None:
        if duration_sec <= 0.0:
            return
        start_ns = self.get_clock().now().nanoseconds
        target_ns = start_ns + int(duration_sec * 1e9)
        while rclpy.ok() and self.get_clock().now().nanoseconds < target_ns:
            time.sleep(0.005)

    def _publish_arm(self, q_rad: np.ndarray) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ARM_JOINTS)
        msg.position = [float(v) for v in q_rad]
        self._pub_arm.publish(msg)

    def _ramp_arm(
        self, q_from: np.ndarray, q_to: np.ndarray, duration_sec: float, smooth: bool = False
    ) -> None:
        hz = float(self.get_parameter("control_hz").value)
        steps = max(1, int(round(duration_sec * hz)))
        dt = duration_sec / float(steps)
        for i in range(1, steps + 1):
            t = i / float(steps)
            s = t * t * t * (10.0 + t * (-15.0 + 6.0 * t)) if smooth else t
            self._publish_arm(q_from * (1.0 - s) + q_to * s)
            self._sleep_sim(dt)

    def _follow_joint_waypoints(self, waypoints: list[np.ndarray], total_duration_sec: float) -> None:
        if len(waypoints) < 2:
            if waypoints:
                self._publish_arm(waypoints[0])
            return
        seg_dur = total_duration_sec / float(len(waypoints) - 1)
        for k in range(len(waypoints) - 1):
            self._ramp_arm(waypoints[k], waypoints[k + 1], seg_dur)

    def _call_grip_cut(self, mode: int, shake_count: int = 0) -> tuple[bool, str]:
        if not self._cut_client.wait_for_service(timeout_sec=3.0):
            return False, "Service /gripper/cut_and_shake unavailable"
        req = GripCutShake.Request()
        req.mode = mode
        req.shake_count = shake_count
        future = self._cut_client.call_async(req)
        while rclpy.ok() and not future.done():
            time.sleep(0.01)
        res = future.result()
        if res is None:
            return False, "GripCutShake call failed"
        return bool(res.success), str(res.message)

    def _run_harvest_sequence(
        self,
        target_pos: np.ndarray,
        target_quat_xyzw: np.ndarray,
        warm_start: np.ndarray | None = None,
        publish_feedback=None,
    ) -> tuple[bool, str, float, int]:
        t0 = self.get_clock().now().nanoseconds
        with self._lock:
            q_cur = None if self._current_arm_rad is None else self._current_arm_rad.copy()
        if q_cur is None:
            return False, "NO_JOINT_STATES", 0.0, 0

        approach_finger = float(self.get_parameter("approach_finger_rad").value)
        cut_finger = float(self.get_parameter("cut_finger_rad").value)
        cut_threshold = float(self.get_parameter("cut_angle_threshold_rad").value)
        pre_dist = float(self.get_parameter("pre_approach_dist_m").value)
        retreat_dist = float(self.get_parameter("retreat_dist_m").value)
        z_offset = float(self.get_parameter("grasp_z_offset_m").value)
        fwd_offset = float(self.get_parameter("grasp_forward_offset_m").value)
        cart_steps = int(self.get_parameter("cartesian_steps").value)
        t_pre = float(self.get_parameter("move_to_pre_duration_sec").value)
        pre_max_spd_rad = np.radians(max(5.0, float(self.get_parameter("pre_approach_max_speed_deg_s").value)))
        t_app = float(self.get_parameter("approach_duration_sec").value)
        t_ret = float(self.get_parameter("retreat_duration_sec").value)
        cut_retry_max = max(0, int(self.get_parameter("cut_retry_max").value))
        cut_retry_depth = float(self.get_parameter("cut_retry_depth_m").value)
        cut_confirm_wait = float(self.get_parameter("cut_confirm_wait_sec").value)
        wall_drop_rad = float(self.get_parameter("wall_contact_open_drop_rad").value)
        wall_retract_step = max(0.001, float(self.get_parameter("wall_flush_retract_step_m").value))
        wall_retract_max = max(0.0, float(self.get_parameter("wall_flush_retract_max_m").value))

        adj_target = target_pos.copy()
        adj_target[2] += z_offset

        # Tool +Z is the forward approach direction; retry ±10 deg yaw candidates if initial IK fails
        approach_path: list[np.ndarray] = []
        chosen_quat = target_quat_xyzw
        chosen_approach_dir = np.array([0.0, 1.0, 0.0], dtype=float)
        pre_pos = adj_target
        retreat_pos = adj_target
        for yaw_off in (0.0, 10.0, -10.0, 20.0, -20.0):
            cand_quat = (
                target_quat_xyzw
                if yaw_off == 0.0
                else build_horizontal_approach_quat(adj_target, yaw_offset_deg=yaw_off)
            )
            R = quat_xyzw_to_rotmat(cand_quat)
            approach_dir = R[:, 2]
            cand_target = adj_target + approach_dir * fwd_offset
            cand_pre = cand_target - approach_dir * pre_dist
            cand_ret = cand_target - approach_dir * retreat_dist
            path, ok = self._kin.plan_cartesian_line(
                cand_pre, cand_target, cand_quat, steps=cart_steps, warm_start=warm_start
            )
            if ok:
                approach_path = path
                chosen_quat = cand_quat
                chosen_approach_dir = approach_dir.copy()
                adj_target = cand_target
                pre_pos = cand_pre
                retreat_pos = cand_ret
                break

        if not approach_path:
            self.get_logger().error(f"[Harvest] IK_FAIL_APPROACH for adj_target={np.round(adj_target, 3)}")
            return False, "IK_FAIL_APPROACH", 0.0, 0

        retreat_path, ok = self._kin.plan_cartesian_line(
            adj_target, retreat_pos, chosen_quat, steps=cart_steps, warm_start=approach_path[-1]
        )
        if not ok:
            return False, "IK_FAIL_RETREAT", 0.0, 0

        # 1. Set half-cone nipper approach aperture & move to Pre-approach
        if publish_feedback:
            publish_feedback("APPROACHING_LIN", 0.0)
        self._pub_gripper.publish(Float64(data=approach_finger))
        max_pre_delta = float(np.max(np.abs(approach_path[0] - q_cur)))
        t_pre_eff = max(t_pre, max_pre_delta / float(pre_max_spd_rad))
        self.get_logger().info(
            f"[Harvest] Moving to Pre-approach {np.round(pre_pos, 3)} "
            f"(finger={approach_finger:.2f} rad, dur={t_pre_eff:.2f}s S-curve)"
        )
        self._ramp_arm(q_cur, approach_path[0], t_pre_eff, smooth=True)
        self._sleep_sim(0.30)

        # 2. Straight-line horizontal approach (monitor finger_joint for bed-wall push-open)
        self.get_logger().info(f"[Harvest] Straight-line approach to {np.round(target_pos, 3)}")
        f_ref = self._get_finger_rad()
        if f_ref is not None:
            f_ref = min(approach_finger, f_ref)
        hit_wall = False
        cur_tip_pos = adj_target.copy()
        cur_tip_q = approach_path[-1].copy()
        if len(approach_path) >= 2:
            seg_dur = t_app / float(len(approach_path) - 1)
            for k in range(len(approach_path) - 1):
                self._ramp_arm(approach_path[k], approach_path[k + 1], seg_dur)
                f_now = self._get_finger_rad()
                if f_ref is not None and f_now is not None and (f_ref - f_now) >= wall_drop_rad:
                    hit_wall = True
                    frac_done = float(k + 1) / float(len(approach_path) - 1)
                    cur_tip_pos = pre_pos + (adj_target - pre_pos) * frac_done
                    cur_tip_q = approach_path[k + 1].copy()
                    self.get_logger().warn(
                        f"[Harvest] 접근 중 베드 벽 접촉 감지 (finger={f_now:.3f} < ref={f_ref:.3f} rad, "
                        f"진행 {frac_done * 100:.0f}%) -> 벽면 위치에서 정지 후 벽 밀착 닫기 전환"
                    )
                    break
        else:
            self._follow_joint_waypoints(approach_path, t_app)
        self._sleep_sim(0.15)

        def _wall_flush_close(seq_ref: int) -> tuple[bool, bool]:
            """베드 벽에 닿아 강제로 벌어진 그리퍼를 벽에 밀착시킨 채 손목을 미세 후퇴(-approach_dir)하며 접는다.

            RG2 4절 링크는 접힐수록 끝단이 앞으로(+Z) 10~15 mm 뻗어 나가므로, 손목을 2 mm씩 뒤로 빼면서
            닫기 명령(cut_finger)을 유지하면 끝단이 벽에 붙어 미끄러지며 cut_threshold(1.130 rad) 이상 닫힌다.
            """
            nonlocal cur_tip_pos, cur_tip_q, retreat_path
            f_cur = self._get_finger_rad()
            if f_cur is None or f_cur >= cut_threshold or wall_retract_max <= 0.0:
                return False, False
            self.get_logger().warn(
                f"[Harvest] 벽 간섭으로 미폐쇄 감지 (finger={f_cur:.3f} < {cut_threshold:.3f} rad) -> "
                f"벽 밀착 미세 후퇴 닫기 시작 (step={wall_retract_step * 1000:.1f}mm, max={wall_retract_max * 1000:.0f}mm)"
            )
            retracted = 0.0
            n_steps = max(1, int(round(wall_retract_max / wall_retract_step)))
            closed_ok = False
            for _ in range(n_steps):
                # 닫기 토크 유지하면서 손목만 접근 반대 방향으로 2 mm 후퇴
                self._pub_gripper.publish(Float64(data=cut_finger))
                next_pos = cur_tip_pos - chosen_approach_dir * wall_retract_step
                step_path, ok_step = self._kin.plan_cartesian_line(
                    cur_tip_pos, next_pos, chosen_quat, steps=2, warm_start=cur_tip_q
                )
                if not ok_step:
                    break
                self._follow_joint_waypoints(step_path, 0.08)
                self._pub_gripper.publish(Float64(data=cut_finger))
                self._sleep_sim(0.08)
                cur_tip_pos = next_pos
                cur_tip_q = step_path[-1].copy()
                retracted += wall_retract_step

                f_cur = self._get_finger_rad()
                if f_cur is not None and f_cur >= (cut_threshold + 0.005):
                    closed_ok = True
                    break

            # 최종 닫힘 홀드 및 후퇴 경로 갱신
            self._pub_gripper.publish(Float64(data=cut_finger))
            self._sleep_sim(0.25)
            new_ret, ok_ret = self._kin.plan_cartesian_line(
                cur_tip_pos, retreat_pos, chosen_quat, steps=cart_steps, warm_start=cur_tip_q
            )
            if ok_ret:
                retreat_path = new_ret
            f_end = self._get_finger_rad()
            cut_ok_after = self._wait_cut_confirmed(seq_ref, cut_confirm_wait)
            self.get_logger().info(
                f"[Harvest] 벽 밀착 후퇴 닫기 종료: 후퇴={retracted * 1000:.1f}mm, "
                f"finger={0.0 if f_end is None else f_end:.3f} rad, 절단감지={cut_ok_after}"
            )
            return True, (closed_ok or cut_ok_after)

        # 3. Two-stage pre-grasp + shear cut + wall-flush close + cut-event verification
        if publish_feedback:
            publish_feedback("GRIP_AND_CUT", 0.0)
        with self._lock:
            seq_before = self._cut_event_seq
        cut_ok, cut_msg = self._call_grip_cut(GripCutShake.Request.MODE_GRIP_CUT_SHAKE, shake_count=0)
        if not cut_ok:
            self._pub_gripper.publish(Float64(data=0.0))
            self._sleep_sim(0.35)
            self._follow_joint_waypoints(retreat_path, t_ret)
            elapsed = (self.get_clock().now().nanoseconds - t0) * 1e-9
            return False, f"CUT_FAIL: {cut_msg}", elapsed, 0

        # 벽에 닿아 강제로 벌려졌거나 닫힘이 cut_threshold 미만이면 벽에 밀착한 채 미세 후퇴하며 완전히 접기
        f_after_cut = self._get_finger_rad()
        if hit_wall or (f_after_cut is not None and f_after_cut < cut_threshold):
            hit_wall = True
            _used_flush, _flush_ok = _wall_flush_close(seq_before)

        cut_confirmed = self._wait_cut_confirmed(seq_before, cut_confirm_wait)
        retries_used = 0

        while not cut_confirmed and retries_used < cut_retry_max:
            retries_used += 1
            f_now_retry = self._get_finger_rad()
            wall_blocked = hit_wall or (f_now_retry is not None and f_now_retry < cut_threshold)
            if publish_feedback:
                publish_feedback("RETRY_CUT", 0.0)
            # 안 잘린 줄기를 물고 끌지 않도록 먼저 그리퍼 개방
            self._pub_gripper.publish(Float64(data=approach_finger))
            self._sleep_sim(0.35)

            if wall_blocked:
                # 벽 간섭 상태에서는 더 앞으로 밀지 않고 4 mm만 떼고 재파지 + 벽 밀착 닫기 수행
                self.get_logger().warn(
                    f"[Harvest] 벽 간섭 미절단 -> 4 mm 여유 확보 후 벽 밀착 재닫기 ({retries_used}/{cut_retry_max})"
                )
                retry_pos = cur_tip_pos - chosen_approach_dir * 0.004
            else:
                self.get_logger().warn(
                    f"[Harvest] 절단 미감지 -> 그리퍼 개방({approach_finger:.2f} rad) 후 "
                    f"+{cut_retry_depth * 100:.1f} cm 전진 재시도 ({retries_used}/{cut_retry_max})"
                )
                retry_pos = cur_tip_pos + chosen_approach_dir * cut_retry_depth

            nudge_path, ok_nudge = self._kin.plan_cartesian_line(
                cur_tip_pos, retry_pos, chosen_quat, steps=4, warm_start=cur_tip_q
            )
            if ok_nudge:
                self._follow_joint_waypoints(nudge_path, 0.45)
                self._sleep_sim(0.15)
                cur_tip_pos = retry_pos
                cur_tip_q = nudge_path[-1].copy()
                new_ret, ok_ret = self._kin.plan_cartesian_line(
                    cur_tip_pos, retreat_pos, chosen_quat, steps=cart_steps, warm_start=cur_tip_q
                )
                if ok_ret:
                    retreat_path = new_ret
            else:
                self.get_logger().warn("[Harvest] 재시도 위치 IK 불가 -> 제자리 재절단 시도")

            with self._lock:
                seq_before = self._cut_event_seq
            cut_ok, cut_msg = self._call_grip_cut(GripCutShake.Request.MODE_GRIP_CUT_SHAKE, shake_count=0)
            if cut_ok:
                f_retry_end = self._get_finger_rad()
                if f_retry_end is not None and f_retry_end < cut_threshold:
                    _wall_flush_close(seq_before)
                cut_confirmed = self._wait_cut_confirmed(seq_before, cut_confirm_wait)

        if not cut_confirmed:
            self.get_logger().warn(
                f"[Harvest] 재시도({retries_used}회) 후에도 절단 미감지 -> 그리퍼 완전 개방(0.0 rad) 후 빈손 안전 후퇴 (적재 스킵)"
            )
            self._pub_gripper.publish(Float64(data=0.0))
            self._sleep_sim(0.40)
            self._follow_joint_waypoints(retreat_path, t_ret)
            elapsed = (self.get_clock().now().nanoseconds - t0) * 1e-9
            return False, "CUT_NOT_DETECTED_AFTER_RETRY", elapsed, retries_used

        if retries_used > 0:
            self.get_logger().info(f"[Harvest] {retries_used}회 재시도 끝에 절단 감지 성공 -> 수확 진행")

        # 4. Straight-line horizontal retreat (8 cm) to clear upper stem before PlaceBerry
        self.get_logger().info(f"[Harvest] Straight-line retreat {retreat_dist*100:.0f} cm to {np.round(retreat_pos, 3)}")
        self._follow_joint_waypoints(retreat_path, t_ret)

        elapsed = (self.get_clock().now().nanoseconds - t0) * 1e-9
        return True, "", elapsed, retries_used

    def _execute_harvest_goal(self, goal_handle) -> HarvestStem.Result:
        goal: HarvestStem.Goal = goal_handle.request
        p = goal.target_pose_base.pose.position
        o = goal.target_pose_base.pose.orientation
        target_pos = np.array([p.x, p.y, p.z], dtype=float)

        q_norm = float(np.linalg.norm([o.x, o.y, o.z, o.w]))
        if q_norm < 1e-3:
            target_quat = build_horizontal_approach_quat(target_pos)
        else:
            target_quat = np.array([o.x, o.y, o.z, o.w], dtype=float) / q_norm

        warm = np.array(goal.backup_joints, dtype=float) if len(goal.backup_joints) == 6 else None

        def _fb(stage: str, err_px: float) -> None:
            fb = HarvestStem.Feedback()
            fb.current_stage = stage
            fb.bbox_offset_error = float(err_px)
            goal_handle.publish_feedback(fb)

        ok, fail_reason, elapsed, retries_used = self._run_harvest_sequence(
            target_pos, target_quat, warm_start=warm, publish_feedback=_fb
        )

        result = HarvestStem.Result()
        result.success = ok
        result.fail_reason = fail_reason
        result.reapproach_count = int(retries_used)
        result.shake_retry_count = 0
        result.elapsed_sec = float(elapsed)

        if ok:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _handle_unit_test(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        target_xyz = np.array(self.get_parameter("unit_test_target_xyz").value, dtype=float)
        ok, fail_reason, elapsed, _retries = self._run_harvest_sequence(target_xyz, DEFAULT_APPROACH_QUAT_XYZW)

        if ok and bool(self.get_parameter("unit_test_include_carry_release").value):
            carry_xyz = np.array(self.get_parameter("unit_test_carry_xyz").value, dtype=float)
            with self._lock:
                q_cur = self._current_arm_rad.copy() if self._current_arm_rad is not None else None
            if q_cur is not None:
                q_carry, ik_ok = self._kin.inverse_kinematics(
                    carry_xyz, DEFAULT_APPROACH_QUAT_XYZW, warm_start=q_cur
                )
                if ik_ok:
                    self._ramp_arm(q_cur, q_carry, 1.25)
                    self._sleep_sim(0.5)
                    self._pub_gripper.publish(Float64(data=0.0))
                    self._sleep_sim(0.5)

        response.success = ok
        response.message = (
            f"Step 1 unit test succeeded in {elapsed:.2f}s"
            if ok
            else f"Step 1 unit test failed: {fail_reason}"
        )
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StrawberryMotionNode()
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
