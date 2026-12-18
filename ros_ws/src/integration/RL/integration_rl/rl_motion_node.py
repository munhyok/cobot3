"""RL 접근 + 규칙 기반 모션 노드 (/motion/harvest_stem). integration_rl 패키지.

문혁 `strawberry_harvest/strawberry_motion_node.py` (md5 e11dbd87…, 2026-12-17) 를 복사한 뒤
**"사전 접근점 → 목표" 접근 구간만** RL 정책(.npz, Option-Critic)으로 바꿨다. 나머지는 원본 규칙 그대로:
  1. 사전 접근 이동 (베드 충돌 방지 접힘 이동 포함)          ← 규칙 (원본)
  2. 접근: RL 정책 (rl_enabled=True) / 원본 wedge·straight·bottom_up (rl_enabled=False)
  3. 2단계 파지 + 절단 + 벽 밀착 닫기 + 재시도              ← 규칙 (원본)
  4. 직선 후퇴                                              ← 규칙 (원본, RL 종료 자세 기준으로 다시 계획)

RL 접근 (rl_core.py 참고)
  - goal 을 받으면 팔이 아직 관측 자세일 때 /vision/get_grasp_point(min_ripeness=0) 를 1회 불러
    목표 근처 미숙 딸기 4개를 스냅샷으로 잡는다 (비전, 시뮬 정답 미사용).
  - 매 1/rl_control_hz 초: 관측 40차원 → 상위 정책(π_Ω)이 고른 옵션 actor → TCP 목표 → IK → /adapter/arm_joint_target.
  - 성공: TCP−목표 ≤ rl_approach_tol_m, |yaw 오차| ≤ rl_approach_yaw_tol_deg → 3단계(절단)로.
  - 실패: 카메라가 TCP 보다 rl_min_camera_above_m 미만 위 / rl_max_steps 초과 / IK 연속 실패 → 니퍼 열고 후퇴, 실패 반환.
  - 노드 이름은 원본과 같은 `strawberry_motion_node` (harvest_params.yaml 의 규칙 설정을 그대로 받기 위해).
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
from strawberry_msgs.srv import GetGraspPoint
from strawberry_harvest_msgs.action import HarvestStem
from strawberry_harvest_msgs.srv import GripCutShake

from strawberry_harvest.m0609_kinematics import (
    ARM_JOINTS,
    DEFAULT_APPROACH_QUAT_XYZW,
    GRIPPER_JOINT,
    M0609Kinematics,
    build_horizontal_approach_quat,
)
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat, rotmat_to_quat_xyzw

from integration_rl import rl_core
from integration_rl.sim_state import Aborted, SimGate
from integration_rl.rl_policy import NpzPolicy


class RlMotionNode(Node):
    def __init__(self) -> None:
        super().__init__("strawberry_motion_node")

        self.declare_parameter("control_hz", 60.0)
        self.declare_parameter("approach_mode", "wedge")  # "wedge" | "bottom_up" | "straight"
        self.declare_parameter("approach_finger_rad", 0.90)
        self.declare_parameter("wedge_entry_enabled", True)
        self.declare_parameter("wedge_finger_rad", 1.165)
        self.declare_parameter("wedge_open_dist_m", 0.035)
        self.declare_parameter("wedge_open_settle_sec", 0.25)
        self.declare_parameter("wedge_approach_duration_sec", 1.2)
        self.declare_parameter("final_engulf_duration_sec", 0.9)
        self.declare_parameter("wedge_wall_open_drop_rad", 0.06)
        self.declare_parameter("bottom_up_finger_rad", 0.55)
        self.declare_parameter("bottom_up_z_drop_m", 0.065)
        self.declare_parameter("bottom_up_forward_m", 0.045)
        self.declare_parameter("bottom_up_duration_sec", 1.5)
        self.declare_parameter("cut_finger_rad", 1.165)
        self.declare_parameter("carry_hold_finger_rad", 1.165)
        self.declare_parameter("cut_angle_threshold_rad", 1.130)
        self.declare_parameter("pre_approach_dist_m", 0.10)
        self.declare_parameter("retreat_dist_m", 0.08)
        self.declare_parameter("grasp_z_offset_m", 0.0)
        self.declare_parameter("grasp_forward_offset_m", 0.0)
        self.declare_parameter("cartesian_steps", 10)
        self.declare_parameter("move_to_pre_duration_sec", 2.6)
        self.declare_parameter("pre_approach_max_speed_deg_s", 15.0)
        self.declare_parameter("tuck_transit_enabled", True)
        self.declare_parameter("tuck_pose_j2_to_j6_deg", [-45.0, 115.0, 0.0, 60.0, 90.0])
        self.declare_parameter("tuck_j1_threshold_deg", 18.0)
        self.declare_parameter("transit_corridor_y_max_m", 0.48)
        self.declare_parameter("approach_duration_sec", 1.8)
        self.declare_parameter("retreat_duration_sec", 1.6)
        self.declare_parameter("cut_retry_max", 2)
        self.declare_parameter("cut_retry_back_m", 0.018)
        self.declare_parameter("cut_retry_depth_m", 0.012)
        self.declare_parameter("berry_jam_lift_z_m", 0.015)
        self.declare_parameter("berry_jam_release_rad", 0.45)
        self.declare_parameter("cut_confirm_wait_sec", 0.30)
        self.declare_parameter("wall_contact_open_drop_rad", 0.04)
        self.declare_parameter("wall_flush_retract_step_m", 0.002)
        self.declare_parameter("wall_flush_retract_max_m", 0.022)
        self.declare_parameter("unit_test_target_xyz", [0.46, 0.00, 0.36])
        self.declare_parameter("unit_test_carry_xyz", [0.36, -0.22, 0.44])
        self.declare_parameter("unit_test_include_carry_release", False)
        # ---- RL 접근 (integration_rl) ----
        self.declare_parameter("rl_enabled", True)
        self.declare_parameter("rl_model_path", "")             # 비면 ros_ws/src/RL/RL_integration/ → 패키지 share/models/
        self.declare_parameter("rl_control_hz", 30.0)           # 학습 정책 주기 1/30 s
        self.declare_parameter("rl_max_steps", 300)             # 학습 에피소드 10 s
        self.declare_parameter("rl_frame_mode", "side")         # side | target | none (rl_core.side_angle)
        self.declare_parameter("rl_approach_tol_m", 0.025)      # hrl.yaml approach_tol
        self.declare_parameter("rl_approach_yaw_tol_deg", 10.0)  # hrl.yaml approach_yaw_tol_deg
        self.declare_parameter("rl_min_camera_above_m", 0.02)   # hrl.yaml min_camera_above
        self.declare_parameter("rl_ik_fail_max", 5)             # IK 연속 실패 허용 횟수
        self.declare_parameter("rl_max_attempts", 3)            # RL 접근 총 시도 수 (실패 시 사전 접근 자세에서 재시도)
        # 진동 방지: 정책 1스텝당 관절 변화 상한 [deg/s] (원본 pre_approach_max_speed_deg_s 와 같은 15). 0 이하 = 제한 없음
        self.declare_parameter("rl_max_joint_speed_deg_s", 15.0)
        self.declare_parameter("rl_action_smoothing", 1.0)      # 행동 지수 평활 계수 (1.0 = 끔, 학습 조건 그대로)
        # RL 접근 성공 뒤 절단 전 처리 (rl_core.FINAL_MODES)
        #   rule_line: 남은 거리(≤ 허용치)를 규칙 기반 직선으로 목표까지 진입 — 지금 모델(허용치 2.5 cm)용 기본값
        #   none     : RL 이 멈춘 곳에서 바로 절단 — 허용치를 줄여 다시 학습한 B 모델용
        self.declare_parameter("rl_final_mode", "rule_line")
        self.declare_parameter("rl_final_speed_mps", 0.02)      # 최종 직선 진입 속도
        # Isaac Play/Pause/Stop 따라가기 (integration_v3 코디네이터와 같은 SimGate)
        self.declare_parameter("rl_follow_sim_state", True)
        self.declare_parameter("sim_state_topic", "/sim/state")
        self.declare_parameter("rl_vision_service", "/vision/get_grasp_point")
        self.declare_parameter("rl_vision_timeout_s", 5.0)
        self.declare_parameter("rl_unripe_threshold", 0.7)      # 숙도 < 이 값 = 미숙 (코디네이터 min_ripeness 와 맞춤)
        self.declare_parameter("rl_same_berry_radius_m", 0.02)  # 목표 자신 제외 반경
        self.declare_parameter("rl_fruit_center_offset_m", 0.0)  # 목표·장애물 모두 같은 검출 파지점이라 상대값 유지 → 0

        self._cb_group = ReentrantCallbackGroup()
        self._kin = M0609Kinematics()
        self._lock = threading.Lock()
        self._current_arm_rad: np.ndarray | None = None
        self._current_finger_rad: float | None = None
        self._gripper_holding: bool = False
        self._cut_feedback_enabled: bool = False
        self._cut_event_seq: int = 0
        self._last_cut_detail: str = ""
        self._current_arm_vel: np.ndarray | None = None
        self._prev_arm_sample: tuple[float, np.ndarray] | None = None

        from ament_index_python.packages import get_package_share_directory

        # 모델 위치: rl_model_path → ros_ws/src/RL/RL_integration/ → 패키지 share/models/ (rl_core.resolve_model_path)
        model_path, model_src = rl_core.resolve_model_path(
            str(self.get_parameter("rl_model_path").value), get_package_share_directory("integration_rl")
        )
        self._policy = NpzPolicy(model_path)
        meta = self._policy.meta
        self._rl_pos_scale = float(meta["action"]["pos_scale_m"])
        self._rl_yaw_scale = float(meta["action"]["yaw_scale_rad"])
        names = list(meta["option_names"])
        self._rl_approach_idx = names.index("approach") if "approach" in names else 0
        self.get_logger().info(
            f"[RL] 정책 ({model_src}) {model_path} kind={self._policy.kind} options={names} "
            f"pos_scale={self._rl_pos_scale} yaw_scale={self._rl_yaw_scale} "
            f"rl_enabled={bool(self.get_parameter('rl_enabled').value)}"
        )

        self._pub_arm = self.create_publisher(JointState, "/adapter/arm_joint_target", 10)
        self._pub_gripper = self.create_publisher(Float64, "/adapter/gripper_joint_target", 10)

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._pub_cut_armed = self.create_publisher(Bool, "/motion/cut_armed", latched)
        self._pub_cut_armed.publish(Bool(data=False))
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
        self._gate = SimGate()       # /sim/state 를 못 받으면 계속 재생 중으로 본다
        rl_core.check_final_mode(str(self.get_parameter("rl_final_mode").value))   # 잘못된 모드면 기동 때 바로 실패
        if bool(self.get_parameter("rl_follow_sim_state").value):
            self.create_subscription(
                String, str(self.get_parameter("sim_state_topic").value),
                lambda m: self._gate.set_state(m.data), latched, callback_group=self._cb_group,
            )
        self._vision_client = self.create_client(
            GetGraspPoint, str(self.get_parameter("rl_vision_service").value), callback_group=self._cb_group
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
            "rl_motion_node ready (action=/motion/harvest_stem, trigger=/motion/run_unit_test, RL 접근)"
        )

    def _on_joint_states(self, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))
        with self._lock:
            if all(j in name_to_pos for j in ARM_JOINTS):
                self._current_arm_rad = np.array([float(name_to_pos[j]) for j in ARM_JOINTS], dtype=float)
                # 관절 속도: 메시지에 있으면 그대로, 없으면 이전 표본과의 차분 (RL 관측 6–11)
                t_now = time.monotonic()
                if len(msg.velocity) == len(msg.name):
                    name_to_vel = dict(zip(msg.name, msg.velocity))
                    self._current_arm_vel = np.array([float(name_to_vel[j]) for j in ARM_JOINTS], dtype=float)
                elif self._prev_arm_sample is not None and t_now - self._prev_arm_sample[0] > 1e-3:
                    self._current_arm_vel = (self._current_arm_rad - self._prev_arm_sample[1]) / (
                        t_now - self._prev_arm_sample[0]
                    )
                self._prev_arm_sample = (t_now, self._current_arm_rad.copy())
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

    # ------------------------------------------------------------------ RL 접근
    def _rl_read_state(self) -> tuple[np.ndarray | None, np.ndarray, float]:
        with self._lock:
            q = None if self._current_arm_rad is None else self._current_arm_rad.copy()
            qd = np.zeros(6) if self._current_arm_vel is None else self._current_arm_vel.copy()
            finger = 0.0 if self._current_finger_rad is None else float(self._current_finger_rad)
        return q, qd, finger

    def _rl_snapshot(self, target: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """관측 자세에서 비전 1회 → 목표 근처 미숙 딸기 4개 (베이스 프레임). 실패하면 빈 슬롯."""
        empty = (np.zeros((rl_core.K_OBST, 3)), np.zeros(rl_core.K_OBST, dtype=bool))
        timeout = float(self.get_parameter("rl_vision_timeout_s").value)
        if not self._vision_client.wait_for_service(timeout_sec=timeout):
            self.get_logger().warn("[RL] 비전 서비스 없음 → 미숙 딸기 슬롯 비움")
            return empty
        req = GetGraspPoint.Request()
        req.scan_trigger = True
        req.min_ripeness = 0.0                      # 미숙 딸기까지 받기
        future = self._vision_client.call_async(req)
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        res = future.result() if future.done() else None
        if res is None or not res.success:
            self.get_logger().warn(f"[RL] 비전 실패 ({None if res is None else res.message}) → 미숙 딸기 슬롯 비움")
            return empty
        pts = np.array([[pt.point.x, pt.point.y, pt.point.z] for pt in res.grasp_points], dtype=float)
        pos, valid = rl_core.select_obstacles(
            pts, np.array(res.ripeness_scores, dtype=float), target,
            float(self.get_parameter("rl_unripe_threshold").value),
            float(self.get_parameter("rl_same_berry_radius_m").value),
            float(self.get_parameter("rl_fruit_center_offset_m").value),
        )
        self.get_logger().info(
            f"[RL] 비전 스냅샷: 검출 {len(pts)}개 → 미숙 장애물 {int(valid.sum())}개 "
            f"{np.round(pos[valid], 3).tolist()}"
        )
        return pos, valid

    def _rl_approach(self, target: np.ndarray, obst: np.ndarray, obst_valid: np.ndarray, publish_feedback=None) -> dict:
        """사전 접근 자세에서 시작해 RL 정책으로 목표까지 접근. 반환 dict: status, q, st, steps."""
        hz = max(1.0, float(self.get_parameter("rl_control_hz").value))
        dt = 1.0 / hz
        max_steps = int(self.get_parameter("rl_max_steps").value)
        tol = float(self.get_parameter("rl_approach_tol_m").value)
        yaw_tol = np.radians(float(self.get_parameter("rl_approach_yaw_tol_deg").value))
        min_cam = float(self.get_parameter("rl_min_camera_above_m").value)
        ik_fail_max = max(1, int(self.get_parameter("rl_ik_fail_max").value))
        theta = rl_core.side_angle(target, str(self.get_parameter("rl_frame_mode").value))
        max_step = np.radians(float(self.get_parameter("rl_max_joint_speed_deg_s").value)) * dt
        alpha = float(self.get_parameter("rl_action_smoothing").value)

        q, qd, finger = self._rl_read_state()
        if q is None:
            return {"status": "NO_JOINT_STATES", "q": None, "st": None, "steps": 0}
        st = rl_core.tool_state(q, self._kin)
        t_snap = self._gate.active_time()   # 스냅샷 경과 시간은 접근 시작부터, 재생 시간으로 (학습: 리셋 순간 0)
        epoch = self._gate.epoch
        obs = rl_core.build_obs(q, qd, finger, st, target, obst, obst_valid, 0.0, theta, False, min_cam)
        option = self._rl_approach_idx
        if self._policy.kind == "oc":
            chosen = self._policy.choose_option(obs)
            names = self._policy.meta["option_names"]
            if chosen != self._rl_approach_idx:
                # 학습 평가에서 approach 100% 선택. observe·push 는 실시간 장애물 추적이 없어 이 노드에서 지원하지 않음
                self.get_logger().warn(f"[RL] 상위 정책 선택 = {names[chosen]} (미지원) → approach 로 대체")
            else:
                self.get_logger().info(f"[RL] 상위 정책 선택 = {names[chosen]}")
        if publish_feedback:
            publish_feedback("RL_APPROACH", 0.0)
        self.get_logger().info(
            f"[RL] 접근 시작: 목표 {np.round(target, 3)}, θ={np.degrees(theta):.0f}°, "
            f"거리 {np.linalg.norm(st['tcp'] - target) * 100:.1f} cm, 카메라 여유 {st['cam_above'] * 100:.1f} cm"
        )

        ik_fail = 0
        q_cmd_prev = q.copy()          # 직전에 보낸 관절 명령 (명령을 연속으로 잇는 기준점)
        a_prev = None
        jump_max_deg = 0.0
        lag_max_deg = 0.0
        for step in range(max_steps):
            try:
                if self._gate.state != "playing":
                    self.get_logger().info(f"[RL] Isaac {self._gate.state} → 재생될 때까지 대기 (step={step})")
                self._gate.checkpoint(epoch)          # Pause 면 Play 까지 대기 (스텝·시간 멈춤), Stop 이면 Aborted
            except Aborted:
                q, qd, finger = self._rl_read_state()
                self.get_logger().warn(f"[RL] Isaac stop → 접근 중단 step={step}")
                return {"status": "SIM_STOPPED", "q": q, "st": None if q is None else rl_core.tool_state(q, self._kin),
                        "steps": step}
            t_start = time.monotonic()
            q, qd, finger = self._rl_read_state()
            lag_max_deg = max(lag_max_deg, float(np.degrees(np.max(np.abs(q_cmd_prev - q)))))
            st = rl_core.tool_state(q, self._kin)
            chk = rl_core.approach_check(st, target, tol, yaw_tol, min_cam)
            if chk["cam_below"]:
                self.get_logger().warn(f"[RL] 카메라 위반 (여유 {st['cam_above'] * 100:.1f} cm) step={step}")
                return {"status": "CAMERA_BELOW", "q": q, "st": st, "steps": step}
            if chk["success"]:
                self.get_logger().info(
                    f"[RL] 접근 성공 step={step} 거리 {chk['dist'] * 100:.1f} cm yaw 오차 {np.degrees(chk['yaw_err']):.1f}°"
                )
                return {"status": "SUCCESS", "q": q, "st": st, "steps": step}
            obs = rl_core.build_obs(q, qd, finger, st, target, obst, obst_valid,
                                    self._gate.active_time() - t_snap, theta, False, min_cam)
            act = rl_core.smooth_action(a_prev, np.clip(self._policy.action(obs, option), -1.0, 1.0), alpha)
            a_prev = act
            tcp_cmd, R_cmd = rl_core.action_to_tcp_target(act, st, theta, self._rl_pos_scale, self._rl_yaw_scale)
            q_cmd, ok = self._kin.inverse_kinematics(tcp_cmd, rotmat_to_quat_xyzw(R_cmd), warm_start=q_cmd_prev)
            if ok:
                ik_fail = 0
                jump_max_deg = max(jump_max_deg, float(np.degrees(np.max(np.abs(q_cmd - q_cmd_prev)))))
                q_next = rl_core.limit_joint_step(q_cmd_prev, q_cmd, max_step)
                # 한 번에 보내지 않고 control_hz(60 Hz) 로 나눠 보간 → 관절 목표가 계단처럼 튀지 않음
                self._ramp_arm(q_cmd_prev, q_next, max(0.0, dt - (time.monotonic() - t_start)))
                q_cmd_prev = q_next
            else:
                ik_fail += 1
                if ik_fail >= ik_fail_max:
                    self.get_logger().warn(f"[RL] IK {ik_fail}회 연속 실패 step={step}")
                    return {"status": "IK_FAIL", "q": q, "st": st, "steps": step}
            if step % 30 == 0:
                self.get_logger().info(
                    f"[RL] step={step} 거리 {chk['dist'] * 100:.1f} cm yaw 오차 {np.degrees(chk['yaw_err']):.1f}° "
                    f"카메라 여유 {st['cam_above'] * 100:.1f} cm, IK 원래 최대 관절 변화 {jump_max_deg:.1f}°/스텝 "
                    f"(제한 {np.degrees(max_step):.2f}°), 명령-실제 관절 차이 지금 "
                    f"{np.degrees(np.max(np.abs(q_cmd_prev - q))):.1f}° / 최대 {lag_max_deg:.1f}°"
                )
                jump_max_deg = 0.0
            self._sleep_sim(max(0.0, dt - (time.monotonic() - t_start)))
        q, qd, finger = self._rl_read_state()
        return {"status": "TIMEOUT", "q": q, "st": rl_core.tool_state(q, self._kin), "steps": max_steps}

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

        rl_on = bool(self.get_parameter("rl_enabled").value)
        if rl_on and (warm_start is None or not rl_core.is_training_branch(warm_start)):
            # 사전 접근 IK 가 학습과 같은 손목 가지(J4≈0°)로 풀리도록 학습 리셋 seed 를 쓴다.
            # 같은 툴 자세라도 손목이 뒤집힌 가지는 정책 입력(관절각)이 학습 밖이라 접근이 발산한다.
            warm_start = rl_core.training_ik_seed(
                rl_core.side_angle(target_pos, str(self.get_parameter("rl_frame_mode").value))
            )
            self.get_logger().info(f"[RL] 사전 접근 IK warm start = 학습 seed {np.round(np.degrees(warm_start), 1)}")

        approach_mode_req = str(self.get_parameter("approach_mode").value).strip().lower()
        approach_finger = float(self.get_parameter("approach_finger_rad").value)
        wedge_enabled = bool(self.get_parameter("wedge_entry_enabled").value)
        cut_finger = float(self.get_parameter("cut_finger_rad").value)
        carry_hold_finger = float(self.get_parameter("carry_hold_finger_rad").value)
        cut_threshold = float(self.get_parameter("cut_angle_threshold_rad").value)
        # Full-closed wedge beak (1.165 rad) is safe because /motion/cut_armed stays False until GRIP_AND_CUT
        wedge_finger = float(self.get_parameter("wedge_finger_rad").value)
        wedge_open_dist_raw = float(self.get_parameter("wedge_open_dist_m").value)
        wedge_open_settle = float(self.get_parameter("wedge_open_settle_sec").value)
        t_wedge = float(self.get_parameter("wedge_approach_duration_sec").value)
        t_engulf = float(self.get_parameter("final_engulf_duration_sec").value)
        wedge_wall_drop = float(self.get_parameter("wedge_wall_open_drop_rad").value)
        bu_finger = float(self.get_parameter("bottom_up_finger_rad").value)
        bu_z_drop = max(0.02, float(self.get_parameter("bottom_up_z_drop_m").value))
        bu_fwd = max(0.02, float(self.get_parameter("bottom_up_forward_m").value))
        t_bu = float(self.get_parameter("bottom_up_duration_sec").value)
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
        cut_retry_back = max(0.0, float(self.get_parameter("cut_retry_back_m").value))
        cut_retry_depth = float(self.get_parameter("cut_retry_depth_m").value)
        berry_jam_lift_z = max(0.0, float(self.get_parameter("berry_jam_lift_z_m").value))
        berry_jam_release = float(self.get_parameter("berry_jam_release_rad").value)
        cut_confirm_wait = float(self.get_parameter("cut_confirm_wait_sec").value)
        wall_drop_rad = float(self.get_parameter("wall_contact_open_drop_rad").value)
        wall_retract_step = max(0.001, float(self.get_parameter("wall_flush_retract_step_m").value))
        wall_retract_max = max(0.0, float(self.get_parameter("wall_flush_retract_max_m").value))

        if approach_mode_req == "bottom_up":
            active_mode = "bottom_up"
        elif approach_mode_req == "straight":
            active_mode = "straight"
        else:
            active_mode = "wedge" if (wedge_enabled and pre_dist >= 0.035) else "straight"
        open_dist = min(max(0.015, wedge_open_dist_raw), max(0.015, pre_dist - 0.015))

        adj_target = target_pos.copy()
        adj_target[2] += z_offset

        # Tool +Z is the forward approach direction; retry ±10/±20 deg yaw candidates if initial IK fails
        approach_path: list[np.ndarray] = []
        wedge_path: list[np.ndarray] = []
        engulf_path: list[np.ndarray] = []
        chosen_quat = target_quat_xyzw
        chosen_approach_dir = np.array([0.0, 1.0, 0.0], dtype=float)
        pre_pos = adj_target
        open_pos = adj_target
        retreat_pos = adj_target
        # bottom_up 모드에서 낮은 딸기 IK 불가 시 기존 wedge 모드로 자동 폴백
        mode_trials = ("bottom_up", "wedge" if (wedge_enabled and pre_dist >= 0.035) else "straight") if active_mode == "bottom_up" else (active_mode,)
        for try_mode in mode_trials:
            for yaw_off in (0.0, 10.0, -10.0, 20.0, -20.0, 30.0, -30.0):
                cand_quat = (
                    target_quat_xyzw
                    if yaw_off == 0.0
                    else build_horizontal_approach_quat(adj_target, yaw_offset_deg=yaw_off)
                )
                R = quat_xyzw_to_rotmat(cand_quat)
                approach_dir = R[:, 2]
                cand_target = adj_target + approach_dir * fwd_offset
                cand_ret = cand_target - approach_dir * retreat_dist
                if try_mode == "bottom_up":
                    cand_pre = cand_target - approach_dir * bu_fwd - np.array([0.0, 0.0, bu_z_drop])
                    path, ok = self._kin.plan_cartesian_line(
                        cand_pre, cand_target, cand_quat, steps=cart_steps, warm_start=warm_start
                    )
                    if ok:
                        active_mode = "bottom_up"
                        approach_path = path
                        chosen_quat = cand_quat
                        chosen_approach_dir = approach_dir.copy()
                        adj_target = cand_target
                        pre_pos = cand_pre
                        retreat_pos = cand_ret
                        break
                elif try_mode == "wedge":
                    cand_pre = cand_target - approach_dir * pre_dist
                    cand_open = cand_target - approach_dir * open_dist
                    w_steps = max(3, int(round(cart_steps * (pre_dist - open_dist) / max(1e-3, pre_dist))))
                    e_steps = max(3, cart_steps - w_steps)
                    pw, ok_w = self._kin.plan_cartesian_line(
                        cand_pre, cand_open, cand_quat, steps=w_steps, warm_start=warm_start
                    )
                    if not ok_w:
                        continue
                    pe, ok_e = self._kin.plan_cartesian_line(
                        cand_open, cand_target, cand_quat, steps=e_steps, warm_start=pw[-1]
                    )
                    if ok_e:
                        active_mode = "wedge"
                        wedge_path = pw
                        engulf_path = pe
                        approach_path = pw + pe[1:]
                        chosen_quat = cand_quat
                        chosen_approach_dir = approach_dir.copy()
                        adj_target = cand_target
                        pre_pos = cand_pre
                        open_pos = cand_open
                        retreat_pos = cand_ret
                        break
                else:
                    cand_pre = cand_target - approach_dir * pre_dist
                    path, ok = self._kin.plan_cartesian_line(
                        cand_pre, cand_target, cand_quat, steps=cart_steps, warm_start=warm_start
                    )
                    if ok:
                        active_mode = "straight"
                        approach_path = path
                        chosen_quat = cand_quat
                        chosen_approach_dir = approach_dir.copy()
                        adj_target = cand_target
                        pre_pos = cand_pre
                        retreat_pos = cand_ret
                        break
            if approach_path:
                break

        use_wedge = active_mode == "wedge"
        use_bottom_up = active_mode == "bottom_up"

        if not approach_path:
            self.get_logger().error(f"[Harvest] IK_FAIL_APPROACH for adj_target={np.round(adj_target, 3)}")
            return False, "IK_FAIL_APPROACH", 0.0, 0

        retreat_path, ok = self._kin.plan_cartesian_line(
            adj_target, retreat_pos, chosen_quat, steps=cart_steps, warm_start=approach_path[-1]
        )
        if not ok:
            return False, "IK_FAIL_RETREAT", 0.0, 0

        if rl_on:
            if not rl_core.is_training_branch(approach_path[0]):
                self.get_logger().warn(
                    f"[RL] 사전 접근 자세 손목이 학습과 다른 가지 (J4={np.degrees(approach_path[0][3]):.0f}°) "
                    f"→ RL 접근이 실패할 수 있음"
                )
            rl_obst, rl_obst_valid = self._rl_snapshot(adj_target)

        # 1. Move to Pre-approach (wedge=1.165 rad 닫힘 / bottom_up=0.55 rad 개방 / straight=0.90 rad)
        # 팔이 펼쳐진 채 J1이 스윙하며 베드를 치지 않도록, 큰 회전/넓은 스윙 시 차체 중앙(반경 33.5 cm)으로
        # 먼저 접은 뒤 J1 회전 -> pre_approach로 짧게 전개한다.
        self._pub_cut_armed.publish(Bool(data=False))
        if publish_feedback:
            publish_feedback("APPROACHING_LIN", 0.0)
        init_finger = wedge_finger if use_wedge else (bu_finger if use_bottom_up else approach_finger)
        mode_tag = f" [{active_mode}]"
        self._pub_gripper.publish(Float64(data=init_finger))
        q_pre = approach_path[0]

        tuck_enabled = bool(self.get_parameter("tuck_transit_enabled").value)
        tuck_j2_j6_deg = list(self.get_parameter("tuck_pose_j2_to_j6_deg").value)
        tuck_j1_rad = np.radians(float(self.get_parameter("tuck_j1_threshold_deg").value))
        corridor_y_max = float(self.get_parameter("transit_corridor_y_max_m").value)

        def _needs_tuck_transit(qa: np.ndarray, qb: np.ndarray) -> bool:
            if not tuck_enabled or len(tuck_j2_j6_deg) != 5:
                return False
            if abs(float(qb[0] - qa[0])) >= tuck_j1_rad:
                return True
            n_chk = max(4, int(np.ceil(float(np.max(np.abs(qb - qa))) / np.radians(6.0))))
            for s_i in range(1, n_chk):
                q_mid = qa + (qb - qa) * (s_i / float(n_chk))
                pts = self._kin.link_positions(q_mid)
                # 팔꿈치(J3)~그리퍼(TCP) 중 어느 링크라도 안전 통로 폭(|y| > corridor_y_max)을 넘으면 접어서 이동
                if float(np.max(np.abs(pts[2:, 1]))) > corridor_y_max:
                    return True
            return False

        def _ramp_speed_limited(qa: np.ndarray, qb: np.ndarray, min_s: float) -> None:
            dmax = float(np.max(np.abs(qb - qa)))
            if dmax < 0.02:
                return
            dur = max(min_s, dmax / float(pre_max_spd_rad))
            self._ramp_arm(qa, qb, dur, smooth=True)

        if _needs_tuck_transit(q_cur, q_pre):
            tuck_tail = np.radians(np.array(tuck_j2_j6_deg, dtype=float))
            q_tuck_start = np.concatenate([[float(q_cur[0])], tuck_tail])
            q_tuck_goal = np.concatenate([[float(q_pre[0])], tuck_tail])
            self.get_logger().info(
                f"[Harvest] 베드 충돌 방지 접힘 이동: 현재(J1={np.degrees(q_cur[0]):.1f}°) -> "
                f"중앙 접힘 회전(J1={np.degrees(q_pre[0]):.1f}°) -> Pre-approach {np.round(pre_pos, 3)} "
                f"(finger={init_finger:.2f} rad{mode_tag})"
            )
            _ramp_speed_limited(q_cur, q_tuck_start, 0.9)
            _ramp_speed_limited(q_tuck_start, q_tuck_goal, 0.8)
            _ramp_speed_limited(q_tuck_goal, q_pre, 1.0)
        else:
            max_pre_delta = float(np.max(np.abs(q_pre - q_cur)))
            t_pre_eff = max(t_pre, max_pre_delta / float(pre_max_spd_rad))
            self.get_logger().info(
                f"[Harvest] Moving to Pre-approach {np.round(pre_pos, 3)} "
                f"(finger={init_finger:.2f} rad{mode_tag}, dur={t_pre_eff:.2f}s S-curve)"
            )
            self._ramp_arm(q_cur, q_pre, t_pre_eff, smooth=True)
        self._sleep_sim(0.30)

        # 2. Approach onto stem (3-stage closed-wedge -> open-in-front -> final engulf, or legacy 1-stage)
        hit_wall = False
        cur_tip_pos = adj_target.copy()
        cur_tip_q = approach_path[-1].copy()
        if rl_on:
            # RL 접근: 학습 때처럼 니퍼를 접근 개방각(0.90 rad)으로 연 뒤 정책으로 접근
            self._pub_gripper.publish(Float64(data=approach_finger))
            self._sleep_sim(wedge_open_settle)
            # 접근 실패(카메라 위반·시간 초과·IK 연속 실패) 시 사전 접근 자세로 돌아가 다시 접근. 총 rl_max_attempts 번
            rl_max_attempts = max(1, int(self.get_parameter("rl_max_attempts").value))
            rl_attempt = 0
            while True:
                rl_attempt += 1
                rl = self._rl_approach(adj_target, rl_obst, rl_obst_valid, publish_feedback)
                if not rl_core.should_retry_approach(rl["status"], rl_attempt, rl_max_attempts):
                    break
                self.get_logger().warn(
                    f"[RL] 접근 실패 {rl['status']} (시도 {rl_attempt}/{rl_max_attempts}, step={rl['steps']}) "
                    f"→ 니퍼 개방, 사전 접근 자세로 복귀 후 재시도"
                )
                if publish_feedback:
                    publish_feedback("RL_RETRY", 0.0)
                self._pub_gripper.publish(Float64(data=approach_finger))
                self._sleep_sim(0.2)
                try:
                    self._gate.checkpoint(self._gate.epoch)   # Pause 중이면 재생될 때까지 기다렸다가 복귀
                except Aborted:
                    break
                q_back = rl["q"] if rl["q"] is not None else approach_path[-1]
                dur_back = max(1.0, float(np.max(np.abs(q_pre - q_back))) / float(pre_max_spd_rad))
                self._ramp_arm(q_back, q_pre, dur_back, smooth=True)
                self._sleep_sim(0.30)
            if rl_attempt > 1:
                self.get_logger().info(f"[RL] 접근 시도 {rl_attempt}/{rl_max_attempts} 번째 결과: {rl['status']}")
            if rl["q"] is not None and rl["st"] is not None:
                cur_tip_q = rl["q"].copy()
                cur_tip_pos = rl["st"]["tcp"].copy()
                chosen_quat = rotmat_to_quat_xyzw(rl["st"]["R"])
                chosen_approach_dir = rl["st"]["fwd"].copy()
                final_mode = rl_core.check_final_mode(str(self.get_parameter("rl_final_mode").value))
                remain = float(np.linalg.norm(adj_target - cur_tip_pos))
                if rl["status"] == "SUCCESS" and rl_core.final_entry_needed(final_mode, remain):
                    # 마지막 남은 거리(≤ 허용치)는 원본처럼 목표 위치까지 직선 진입 (규칙 기반)
                    fin_steps = max(2, int(round(remain / 0.005)))
                    fin_path, ok_fin = self._kin.plan_cartesian_line(
                        cur_tip_pos, adj_target, chosen_quat, steps=fin_steps, warm_start=cur_tip_q
                    )
                    if ok_fin:
                        fin_dur = max(0.3, remain / max(1e-3, float(self.get_parameter("rl_final_speed_mps").value)))
                        self.get_logger().info(
                            f"[RL] 최종 직선 진입 (rule_line): 남은 {remain * 100:.1f} cm → 목표 {np.round(adj_target, 3)}, "
                            f"{fin_dur:.2f}s"
                        )
                        if publish_feedback:
                            publish_feedback("RL_FINAL_LINE", 0.0)
                        self._follow_joint_waypoints(fin_path, fin_dur)
                        self._sleep_sim(0.15)
                        cur_tip_q = fin_path[-1].copy()
                        cur_tip_pos = adj_target.copy()
                    else:
                        self.get_logger().warn(
                            f"[RL] 최종 직선 진입 IK 불가 → RL 이 멈춘 곳(남은 {remain * 100:.1f} cm)에서 절단"
                        )
                elif rl["status"] == "SUCCESS":
                    self.get_logger().info(f"[RL] 최종 진입 생략 (mode={final_mode}, 남은 {remain * 100:.1f} cm) → 바로 절단")
                retreat_pos = cur_tip_pos - chosen_approach_dir * retreat_dist
                new_ret, ok_ret = self._kin.plan_cartesian_line(
                    cur_tip_pos, retreat_pos, chosen_quat, steps=cart_steps, warm_start=cur_tip_q
                )
                # 직선 후퇴 계획이 안 되면 사전 접근 자세로 관절 보간 후퇴
                retreat_path = new_ret if ok_ret else [cur_tip_q, approach_path[0]]
            if rl["status"] != "SUCCESS":
                self.get_logger().warn(
                    f"[RL] 접근 실패 {rl['status']} (시도 {rl_attempt}/{rl_max_attempts}, step={rl['steps']}) "
                    f"→ 니퍼 개방 후 후퇴"
                )
                self._pub_gripper.publish(Float64(data=approach_finger))
                self._sleep_sim(0.2)
                self._follow_joint_waypoints(retreat_path, t_ret)
                elapsed = (self.get_clock().now().nanoseconds - t0) * 1e-9
                return False, f"RL_{rl['status']}", elapsed, rl_attempt - 1
        else:

            def _drive_monitored_segment(
                seg_path: list[np.ndarray],
                p_start: np.ndarray,
                p_end: np.ndarray,
                dur_s: float,
                cmd_finger: float,
                drop_thresh: float,
                stage_label: str,
            ) -> bool:
                nonlocal cur_tip_pos, cur_tip_q
                f_ref_local = self._get_finger_rad()
                if f_ref_local is not None:
                    f_ref_local = min(cmd_finger, f_ref_local)
                if len(seg_path) >= 2:
                    seg_dt = dur_s / float(len(seg_path) - 1)
                    for k in range(len(seg_path) - 1):
                        self._ramp_arm(seg_path[k], seg_path[k + 1], seg_dt)
                        f_now = self._get_finger_rad()
                        if f_ref_local is not None and f_now is not None and (f_ref_local - f_now) >= drop_thresh:
                            frac_done = float(k + 1) / float(len(seg_path) - 1)
                            cur_tip_pos = p_start + (p_end - p_start) * frac_done
                            cur_tip_q = seg_path[k + 1].copy()
                            self.get_logger().warn(
                                f"[Harvest] {stage_label} 중 베드 벽 접촉 감지 "
                                f"(finger={f_now:.3f} < ref={f_ref_local:.3f} rad, 진행 {frac_done * 100:.0f}%) "
                                f"-> 정지 후 벽 밀착 닫기 전환"
                            )
                            return True
                else:
                    self._follow_joint_waypoints(seg_path, dur_s)
                cur_tip_pos = p_end.copy()
                cur_tip_q = seg_path[-1].copy()
                return False

            if use_wedge:
                # Stage A: Closed-tip wedge parting (-10 cm -> -3.5 cm in front of stem)
                if publish_feedback:
                    publish_feedback("WEDGE_PARTING", 0.0)
                self.get_logger().info(
                    f"[Harvest] [1/3] 닫힘 쐐기 진입 ({wedge_finger:.2f} rad) -> 줄기 앞 {open_dist * 100:.1f} cm "
                    f"{np.round(open_pos, 3)}"
                )
                hit_wall = _drive_monitored_segment(
                    wedge_path, pre_pos, open_pos, t_wedge, wedge_finger, wedge_wall_drop, "쐐기 진입"
                )

                # Stage B: Open gripper cleanly right in front of the stem
                if publish_feedback:
                    publish_feedback("OPENING_AT_STEM", 0.0)
                self.get_logger().info(
                    f"[Harvest] [2/3] 줄기 앞 개방 ({wedge_finger:.2f} -> {approach_finger:.2f} rad, "
                    f"settle={wedge_open_settle:.2f}s)"
                )
                self._pub_gripper.publish(Float64(data=approach_finger))
                self._sleep_sim(wedge_open_settle)

                # Stage C: Final straight-line engulf onto the stem (-3.5 cm -> 0 cm)
                if not hit_wall:
                    if publish_feedback:
                        publish_feedback("ENGULFING_STEM", 0.0)
                    self.get_logger().info(
                        f"[Harvest] [3/3] 줄기 최종 진입 ({open_dist * 100:.1f} cm) -> {np.round(target_pos, 3)}"
                    )
                    hit_wall = _drive_monitored_segment(
                        engulf_path, open_pos, adj_target, t_engulf, approach_finger, wall_drop_rad, "최종 진입"
                    )
            elif use_bottom_up:
                if publish_feedback:
                    publish_feedback("BOTTOM_UP_LIFT", 0.0)
                self.get_logger().info(
                    f"[Harvest] [bottom_up] 넓게 개방({bu_finger:.2f} rad) 상태로 아래->위 대각선 진입 "
                    f"(-{bu_fwd * 100:.1f}cm 앞, -{bu_z_drop * 100:.1f}cm 아래 -> {np.round(target_pos, 3)})"
                )
                hit_wall = _drive_monitored_segment(
                    approach_path, pre_pos, adj_target, t_bu, bu_finger, wall_drop_rad, "하방 대각선 진입"
                )
            else:
                self.get_logger().info(f"[Harvest] Straight-line approach to {np.round(target_pos, 3)}")
                hit_wall = _drive_monitored_segment(
                    approach_path, pre_pos, adj_target, t_app, approach_finger, wall_drop_rad, "접근"
                )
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
        self._pub_cut_armed.publish(Bool(data=True))
        cut_ok, cut_msg = self._call_grip_cut(GripCutShake.Request.MODE_GRIP_CUT_SHAKE, shake_count=0)
        if not cut_ok:
            self._pub_cut_armed.publish(Bool(data=False))
            self._pub_gripper.publish(Float64(data=0.0))
            self._sleep_sim(0.35)
            self._follow_joint_waypoints(retreat_path, t_ret)
            elapsed = (self.get_clock().now().nanoseconds - t0) * 1e-9
            return False, f"CUT_FAIL: {cut_msg}", elapsed, 0

        # 이미 절단이 확인됐으면 채터링에 의한 불필요한 벽 밀착 후퇴를 건너뛴다
        cut_confirmed = self._wait_cut_confirmed(seq_before, 0.10)
        if not cut_confirmed:
            f_after_cut = self._get_finger_rad()
            if hit_wall or (f_after_cut is not None and f_after_cut < cut_threshold):
                hit_wall = True
                _used_flush, _flush_ok = _wall_flush_close(seq_before)
            cut_confirmed = self._wait_cut_confirmed(seq_before, cut_confirm_wait)
        retries_used = 0
        base_cut_pos = cur_tip_pos.copy()

        while not cut_confirmed and retries_used < cut_retry_max:
            retries_used += 1
            f_now_retry = self._get_finger_rad()
            berry_jammed = (not hit_wall) and (f_now_retry is not None and f_now_retry < cut_threshold)
            wall_blocked = hit_wall
            if publish_feedback:
                publish_feedback("RETRY_CUT", 0.0)
            # 안 잘린 줄기/딸기를 물고 끌지 않도록 먼저 절단 해제 후 그리퍼 개방
            self._pub_cut_armed.publish(Bool(data=False))
            open_rad = berry_jam_release if berry_jammed else approach_finger
            self._pub_gripper.publish(Float64(data=open_rad))
            self._sleep_sim(0.35)

            if berry_jammed and retries_used == 1:
                # 스펀지/그리퍼 안쪽에 딸기 몸통이 끼여 못 닫힌 경우:
                # 넓게 열어 딸기를 풀어준 뒤 뒤(-1.5cm) + 위(+1.5cm)로 피해 올라가 줄기 높이에 재진입
                self.get_logger().warn(
                    f"[Harvest] 그리퍼 내 딸기 끼임 감지 (finger={f_now_retry:.3f} < {cut_threshold:.3f}) -> "
                    f"개방({open_rad:.2f} rad) 후 뒤 -1.5cm·위 +{berry_jam_lift_z * 100:.1f}cm 상승 재시도"
                )
                clear_pos = cur_tip_pos - chosen_approach_dir * 0.015 + np.array([0.0, 0.0, berry_jam_lift_z])
                retry_pos = cur_tip_pos + np.array([0.0, 0.0, berry_jam_lift_z])
                clr_path, ok_clr = self._kin.plan_cartesian_line(
                    cur_tip_pos, clear_pos, chosen_quat, steps=4, warm_start=cur_tip_q
                )
                if ok_clr:
                    self._follow_joint_waypoints(clr_path, 0.40)
                    cur_tip_pos = clear_pos
                    cur_tip_q = clr_path[-1].copy()
                    self._pub_gripper.publish(Float64(data=approach_finger))
                    self._sleep_sim(0.18)
            elif wall_blocked:
                # 벽 간섭 상태에서는 더 앞으로 밀지 않고 4 mm만 떼고 재파지 + 벽 밀착 닫기 수행
                self.get_logger().warn(
                    f"[Harvest] 벽 간섭 미절단 -> 4 mm 여유 확보 후 벽 밀착 재닫기 ({retries_used}/{cut_retry_max})"
                )
                retry_pos = cur_tip_pos - chosen_approach_dir * 0.004
            elif retries_used == 1 and cut_retry_back > 0.0:
                # 1차 재시도: 과진입으로 너클 틈에 낀 줄기를 칼날·스펀지 구간으로 끌어내기 위해 뒤로 후퇴
                self.get_logger().warn(
                    f"[Harvest] 절단 미감지 -> 과진입 보정: 개방({approach_finger:.2f} rad) 후 "
                    f"-{cut_retry_back * 100:.1f} cm 후퇴 재시도 ({retries_used}/{cut_retry_max})"
                )
                retry_pos = base_cut_pos - chosen_approach_dir * cut_retry_back
            else:
                # 2차 재시도: 뒤로 빼도 안 잘렸으면 덜 들어간 경우 -> 1차 기준 +cut_retry_depth 전진 재시도
                self.get_logger().warn(
                    f"[Harvest] 절단 미감지 -> 깊이 부족 보정: 개방({approach_finger:.2f} rad) 후 "
                    f"1차 위치 +{cut_retry_depth * 100:.1f} cm 전진 재시도 ({retries_used}/{cut_retry_max})"
                )
                retry_pos = base_cut_pos + chosen_approach_dir * cut_retry_depth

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
            self._pub_cut_armed.publish(Bool(data=True))
            cut_ok, cut_msg = self._call_grip_cut(GripCutShake.Request.MODE_GRIP_CUT_SHAKE, shake_count=0)
            if cut_ok:
                cut_confirmed = self._wait_cut_confirmed(seq_before, 0.10)
                if not cut_confirmed:
                    f_retry_end = self._get_finger_rad()
                    if f_retry_end is not None and f_retry_end < cut_threshold:
                        _wall_flush_close(seq_before)
                    cut_confirmed = self._wait_cut_confirmed(seq_before, cut_confirm_wait)

        self._pub_cut_armed.publish(Bool(data=False))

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

        # 절단 완료 후 과압착 반발(채터링) 완화를 위해 이송 유지 각도(1.145 rad)로 미세 안정화
        if 0.90 < carry_hold_finger < cut_finger:
            self._pub_gripper.publish(Float64(data=carry_hold_finger))
            self._sleep_sim(0.10)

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
    node = RlMotionNode()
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
