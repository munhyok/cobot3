"""적재 노드 (v3 4.4, 11단계). 자른 딸기 1개를 적재 로봇의 상자에 놓는다.

판단은 core.place_sequence.PlaceSequence가 하고, 이 노드는 ROS 연결만 한다 (place_bridge.py의 ROS 없는 부분 사용).

액션 서버
    /harvest/place_berry        strawberry_crate_msgs/action/PlaceBerry   한 번에 하나. 진행 중이면 거절
발행
    /harvest/place_result       strawberry_crate_msgs/msg/PlaceResult     액션 결과와 같은 내용
구독 (r = robots 파라미터의 로봇마다)
    /<r>/crate_pose_in_arm      geometry_msgs/PoseStamped (crate_pose_provider). pose_max_age_sec 넘게 안 오면 없는 것으로 봄
부르는 서비스
    /<r>/measure_crate          MeasureCrate (PRE_SELECT. 직전에 놓은 구역을 target_zone_index로 보내 적재 확인을 겸한다)
    /farm/reserve_slot          ReserveSlot (RESERVE / RELEASE / COMMIT)

팔 실행: executor 파라미터. 지금은 fake(팔을 움직이지 않고 구간 시간만 보냄)뿐이다.
    가짜 팔은 작업마다 start_joints_deg(수확을 마친 자세)에서 시작한다.
    ⚠ 실제 팔 실행기는 팔 실행 경계(docs/interface_loading_exchange.md 5장 2번)가 정해지면 같은 자리에 넣는다.
취소: 그리퍼를 벌리기 전이면 멈추고 예약을 푼다 (딸기를 쥔 채, status = CANCELED). 벌린 뒤에는 끝까지 마무리한다.
motion_lock_token: SetMotionLock 정의 전이라 받기만 하고 확인하지 않는다.

실행 예:
    ros2 run strawberry_place place_controller
    ros2 run strawberry_place place_controller --ros-args -p time_scale:=0.2
"""

from __future__ import annotations

import math
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from strawberry_crate_msgs.action import PlaceBerry
from strawberry_crate_msgs.msg import PlaceResult
from strawberry_crate_msgs.srv import MeasureCrate, ReserveSlot

from ..core.arm_kinematics import ArmModel
from ..core.collision_world import CollisionWorld, crate_boxes
from ..core.error_codes import RESERVE_FAILED
from ..core.place_sequence import Measurement, PlaceOutcome, PlaceSequence, Reservation
from ..core.reachability import ShootParams
from ..place_bridge import (
    GOAL_REJECTED,
    LastPlaced,
    PoseHolder,
    RequestIds,
    StageTracker,
    TimedExecutor,
    commit_state,
    result_fields,
)

UNREACHABLE = "UNREACHABLE"
SERVICE_UNAVAILABLE = "SERVICE_UNAVAILABLE"
_AFTER_OPEN = ("RELEASE", "ASCEND", "COMMIT")  # 이 단계부터는 취소해도 끝까지 간다


def _default_arm_config() -> str:
    name = "arm_m0609_rg2_cutter.yaml"
    try:
        from ament_index_python.packages import get_package_share_directory
        return str(Path(get_package_share_directory("strawberry_place")) / "config" / name)
    except Exception:  # noqa: BLE001  (소스 폴더에서 바로 실행)
        return str(Path(__file__).resolve().parents[2] / "config" / name)


def _pose_matrix(pose) -> np.ndarray:
    q, p = pose.orientation, pose.position
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = (p.x, p.y, p.z)
    return m


class _Job:
    """액션 한 건 동안의 상태 (PlaceServices 구현). 서비스 호출은 노드가 한다."""

    def __init__(self, node: "PlaceController", goal) -> None:
        self.node, self.goal = node, goal
        self.ids = RequestIds(goal.task_id)
        self.reservation: Reservation | None = None
        self.crate_after = None

    # ---- PlaceServices
    def crate_pose(self) -> np.ndarray | None:
        return self.node.poses[self.goal.robot_id].get(self.node.now())

    def measure(self, task_id: str) -> Measurement:
        n, g = self.node, self.goal
        target = n.last_placed.peek(g.robot_id, g.crate_id)
        req = MeasureCrate.Request(reason=MeasureCrate.Request.PRE_SELECT, request_id=self.ids.next("measure"),
                                   crate_id=g.crate_id, target_zone_index=target)
        resp = n.call(n.measure_cli[g.robot_id], req, n.measure_timeout)
        if resp is None:
            return Measurement(False, SERVICE_UNAVAILABLE, f"/{g.robot_id}/measure_crate 응답 없음")
        if resp.success and target >= 0:
            n.last_placed.clear(g.robot_id, g.crate_id)  # 확인이 끝났다 (결과는 장부 노드가 높이맵에서 읽는다)
            if resp.placement_result not in ("", "OCCUPIED"):
                n.get_logger().warn(f"직전에 놓은 딸기 (구역 {target}): {resp.placement_result} "
                                    f"→ 구역 {resp.detected_zone_index}")
        return Measurement(bool(resp.success), resp.error_code, resp.message)

    def _slot(self, op: int, kind: str, **kw) -> ReserveSlot.Response | None:
        g = self.goal
        req = ReserveSlot.Request(operation=op, request_id=self.ids.next(kind), task_id=g.task_id,
                                  robot_id=g.robot_id, crate_id=g.crate_id, berry_id=g.berry_id,
                                  motion_lock_token=g.motion_lock_token, requested_slot_index=-1, **kw)
        resp = self.node.call(self.node.slot_cli, req, self.node.slot_timeout)
        if resp is not None and resp.crate_after.crate_id:
            self.crate_after = resp.crate_after
        return resp

    def reserve(self, task_id: str, allow_blind: bool) -> Reservation:
        resp = self._slot(ReserveSlot.Request.RESERVE, "reserve", allow_blind=bool(allow_blind),
                          requested_lease_sec=float(self.node.lease))
        if resp is None:
            return Reservation(False, error_code=RESERVE_FAILED, message="/farm/reserve_slot 응답 없음")
        if not resp.success:
            return Reservation(False, error_code=resp.error_code, message=f"구역 예약 거절: {resp.error_code}")
        p, q = resp.slot_pose.pose.position, resp.slot_pose.pose.orientation
        # slot_pose z = 놓을 때 파지 위치 높이, 자세 = z축 회전(손가락이 벌어지는 방향)
        self.reservation = Reservation(True, resp.grant.token, int(resp.slot_index), (p.x, p.y, p.z), float(p.z),
                                       2.0 * math.atan2(q.z, q.w), bool(resp.blind))
        return self.reservation

    def release(self, token: str, unreachable: bool) -> None:
        resp = self._slot(ReserveSlot.Request.RELEASE, "release", reservation_token=token,
                          final_slot_state=UNREACHABLE if unreachable else "")
        if resp is None or not resp.success:
            self.node.get_logger().error(f"예약 풀기 실패 (토큰 {token}): "
                                         f"{'응답 없음' if resp is None else resp.error_code} — 기간이 지나면 막힌 채 남는다")

    def commit(self, token: str, result: str) -> None:
        g, n = self.goal, self.node
        kw = dict(reservation_token=token, final_slot_state=commit_state(result), quality_status="UNKNOWN")
        for _ in range(3):  # 딸기는 이미 손에 없다 → 장부에 꼭 반영한다
            resp = self._slot(ReserveSlot.Request.COMMIT, "commit", **kw)
            if resp is not None and resp.success:
                if self.reservation is not None:
                    n.last_placed.set(g.robot_id, g.crate_id, self.reservation.zone_id)
                return
            if resp is not None:
                break
        n.get_logger().error(f"장부 확정 실패 (토큰 {token}, {result}): "
                             f"{'응답 없음' if resp is None else resp.error_code} — 적재 수가 실제보다 하나 적다")


class PlaceController(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("place_controller", **kwargs)
        self.robots = list(self.declare_parameter("robots", ["robot_a", "robot_b"]).value)
        arm_path = self.declare_parameter("arm_config", _default_arm_config()).value
        self.arm_frame = self.declare_parameter("arm_frame", "m0609_base").value
        kind = self.declare_parameter("executor", "fake").value
        time_scale = float(self.declare_parameter("time_scale", 1.0).value)
        start_deg = list(self.declare_parameter("start_joints_deg", [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]).value)
        pose_age = float(self.declare_parameter("pose_max_age_sec", 0.5).value)
        self.measure_timeout = float(self.declare_parameter("measure_timeout_sec", 10.0).value)
        self.slot_timeout = float(self.declare_parameter("slot_timeout_sec", 3.0).value)
        self.lease = float(self.declare_parameter("lease_sec", 60.0).value)
        crate = [float(v) for v in self.declare_parameter("crate_inner_m", [0.455, 0.280, 0.077]).value]
        max_replans = int(self.declare_parameter("max_replans", 2).value)
        measure_retries = int(self.declare_parameter("measure_retries", 1).value)
        # 촬영 위치 후보 (상자 좌표 x, y, z를 이어 쓴다). 기본값 = 세로 배치(상자 긴 변이 팔의 앞 방향, 2026-12-13)에서
        # 팔 쪽(−X)에서 내려다보는 자리. isaac/place_demo_logic.py의 LONG_SHOOT_EYES와 같은 가정값
        eyes = [float(v) for v in self.declare_parameter(
            "shoot_eyes_m", [-0.30, 0.0, 0.50, -0.34, 0.0, 0.46, -0.26, 0.0, 0.54]).value]
        if not eyes or len(eyes) % 3:
            raise ValueError("shoot_eyes_m은 x, y, z를 후보마다 3개씩")
        shoot = ShootParams(eyes=tuple(tuple(eyes[i:i + 3]) for i in range(0, len(eyes), 3)))
        if kind != "fake":
            raise ValueError(f"executor는 지금 fake만 있다: {kind} (실제 팔 실행기는 팔 실행 경계가 정해지면 추가)")
        if len(crate) != 3 or len(start_deg) != 6:
            raise ValueError("crate_inner_m은 [안쪽 x, 안쪽 y, 깊이], start_joints_deg는 관절 6개")

        self.arm = ArmModel.load(arm_path)
        self._start_q = np.radians(start_deg)
        self.executor_arm = TimedExecutor(self._start_q, time_scale, on_segment=self._on_segment)
        self.sequence = PlaceSequence(
            self.arm, None, self.executor_arm,
            world_factory=lambda t: CollisionWorld(self.arm, crate_boxes(t, *crate)),
            max_replans=max_replans, measure_retries=measure_retries, shoot=shoot, on_step=self._on_step)
        self.last_placed = LastPlaced()
        self.poses = {r: PoseHolder(pose_age) for r in self.robots}
        self._busy = threading.Lock()
        self._handle = None
        self._tracker: StageTracker | None = None
        self._done: dict[str, PlaceResult] = {}  # 그리퍼를 벌린 작업의 결과 (같은 task_id 재요청용)

        group = ReentrantCallbackGroup()
        for r in self.robots:
            self.create_subscription(PoseStamped, f"/{r}/crate_pose_in_arm", lambda m, k=r: self._on_pose(k, m), 10,
                                     callback_group=group)
        self.measure_cli = {r: self.create_client(MeasureCrate, f"/{r}/measure_crate", callback_group=group)
                            for r in self.robots}
        self.slot_cli = self.create_client(ReserveSlot, "/farm/reserve_slot", callback_group=group)
        self.pub_result = self.create_publisher(PlaceResult, "/harvest/place_result", 10)
        self.server = ActionServer(self, PlaceBerry, "/harvest/place_berry", execute_callback=self._execute,
                                   goal_callback=self._on_goal, cancel_callback=self._on_cancel, callback_group=group)
        self.get_logger().info(f"/harvest/place_berry 준비: 상자 로봇 {self.robots}, 팔 실행기 = {kind} "
                               f"(시간 배율 {time_scale}), 팔 설정 {Path(arm_path).name}")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ 입력
    def _on_pose(self, robot: str, msg: PoseStamped) -> None:
        if msg.header.frame_id != self.arm_frame:
            self.get_logger().warn(f"{robot} 상자 자세 frame_id {msg.header.frame_id!r} ≠ {self.arm_frame!r} — 무시",
                                   throttle_duration_sec=10.0)
            return
        self.poses[robot].update(self.now(), _pose_matrix(msg.pose))

    def call(self, client, request, timeout: float):
        """서비스 호출 (액션 실행 스레드에서 부른다). 준비 안 됨·시간 초과면 None."""
        if not client.wait_for_service(timeout_sec=min(timeout, 1.0)):
            return None
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            future.cancel()
            return None
        try:
            return future.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"서비스 호출 실패 {client.srv_name}: {e!r}")
            return None

    # ------------------------------------------------------------------ 액션
    def _reject_reason(self, goal) -> str:
        if not goal.task_id or not goal.crate_id:
            return "task_id와 crate_id가 필요하다"
        if goal.robot_id not in self.robots:
            return f"모르는 robot_id {goal.robot_id!r} (가능: {self.robots})"
        if not goal.release_gripper:
            return "release_gripper = false는 받지 않는다 (쥔 채 옮기기만 하는 동작은 없다)"
        return ""

    def _on_goal(self, goal) -> GoalResponse:
        why = self._reject_reason(goal)
        if not why and self._busy.locked() and goal.task_id not in self._done:
            why = "다른 딸기를 놓는 중"
        if why:
            self.get_logger().warn(f"{GOAL_REJECTED} {goal.task_id!r}: {why}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, _handle) -> CancelResponse:
        stage = self._tracker.stage if self._tracker else ""
        if stage in _AFTER_OPEN:
            self.get_logger().info(f"취소 요청: 이미 {stage} 단계 → 끝까지 마무리한다")
        else:
            self.get_logger().info(f"취소 요청 ({stage or '시작 전'}) → 팔을 멈추고 예약을 푼다")
            self.executor_arm.cancel()
        return CancelResponse.ACCEPT

    def _on_step(self, step: str) -> None:
        if self._tracker is not None:
            self._tracker.enter(step)

    def _on_segment(self, _q: np.ndarray) -> None:
        self._feedback()

    def _feedback(self) -> None:
        handle, tracker = self._handle, self._tracker
        if handle is None or tracker is None:
            return
        fb = PlaceBerry.Feedback(current_stage=tracker.stage, progress_ratio=float(tracker.progress))
        fb.current_tcp_pose.header.stamp = self.get_clock().now().to_msg()
        fb.current_tcp_pose.header.frame_id = self.arm_frame
        t = self.arm.fk(self.executor_arm.current_joints())
        p = fb.current_tcp_pose.pose.position
        p.x, p.y, p.z = (float(v) for v in t[:3, 3])
        # 자세: 회전 행렬 → 쿼터니언 (대각합이 양수인 일반 경우만 정확. 피드백용 참고값)
        r = t[:3, :3]
        w = math.sqrt(max(1.0 + r[0, 0] + r[1, 1] + r[2, 2], 1e-12)) / 2.0
        o = fb.current_tcp_pose.pose.orientation
        o.w, o.x, o.y, o.z = w, (r[2, 1] - r[1, 2]) / (4 * w), (r[0, 2] - r[2, 0]) / (4 * w), (r[1, 0] - r[0, 1]) / (4 * w)
        handle.publish_feedback(fb)

    def _result_msg(self, goal, out: PlaceOutcome, job: _Job | None, duration: float, canceled: bool) -> PlaceResult:
        drop = job.reservation.grasp_height if (job and job.reservation) else None
        f = result_fields(out, drop, duration, canceled)
        m = PlaceResult()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), f"{goal.robot_id}/crate_seat"
        m.session_id, m.task_id, m.berry_id = goal.session_id, goal.task_id, goal.berry_id
        m.robot_id, m.crate_id = goal.robot_id, goal.crate_id
        for key in ("slot_index", "success", "status", "error_code", "inside_crate", "inside_known", "quality_status",
                    "drop_height_valid", "drop_height_m", "contact_force_valid", "contact_force_n", "arm_clear",
                    "slot_state", "duration_sec", "blind", "holding_berry"):
            setattr(m, key, f[key])
        if job is not None and job.crate_after is not None:
            m.crate_snapshot_valid, m.crate_after = True, job.crate_after
        return m

    def _execute(self, handle):
        goal = handle.request
        if goal.task_id in self._done:  # 이미 놓은 딸기: 앞 결과 그대로 (두 번 놓지 않는다)
            handle.succeed() if self._done[goal.task_id].success else handle.abort()
            return PlaceBerry.Result(result=self._done[goal.task_id])
        if not self._busy.acquire(blocking=False):  # 수락과 실행 사이에 다른 작업이 먼저 시작됨
            handle.abort()
            out = PlaceOutcome(False, goal.task_id, GOAL_REJECTED, "다른 딸기를 놓는 중")
            return PlaceBerry.Result(result=self._result_msg(goal, out, None, 0.0, False))
        t0 = time.monotonic()
        job = _Job(self, goal)
        try:
            self.executor_arm.reset()
            # 가짜 팔은 수확 동작을 흉내 내지 않는다 → 작업마다 수확을 마친 자세(start_joints_deg)에서 시작한 것으로 본다
            self.executor_arm.q = self._start_q.copy()
            self._handle, self._tracker = handle, StageTracker(lambda _s, _p: self._feedback())
            self.sequence.services = job
            try:
                out = self.sequence.run(goal.task_id)
            except Exception as e:  # noqa: BLE001  (판단 코드의 예외로 노드가 죽지 않게)
                self.get_logger().error(f"놓기 중 예외: {e!r}")
                self.executor_arm.stop()
                if job.reservation is not None:
                    job.release(job.reservation.token, False)
                out = PlaceOutcome(False, goal.task_id, "INTERNAL_ERROR", repr(e),
                                   job.reservation.zone_id if job.reservation else -1)
            canceled = self.executor_arm.canceled and not out.opened
            msg = self._result_msg(goal, out, job, time.monotonic() - t0, canceled)
            if out.opened:
                self._done[goal.task_id] = msg
            self.pub_result.publish(msg)
            text = (f"{goal.task_id} → {goal.robot_id} 구역 {out.zone_id}: {msg.status} {out.error_code} {out.message} "
                    f"({msg.duration_sec:.1f} s, 다시 계획 {out.replans}번{', 측정 없이' if out.blind else ''})")
            if out.success:  # rclpy는 같은 줄에서 로그 수준을 바꾸지 못한다
                self.get_logger().info(text)
            else:
                self.get_logger().warn(text)
            if out.success:
                handle.succeed()
            elif canceled and handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
            return PlaceBerry.Result(result=msg)
        finally:
            self._handle, self._tracker = None, None
            self._busy.release()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PlaceController()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
