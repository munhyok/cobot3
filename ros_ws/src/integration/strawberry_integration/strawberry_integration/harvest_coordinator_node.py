"""1~10단계 통합 오케스트레이터 노드 (world_pose -> GetGraspPoint -> HarvestStem -> resume)."""

import threading
from typing import Optional

from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from strawberry_harvest.m0609_kinematics import build_horizontal_approach_quat
from strawberry_harvest_msgs.action import HarvestStem
from strawberry_msgs.srv import GetGraspPoint


WORLD_POSE_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class HarvestCoordinatorNode(Node):
    """정지 좌표(/robot/world_pose) 수신 후 정밀 파지점 탐지 및 순차 수확, 주행 재개를 조율한다."""

    def __init__(self) -> None:
        super().__init__('harvest_coordinator_node')
        self.declare_parameter('min_ripeness', 0.8)
        self.declare_parameter('base_frame', 'm0609_base')
        self.declare_parameter('service_timeout_s', 10.0)
        self.declare_parameter('action_timeout_s', 60.0)
        self.declare_parameter('max_reapproach_retries', 3)
        self.declare_parameter('max_shake_retries', 2)

        self._min_ripeness = float(self.get_parameter('min_ripeness').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._service_timeout_s = float(self.get_parameter('service_timeout_s').value)
        self._action_timeout_s = float(self.get_parameter('action_timeout_s').value)
        self._max_reapproach = int(self.get_parameter('max_reapproach_retries').value)
        self._max_shake = int(self.get_parameter('max_shake_retries').value)

        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._busy = False

        self._grasp_client = self.create_client(
            GetGraspPoint,
            '/vision/get_grasp_point',
            callback_group=self._cb_group,
        )
        self._harvest_client = ActionClient(
            self,
            HarvestStem,
            '/motion/harvest_stem',
            callback_group=self._cb_group,
        )
        self._resume_client = self.create_client(
            Trigger,
            '/nav/resume_patrol',
            callback_group=self._cb_group,
        )

        self._world_pose_sub = self.create_subscription(
            PoseStamped,
            '/robot/world_pose',
            self._on_world_pose,
            WORLD_POSE_QOS,
            callback_group=self._cb_group,
        )
        self.get_logger().info('1~10단계 통합 오케스트레이터 시작 (/robot/world_pose 대기)')

    def _on_world_pose(self, msg: PoseStamped) -> None:
        """로봇 정지 좌표 수신 시 별도 워커 스레드에서 6~10단계 수확 시퀀스를 시작한다."""
        with self._lock:
            if self._busy:
                self.get_logger().debug('수확 시퀀스 진행 중이므로 중복 /robot/world_pose 무시')
                return
            self._busy = True

        worker = threading.Thread(
            target=self._run_sequence,
            args=(msg,),
            daemon=True,
        )
        worker.start()

    def _wait_future(self, future, timeout_s: float) -> Optional[object]:
        """비동기 Future 완료를 이벤트로 대기한다."""
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=timeout_s):
            return None
        return future.result()

    def _call_get_grasp_point(self) -> Optional[GetGraspPoint.Response]:
        """7단계 GetGraspPoint 서비스를 호출한다."""
        if not self._grasp_client.wait_for_service(timeout_sec=self._service_timeout_s):
            self.get_logger().error('/vision/get_grasp_point 서비스 응답 없음')
            return None

        req = GetGraspPoint.Request()
        req.scan_trigger = True
        req.min_ripeness = float(self._min_ripeness)
        future = self._grasp_client.call_async(req)
        res = self._wait_future(future, self._service_timeout_s)
        if res is None:
            self.get_logger().error('/vision/get_grasp_point 호출 타임아웃')
        return res

    def _execute_harvest_stem(self, berry_id: str, xyz: np.ndarray, frame_id: str) -> bool:
        """8~10단계 HarvestStem 액션을 실행하고 완료 결과를 반환한다."""
        if not self._harvest_client.wait_for_server(timeout_sec=self._service_timeout_s):
            self.get_logger().error('/motion/harvest_stem 액션 서버 응답 없음')
            return False

        quat_xyzw = build_horizontal_approach_quat(xyz)
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = frame_id or self._base_frame
        pose.pose.position.x = float(xyz[0])
        pose.pose.position.y = float(xyz[1])
        pose.pose.position.z = float(xyz[2])
        pose.pose.orientation.x = float(quat_xyzw[0])
        pose.pose.orientation.y = float(quat_xyzw[1])
        pose.pose.orientation.z = float(quat_xyzw[2])
        pose.pose.orientation.w = float(quat_xyzw[3])

        goal = HarvestStem.Goal()
        goal.berry_id = berry_id
        goal.target_pose_base = pose
        goal.max_reapproach_retries = self._max_reapproach
        goal.max_shake_retries = self._max_shake

        send_future = self._harvest_client.send_goal_async(goal)
        goal_handle = self._wait_future(send_future, self._service_timeout_s)
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f'HarvestStem Goal 거절됨: {berry_id}')
            return False

        res_future = goal_handle.get_result_async()
        wrapped = self._wait_future(res_future, self._action_timeout_s)
        if wrapped is None:
            self.get_logger().error(f'HarvestStem 결과 타임아웃: {berry_id}')
            return False

        action_res = wrapped.result
        self.get_logger().info(
            f'수확 완료 [{berry_id}]: success={action_res.success}, '
            f'reason={action_res.fail_reason}, elapsed={action_res.elapsed_sec:.2f}s'
        )
        return bool(action_res.success)

    def _call_resume_patrol(self) -> None:
        """2-A: 절단 완료 후 /nav/resume_patrol 서비스를 호출해 주행을 재개한다."""
        if not self._resume_client.wait_for_service(timeout_sec=self._service_timeout_s):
            self.get_logger().error('/nav/resume_patrol 서비스 응답 없음')
            return
        future = self._resume_client.call_async(Trigger.Request())
        res = self._wait_future(future, self._service_timeout_s)
        if res is None:
            self.get_logger().error('/nav/resume_patrol 호출 타임아웃')
            return
        self.get_logger().info(f'/nav/resume_patrol 응답: success={res.success} ({res.message})')

    def _run_sequence(self, world_pose: PoseStamped) -> None:
        """1-B(다중 딸기 순차 수확) 및 2-A(완료 후 주행 재개) 전체 흐름을 실행한다."""
        try:
            self.get_logger().info(
                f'/robot/world_pose 수신 (x={world_pose.pose.position.x:.3f}, '
                f'y={world_pose.pose.position.y:.3f}) -> 7단계 정밀 탐지 요청'
            )
            grasp_res = self._call_get_grasp_point()
            if grasp_res is not None and grasp_res.success and grasp_res.grasp_points:
                total = len(grasp_res.grasp_points)
                self.get_logger().info(f'탐지된 수확 대상 {total}개 -> 순차 수확 시작 (1-B)')
                for idx, pt_stamped in enumerate(grasp_res.grasp_points):
                    berry_id = (
                        grasp_res.berry_ids[idx]
                        if idx < len(grasp_res.berry_ids)
                        else f'berry_{idx}'
                    )
                    xyz = np.array(
                        [pt_stamped.point.x, pt_stamped.point.y, pt_stamped.point.z],
                        dtype=float,
                    )
                    frame_id = pt_stamped.header.frame_id or self._base_frame
                    self._execute_harvest_stem(berry_id, xyz, frame_id)
            else:
                msg = grasp_res.message if grasp_res is not None else 'NO_RESPONSE'
                self.get_logger().warn(f'정밀 파지점 없음 ({msg}) -> 주행 재개 진행')

            self._call_resume_patrol()
        finally:
            with self._lock:
                self._busy = False


def main(args=None) -> None:
    """통합 오케스트레이터 노드를 실행한다."""
    rclpy.init(args=args)
    node = HarvestCoordinatorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
