"""1~10단계 통합 오케스트레이터(1-B 다중 순차 수확 + 2-A 주행 재개) 테스트."""

import threading
import time

from geometry_msgs.msg import PointStamped, PoseStamped
import rclpy
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger
from strawberry_harvest_msgs.action import HarvestStem
from strawberry_integration.harvest_coordinator_node import (
    HarvestCoordinatorNode,
    WORLD_POSE_QOS,
)
from strawberry_msgs.srv import GetGraspPoint


def test_coordinator_multi_berry_harvest_and_resume() -> None:
    """/robot/world_pose 수신 시 다중 딸기 순차 수확(1-B) 후 /nav/resume_patrol(2-A)을 호출한다."""
    rclpy.init()
    coordinator = HarvestCoordinatorNode()
    mock = Node('mock_integration_peers')

    events = {
        'grasp_calls': 0,
        'harvested_ids': [],
        'resume_calls': 0,
    }
    done_event = threading.Event()

    def _on_get_grasp(req: GetGraspPoint.Request, res: GetGraspPoint.Response):
        events['grasp_calls'] += 1
        assert req.scan_trigger is True
        res.success = True
        res.message = 'OK'
        res.berry_ids = ['berry_1', 'berry_2']
        res.ripeness_scores = [0.95, 0.90]
        res.confidences = [0.92, 0.88]
        res.sigma_mm = [1.0, 1.5]
        pts = []
        for idx, y_val in enumerate((0.45, 0.50)):
            p = PointStamped()
            p.header.frame_id = 'm0609_base'
            p.point.x = 0.05 * idx
            p.point.y = y_val
            p.point.z = 0.25
            pts.append(p)
        res.grasp_points = pts
        return res

    def _on_harvest_execute(goal_handle):
        events['harvested_ids'].append(goal_handle.request.berry_id)
        goal_handle.succeed()
        res = HarvestStem.Result()
        res.success = True
        res.fail_reason = ''
        res.elapsed_sec = 0.05
        return res

    def _on_resume(_req: Trigger.Request, res: Trigger.Response):
        events['resume_calls'] += 1
        res.success = True
        res.message = '주행 재개'
        done_event.set()
        return res

    mock.create_service(GetGraspPoint, '/vision/get_grasp_point', _on_get_grasp)
    ActionServer(mock, HarvestStem, '/motion/harvest_stem', _on_harvest_execute)
    mock.create_service(Trigger, '/nav/resume_patrol', _on_resume)
    pose_pub = mock.create_publisher(PoseStamped, '/robot/world_pose', WORLD_POSE_QOS)

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(coordinator)
    executor.add_node(mock)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = 'map'
        pose_msg.pose.position.x = 0.55
        pose_msg.pose.position.y = -2.60
        pose_msg.pose.orientation.w = 1.0
        time.sleep(0.2)
        pose_pub.publish(pose_msg)

        assert done_event.wait(timeout=8.0), '통합 시퀀스가 시간 내에 완료되지 않았습니다.'
        assert events['grasp_calls'] == 1
        assert events['harvested_ids'] == ['berry_1', 'berry_2']
        assert events['resume_calls'] == 1
    finally:
        executor.shutdown()
        coordinator.destroy_node()
        mock.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)
