"""적재 로봇(robot_a) 상자 슬롯 예약·확정·초기화 및 FULL 상태 관리 노드 (11~12단계).

서비스 (추가 메시지 패키지 의존성 없이 std_srvs/Trigger + JSON 응답으로 모든 팀원 PC에서 즉시 빌드):
  - /farm/reserve_next_slot : 다음 빈 슬롯 예약 -> message JSON {slot_index, xyz_base, count, threshold, full}
  - /farm/commit_slot       : 예약된 슬롯 적재 확정
  - /farm/reset_crate       : Y-스테이션 상자 교환 후 빈 상자로 초기화
토픽:
  - /robot_a/crate_status   : std_msgs/String (latched JSON: state=EMPTY|ACTIVE|FULL, count, threshold)
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Dict

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from integration_v2.crate_slot_logic import CrateSlotManager

LATCHED_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class CrateManagerNode(Node):
    """ROS 2 상자 슬롯 관리 노드."""

    def __init__(self, **kwargs) -> None:
        super().__init__('crate_manager_node', **kwargs)
        self.declare_parameter('zones_file', '')
        self.declare_parameter('exchange_threshold', -1)

        zones_file = str(self.get_parameter('zones_file').value)
        loading: Dict[str, object] = {}
        if zones_file and Path(zones_file).is_file():
            raw = yaml.safe_load(Path(zones_file).read_text(encoding='utf-8')) or {}
            loading = raw.get('zone_harvest', {}).get('loading', {}) or {}

        thresh_param = int(self.get_parameter('exchange_threshold').value)
        threshold = thresh_param if thresh_param > 0 else int(loading.get('exchange_threshold', 3))

        self._mgr = CrateSlotManager(
            crate_center_base_m=loading.get('crate_center_base_m', [0.58, 0.0, 0.02]),
            rows=int(loading.get('slot_grid_rows', 3)),
            cols=int(loading.get('slot_grid_cols', 3)),
            spacing_x_m=float(loading.get('slot_spacing_x_m', 0.090)),
            spacing_y_m=float(loading.get('slot_spacing_y_m', 0.075)),
            release_height_m=float(loading.get('release_height_above_floor_m', 0.055)),
            exchange_threshold=threshold,
        )

        self._status_pub = self.create_publisher(String, '/robot_a/crate_status', LATCHED_QOS)
        self.create_service(Trigger, '/farm/reserve_next_slot', self._on_reserve)
        self.create_service(Trigger, '/farm/commit_slot', self._on_commit)
        self.create_service(Trigger, '/farm/reset_crate', self._on_reset)
        self._publish_status()
        self.get_logger().info(
            f'crate_manager_node 시작 (threshold={self._mgr.exchange_threshold}/{self._mgr.capacity})'
        )

    def _publish_status(self) -> None:
        self._status_pub.publish(String(data=json.dumps(self._mgr.status_dict())))

    def _on_reserve(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ok, payload = self._mgr.reserve_next()
        res.success = ok
        res.message = json.dumps(payload)
        self._publish_status()
        return res

    def _on_commit(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ok, payload = self._mgr.commit()
        res.success = ok
        res.message = json.dumps(payload)
        self._publish_status()
        self.get_logger().info(
            f'상자 적재 확정: {self._mgr.count}/{self._mgr.exchange_threshold} ({self._mgr.state})'
        )
        return res

    def _on_reset(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        payload = self._mgr.reset()
        res.success = True
        res.message = json.dumps(payload)
        self._publish_status()
        self.get_logger().info('상자 초기화 완료 (새 빈 상자 장착 -> EMPTY)')
        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CrateManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
