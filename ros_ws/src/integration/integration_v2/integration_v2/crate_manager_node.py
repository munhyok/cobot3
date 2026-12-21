"""적재 로봇 2대(front: 전방 +X / back: 후방 -X) 상자 슬롯 예약·확정·교대 초기화 관리 노드.

서비스 (std_srvs/Trigger + JSON 응답):
  - /farm/reserve_next_slot : 사용 가능한 로더(front 우선 -> back 교대)의 다음 빈 슬롯 예약
                              -> message JSON {loader_id, slot_index, xyz_base, count, threshold, full, loaders}
  - /farm/commit_slot       : 예약된 슬롯 적재 확정 -> {loader_id, committed_slot, loader_just_filled, ...}
  - /farm/reset_front       : front 로더 상자 교환 완료 후 EMPTY 초기화
  - /farm/reset_back        : back 로더 상자 교환 완료 후 EMPTY 초기화
  - /farm/reset_crate       : 양쪽 로더 상자 일괄 초기화 (하위 호환)
토픽:
  - /loader/front/crate_status : std_msgs/String (latched JSON)
  - /loader/back/crate_status  : std_msgs/String (latched JSON)
  - /robot_a/crate_status      : std_msgs/String (latched JSON, front 미러)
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

from integration_v2.crate_slot_logic import DualCrateSlotManager

LATCHED_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class CrateManagerNode(Node):
    """ROS 2 전방(front)/후방(back) 듀얼 적재 로봇 상자 슬롯 관리 노드."""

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
        front_center = loading.get(
            'crate_center_front_base_m', loading.get('crate_center_base_m', [0.94, 0.0, 0.06])
        )
        back_center = loading.get('crate_center_back_base_m', [-0.94, 0.0, 0.06])

        self._mgr = DualCrateSlotManager(
            front_center_base_m=front_center,
            back_center_base_m=back_center,
            rows=int(loading.get('slot_grid_rows', 3)),
            cols=int(loading.get('slot_grid_cols', 3)),
            spacing_x_m=float(loading.get('slot_spacing_x_m', 0.075)),
            spacing_y_m=float(loading.get('slot_spacing_y_m', 0.075)),
            release_height_m=float(loading.get('release_height_above_floor_m', 0.060)),
            exchange_threshold=threshold,
        )

        self._front_pub = self.create_publisher(String, '/loader/front/crate_status', LATCHED_QOS)
        self._back_pub = self.create_publisher(String, '/loader/back/crate_status', LATCHED_QOS)
        self._legacy_pub = self.create_publisher(String, '/robot_a/crate_status', LATCHED_QOS)
        self.create_subscription(String, '/sim/exchange_status', self._on_exchange_status, 10)
        self.create_service(Trigger, '/farm/reserve_next_slot', self._on_reserve)
        self.create_service(Trigger, '/farm/commit_slot', self._on_commit)
        self.create_service(Trigger, '/farm/reset_front', lambda req, res: self._on_reset_loader('front', res))
        self.create_service(Trigger, '/farm/reset_back', lambda req, res: self._on_reset_loader('back', res))
        self.create_service(Trigger, '/farm/reset_crate', self._on_reset_all)
        self._publish_status()
        self.get_logger().info(
            f'crate_manager_node 시작 (듀얼 로더 front/back, threshold={threshold}/'
            f'{self._mgr.managers["front"].capacity})'
        )

    def _publish_status(self) -> None:
        st_front = json.dumps(self._mgr.loader_status('front'))
        st_back = json.dumps(self._mgr.loader_status('back'))
        self._front_pub.publish(String(data=st_front))
        self._back_pub.publish(String(data=st_back))
        self._legacy_pub.publish(String(data=st_front))

    def _on_exchange_status(self, msg: String) -> None:
        raw = msg.data.strip()
        if ':' in raw:
            lid, st = raw.split(':', 1)
            lid = lid.strip().lower()
            st = st.strip().upper()
        else:
            lid, st = 'front', raw.upper()
        if lid not in ('front', 'back'):
            return
        if st in ('DEPARTING', 'DOCKING', 'EXCHANGING', 'RETURNING'):
            self._mgr.mark_exchanging(lid, True)
            self._publish_status()
        elif st == 'DONE':
            self._mgr.reset(lid)
            self._publish_status()
            self.get_logger().info(f'[{lid}] 상자 교환 복귀 확인 -> EMPTY 초기화 완료')
        elif st == 'FAILED':
            self._mgr.mark_exchanging(lid, False)
            self._publish_status()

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
        lid = str(payload.get('loader_id', 'front'))
        m = self._mgr.managers[lid]
        self.get_logger().info(
            f'[{lid}] 상자 적재 확정: {m.count}/{m.exchange_threshold} ({m.state}) '
            f'-> 다음 활성 로더={payload.get("next_active_loader")}'
        )
        return res

    def _on_reset_loader(self, loader_id: str, res: Trigger.Response) -> Trigger.Response:
        payload = self._mgr.reset(loader_id)
        res.success = True
        res.message = json.dumps(payload)
        self._publish_status()
        self.get_logger().info(f'[{loader_id}] 상자 초기화 완료 (새 빈 상자 장착 -> EMPTY)')
        return res

    def _on_reset_all(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        payload = self._mgr.reset(None)
        res.success = True
        res.message = json.dumps(payload)
        self._publish_status()
        self.get_logger().info('[front/back] 전체 상자 초기화 완료 -> EMPTY')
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
