"""적재 로봇(robot_a) Y-스테이션 상자 교환 미션 오케스트레이터 노드 (12단계).

인터페이스:
  - 제공 서비스: /transport/exchange_crate (std_srvs/Trigger)
  - Isaac Sim 브리지:
      * 발행 /sim/exchange_cmd    (std_msgs/String: 'START_EXCHANGE')
      * 구독 /sim/exchange_status (std_msgs/String: 'IDLE'|'DEPARTING'|'DOCKING'|'EXCHANGING'|'RETURNING'|'DONE'|'FAILED')
  - 완료 시 자동 호출: /farm/reset_crate (상자 상태 EMPTY 초기화)
"""

from __future__ import annotations

import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class TransportExchangeNode(Node):
    """적재 로봇의 Y-스테이션 이동·도킹·상자 교환·복귀를 ROS 2 서비스로 래핑한다."""

    def __init__(self, **kwargs) -> None:
        super().__init__('transport_exchange_node', **kwargs)
        self.declare_parameter('exchange_timeout_s', 240.0)
        self._timeout_s = float(self.get_parameter('exchange_timeout_s').value)

        self._cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._status = 'IDLE'
        self._done_evt = threading.Event()

        self._cmd_pub = self.create_publisher(String, '/sim/exchange_cmd', 10)
        self._reset_cli = self.create_client(Trigger, '/farm/reset_crate', callback_group=self._cb)
        self.create_subscription(
            String, '/sim/exchange_status', self._on_status, 10, callback_group=self._cb
        )
        self.create_service(
            Trigger, '/transport/exchange_crate', self._on_exchange, callback_group=self._cb
        )
        self.get_logger().info('transport_exchange_node 시작 (service=/transport/exchange_crate)')

    def _on_status(self, msg: String) -> None:
        st = msg.data.strip().upper()
        with self._lock:
            prev = self._status
            self._status = st
        if st != prev:
            self.get_logger().info(f'[TransportExchange] 적재 로봇 상태: {prev} -> {st}')
        if st in ('DONE', 'FAILED'):
            self._done_evt.set()

    def _call_reset_crate(self) -> None:
        if not self._reset_cli.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn('/farm/reset_crate 서비스 없음')
            return
        fut = self._reset_cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 3.0
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)

    def _on_exchange(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._done_evt.clear()
        with self._lock:
            self._status = 'STARTING'
        self.get_logger().info('[TransportExchange] Y-스테이션 상자 교환 미션 시작 (/sim/exchange_cmd=START_EXCHANGE)')
        self._cmd_pub.publish(String(data='START_EXCHANGE'))

        finished = self._done_evt.wait(timeout=self._timeout_s)
        with self._lock:
            final_st = self._status

        if not finished:
            res.success = False
            res.message = f'EXCHANGE_TIMEOUT ({self._timeout_s:.0f}s, last={final_st})'
            self.get_logger().error(f'[TransportExchange] {res.message}')
            return res

        if final_st == 'DONE':
            self._call_reset_crate()
            res.success = True
            res.message = 'EXCHANGE_DONE'
            self.get_logger().info('[TransportExchange] 상자 교환 및 복귀 완료 -> 새 빈 상자 준비됨')
            return res

        res.success = False
        res.message = f'EXCHANGE_FAILED ({final_st})'
        self.get_logger().error(f'[TransportExchange] {res.message}')
        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TransportExchangeNode()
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


if __name__ == '__main__':
    main()
