"""적재 로봇 2대(front: 전방 +X / back: 후방 -X) Y-스테이션 상자 교환 미션 오케스트레이터 노드.

인터페이스:
  - 제공 서비스:
      * /transport/dispatch_front  (std_srvs/Trigger) : front 로더 비동기(백그라운드) 교환 출차
      * /transport/dispatch_back   (std_srvs/Trigger) : back 로더 비동기(백그라운드) 교환 출차
      * /transport/exchange_crate  (std_srvs/Trigger) : 양쪽 모두 교환 중/가득 참일 때 어느 한 대가
                                                        복귀(DONE)할 때까지 블로킹 대기
  - Isaac Sim 브리지:
      * 발행 /sim/exchange_cmd    (std_msgs/String: 'START_EXCHANGE:front' | 'START_EXCHANGE:back')
      * 구독 /sim/exchange_status (std_msgs/String: '<front|back>:<IDLE|DEPARTING|EXCHANGING|RETURNING|DONE|FAILED>')
  - 완료 시 자동 호출: /farm/reset_front 또는 /farm/reset_back
"""

from __future__ import annotations

import threading
import time
from typing import Dict

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from integration_v4.sim_state import node_clock


class TransportExchangeNode(Node):
    """전방(front)/후방(back) 적재 로봇의 Y-스테이션 교환을 비동기·동기 ROS 2 서비스로 관리한다."""

    def __init__(self, **kwargs) -> None:
        super().__init__('transport_exchange_node', **kwargs)
        self.declare_parameter('exchange_timeout_s', 240.0)
        self._timeout_s = float(self.get_parameter('exchange_timeout_s').value)

        self._cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._status: Dict[str, str] = {'front': 'IDLE', 'back': 'IDLE'}
        self._any_done_evt = threading.Event()
        self._last_done_loader = ''

        self._cmd_pub = self.create_publisher(String, '/sim/exchange_cmd', 10)
        self._front_status_pub = self.create_publisher(String, '/loader/front/status', 10)
        self._back_status_pub = self.create_publisher(String, '/loader/back/status', 10)
        self._reset_clients = {
            'front': self.create_client(Trigger, '/farm/reset_front', callback_group=self._cb),
            'back': self.create_client(Trigger, '/farm/reset_back', callback_group=self._cb),
        }
        self.create_subscription(
            String, '/sim/exchange_status', self._on_status, 10, callback_group=self._cb
        )
        self.create_service(
            Trigger, '/transport/dispatch_front',
            lambda req, res: self._on_dispatch('front', res), callback_group=self._cb,
        )
        self.create_service(
            Trigger, '/transport/dispatch_back',
            lambda req, res: self._on_dispatch('back', res), callback_group=self._cb,
        )
        self.create_service(
            Trigger, '/transport/exchange_crate', self._on_wait_any_exchange, callback_group=self._cb
        )
        self.get_logger().info(
            'transport_exchange_node 시작 (/transport/dispatch_front, /transport/dispatch_back, /transport/exchange_crate)'
        )

    def _on_status(self, msg: String) -> None:
        raw = msg.data.strip()
        if ':' in raw:
            lid, st = raw.split(':', 1)
            lid = lid.strip().lower()
            st = st.strip().upper()
        else:
            lid, st = 'front', raw.upper()
        if lid not in ('front', 'back'):
            return
        with self._lock:
            prev = self._status[lid]
            self._status[lid] = st
        if st != prev:
            self.get_logger().info(f'[TransportExchange][{lid}] 상태: {prev} -> {st}')
        pub = self._front_status_pub if lid == 'front' else self._back_status_pub
        pub.publish(String(data=st))
        if st == 'DONE':
            threading.Thread(target=self._call_reset_crate, args=(lid,), daemon=True).start()
            with self._lock:
                self._last_done_loader = lid
            self._any_done_evt.set()
        elif st == 'FAILED':
            self._any_done_evt.set()

    def _call_reset_crate(self, loader_id: str) -> None:
        cli = self._reset_clients[loader_id]
        if not cli.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn(f'/farm/reset_{loader_id} 서비스 없음')
            return
        fut = cli.call_async(Trigger.Request())
        now = node_clock(self)
        deadline = now() + 3.0
        while rclpy.ok() and not fut.done() and now() < deadline:
            time.sleep(0.02)

    def _on_dispatch(self, loader_id: str, res: Trigger.Response) -> Trigger.Response:
        with self._lock:
            cur = self._status[loader_id]
            if cur in ('STARTING', 'DEPARTING', 'DOCKING', 'EXCHANGING', 'RETURNING'):
                res.success = True
                res.message = f'ALREADY_DISPATCHED:{loader_id} ({cur})'
                return res
            self._status[loader_id] = 'STARTING'
        self._cmd_pub.publish(String(data=f'START_EXCHANGE:{loader_id}'))
        self.get_logger().info(
            f'[TransportExchange][{loader_id}] 백그라운드 상자 교환 출차 명령 발행 (START_EXCHANGE:{loader_id})'
        )
        res.success = True
        res.message = f'DISPATCHED:{loader_id}'
        return res

    def _on_wait_any_exchange(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._any_done_evt.clear()
        with self._lock:
            active = [
                lid for lid, st in self._status.items()
                if st in ('STARTING', 'DEPARTING', 'DOCKING', 'EXCHANGING', 'RETURNING')
            ]
        if not active:
            with self._lock:
                self._status['front'] = 'STARTING'
            self._cmd_pub.publish(String(data='START_EXCHANGE:front'))
            active = ['front']
            self.get_logger().info(
                '[TransportExchange] 활성 교환 없음 -> front 로더 교환 출차 및 복귀 대기'
            )
        else:
            self.get_logger().info(
                f'[TransportExchange] 진행 중인 로더 교환 완료 대기 중: {active}'
            )

        finished = self._any_done_evt.wait(timeout=self._timeout_s)
        with self._lock:
            done_lid = self._last_done_loader
            st_snap = dict(self._status)

        if not finished:
            res.success = False
            res.message = f'EXCHANGE_TIMEOUT ({self._timeout_s:.0f}s, status={st_snap})'
            self.get_logger().error(f'[TransportExchange] {res.message}')
            return res

        if done_lid and st_snap.get(done_lid) == 'DONE':
            res.success = True
            res.message = f'EXCHANGE_DONE:{done_lid}'
            self.get_logger().info(f'[TransportExchange][{done_lid}] 복귀 완료 -> 수확 재개 가능')
            return res

        res.success = False
        res.message = f'EXCHANGE_FAILED ({st_snap})'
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
