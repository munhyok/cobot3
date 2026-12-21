"""ROS 평가 노드: Isaac 측정기의 /eval/fruit_states 를 받아 지표를 계산한다.

- 받을 때마다 /eval/summary (std_msgs/String JSON, latched) 발행 + 바뀌면 콘솔 한 줄 요약
- /sim/state 가 stopped 로 바뀌거나 노드가 끝날 때 마지막 상태를 out_dir 에 저장
  (harvest_eval_ros_<시각>.json / .csv)

실행:
  source /opt/ros/jazzy/setup.bash
  python3 ~/Desktop/cobot3/ros_ws/src/Hoteasik/harvest_eval/harvest_eval_node.py \
      2>&1 | tee ~/Desktop/cobot3/logs/harvest_eval.log
파라미터: damage_config (기본 config/damage.yaml), out_dir (기본 ~/Desktop/cobot3/logs)
"""
from __future__ import annotations

import json
import sys
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from damage_model import load_config  # noqa: E402
from metrics import summarize, summary_line, write_fruit_csv, write_summary_json  # noqa: E402

REPO = HERE.parents[3]


def parse_fruit_states(text: str):
    """'/eval/fruit_states' JSON -> (sim_time, zones, fruits). 형식이 틀리면 ValueError."""
    try:
        data = json.loads(text)
        return float(data['sim_time']), list(data['zones']), list(data['fruits'])
    except (json.JSONDecodeError, KeyError, TypeError) as exc:
        raise ValueError(f'fruit_states 형식 오류: {exc}') from exc


def main(args=None) -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class HarvestEvalNode(Node):
        def __init__(self) -> None:
            super().__init__('harvest_eval')
            self.declare_parameter('damage_config', str(HERE / 'config' / 'damage.yaml'))
            self.declare_parameter('out_dir', str(REPO / 'logs'))
            self.cfg = load_config(self.get_parameter('damage_config').value)
            self.out_dir = Path(self.get_parameter('out_dir').value)
            self.last = None          # (sim_time, zones, fruits)
            self.last_line = ''
            self.sim_state = None
            self.pub = self.create_publisher(String, '/eval/summary', latched)
            self.create_subscription(String, '/eval/fruit_states', self.on_states, latched)
            self.create_subscription(String, '/sim/state', self.on_sim_state, latched)
            self.get_logger().info('harvest_eval 시작: /eval/fruit_states 대기')

        def on_states(self, msg: String) -> None:
            try:
                self.last = parse_fruit_states(msg.data)
            except ValueError as exc:
                self.get_logger().warning(str(exc))
                return
            s = summarize(self.last[2], self.cfg)
            self.pub.publish(String(data=json.dumps({'sim_time': self.last[0], 'zones': self.last[1], 'summary': s},
                                                    ensure_ascii=False)))
            line = summary_line(s)
            if line != self.last_line:
                self.get_logger().info(line)
                self.last_line = line

        def on_sim_state(self, msg: String) -> None:
            if msg.data == 'stopped' and self.sim_state not in (None, 'stopped'):
                self.save('Stop')
            self.sim_state = msg.data

        def save(self, reason: str) -> None:
            if self.last is None:
                self.get_logger().info(f'{reason}: 받은 열매 상태 없음 — 저장 안 함')
                return
            sim_time, zones, fruits = self.last
            stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            self.out_dir.mkdir(parents=True, exist_ok=True)
            base = self.out_dir / f'harvest_eval_ros_{stamp}'
            write_fruit_csv(f'{base}.csv', fruits)
            write_summary_json(f'{base}.json', summarize(fruits, self.cfg),
                               {'zones': zones, 'reason': reason, 'sim_time': sim_time, 'saved_at': stamp})
            self.get_logger().info(f'{reason}: 저장 {base}.json / .csv')

    rclpy.init(args=args)
    node = HarvestEvalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save('종료')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
