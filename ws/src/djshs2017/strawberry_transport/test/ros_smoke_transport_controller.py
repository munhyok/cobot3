#!/usr/bin/env python3
"""transport_controller ROS 단독 시험 (Isaac 없이). pytest가 모으지 않도록 이름이 test_로 시작하지 않는다.

한 프로세스에 주행 노드 + 가짜 로봇 2대 (cmd_vel 을 받아 자세를 적분해 odom 으로 돌려준다) + 가짜 수확 로봇 좌표를 띄우고
/<r>/exchange_crate 액션으로 통로 → 교환대 → 가짜 상자 교환 → 통로 복귀를 실제 시간으로 돌린다 (왕복 약 2분, 전체 약 3분).

필요: ROS 2 Jazzy, strawberry_crate_msgs 빌드 후 source
    source /opt/ros/jazzy/setup.bash && source <ws>/install/setup.bash
    python3 test/ros_smoke_transport_controller.py
"""

from __future__ import annotations

import math
import sys
import threading
import time
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, PKG_ROOT / "test"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from action_msgs.msg import GoalStatus  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import Empty  # noqa: E402

from strawberry_crate_msgs.action import ExchangeCrate  # noqa: E402
from strawberry_crate_msgs.msg import DockingStatus, ExchangeResult, RobotStatus  # noqa: E402
from strawberry_transport.core.path_follower import DiffDriveModel  # noqa: E402
from strawberry_transport.nodes.transport_controller import TransportControllerNode  # noqa: E402

A, B = "robot_a", "robot_b"
STARTS = {A: (0.9, -0.06, 0.0), B: (0.9, -1.56, 0.0)}  # A 는 통로2, B 는 통로1
HARVEST = (0.0, -0.06)  # 통로2 에서 A 의 0.9 m 뒤
RATE = 60.0


class FakeRobots(Node):
    """cmd_vel → 차동구동 모델 → odom. 명령이 0.5 s 끊기면 선다 (실제 구동부의 감시와 같게)."""

    def __init__(self) -> None:
        super().__init__("smoke_fake_robots")
        self.model = {r: DiffDriveModel(p) for r, p in STARTS.items()}
        self.cmd = {r: (0.0, 0.0, -math.inf) for r in STARTS}
        self.cmd_log = {r: [] for r in STARTS}  # (시각, v, w)
        self.odom_on = {A: True, B: True}
        self.pub = {r: self.create_publisher(Odometry, f"/{r}/odom", 10) for r in STARTS}
        self.harvest_pub = self.create_publisher(Odometry, "/harvest/odom", 10)
        for r in STARTS:
            self.create_subscription(Twist, f"/{r}/cmd_vel", lambda m, k=r: self._on_cmd(k, m), 10)
        self._last = time.monotonic()
        self.create_timer(1.0 / RATE, self._tick)

    def _on_cmd(self, r: str, m: Twist) -> None:
        now = time.monotonic()
        self.cmd[r] = (m.linear.x, m.angular.z, now)
        self.cmd_log[r].append((now, m.linear.x, m.angular.z))

    def _odom(self, x, y, yaw, v=0.0, w=0.0) -> Odometry:
        m = Odometry()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), "map"
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.twist.twist.linear.x, m.twist.twist.angular.z = float(v), float(w)
        return m

    def _tick(self) -> None:
        now = time.monotonic()
        dt, self._last = min(now - self._last, 0.1), now
        for r, md in self.model.items():
            v, w, t = self.cmd[r]
            if now - t > 0.5:
                v = w = 0.0
            md.step(v, w, dt)
            if self.odom_on[r]:
                self.pub[r].publish(self._odom(*md.pose, md.v, md.w))
        self.harvest_pub.publish(self._odom(HARVEST[0], HARVEST[1], 0.0))


class Client(Node):
    def __init__(self) -> None:
        super().__init__("smoke_transport_client")
        self.act = {r: ActionClient(self, ExchangeCrate, f"/{r}/exchange_crate") for r in STARTS}
        self.dock: dict = {r: [] for r in STARTS}
        self.status: dict = {r: [] for r in STARTS}
        self.events: dict = {r: [] for r in STARTS}  # (시각, "moved" | "exchanged")
        self.results: list[ExchangeResult] = []
        for r in STARTS:
            self.create_subscription(DockingStatus, f"/{r}/docking_status", self.dock[r].append, 10)
            self.create_subscription(RobotStatus, f"/{r}/status", self.status[r].append, 10)
            for name in ("moved", "exchanged"):
                topic = f"/{r}/mir_moved" if name == "moved" else f"/{r}/crate_exchanged"
                self.create_subscription(Empty, topic, lambda _m, k=r, n=name: self.events[k].append((time.monotonic(), n)), 10)
        self.create_subscription(ExchangeResult, "/farm/exchange_result", self.results.append, 10)

    @staticmethod
    def wait(future, what: str, timeout: float = 30.0):
        t0 = time.monotonic()
        while not future.done():
            if time.monotonic() - t0 > timeout:
                raise TimeoutError(what)
            time.sleep(0.01)
        return future.result()

    def send(self, robot: str, mission_id: str, crate_id: str = "crate-001", robot_id: str | None = None):
        """Goal 을 보낸다 → (goal handle, 피드백 목록). 거절이면 handle.accepted = False."""
        goal = ExchangeCrate.Goal(session_id="s1", mission_id=mission_id, robot_id=robot if robot_id is None else robot_id,
                                  crate_id=crate_id, station_id="y_station", formation_position="FRONT")
        fbs: list = []
        handle = self.wait(self.act[robot].send_goal_async(goal, feedback_callback=lambda m: fbs.append(m.feedback)),
                           f"{mission_id} 수락")
        return handle, fbs

    def result(self, handle, what: str, timeout: float = 300.0):
        res = self.wait(handle.get_result_async(), what, timeout)
        return res.status, res.result.result


def wait_until(cond, timeout: float) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.02)
    return False


def main() -> int:
    rclpy.init()
    tc = TransportControllerNode(parameter_overrides=[Parameter("fake_exchange_sec", value=2.0)])
    robots = FakeRobots()
    client = Client()
    nodes = (tc, robots, client)
    ex = MultiThreadedExecutor(num_threads=8)
    for n in nodes:
        ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    results = []

    def check(name, ok, detail=""):
        results.append(bool(ok))
        print(f"{'PASS' if ok else 'FAIL'} {name} {detail}", flush=True)

    def pose(r):
        return robots.model[r].pose.copy()

    def offset(r):
        return float(np.hypot(*(pose(r)[:2] - STARTS[r][:2])))

    try:
        assert all(a.wait_for_server(timeout_sec=10.0) for a in client.act.values())

        # ---- odom 이 없는 로봇
        robots.odom_on[B] = False
        time.sleep(0.6)
        h, _ = client.send(B, "m-noodom")
        status, res = client.result(h, "odom 없음 결과", 10.0)
        check("odom 없음 → 출발하지 않고 TF_INVALID", status == GoalStatus.STATUS_ABORTED and res.error_code == "TF_INVALID"
              and res.status == "FAILED" and not robots.cmd_log[B], f"{res.status} {res.error_code}")
        st = client.status[B][-1]
        check("odom 없는 로봇 상태: healthy = false", not st.healthy and st.state == "IDLE" and st.robot_type == "LOADER", st.state)
        robots.odom_on[B] = True

        # ---- 잘못된 robot_id
        h, _ = client.send(A, "m-wrong", robot_id="robot_z")
        check("Goal 의 robot_id 가 다르면 거절", not h.accepted)

        # ---- A 왕복 (그동안 B 는 출발했다가 취소)
        t_start = time.monotonic()
        ha, fb_a = client.send(A, "m-a1", crate_id="crate-A")
        check("교환 명령 수락", ha.accepted)
        h2, _ = client.send(A, "m-a-dup")
        check("진행 중 두 번째 명령 거절", not h2.accepted)

        hb, fb_b = client.send(B, "m-b1", crate_id="crate-B")
        moved = wait_until(lambda: offset(B) > 0.5, 30.0)
        wait_until(lambda: False, 1.0)
        hb.cancel_goal_async()
        status_b, res_b = client.result(hb, "B 취소 결과", 20.0)
        time.sleep(1.5)
        vb = abs(robots.model[B].v)
        last_cmd_b = robots.cmd_log[B][-1]
        check("B: 주행 중 취소 → CANCELED 로 끝나고 멈춤", moved and status_b == GoalStatus.STATUS_CANCELED and res_b.status == "CANCELED"
              and res_b.error_code == "CANCELED" and not res_b.success and vb < 1e-3 and last_cmd_b[1:] == (0.0, 0.0),
              f"{res_b.status}, 단계 {res_b.final_transfer_phase}, {res_b.travel_distance_m:.2f} m 감, 속도 {vb:.4f} m/s")
        held_b = tc._traffic.held_by(B)
        check("B: 취소 뒤 예약은 선 자리만", 0 < len(held_b) <= 2 and not held_b & {"S", "D", "dock", "link"}, f"{sorted(held_b)}")
        p_b = pose(B)
        time.sleep(1.0)
        check("B: 취소 뒤 제자리", float(np.hypot(*(pose(B)[:2] - p_b[:2]))) < 1e-3)

        docked_seen = wait_until(lambda: client.dock[A] and client.dock[A][-1].docked, 120.0)
        d = client.dock[A][-1]
        dock_xy = (-4.8, 1.8955)
        check("A: 도킹 완료 (docked, 오차 ±3 mm · ±0.5°)", docked_seen and d.measurement_valid and abs(d.error_x_m) <= 0.003
              and abs(d.error_y_m) <= 0.003 and abs(d.error_yaw_rad) <= math.radians(0.5) and d.retreat_path_reserved
              and float(np.hypot(pose(A)[0] - dock_xy[0], pose(A)[1] - dock_xy[1])) < 0.005,
              f"x {1e3 * d.error_x_m:+.2f} mm y {1e3 * d.error_y_m:+.2f} mm yaw {math.degrees(d.error_yaw_rad):+.3f}°,"
              f" {time.monotonic() - t_start:.0f} s")
        status_a, res_a = client.result(ha, "A 왕복 결과", 200.0)
        time.sleep(0.5)
        states = list(dict.fromkeys(f.current_state.split("/")[0] for f in fb_a))
        check("A: 왕복 성공", status_a == GoalStatus.STATUS_SUCCEEDED and res_a.success and res_a.status == "DONE"
              and res_a.error_code == "" and res_a.final_transfer_phase == "DONE",
              f"{res_a.status} {res_a.error_code}, {res_a.duration_sec:.1f} s, {res_a.travel_distance_m:.1f} m")
        check("A: 피드백 단계 순서", states == ["TRANSPORT", "DOCKING", "EXCHANGE", "RETURN"], f"{states}")
        ratios = [f.progress_ratio for f in fb_a]
        check("A: 진행률이 줄지 않고 1 미만", all(b >= a - 1e-6 for a, b in zip(ratios, ratios[1:])) and 0.6 < ratios[-1] < 1.0,
              f"{ratios[0]:.2f} → {ratios[-1]:.2f}")
        check("A: 출발한 자리로 복귀 (3 cm · 2° 안)", offset(A) < 0.03 and abs(pose(A)[2] - STARTS[A][2]) < math.radians(2.0),
              f"자리 오차 {1e3 * offset(A):.1f} mm, 방향 {math.degrees(pose(A)[2]):+.2f}°")
        ev = [n for _, n in client.events[A]]
        check("A: mir_moved 1번, crate_exchanged 1번 (이 순서)", ev == ["moved", "exchanged"], f"{ev}")
        check("A: 결과 내용 (새 상자, 도킹 오차, 로봇 상태)", res_a.crate_id == "crate-A" and res_a.new_crate_id == "robot_a-crate-001"
              and res_a.docking_measurement_valid and res_a.robot_snapshot_valid and res_a.robot_after.state == "DONE"
              and res_a.robot_after.active_crate_id == "robot_a-crate-001" and res_a.robot_after.stopped
              and res_a.mission_id == "m-a1", f"새 상자 {res_a.new_crate_id}, 상태 {res_a.robot_after.state}")
        topic = [m for m in client.results if m.mission_id == "m-a1"]
        check("A: /farm/exchange_result 가 액션 결과와 같다", len(topic) == 1 and topic[0].success and topic[0].new_crate_id == res_a.new_crate_id
              and abs(topic[0].duration_sec - res_a.duration_sec) < 1e-6, f"{len(topic)}개")
        d = client.dock[A][-1]
        check("A: 돌아온 뒤 docked = false, 교환대 쪽 예약 없음", not d.docked and not d.retreat_path_reserved
              and not tc._traffic.held_by(A) & {"S", "D", "dock", "link"}, f"예약 {sorted(tc._traffic.held_by(A))}")
        versions = [m.state_version for m in client.status[A]]
        check("A: 상태 번호가 줄지 않고 늘었다", all(b >= a for a, b in zip(versions, versions[1:])) and versions[-1] > versions[0],
              f"{versions[0]} → {versions[-1]}")

        # ---- 주행 중 odom 끊김
        n_ev = len(client.events[A])
        ha, _ = client.send(A, "m-a2", crate_id="robot_a-crate-001")
        wait_until(lambda: abs(robots.model[A].v) > 0.1, 30.0)
        time.sleep(2.0)
        robots.odom_on[A] = False
        t_off = time.monotonic()
        status, res = client.result(ha, "odom 끊김 결과", 20.0)
        took = time.monotonic() - t_off
        time.sleep(1.0)
        after = [c for c in robots.cmd_log[A] if c[0] > t_off + 0.45]
        check("주행 중 odom 끊김 → TF_INVALID 로 실패", status == GoalStatus.STATUS_ABORTED and res.error_code == "TF_INVALID"
              and res.final_transfer_phase == "TRANSPORT" and not res.robot_snapshot_valid and took < 2.0,
              f"{res.status} {res.error_code}, 끊긴 뒤 {took:.2f} s")
        check("odom 이 끊긴 동안 속도 명령은 0", after and all(c[1:] == (0.0, 0.0) for c in after) and abs(robots.model[A].v) < 1e-3,
              f"명령 {len(after)}개, 로봇 속도 {abs(robots.model[A].v):.4f} m/s")
        check("실패한 임무는 crate_exchanged 를 내지 않는다", [n for _, n in client.events[A][n_ev:]] == ["moved"])
    except Exception as e:  # noqa: BLE001
        import traceback
        traceback.print_exc()
        check("예외 없이 끝남", False, repr(e))
    finally:
        ex.shutdown()
        for n in nodes:
            n.destroy_node()
        rclpy.shutdown()
    failed = results.count(False)
    print(f"\n{len(results) - failed}/{len(results)} 통과")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
