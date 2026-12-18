"""운반 · 도킹 · 복귀 노드 (v3 4.4, 12단계). 적재 로봇이 찬 상자를 교환대에 가져가 빈 상자를 받아 돌아온다.

판단은 core.exchange_mission.ExchangeMission 이 하고, 이 노드는 ROS 연결만 한다 (transport_bridge.py 의 ROS 없는 부분 사용).
⚠ 노드 하나가 robots 파라미터의 로봇을 모두 맡는다: 통행 예약 장부(TrafficManager)가 이 노드 안에 하나 있어서다.
   장부가 /farm/reserve_path 서비스로 나가면 로봇마다 노드를 나눌 수 있다.

액션 서버 (r = robots 의 로봇마다)
    /<r>/exchange_crate     strawberry_crate_msgs/action/ExchangeCrate   로봇당 한 번에 하나. 진행 중이면 거절
구독
    /<r>/odom               nav_msgs/Odometry   자세 (map 기준이라고 본다 ⚠) 와 속도. odom_max_age_sec 넘게 안 오면 없는 것으로 봄
    /harvest/odom           nav_msgs/Odometry   수확 로봇 좌표. 길을 막는지와 돌아올 자리(그 옆)에 쓴다. 안 오면 출발한 자리로 돌아온다
발행
    /<r>/cmd_vel            geometry_msgs/Twist                     임무 중에만 (끝나면 0 을 1 s 동안 더 낸다)
    /<r>/docking_status     strawberry_crate_msgs/msg/DockingStatus status_rate
    /<r>/status             strawberry_crate_msgs/msg/RobotStatus   status_rate
    /<r>/mir_moved          std_msgs/Empty   임무를 시작할 때 (저장된 높이맵 무효화. 임시)
    /<r>/crate_exchanged    std_msgs/Empty   새 상자를 받았을 때 (장부 · 높이맵 초기화. 임시)
    /farm/exchange_result   strawberry_crate_msgs/msg/ExchangeResult 액션 결과와 같은 내용

상자 교환: exchange 파라미터. 지금은 fake (fake_exchange_sec 만 기다리고 새 상자 id 를 만든다) 뿐이다.
    ⚠ 컨베이어 노드 (/<r>/control_conveyor) 가 생기면 같은 자리에 넣는다. 교환대 예약 · 재고 조회 · 주행 잠금도 아직 없다.
취소: 세우고 예약을 지금 선 자리만 남긴다 (status = CANCELED). 상자 교환 중이면 교환을 끝낸 뒤 도킹한 채로 끝낸다.
시각: 노드 시계를 쓴다. Isaac 과 같이 돌릴 때는 use_sim_time:=true 로 준다 (제한 시간이 시뮬레이션 시간으로 흐른다).

실행 예:
    ros2 run strawberry_transport transport_controller
    ros2 action send_goal /robot_a/exchange_crate strawberry_crate_msgs/action/ExchangeCrate "{robot_id: robot_a, crate_id: crate-1}"
"""

from __future__ import annotations

import math
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty
from strawberry_crate_msgs.action import ExchangeCrate
from strawberry_crate_msgs.msg import DockingStatus, ExchangeResult, RobotStatus

from ..core import docking as dk
from ..core.exchange_mission import TF_INVALID, ExchangeMission, FakeExchange, MissionConfig, Phase
from ..core.road_graph import RoadGraph
from ..core.traffic import TrafficManager
from ..transport_bridge import GOAL_REJECTED, CrateIds, OdomHolder, result_fields, state_text, yaw_of

_ROADS = "roads_1m_test_v2.yaml"


def _default_roads() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return str(Path(get_package_share_directory("strawberry_transport")) / "config" / _ROADS)
    except Exception:  # noqa: BLE001  (소스 폴더에서 바로 실행)
        return str(Path(__file__).resolve().parents[2] / "config" / _ROADS)


class _Robot:
    """로봇 한 대의 연결과 임무."""

    def __init__(self, robot_id: str, max_age: float):
        self.id = robot_id
        self.odom = OdomHolder(max_age)
        self.mission: ExchangeMission | None = None
        self.busy = False  # 액션이 진행 중이다 (임무를 만들기 전부터 결과를 보낼 때까지)
        self.exchanged_sent = False
        self.zero_until = -math.inf
        self.state = "IDLE"
        self.version = 0
        self.crate_id = ""
        self.formation = ""


class TransportControllerNode(Node):
    def __init__(self, **kwargs):
        super().__init__("transport_controller", **kwargs)
        p = self.declare_parameter
        self._robot_ids = list(p("robots", ["robot_a", "robot_b"]).value)
        roads = p("roads", "").value or _default_roads()
        self._rate = float(p("control_rate", 30.0).value)
        self._status_rate = float(p("status_rate", 10.0).value)
        max_age = float(p("odom_max_age_sec", 0.3).value)
        self._harvest_age = float(p("harvest_max_age_sec", 1.0).value)
        self._exchange_kind = str(p("exchange", "fake").value)
        self._fake_sec = float(p("fake_exchange_sec", 3.0).value)
        self._station_id = str(p("station_id", "y_station").value)
        self._frame = str(p("map_frame", "map").value)
        self._mcfg = MissionConfig(approach_node=str(p("approach_node", "S").value), dock_node=str(p("dock_node", "D").value),
                                   pose_timeout_s=float(p("pose_timeout_sec", 0.5).value))
        harvest_topic = str(p("harvest_odom_topic", "/harvest/odom").value)
        if self._exchange_kind != "fake":
            raise ValueError(f"exchange 는 지금 fake 뿐이다 (받은 값: {self._exchange_kind})")
        if self._rate <= 0 or self._status_rate <= 0:
            raise ValueError("control_rate, status_rate 는 0 보다 커야 한다")

        self._graph = RoadGraph.load(roads)
        self._traffic = TrafficManager.for_graph(self._graph)
        d, s = self._graph.nodes[self._mcfg.dock_node], self._graph.nodes[self._mcfg.approach_node]
        self._dock_pos, self._dock_yaw_deg = dk.dock_frame(d.xy, s.xy, self._mcfg.deck_offset)
        self._retreat = float(math.hypot(s.x - d.x, s.y - d.y))
        self._dock_segs = {self._mcfg.approach_node, self._mcfg.dock_node}
        self._radius = self._graph.footprint.turn_radius
        self._ids = CrateIds()
        self._lock = threading.Lock()  # 임무 · 장부는 이 잠금을 쥐고만 만진다
        self._harvest = OdomHolder(self._harvest_age)
        self._last_tick = None

        self._robots = {r: _Robot(r, max_age) for r in self._robot_ids}
        self._pub = {}
        self._servers = []
        act = ReentrantCallbackGroup()
        io = MutuallyExclusiveCallbackGroup()
        for r in self._robot_ids:
            self._pub[r] = {
                "cmd": self.create_publisher(Twist, f"/{r}/cmd_vel", 10),
                "dock": self.create_publisher(DockingStatus, f"/{r}/docking_status", 10),
                "status": self.create_publisher(RobotStatus, f"/{r}/status", 10),
                "moved": self.create_publisher(Empty, f"/{r}/mir_moved", 10),
                "exchanged": self.create_publisher(Empty, f"/{r}/crate_exchanged", 10),
            }
            self.create_subscription(Odometry, f"/{r}/odom", lambda m, k=r: self._on_odom(self._robots[k].odom, m),
                                     qos_profile_sensor_data, callback_group=io)
            self._servers.append(ActionServer(
                self, ExchangeCrate, f"/{r}/exchange_crate", execute_callback=lambda gh, k=r: self._execute(k, gh),
                goal_callback=lambda g, k=r: self._on_goal(k, g), cancel_callback=lambda _gh: CancelResponse.ACCEPT,
                callback_group=act))
        self.create_subscription(Odometry, harvest_topic, lambda m: self._on_odom(self._harvest, m), qos_profile_sensor_data,
                                 callback_group=io)
        self._result_pub = self.create_publisher(ExchangeResult, "/farm/exchange_result", 10)
        self.create_timer(1.0 / self._rate, self._tick, callback_group=io)
        self.create_timer(1.0 / self._status_rate, self._publish_status, callback_group=io)
        self.get_logger().info(
            f"로봇 {self._robot_ids}, 도로 지도 {Path(roads).name} (교차점 {len(self._graph.nodes)}, 구간 {len(self._graph.edges)}),"
            f" 교환대 도킹 지점 ({self._dock_pos[0]:+.3f}, {self._dock_pos[1]:+.3f}) 방향 {self._dock_yaw_deg:+.1f}°,"
            f" 제어 {self._rate:.0f} Hz, 상자 교환 = {self._exchange_kind}")

    # ----- 시각 · 입력 -----
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, holder: OdomHolder, m: Odometry) -> None:
        q, pos, tw = m.pose.pose.orientation, m.pose.pose.position, m.twist.twist
        holder.update(self._now(), pos.x, pos.y, yaw_of(q.x, q.y, q.z, q.w), math.hypot(tw.linear.x, tw.linear.y), tw.angular.z)

    def _others(self, robot_id: str, now: float) -> dict:
        out = {}
        for k, rb in self._robots.items():
            pose = rb.odom.pose(now) if k != robot_id else None
            if pose is not None:
                out[k] = (float(pose[0]), float(pose[1]), self._radius)
        h = self._harvest.pose(now)
        if h is not None:
            out["harvest"] = (float(h[0]), float(h[1]))
        return out

    # ----- 제어 주기 -----
    def _tick(self) -> None:
        now = self._now()
        dt = 0.0 if self._last_tick is None else now - self._last_tick
        self._last_tick = now
        if dt <= 0.0:  # 시뮬레이션 시계가 멈췄거나 되돌아갔다
            return
        dt = min(dt, 0.2)
        h = self._harvest.pose(now)
        hxy = None if h is None else (float(h[0]), float(h[1]))
        with self._lock:
            for r, rb in self._robots.items():
                ms = rb.mission
                if ms is None or ms.phase is Phase.IDLE:
                    continue
                if ms.done:
                    if now < rb.zero_until:
                        self._pub[r]["cmd"].publish(Twist())
                    continue
                v_now, w_now = rb.odom.twist(now)
                v, w = ms.step(rb.odom.pose(now), v_now, w_now, self._others(r, now), hxy, dt)
                cmd = Twist()
                cmd.linear.x, cmd.angular.z = float(v), float(w)
                self._pub[r]["cmd"].publish(cmd)
                if ms.new_crate_id and not rb.exchanged_sent:
                    rb.exchanged_sent, rb.crate_id = True, ms.new_crate_id
                    self._pub[r]["exchanged"].publish(Empty())
                if ms.done:
                    rb.zero_until = now + 1.0
                    self._pub[r]["cmd"].publish(Twist())

    def _book_clock(self) -> float:
        """장부에 쓰는 공통 시계 (모든 로봇의 임무가 같은 값을 본다)."""
        return self._last_tick if self._last_tick is not None else self._now()

    # ----- 상태 발행 -----
    def _pose_msg(self, pose, stamp) -> PoseStamped:
        m = PoseStamped()
        m.header.stamp, m.header.frame_id = stamp, self._frame
        if pose is not None:
            m.pose.position.x, m.pose.position.y = float(pose[0]), float(pose[1])
            m.pose.orientation.z, m.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        return m

    def _robot_status(self, rb: _Robot, now: float, stamp) -> RobotStatus:
        m = RobotStatus()
        m.header.stamp, m.header.frame_id = stamp, self._frame
        m.robot_id, m.robot_type, m.formation_position = rb.id, "LOADER", rb.formation
        state = state_text(rb.mission)
        if state != rb.state:
            rb.state, rb.version = state, rb.version + 1
        m.state, m.state_version = state, rb.version
        m.pose = self._pose_msg(rb.odom.pose(now), stamp)
        m.twist.linear.x, m.twist.angular.z = (float(a) for a in rb.odom.twist(now))
        m.stopped = rb.odom.stopped(now)
        m.arm_clear = True
        m.healthy = m.comm_ok = rb.odom.fresh(now)
        m.active_crate_id = rb.crate_id
        return m

    def _publish_status(self) -> None:
        now, stamp = self._now(), self.get_clock().now().to_msg()
        with self._lock:
            for r, rb in self._robots.items():
                self._pub[r]["status"].publish(self._robot_status(rb, now, stamp))
                d = DockingStatus()
                d.header.stamp, d.header.frame_id = stamp, self._frame
                d.robot_id, d.station_id = r, self._station_id
                pose = rb.odom.pose(now)
                d.measurement_valid = pose is not None
                if pose is not None:
                    e = dk.dock_error(pose, self._dock_pos, self._dock_yaw_deg, self._mcfg.deck_offset)
                    d.error_x_m, d.error_y_m, d.error_yaw_rad = float(e[0]), float(e[1]), float(e[2])
                d.rear_clear = True
                d.checked_retreat_distance_m = self._retreat
                d.retreat_path_reserved = self._dock_segs <= self._traffic.held_by(r)
                d.docked = bool(rb.mission is not None and rb.mission.docked and pose is not None)
                self._pub[r]["dock"].publish(d)

    # ----- 액션 -----
    def _on_goal(self, robot_id: str, goal) -> GoalResponse:
        rb = self._robots[robot_id]
        with self._lock:
            if goal.robot_id and goal.robot_id != robot_id:
                self.get_logger().warning(f"[{robot_id}] 거절: Goal 의 robot_id 가 {goal.robot_id!r} 다")
                return GoalResponse.REJECT
            if rb.busy:
                self.get_logger().warning(f"[{robot_id}] 거절: 임무가 진행 중이다 ({state_text(rb.mission)})")
                return GoalResponse.REJECT
            rb.busy = True
        return GoalResponse.ACCEPT

    def _result(self, rb: _Robot, goal, fields: dict) -> ExchangeResult:
        now, stamp = self._now(), self.get_clock().now().to_msg()
        m = ExchangeResult()
        m.header.stamp, m.header.frame_id = stamp, self._frame
        m.session_id, m.mission_id, m.robot_id = goal.session_id, goal.mission_id, rb.id
        m.formation_position, m.exit_direction, m.station_id = goal.formation_position, goal.exit_direction, self._station_id
        for k, v in fields.items():
            setattr(m, k, v)
        m.robot_snapshot_valid = rb.odom.fresh(now)
        m.robot_after = self._robot_status(rb, now, stamp)
        return m

    def _execute(self, robot_id: str, gh):
        rb, goal, log = self._robots[robot_id], gh.request, self.get_logger()
        try:
            return self._run_goal(rb, gh)
        except Exception as e:  # noqa: BLE001
            log.error(f"[{robot_id}] 임무 중 오류: {e!r}")
            with self._lock:
                if rb.mission is not None and not rb.mission.done:
                    rb.mission.cancel()
                rb.zero_until = self._now() + 1.0
            self._pub[robot_id]["cmd"].publish(Twist())
            res = ExchangeCrate.Result()
            res.result = self._result(rb, goal, {"crate_id": goal.crate_id, "status": "FAILED", "error_code": "INTERNAL_ERROR"})
            gh.abort()
            return res
        finally:
            with self._lock:
                rb.busy = False

    def _run_goal(self, rb: _Robot, gh):
        goal, log, r = gh.request, self.get_logger(), rb.id
        res = ExchangeCrate.Result()
        with self._lock:
            now = self._now()
            pose = rb.odom.pose(now)
            h = self._harvest.pose(now)
            started = False
            if pose is not None:
                fake = FakeExchange(self._fake_sec, new_id=lambda _old, k=r: self._ids.next(k))
                ms = ExchangeMission(r, self._graph, self._traffic, fake, clock=self._book_clock, cfg=self._mcfg)
                rb.exchanged_sent, rb.crate_id, rb.formation = False, goal.crate_id, goal.formation_position
                started = ms.start(pose, goal.crate_id, None if h is None else (float(h[0]), float(h[1])))
                rb.mission = ms
        if pose is None:
            log.warning(f"[{r}] 실패: /{r}/odom 이 들어오지 않는다")
            res.result = self._result(rb, goal, {"crate_id": goal.crate_id, "status": "FAILED", "error_code": TF_INVALID})
            self._result_pub.publish(res.result)
            gh.abort()
            return res
        if started:
            self._pub[r]["moved"].publish(Empty())
            log.info(f"[{r}] 임무 시작: 상자 {goal.crate_id or '?'}, 출발 ({pose[0]:+.2f}, {pose[1]:+.2f}),"
                     f" 수확 로봇 좌표 {'있음' if h is not None else '없음 → 출발한 자리로 돌아온다'}")
        n_log = 0
        while rclpy.ok():
            with self._lock:
                done = ms.done
                lines, n_log = ms.log[n_log:], len(ms.log)
                state, progress, retries = state_text(ms), ms.progress, ms.retry_count
                cur = rb.odom.pose(self._now())
            for t, phase, st, note in lines:
                log.info(f"[{r}] t={t:6.1f}s {phase}/{st} {note}")
            if done:
                break
            if gh.is_cancel_requested:
                with self._lock:
                    ms.cancel()
            fb = ExchangeCrate.Feedback()
            fb.current_state, fb.progress_ratio, fb.retry_count = state, float(progress), int(min(retries, 255))
            fb.current_pose = self._pose_msg(cur, self.get_clock().now().to_msg())
            gh.publish_feedback(fb)
            time.sleep(0.1)
        with self._lock:
            fields = result_fields(ms)
        res.result = self._result(rb, goal, fields)
        self._result_pub.publish(res.result)
        log.info(f"[{r}] 임무 끝: {fields['status']} {fields['error_code']} ({fields['duration_sec']:.1f} s,"
                 f" {fields['travel_distance_m']:.1f} m, 새 상자 {fields['new_crate_id'] or '없음'})")
        if fields["success"]:
            gh.succeed()
        elif fields["status"] == "CANCELED" and gh.is_cancel_requested:
            gh.canceled()
        else:
            gh.abort()
        return res

    def stop_all(self) -> None:
        for r in self._robot_ids:
            try:
                self._pub[r]["cmd"].publish(Twist())
            except Exception:  # noqa: BLE001
                pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TransportControllerNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop_all()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
