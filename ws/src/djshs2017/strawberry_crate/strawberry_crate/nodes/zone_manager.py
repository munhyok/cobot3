"""구역 예약 장부 노드 — v3 slot_manager의 높이맵판 임시 구현 (설계 7.1 #1·#2, 9.4). A·B 상자를 노드 하나가 관리한다.

판단은 core.zone_book.ZoneBook이 하고, 이 노드는 ROS 연결만 한다. 콜백은 한 스레드에서 차례로 돈다 (상자별 단일 작성자).

서비스
    /farm/reserve_slot          strawberry_crate_msgs/ReserveSlot (v3 형식, RESERVE / RENEW / COMMIT / RELEASE)
                                slot_pose = (구역 중심 x, y, 놓을 때 파지 위치 높이) + 손가락 벌림 방향(z축 회전)
                                RESERVE allow_blind: 높이맵을 쓸 수 없으면 채우는 순서대로 예약 (응답 blind = true)
                                RELEASE final_slot_state = UNREACHABLE: 그 구역을 '팔이 닿지 않음'으로 표시
구독 (r = robot_a, robot_b)
    /<r>/crate_height_map       CrateHeightMap (Reliable, Transient Local)  최신 높이맵
                                placement_result = NOT_FOUND(직전에 놓은 딸기가 상자에 없음)이면 적재 수를 하나 줄인다
    /<r>/mir_moved, /<r>/crate_external_placement   std_msgs/Empty  → 그 이전 높이맵으로는 예약 안 함 ⚠ 임시
    /<r>/crate_exchanged        std_msgs/Empty  → 장부 초기화 대기 (새 BASELINE의 crate_id로 시작) ⚠ 임시
발행
    /<r>/crate_status           CrateStatus (Reliable, Transient Local)  바뀔 때 + status_rate_hz

    ros2 run strawberry_crate zone_manager
"""

from __future__ import annotations

import math
from pathlib import Path

import yaml
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty

from strawberry_crate_msgs.msg import CrateHeightMap, CrateStatus
from strawberry_crate_msgs.srv import ReserveSlot

from ..core.zone_book import (
    CRATE_MISMATCH,
    REQUEST_ID_CONFLICT,
    TOKEN_INVALID,
    BookReply,
    RequestCache,
    ZoneBook,
    book_params_from_config,
    map_view,
)
from ..core.zone_selector import ZoneSelector, params_from_config
from ..crate_setup import load_crate_setup

Req = ReserveSlot.Request
UNREACHABLE = "UNREACHABLE"  # RELEASE의 final_slot_state: 예약한 구역에 팔이 닿지 않아 푼다
OPS = {Req.RESERVE: "RESERVE", Req.RENEW: "RENEW", Req.COMMIT: "COMMIT", Req.RELEASE: "RELEASE"}


def _default_config_dir() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return str(Path(get_package_share_directory("strawberry_crate")) / "config")
    except Exception:  # noqa: BLE001  (소스 폴더에서 바로 실행)
        return str(Path(__file__).resolve().parents[2] / "config")


def _sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class ZoneManager(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("zone_manager", **kwargs)
        config_dir = self.declare_parameter("config_dir", _default_config_dir()).value
        cfg = yaml.safe_load((Path(config_dir) / "zone_manager.yaml").read_text(encoding="utf-8")) or {}
        robots = list(self.declare_parameter("robots", list(cfg.get("robots", ["robot_a", "robot_b"]))).value)
        service = self.declare_parameter("service_name", str(cfg.get("service_name", "/farm/reserve_slot"))).value
        rate = float(self.declare_parameter("status_rate_hz", float(cfg.get("status_rate_hz", 1.0))).value)
        params = book_params_from_config(cfg)
        self.cache = RequestCache(int(cfg.get("request_cache_size", 256)))

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.books: dict[str, ZoneBook] = {}
        self.pub_status = {}
        self._sent_version: dict[str, int] = {}
        self._warned_expired: set[str] = set()
        for r in robots:
            setup = load_crate_setup(config_dir, r)
            sel_cfg = setup.selector_cfg
            side = sel_cfg.get("robots", {}).get(r)
            if side is None:
                raise ValueError(f"zone_selector.yaml에 {r} 없음")
            selector = ZoneSelector.for_robot(setup.grid, int(side["camera_side"]), int(side["arm_side"]),
                                              params_from_config(sel_cfg),
                                              bool(sel_cfg.get("far_column_first", False)))
            self.books[r] = ZoneBook(r, selector, self._now, params)
            self.create_subscription(CrateHeightMap, f"/{r}/crate_height_map", lambda m, k=r: self._on_map(k, m), latched)
            for topic in ("mir_moved", "crate_external_placement"):
                self.create_subscription(Empty, f"/{r}/{topic}", lambda _m, k=r, t=topic: self._on_stale(k, t), 10)
            self.create_subscription(Empty, f"/{r}/crate_exchanged", lambda _m, k=r: self._on_exchanged(k), 10)
            self.pub_status[r] = self.create_publisher(CrateStatus, f"/{r}/crate_status", latched)
            self.get_logger().info(f"{r}: 구역 {len(setup.grid.zones)}개 (grid_hash {setup.grid.grid_hash}), "
                                   f"채우는 순서 {list(selector.order)}")
        self.create_service(ReserveSlot, service, self._on_request)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f"{service} 준비 (임시 높이맵 구역 장부, v3 slot_manager 대신)")
        self._publish_all(force=True)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ 입력
    def _drain_warnings(self, book: ZoneBook) -> None:
        for w in book.warnings:
            self.get_logger().warn(w)
        book.warnings.clear()

    def _on_map(self, robot: str, m: CrateHeightMap) -> None:
        book = self.books[robot]
        book.update_map(map_view(_sec(m.header.stamp), m.crate_id, m.reason, m.valid, m.uncertain,
                                 m.zone_height_m, m.zone_mean_height_m, m.zone_state, m.grid_hash))
        if book.apply_verification(m.request_id, m.crate_id, m.placement_result):
            self.get_logger().warn(f"{robot}: 직전에 놓은 딸기가 상자에 없음 (측정 {m.request_id}) → 적재 수 {book.loaded}")
        self._drain_warnings(book)
        self._publish(robot)

    def _on_stale(self, robot: str, topic: str) -> None:
        self.books[robot].mark_stale()
        self.get_logger().info(f"{robot}: {topic} → 이전 높이맵으로는 예약하지 않음")
        self._publish(robot)

    def _on_exchanged(self, robot: str) -> None:
        book = self.books[robot]
        if book.reset(""):
            self.get_logger().info(f"{robot}: 상자 교환 → 새 BASELINE을 기다림")
        self._drain_warnings(book)
        self._publish(robot)

    # ------------------------------------------------------------------ 서비스
    def _on_request(self, req: ReserveSlot.Request, res: ReserveSlot.Response) -> ReserveSlot.Response:
        body = (req.operation, req.task_id, req.robot_id, req.crate_id, req.reservation_token, req.requested_slot_index,
                round(float(req.requested_lease_sec), 6), req.final_slot_state, req.berry_id, req.quality_status,
                bool(req.allow_blind))
        try:
            found, saved = self.cache.lookup(req.request_id, body)
        except ValueError as e:
            res.success, res.error_code, res.slot_index = False, REQUEST_ID_CONFLICT, -1
            self.get_logger().warn(str(e))
            return res
        if found:
            return saved
        book = self.books.get(req.robot_id)
        op = OPS.get(req.operation)
        if book is None or op is None:
            res.success, res.error_code, res.slot_index = False, CRATE_MISMATCH, -1
            self.get_logger().warn(f"모르는 robot_id {req.robot_id!r} 또는 operation {req.operation}")
            return res
        if op == "RESERVE":
            reply = book.reserve(req.crate_id, req.task_id, int(req.requested_slot_index),
                                 float(req.requested_lease_sec), allow_blind=bool(req.allow_blind))
        elif op == "RENEW":
            reply = book.renew(req.reservation_token, float(req.requested_lease_sec))
        elif op == "COMMIT":
            reply = book.commit(req.reservation_token, req.final_slot_state, req.quality_status,
                                int(req.requested_slot_index))  # COMMIT에서는 실제 들어간 구역 (−1 = 예약 구역)
        elif req.final_slot_state not in ("", UNREACHABLE):
            reply = book.reject(TOKEN_INVALID, f"RELEASE의 final_slot_state는 \"\" 또는 {UNREACHABLE}: "
                                               f"{req.final_slot_state!r}")
        else:
            reply = book.release(req.reservation_token, unreachable=req.final_slot_state == UNREACHABLE)
        self._fill(res, req, book, reply)
        text = f"{req.robot_id} {op} {req.request_id}: success={reply.success} {reply.error_code} " \
               f"구역 {reply.zone_id} {reply.message}".rstrip()
        if reply.success:
            self.get_logger().info(text)
        else:
            self.get_logger().warn(text)
        self.cache.store(req.request_id, body, res)
        self._publish(req.robot_id)
        return res

    def _fill(self, res: ReserveSlot.Response, req: ReserveSlot.Request, book: ZoneBook, reply: BookReply) -> None:
        res.success, res.error_code, res.slot_index = reply.success, reply.error_code, reply.zone_id
        res.blind = bool(reply.blind)
        res.grant.token = reply.token
        res.grant.owner_id = req.task_id or req.robot_id
        res.grant.resource_id = reply.resource_id
        res.grant.lease_remaining_sec = float(reply.lease_remaining)
        res.grant.resource_version = reply.status.version
        if reply.place_point is not None:
            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = f"{book.robot}/crate_seat"
            x, y, top = (float(v) for v in reply.place_point)
            # z = 놓을 때 파지 위치(패드 중심) 높이. 장부가 못 준 경우(NaN)에만 구역 최고 높이를 그대로 둔다
            z = top if math.isnan(reply.grasp_height) else float(reply.grasp_height)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(reply.yaw / 2), math.cos(reply.yaw / 2)
            res.slot_pose = pose
        res.crate_after = self._status_msg(book, reply.status)

    # ------------------------------------------------------------------ 발행
    def _status_msg(self, book: ZoneBook, st) -> CrateStatus:
        m = CrateStatus()
        m.crate_id, m.robot_id, m.status = st.crate_id, book.robot, st.status
        m.capacity, m.loaded_count, m.damaged_count = st.capacity, st.loaded_count, st.damaged_count
        m.reserved_count, m.quarantined_count = st.reserved_count, st.quarantined_count
        m.remaining_slots, m.eligible_zones, m.zone_count = st.eligible_zones, st.eligible_zones, st.zone_count
        m.is_locked = False  # ⚠ 상자 잠금 정보 없음 (ConveyorStatus 정의 전)
        m.state_version = st.version
        return m

    def _publish(self, robot: str, force: bool = False) -> None:
        book = self.books[robot]
        st = book.status()
        if force or self._sent_version.get(robot) != st.version:
            self.pub_status[robot].publish(self._status_msg(book, st))
            self._sent_version[robot] = st.version

    def _publish_all(self, force: bool = False) -> None:
        for r in self.books:
            self._publish(r, force)

    def _tick(self) -> None:
        for r, book in self.books.items():
            for res in book.expired():
                if res.token not in self._warned_expired:
                    self._warned_expired.add(res.token)
                    self.get_logger().warn(f"{r}: 구역 {res.zone_id} 예약 만료 (task {res.task_id!r}) — "
                                           f"자동 해제하지 않음, COMMIT 또는 RELEASE 필요")
        self._publish_all(force=True)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ZoneManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
