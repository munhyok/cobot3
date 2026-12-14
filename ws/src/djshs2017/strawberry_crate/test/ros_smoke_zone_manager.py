#!/usr/bin/env python3
"""zone_manager ROS 단독 시험 (Isaac 없이). pytest가 모으지 않도록 이름이 test_로 시작하지 않는다.

한 프로세스: 가짜 카메라 + crate_height_mapper(robot_a) + zone_manager + 클라이언트.
    BASELINE → RESERVE(구역 선택) → 같은 request_id 반복 → 딸기 놓기 + POST_PLACE → COMMIT
    → 다시 RESERVE(다른 구역) → MiR 이동 뒤 HEIGHTMAP_STALE → PRE_SELECT 뒤 RESERVE → RELEASE → /robot_a/crate_status

    source /opt/ros/jazzy/setup.bash && source <ws>/install/setup.bash
    python3 test/ros_smoke_zone_manager.py
"""

from __future__ import annotations

import math
import sys
import threading
import time
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, PKG_ROOT / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import rclpy  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import Empty  # noqa: E402

from fake_crate_camera import FakeCrateCamera  # noqa: E402
from strawberry_crate.nodes.crate_height_mapper import CrateHeightMapper  # noqa: E402
from strawberry_crate.nodes.zone_manager import ZoneManager  # noqa: E402
from strawberry_crate_msgs.msg import CrateStatus  # noqa: E402
from strawberry_crate_msgs.srv import MeasureCrate, ReserveSlot  # noqa: E402

M = MeasureCrate.Request
Z = ReserveSlot.Request
CRATE = "crate-001"


class Client(Node):
    def __init__(self) -> None:
        super().__init__("zone_smoke_client")
        self.measure_cli = self.create_client(MeasureCrate, "/robot_a/measure_crate")
        self.zone_cli = self.create_client(ReserveSlot, "/farm/reserve_slot")
        self.moved = self.create_publisher(Empty, "/robot_a/mir_moved", 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status: list[CrateStatus] = []
        self.create_subscription(CrateStatus, "/robot_a/crate_status", self.status.append, latched)

    def _wait(self, fut, what):
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > 20.0:
                raise TimeoutError(f"응답 없음: {what}")
            time.sleep(0.01)
        return fut.result()

    def measure(self, reason, request_id, target=-1):
        return self._wait(self.measure_cli.call_async(
            M(reason=reason, request_id=request_id, crate_id=CRATE, target_zone_index=target)), request_id)

    def zone(self, op, request_id, **kw):
        req = Z(operation=op, request_id=request_id, task_id=kw.pop("task_id", "task-" + request_id),
                robot_id=kw.pop("robot_id", "robot_a"), crate_id=kw.pop("crate_id", CRATE), requested_slot_index=-1)
        for k, v in kw.items():
            setattr(req, k, v)
        return self._wait(self.zone_cli.call_async(req), request_id)


def main() -> int:
    rclpy.init()
    cam = FakeCrateCamera(namespace="robot_a")
    mapper = CrateHeightMapper(namespace="robot_a", parameter_overrides=[
        Parameter("camera_ns", value="crate_cam"),  # 가짜 카메라 토픽 (실제는 손목 카메라 /camera)
        Parameter("camera_frame", value="robot_a/fake_camera_optical_frame")])
    zm = ZoneManager(parameter_overrides=[Parameter("robots", value=["robot_a"])])
    client = Client()
    nodes = (cam, mapper, zm, client)
    ex = MultiThreadedExecutor(num_threads=6)
    for n in nodes:
        ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    results = []

    def check(name, ok, detail=""):
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'} {name} {detail}", flush=True)

    try:
        assert client.measure_cli.wait_for_service(timeout_sec=10.0) and client.zone_cli.wait_for_service(timeout_sec=10.0)
        t0 = time.monotonic()
        while mapper.session is None and time.monotonic() - t0 < 10.0:
            time.sleep(0.05)
        r = client.zone(Z.RESERVE, "z-early")
        check("T0 전 RESERVE → HEIGHTMAP_STALE", not r.success and r.error_code == "HEIGHTMAP_STALE", r.error_code)

        r = client.measure(M.BASELINE, "t0")
        time.sleep(0.3)
        st = client.status[-1] if client.status else None
        sel = zm.books["robot_a"].selector
        check(f"BASELINE → crate_status EMPTY, 고를 구역 15, capacity {sel.capacity}",
              r.success and st is not None and st.crate_id == CRATE
              and st.status == "EMPTY" and st.eligible_zones == 15 and st.capacity == sel.capacity,
              "" if st is None else f"{st.status} {st.eligible_zones} capacity {st.capacity}")

        a = client.zone(Z.RESERVE, "z1")
        first = zm.books["robot_a"].selector.order[0]
        p = a.slot_pose.pose.position
        grasp0 = sel.params.grasp_height(0.0)  # 빈 구역: 바닥 + 파지 위치 오프셋
        check("RESERVE → 채우는 순서 첫 구역, slot_pose z = 파지 위치 높이", a.success and a.slot_index == first
              and a.grant.token != "" and not a.blind
              and a.slot_pose.header.frame_id == "robot_a/crate_seat" and abs(p.z - grasp0) < 0.004
              and a.crate_after.reserved_count == 1,
              f"구역 {a.slot_index}, ({p.x:.3f}, {p.y:.3f}, {1000 * p.z:.1f} mm), 기간 {a.grant.lease_remaining_sec:.0f} s")
        again = client.zone(Z.RESERVE, "z1")
        conflict = client.zone(Z.RESERVE, "z1", requested_slot_index=0)
        check("같은 request_id → 같은 응답, 다른 내용 → REQUEST_ID_CONFLICT",
              again.grant.token == a.grant.token and zm.books["robot_a"].status().reserved_count == 1
              and conflict.error_code == "REQUEST_ID_CONFLICT")

        cam.set_zones([a.slot_index])
        time.sleep(0.3)
        pp = client.measure(M.POST_PLACE, "t2", target=a.slot_index)
        c = client.zone(Z.COMMIT, "z1-commit", reservation_token=a.grant.token, final_slot_state="OCCUPIED",
                        quality_status="OK")
        check("놓기 → POST_PLACE OCCUPIED → COMMIT", pp.placement_result == "OCCUPIED" and c.success
              and c.crate_after.loaded_count == 1 and c.crate_after.reserved_count == 0 and c.crate_after.status == "ACTIVE",
              f"{pp.placement_result}, loaded {c.crate_after.loaded_count}")

        b = client.zone(Z.RESERVE, "z2")
        h = pp.map.zone_height_m[a.slot_index]
        check("POST_PLACE 높이맵으로 다시 RESERVE → 다른 구역", b.success and b.slot_index != a.slot_index,
              f"구역 {b.slot_index} (구역 {a.slot_index} 높이 {1000 * h:.1f} mm)")
        client.zone(Z.RELEASE, "z2-release", reservation_token=b.grant.token)

        client.moved.publish(Empty())
        time.sleep(0.3)
        s = client.zone(Z.RESERVE, "z3")
        check("MiR 이동 뒤 RESERVE → HEIGHTMAP_STALE", not s.success and s.error_code == "HEIGHTMAP_STALE", s.error_code)
        bl = client.zone(Z.RESERVE, "z3-blind", allow_blind=True)
        blind_z = sel.params.grasp_height(float("nan"))
        check("allow_blind → 측정 없이 예약 (blind, z = 기본 파지 높이)", bl.success and bl.blind
              and abs(bl.slot_pose.pose.position.z - blind_z) < 1e-4,
              f"구역 {bl.slot_index}, z {1000 * bl.slot_pose.pose.position.z:.1f} mm")
        badrel = client.zone(Z.RELEASE, "z3-badrel", reservation_token=bl.grant.token, final_slot_state="OCCUPIED")
        unr = client.zone(Z.RELEASE, "z3-unreach", reservation_token=bl.grant.token, final_slot_state="UNREACHABLE")
        check("RELEASE UNREACHABLE → 그 구역을 후보에서 뺌", badrel.error_code == "TOKEN_INVALID" and unr.success
              and bl.slot_index in zm.books["robot_a"].unreachable
              and unr.crate_after.eligible_zones == 14,
              f"{badrel.error_code}, 닿지 않는 구역 {sorted(zm.books['robot_a'].unreachable)}, "
              f"고를 구역 {unr.crate_after.eligible_zones}")
        pre = client.measure(M.PRE_SELECT, "t1")
        d = client.zone(Z.RESERVE, "z4")
        check("PRE_SELECT 뒤 RESERVE 성공", pre.success and d.success,
              f"구역 {d.slot_index}")
        rel = client.zone(Z.RELEASE, "z4-release", reservation_token=d.grant.token)
        bad = client.zone(Z.RELEASE, "z4-release2", reservation_token=d.grant.token)
        check("RELEASE, 두 번째 RELEASE → TOKEN_INVALID", rel.success and bad.error_code == "TOKEN_INVALID")

        wrong = client.zone(Z.RESERVE, "z5", crate_id="crate-999")
        nobody = client.zone(Z.RESERVE, "z6", robot_id="robot_c")
        check("다른 상자·모르는 로봇 → CRATE_MISMATCH", wrong.error_code == "CRATE_MISMATCH"
              and nobody.error_code == "CRATE_MISMATCH")

        time.sleep(1.2)
        st = client.status[-1]
        check("crate_status 발행 (loaded 1, 예약 0)", st.loaded_count == 1 and st.reserved_count == 0
              and st.status == "ACTIVE" and st.remaining_slots == st.eligible_zones == 14
              and not math.isnan(h), f"{st.status} loaded {st.loaded_count}, 고를 구역 {st.eligible_zones}, "
              f"version {st.state_version}, {len(client.status)}개 수신")
    except Exception as e:  # noqa: BLE001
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
