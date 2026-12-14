#!/usr/bin/env python3
"""crate_height_mapper ROS 단독 시험 (Isaac 없이). pytest가 모으지 않도록 이름이 test_로 시작하지 않는다.

한 프로세스에서 가짜 카메라 + 측정 노드 + 서비스 클라이언트를 띄우고 실제 토픽·서비스로
BASELINE → PRE_SELECT → POST_PLACE(놓기·굴러감·변화 없음)를 차례로 호출한다.
--with-injector: 가짜 카메라는 노이즈 없는 깊이를 _clean 토픽으로 내고, depth_noise_injector가 노이즈를 넣는다
(Isaac 구성과 같음).

필요: ROS 2 Jazzy, strawberry_crate_msgs 빌드 후 source
    source /opt/ros/jazzy/setup.bash && source <ws>/install/setup.bash
    python3 test/ros_smoke_crate_height_mapper.py
"""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, PKG_ROOT / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import math  # noqa: E402

import numpy as np  # noqa: E402

import rclpy  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import Empty  # noqa: E402

from rclpy.parameter import Parameter  # noqa: E402

from fake_crate_camera import FakeCrateCamera  # noqa: E402
from strawberry_crate.nodes.depth_noise_injector import DepthNoiseInjector  # noqa: E402
from strawberry_crate.nodes.crate_height_mapper import CrateHeightMapper  # noqa: E402
from strawberry_crate_msgs.msg import CrateHeightMap  # noqa: E402
from strawberry_crate_msgs.srv import MeasureCrate  # noqa: E402

NS = "robot_a"
R = MeasureCrate.Request


class Client(Node):
    def __init__(self) -> None:
        super().__init__("smoke_client", namespace=NS)
        self.cli = self.create_client(MeasureCrate, "measure_crate")
        self.placed = self.create_publisher(Empty, "crate_external_placement", 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.maps: list[CrateHeightMap] = []
        self.create_subscription(CrateHeightMap, "crate_height_map", self.maps.append, latched)

    def call(self, reason: int, target: int = -1, request_id: str = "") -> MeasureCrate.Response:
        req = R(reason=reason, request_id=request_id, crate_id="crate-001", target_zone_index=target)
        fut = self.cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > 20.0:
                raise TimeoutError(f"서비스 응답 없음: {request_id}")
            time.sleep(0.01)
        return fut.result()


def main() -> int:
    with_injector = "--with-injector" in sys.argv
    rclpy.init()
    if with_injector:
        cam = FakeCrateCamera(namespace=NS, parameter_overrides=[
            Parameter("add_noise", value=False),
            Parameter("depth_topic", value="crate_cam/aligned_depth_to_color/image_raw_clean")])
        extra = [DepthNoiseInjector(namespace=NS, parameter_overrides=[
            Parameter("seed", value=7), Parameter("camera_ns", value="crate_cam")])]
    else:
        cam, extra = FakeCrateCamera(namespace=NS), []
    print(f"구성: 가짜 카메라{' → depth_noise_injector' if with_injector else ' (노이즈 직접)'} → crate_height_mapper")
    mapper = CrateHeightMapper(namespace=NS, parameter_overrides=[
        Parameter("camera_ns", value="crate_cam"),  # 가짜 카메라 토픽 (실제는 손목 카메라 /camera)
        Parameter("camera_frame", value="robot_a/fake_camera_optical_frame")])
    client = Client()
    ex = MultiThreadedExecutor(num_threads=6)
    for n in (cam, *extra, mapper, client):
        ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()

    results: list[tuple[str, bool, str]] = []

    def check(name: str, ok: bool, detail: str = "") -> None:
        results.append((name, ok, detail))
        print(f"{'PASS' if ok else 'FAIL'} {name} {detail}", flush=True)

    try:
        assert client.cli.wait_for_service(timeout_sec=10.0), "measure_crate 서비스 없음"
        t0 = time.monotonic()
        while mapper.session is None and time.monotonic() - t0 < 10.0:
            time.sleep(0.05)
        check("camera_info 수신 → 세션 생성", mapper.session is not None)

        t = time.monotonic()
        r = client.call(R.BASELINE, request_id="t0")
        check("BASELINE → READY", r.success and r.error_code == "" and mapper.session.ready,
              f"{r.error_code} {r.message} ({time.monotonic() - t:.2f} s)")
        check("빈 상자 구역 높이 ≈ 0", max(abs(v) for v in r.map.zone_height_m) < 0.003,
              f"max {1000 * max(abs(v) for v in r.map.zone_height_m):.1f} mm")
        n_zones = len(mapper.setup.grid.zones)
        check("높이맵 메시지 필드", len(r.map.zone_height_m) == n_zones and len(r.map.zone_mean_height_m) == n_zones
              and r.map.header.frame_id == "robot_a/crate_seat" and r.map.grid_hash == mapper.setup.grid.grid_hash,
              f"구역 {n_zones}개, grid_hash {r.map.grid_hash}")
        check("카메라 자세를 TF에서 읽음", mapper.pose_source == "tf" and mapper.session._cam is not mapper.session.camera
              and np.allclose(mapper.session._cam.t_seat_cam, cam.camera.t_seat_cam, atol=1e-6))

        cam.set_zones([2, 12])
        client.placed.publish(Empty())
        time.sleep(0.3)
        r = client.call(R.PRE_SELECT, request_id="t1")
        check("PRE_SELECT 새로 측정", r.success and r.map.berry_instance_count == 2
              and r.map.zone_mean_height_m[2] > 0.002 and abs(r.map.zone_mean_height_m[0]) < 0.002,
              f"구역 2 최고 {1000 * r.map.zone_height_m[2]:.1f} mm · 평균 {1000 * r.map.zone_mean_height_m[2]:.1f} mm, "
              f"인스턴스 {r.map.berry_instance_count}")
        n_maps = len(client.maps)
        r = client.call(R.PRE_SELECT, request_id="t1b")
        time.sleep(0.2)
        check("PRE_SELECT는 매번 새로 잰다", r.success and len(client.maps) == n_maps + 1, f"발행 {len(client.maps)}개")

        cam.set_zones([2, 12, 7])
        r = client.call(R.POST_PLACE, 7, "t2-place")
        check("POST_PLACE 목표 구역 → OCCUPIED", r.placement_result == "OCCUPIED" and r.detected_zone_index == 7,
              f"{r.placement_result} {r.detected_zone_index} {r.message}")

        cam.set_zones([2, 12, 7, 8])
        r = client.call(R.POST_PLACE, 6, "t2-roll")
        check("POST_PLACE 구역 6 목표, 8에 놓임 → ROLLED", r.placement_result == "ROLLED" and r.detected_zone_index == 8,
              f"{r.placement_result} {r.detected_zone_index}")

        r = client.call(R.POST_PLACE, 3, "t2-none")
        check("POST_PLACE 변화 없음 → NOT_FOUND", r.placement_result == "NOT_FOUND" and r.error_code == "BERRY_DROPPED",
              f"{r.placement_result} {r.error_code}")

        time.sleep(0.3)
        last = client.maps[-1] if client.maps else None
        check("crate_height_map 발행", last is not None and len(client.maps) >= 5
              and not math.isnan(last.zone_height_m[7]) and abs(last.zone_height_m[7] - 0.033) < 0.006,
              f"{len(client.maps)}개, 마지막 구역 7 {1000 * last.zone_height_m[7]:.1f} mm" if last else "")

        # ---- 카메라 자세 (손목 카메라): 팔이 움직이는 중 / TF 없음 / 공칭 자세 ----
        read_pose, n_call = mapper._camera_pose, [0]

        def drifting(stamp, timeout):  # 읽을 때마다 3 mm씩 움직이는 팔
            n_call[0] += 1
            p = read_pose(stamp, timeout)
            if p is not None:
                p[0, 3] += 0.003 * n_call[0]
            return p

        mapper._camera_pose = drifting
        t = time.monotonic()
        r = client.call(R.PRE_SELECT, request_id="t3-moving")
        check("팔이 움직이는 중 → ARM_CLEARANCE_FAILED", not r.success and r.error_code == "ARM_CLEARANCE_FAILED",
              f"{r.error_code} {r.message} ({time.monotonic() - t:.1f} s)")
        mapper._camera_pose = read_pose
        r = client.call(R.PRE_SELECT, request_id="t3-still")
        check("다시 멈춤 → 측정 성공", r.success, f"{r.error_code} {r.message}")

        mapper.camera_frame = "robot_a/no_such_camera_frame"
        t = time.monotonic()
        r = client.call(R.PRE_SELECT, request_id="t4-no-tf")
        check("카메라 자세 TF 없음 → CAMERA_INVALID (공칭 자세로 넘어가지 않음)",
              not r.success and r.error_code == "CAMERA_INVALID",
              f"{r.error_code} {r.message} ({time.monotonic() - t:.1f} s)")
        mapper.pose_source = "nominal"
        r = client.call(R.PRE_SELECT, request_id="t4-nominal")
        check("camera_pose_source=nominal → TF 없이 공칭 자세로 측정", r.success, f"{r.error_code} {r.message}")
    except Exception as e:  # noqa: BLE001
        check("예외 없이 끝남", False, repr(e))
    finally:
        ex.shutdown()
        for n in (cam, *extra, mapper, client):
            n.destroy_node()
        rclpy.shutdown()

    failed = sum(not ok for _, ok, _ in results)
    print(f"\n{len(results) - failed}/{len(results)} 통과")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
