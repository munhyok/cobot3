#!/usr/bin/env python3
"""launch 파일 ROS 시험 (Isaac 없이, fake_camera:=true). pytest가 모으지 않도록 이름이 test_로 시작하지 않는다.

1) crate_system.launch.py fake_camera:=true
   → A·B 각각 측정 노드·노이즈 주입 노드·가짜 카메라 + crate_pose_provider·zone_manager 하나씩 뜨는지
   → robot_a BASELINE → PRE_SELECT(딸기 2개), robot_b BASELINE, 상자 위치 상태 TF_INVALID(정답 위치 없음)
2) crate_robot.launch.py robot:=robot_b sim:=false fake_camera:=true → 노이즈 주입 노드 없이 BASELINE
3) Ctrl+C로 깔끔하게 끝나는지

    source /opt/ros/jazzy/setup.bash && source <ws>/install/setup.bash
    python3 test/ros_smoke_crate_launch.py
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String

from strawberry_crate_msgs.srv import MeasureCrate

R = MeasureCrate.Request


class Probe(Node):
    def __init__(self) -> None:
        super().__init__("launch_probe")
        self.clients_ = {r: self.create_client(MeasureCrate, f"/{r}/measure_crate") for r in ("robot_a", "robot_b")}
        self.scene = self.create_publisher(String, "/robot_a/fake_scene", 10)
        self.placed = self.create_publisher(Empty, "/robot_a/crate_external_placement", 10)
        self.pose_status: str | None = None
        self.create_subscription(String, "/robot_a/crate_pose_status",
                                 lambda m: setattr(self, "pose_status", m.data), 10)

    def nodes(self) -> set[str]:
        return {f"{ns.rstrip('/')}/{n}" for n, ns in self.get_node_names_and_namespaces()}

    def wait_nodes(self, want: set[str], timeout=20.0) -> set[str]:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if want <= self.nodes():
                break
            time.sleep(0.2)
        time.sleep(1.0)  # 늦게 뜨는 것까지
        return self.nodes()

    def measure(self, robot: str, reason: int, request_id: str, timeout=30.0):
        """세션이 생길 때까지(camera_info) 재시도."""
        cli = self.clients_[robot]
        t0 = time.monotonic()
        r = None
        while time.monotonic() - t0 < timeout:
            if not cli.service_is_ready():
                time.sleep(0.2)
                continue
            fut = cli.call_async(R(reason=reason, request_id=request_id, crate_id="crate-001", target_zone_index=-1))
            while not fut.done() and time.monotonic() - t0 < timeout:
                time.sleep(0.01)
            r = fut.result()
            if r is not None and r.success:
                return r
            time.sleep(0.5)
        return r


def start(args: list[str]) -> subprocess.Popen:
    return subprocess.Popen(["ros2", "launch", "strawberry_crate", *args], stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, start_new_session=True)


def stop(proc: subprocess.Popen, log: list[str]) -> bool:
    proc.send_signal(signal.SIGINT)  # launch에만 (launch가 노드들에 전달한다. 그룹 전체에 보내면 두 번 받는다)
    try:
        proc.wait(timeout=15)
        ok = True
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
        ok = False
    log.extend(proc.stdout.read().splitlines())
    return ok


def main() -> int:
    results = []

    def check(name, ok, detail=""):
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'} {name} {detail}", flush=True)

    rclpy.init()
    probe = Probe()
    stop_spin = threading.Event()

    def spin():
        while not stop_spin.is_set():
            rclpy.spin_once(probe, timeout_sec=0.05)

    spinner = threading.Thread(target=spin)
    spinner.start()
    log: list[str] = []
    os.environ.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)  # launch가 패키지 프로필을 지정하는지 본다
    proc = start(["crate_system.launch.py", "fake_camera:=true"])
    try:
        want = {f"/{r}/{n}" for r in ("robot_a", "robot_b")
                for n in ("crate_height_mapper", "depth_noise_injector", "fake_crate_camera")} | {"/crate_pose_provider", "/zone_manager"}
        got = probe.wait_nodes(want)
        check("system: 노드 8개", want <= got, f"없음 {sorted(want - got)}")
        r = probe.measure("robot_a", R.BASELINE, "a0")
        check("system: robot_a BASELINE", r is not None and r.success,
              "" if r is None else f"{r.error_code} {r.message}")
        probe.scene.publish(String(data="2,12"))
        time.sleep(0.5)
        probe.placed.publish(Empty())
        time.sleep(0.5)
        r = probe.measure("robot_a", R.PRE_SELECT, "a1")
        check("system: robot_a PRE_SELECT 딸기 2개 (노이즈 주입 경유)",
              r is not None and r.success and r.map.berry_instance_count == 2,
              "" if r is None or not r.success else f"인스턴스 {r.map.berry_instance_count}, "
              f"구역 2 {1000 * r.map.zone_height_m[2]:.1f} mm, 구역 12 {1000 * r.map.zone_height_m[12]:.1f} mm")
        if r is not None and not r.success:
            print(f"     {r.error_code} {r.message}")
        r = probe.measure("robot_b", R.BASELINE, "b0")
        check("system: robot_b BASELINE", r is not None and r.success,
              "" if r is None else f"{r.error_code} {r.message}")
        s = probe.pose_status
        check("system: 상자 위치 TF_INVALID (정답 위치 없음)", s is not None and s.startswith("TF_INVALID"), str(s))
    except Exception as e:  # noqa: BLE001
        check("system: 예외 없이 끝남", False, repr(e))
    finally:
        check("system: Ctrl+C로 종료", stop(proc, log))

    proc = start(["crate_robot.launch.py", "robot:=robot_b", "sim:=false", "fake_camera:=true"])
    try:
        got = probe.wait_nodes({"/robot_b/crate_height_mapper", "/robot_b/fake_crate_camera"})
        ours = {n for n in got if n.startswith("/robot_") or n in ("/crate_pose_provider", "/zone_manager")}
        check("robot(sim:=false): 측정 노드 + 가짜 카메라만", ours == {"/robot_b/crate_height_mapper",
                                                                 "/robot_b/fake_crate_camera"}, str(sorted(ours)))
        r = probe.measure("robot_b", R.BASELINE, "b1")
        check("robot(sim:=false): BASELINE", r is not None and r.success,
              "" if r is None else f"{r.error_code} {r.message}")
    except Exception as e:  # noqa: BLE001
        check("robot: 예외 없이 끝남", False, repr(e))
    finally:
        check("robot: Ctrl+C로 종료", stop(proc, log))

    errors = [line for line in log if "Traceback" in line or "process has died" in line]
    check("launch 로그에 오류 없음", not errors, " | ".join(errors[:3]))
    if "-v" in sys.argv or errors:
        print("\n".join(log[-60:]))
    stop_spin.set()
    spinner.join()
    probe.destroy_node()
    rclpy.shutdown()
    failed = results.count(False)
    print(f"\n{len(results) - failed}/{len(results)} 통과")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
