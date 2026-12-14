#!/usr/bin/env python3
"""crate_pose_provider ROS 단독 시험 (Isaac 없이). pytest가 모으지 않도록 이름이 test_로 시작하지 않는다.

가짜 정답 위치 노드가 /sim/ground_truth/{harvest,robot_a,robot_b}/pose와 /<r>/motion_locked를 30 Hz로 내고,
출력 /<r>/crate_pose_in_arm, /<r>/crate_pose_status를 확인한다.

    source /opt/ros/jazzy/setup.bash && source <ws>/install/setup.bash
    python3 test/ros_smoke_crate_pose_provider.py
"""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import yaml  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402
from tf2_ros import Buffer, TransformListener  # noqa: E402

from strawberry_crate.core.camera_model import pose_from_xyz_rpy  # noqa: E402
from strawberry_crate.core.crate_pose import (  # noqa: E402
    arm_to_crate,
    invert,
    pose_config,
    yaw_deg,
)
from strawberry_crate.core.euler import fill_pose_msg, pose_msg_to_matrix, quat_to_matrix  # noqa: E402
from strawberry_crate.nodes.crate_pose_provider import CratePoseProvider  # noqa: E402

CFG = yaml.safe_load((PKG_ROOT / "config" / "crate_pose.yaml").read_text(encoding="utf-8"))
ROBOTS = ("robot_a", "robot_b")


def planar(x, y, yaw_deg_):
    return pose_from_xyz_rpy((x, y, 0.0), (0, 0, np.radians(yaw_deg_)))


class FakeTruth(Node):
    """수확 로봇과 MiR 두 대의 정답 위치. poses[name]는 시각(s) → 4×4 함수. None이면 발행 안 함."""

    def __init__(self) -> None:
        super().__init__("fake_ground_truth")
        self.poses = {"harvest": lambda t: planar(10.0, 5.0, 90.0),
                      "robot_a": lambda t: planar(10.0, 6.4, 90.0),    # 수확 로봇 앞 1.4 m
                      "robot_b": lambda t: planar(10.0, 3.6, -90.0)}   # 뒤 1.4 m, 반대 방향
        self.locked = {r: True for r in ROBOTS}
        self.pubs = {k: self.create_publisher(PoseStamped, f"/sim/ground_truth/{k}/pose", 10) for k in self.poses}
        self.lock_pubs = {r: self.create_publisher(Bool, f"/{r}/motion_locked", 10) for r in ROBOTS}
        self.t0 = time.monotonic()
        self.create_timer(1 / 30, self._tick)

    def _tick(self) -> None:
        stamp = self.get_clock().now().to_msg()
        t = time.monotonic() - self.t0
        for k, f in self.poses.items():
            if f is None:
                continue
            m = f(t)
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = stamp, "map"
            fill_pose_msg(msg.pose, m)
            self.pubs[k].publish(msg)
        for r, p in self.lock_pubs.items():
            p.publish(Bool(data=self.locked[r]))


class Probe(Node):
    def __init__(self) -> None:
        super().__init__("pose_probe")
        self.lock = threading.Lock()
        self.pose = {r: [] for r in ROBOTS}
        self.status = {r: None for r in ROBOTS}  # 아직 받은 상태 없음
        for r in ROBOTS:
            self.create_subscription(PoseStamped, f"/{r}/crate_pose_in_arm", lambda m, k=r: self._pose(k, m), 10)
            self.create_subscription(String, f"/{r}/crate_pose_status", lambda m, k=r: self._status(k, m), 10)

    def _pose(self, r, m):
        with self.lock:
            self.pose[r].append((m.header.frame_id, pose_msg_to_matrix(m.pose)))

    def _status(self, r, m):
        with self.lock:
            self.status[r] = m.data

    def clear(self):
        with self.lock:
            for r in ROBOTS:
                self.pose[r].clear()

    def wait_status(self, r, pred, timeout=3.0) -> str:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self.lock:
                s = self.status[r]
            if s is not None and pred(s):
                return s
            time.sleep(0.02)
        return "" if s is None else s + " (시간 초과)"


def expected(truth: FakeTruth, r: str) -> np.ndarray:
    _, _, t_arm, t_seat, _ = pose_config(CFG, r)
    return arm_to_crate(truth.poses["harvest"](0), t_arm, truth.poses[r](0), t_seat)


def main() -> int:
    results = []

    def check(name, ok, detail=""):
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'} {name} {detail}", flush=True)

    rclpy.init()
    truth, probe = FakeTruth(), Probe()
    gt = CratePoseProvider()
    noisy = CratePoseProvider(parameter_overrides=[Parameter("source", value="ground_truth_noisy"),
                                                   Parameter("publish_tf", value=False),  # TF는 gt 하나만 낸다
                                                   Parameter("robots", value=["robot_a"]),
                                                   Parameter("seed", value=5)])
    # noisy 노드는 따로 확인할 수 있게 다른 토픽으로 (같은 이름이면 섞임)
    noisy.pub_pose["robot_a"] = noisy.create_publisher(PoseStamped, "/noisy/robot_a/crate_pose_in_arm", 10)
    noisy_poses = []
    probe.create_subscription(PoseStamped, "/noisy/robot_a/crate_pose_in_arm",
                              lambda m: noisy_poses.append(m), 10)
    ex = MultiThreadedExecutor(num_threads=4)
    for n in (truth, probe, gt, noisy):
        ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    tf_buf = Buffer()
    tf_listener = TransformListener(tf_buf, probe)  # noqa: F841
    try:
        for r in ROBOTS:
            s = probe.wait_status(r, lambda s: s == "")
            check(f"{r} 정지·잠금 → 유효", s == "", s)
        time.sleep(0.5)
        for r in ROBOTS:
            with probe.lock:
                frames = {f for f, _ in probe.pose[r]}
                last = probe.pose[r][-1][1] if probe.pose[r] else None
            exp = expected(truth, r)
            ok = last is not None and frames == {"m0609_base"} and np.allclose(last, exp, atol=1e-6)
            check(f"{r} 위치 = 손 계산값", ok,
                  "" if last is None else f"xyz {np.round(last[:3, 3], 3)}, yaw {yaw_deg(last):.1f}°")
            try:
                t = tf_buf.lookup_transform("m0609_base", f"{r}/crate_seat", rclpy.time.Time()).transform
                got = np.eye(4)
                got[:3, :3] = quat_to_matrix((t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
                got[:3, 3] = (t.translation.x, t.translation.y, t.translation.z)
                check(f"{r} TF m0609_base → {r}/crate_seat = 같은 값", np.allclose(got, exp, atol=1e-6))
            except Exception as e:  # noqa: BLE001
                check(f"{r} TF m0609_base → {r}/crate_seat = 같은 값", False, repr(e))

        truth.poses["robot_a"] = lambda t: planar(10.0, 6.4 + 0.05 * t, 90.0)  # 5 cm/s 주행
        s = probe.wait_status("robot_a", lambda s: "움직임" in s)
        check("robot_a 주행 중 → TF_INVALID", s.startswith("TF_INVALID") and "움직임" in s, s)
        probe.clear()
        time.sleep(0.4)
        with probe.lock:
            n_a, n_b = len(probe.pose["robot_a"]), len(probe.pose["robot_b"])
        check("무효인 동안 위치 발행 안 함 (robot_b는 계속)", n_a == 0 and n_b >= 2, f"a {n_a}, b {n_b}")
        x_stop = 6.4 + 0.05 * (time.monotonic() - truth.t0)
        truth.poses["robot_a"] = lambda t: planar(10.0, x_stop, 90.0)
        s = probe.wait_status("robot_a", lambda s: s == "")
        check("다시 정지 → 0.5 s 뒤 유효", s == "", s)

        truth.locked["robot_a"] = False
        s = probe.wait_status("robot_a", lambda s: "잠금" in s)
        check("잠금 해제 → TF_INVALID", "잠금" in s, s)
        truth.locked["robot_a"] = True

        truth.poses["robot_b"] = None
        s = probe.wait_status("robot_b", lambda s: "오래됨" in s)
        check("robot_b 정답 위치 끊김 → TF_INVALID", "오래됨" in s, s)

        # ground_truth_noisy: 정지 중 오차 고정, 범위 안
        noisy_poses.clear()
        time.sleep(0.6)
        exp = expected(truth, "robot_a")
        exp = arm_to_crate(truth.poses["harvest"](0), pose_config(CFG, "robot_a")[2],
                           truth.poses["robot_a"](0), pose_config(CFG, "robot_a")[3])
        offs = []
        for m in noisy_poses:
            d = invert(exp) @ pose_msg_to_matrix(m.pose)
            offs.append((d[0, 3], d[1, 3], yaw_deg(d)))
        offs = np.round(np.array(offs), 9)
        ok = len(offs) >= 3 and len({tuple(o) for o in offs}) == 1 and np.all(np.abs(offs[:, :2]) <= 0.02) \
            and np.all(np.abs(offs[:, 2]) <= 1.0) and np.any(offs[0] != 0)
        check("ground_truth_noisy: 정지 중 오차 고정·범위 안", ok,
              "" if not len(offs) else f"dx {1000 * offs[0, 0]:.1f} mm, dy {1000 * offs[0, 1]:.1f} mm, yaw {offs[0, 2]:.2f}°")
    except Exception as e:  # noqa: BLE001
        check("예외 없이 끝남", False, repr(e))
    finally:
        ex.shutdown()
        for n in (truth, probe, gt, noisy):
            n.destroy_node()
        rclpy.shutdown()
    failed = results.count(False)
    print(f"\n{len(results) - failed}/{len(results)} 통과")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
