#!/usr/bin/env python3
"""depth_noise_injector ROS 단독 시험 (Isaac 없이). pytest가 모으지 않도록 이름이 test_로 시작하지 않는다.

가짜 카메라가 노이즈 없는 깊이를 _clean 토픽으로 내고, 같은 시각의 입력·출력을 짝지어 비교한다.
    1. k = 0, 누락 0, 튐 0 → 출력 = 입력 (16UC1, 32FC1 둘 다)
    2. 실행 중 k = 3으로 변경 → 바닥 노이즈 표준편차가 σ(z)와 맞음, 누락 약 1%
    3. enabled = false → 그대로 통과
    4. 잘못된 값(k = −1)은 거부되고 이전 값 유지

    source /opt/ros/jazzy/setup.bash && source <ws>/install/setup.bash
    python3 test/ros_smoke_depth_noise_injector.py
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

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402

from fake_crate_camera import FakeCrateCamera  # noqa: E402
from strawberry_crate.core.noise_model import depth_sigma  # noqa: E402
from strawberry_crate.frame_io import depth_to_m  # noqa: E402
from strawberry_crate.nodes.depth_noise_injector import DepthNoiseInjector  # noqa: E402

NS = "robot_a"
CLEAN = "crate_cam/aligned_depth_to_color/image_raw_clean"
NOISY = "crate_cam/aligned_depth_to_color/image_raw"


class Pairs(Node):
    """같은 헤더 시각의 입력·출력 깊이를 짝짓는다."""

    def __init__(self) -> None:
        super().__init__("injector_probe", namespace=NS)
        self._lock = threading.Lock()
        self.clean: dict = {}
        self.pairs: list = []
        q = qos_profile_sensor_data
        self.create_subscription(Image, CLEAN, lambda m: self._add("clean", m), q)
        self.create_subscription(Image, NOISY, lambda m: self._add("noisy", m), q)

    def _add(self, kind: str, m: Image) -> None:
        key = (m.header.stamp.sec, m.header.stamp.nanosec)
        with self._lock:
            if kind == "clean":
                self.clean[key] = m
                while len(self.clean) > 30:
                    self.clean.pop(next(iter(self.clean)))
            elif key in self.clean:
                self.pairs.append((self.clean.pop(key), m))

    def collect(self, n: int, timeout: float = 10.0) -> list:
        with self._lock:
            self.pairs.clear()
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self._lock:
                if len(self.pairs) >= n:
                    return list(self.pairs[:n])
            time.sleep(0.02)
        raise TimeoutError(f"짝 {n}개를 {timeout} s 안에 못 모음")


def main() -> int:
    results: list[tuple[str, bool, str]] = []

    def check(name: str, ok: bool, detail: str = "") -> None:
        results.append((name, ok, detail))
        print(f"{'PASS' if ok else 'FAIL'} {name} {detail}", flush=True)

    rclpy.init()
    for encoding in ("16UC1", "32FC1"):
        cam = FakeCrateCamera(namespace=NS, parameter_overrides=[
            Parameter("add_noise", value=False), Parameter("depth_topic", value=CLEAN),
            Parameter("depth_encoding", value=encoding), Parameter("fps", value=10.0)])
        cam.set_zones([2, 7, 12])
        inj = DepthNoiseInjector(namespace=NS, parameter_overrides=[
            Parameter("k", value=0.0), Parameter("dropout", value=0.0), Parameter("flying_ratio", value=0.0),
            Parameter("seed", value=1), Parameter("camera_ns", value="crate_cam")])  # 가짜 카메라 토픽
        probe = Pairs()
        ex = MultiThreadedExecutor(num_threads=4)
        for n in (cam, inj, probe):
            ex.add_node(n)
        th = threading.Thread(target=ex.spin, daemon=True)
        th.start()
        try:
            pairs = probe.collect(3)
            check(f"[{encoding}] k=0·누락 0·튐 0 → 출력 = 입력",
                  all(bytes(a.data) == bytes(b.data) and a.encoding == b.encoding == encoding
                      and a.header.frame_id == b.header.frame_id for a, b in pairs))

            res = inj.set_parameters([Parameter("k", value=3.0), Parameter("dropout", value=0.01),
                                      Parameter("flying_ratio", value=0.5)])
            check(f"[{encoding}] 실행 중 k=3으로 변경", all(r.successful for r in res))
            z_list, r_list, drop = [], [], []
            for a, b in probe.collect(5):
                ca = depth_to_m(a.encoding, a.height, a.width, a.step, a.data)
                cb = depth_to_m(b.encoding, b.height, b.width, b.step, b.data)
                floor = np.zeros(ca.shape, bool)
                floor[200:300, 300:550] = True  # 상자 바닥 가운데 (경계 없음)
                both = floor & np.isfinite(ca) & np.isfinite(cb)
                z_list.append(ca[both])
                r_list.append((cb - ca)[both] / depth_sigma(ca[both]))
                drop.append(np.isnan(cb[np.isfinite(ca)]).mean())
            ratio = float(np.concatenate(r_list).std())
            # 16UC1은 1 mm 양자화가 더해져 조금 커진다
            check(f"[{encoding}] 노이즈 표준편차 / σ(z) ≈ 1", 0.9 < ratio < 1.15,
                  f"{ratio:.3f} (z {np.concatenate(z_list).mean():.3f} m, σ {1000 * depth_sigma(np.concatenate(z_list).mean()):.1f} mm)")
            check(f"[{encoding}] 누락 약 1%", 0.007 < float(np.mean(drop)) < 0.013, f"{100 * np.mean(drop):.2f}%")

            bad = inj.set_parameters([Parameter("k", value=-1.0)])
            check(f"[{encoding}] k=-1 거부, 이전 값 유지", not bad[0].successful and inj._noise.k == 3.0,
                  bad[0].reason)

            inj.set_parameters([Parameter("enabled", value=False)])
            pairs = probe.collect(3)
            check(f"[{encoding}] enabled=false → 그대로 통과", all(bytes(a.data) == bytes(b.data) for a, b in pairs))
        except Exception as e:  # noqa: BLE001
            check(f"[{encoding}] 예외 없이 끝남", False, repr(e))
        finally:
            ex.shutdown()
            for n in (cam, inj, probe):
                n.destroy_node()
    rclpy.shutdown()

    failed = sum(not ok for _, ok, _ in results)
    print(f"\n{len(results) - failed}/{len(results)} 통과")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
