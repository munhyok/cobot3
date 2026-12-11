"""Isaac 상자 장면 시험 도우미 (ros_smoke_isaac_place.py, ros_smoke_isaac_measure.py가 같이 쓴다).

- Isaac을 하위 프로세스로 띄우고 끄기 (isaac/run_crate_scene.sh, 같은 Fast DDS 프로필)
- 벽시계 맞춤 반복 시작("ROS 2 발행 중") 기다리기
- /sim/crate_test/cmd 명령 보내고 같은 seq 결과 받기 (crate_test_control.py)

pytest가 모으지 않도록 이름이 test_로 시작하지 않는다. rclpy는 부르는 쪽이 init한다.
"""

from __future__ import annotations

import json
import os
import signal
import subprocess
import time
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
LARGE_PROFILE = str(PKG_ROOT / "config" / "fastdds_large_images.xml")
CMD_TOPIC = "/sim/crate_test/cmd"
RESULT_TOPIC = "/sim/crate_test/result"


def start_isaac(args: list[str], log_path: Path, profile: str = LARGE_PROFILE, headless: bool = True) -> subprocess.Popen:
    """headless=False면 Isaac 창을 띄운다 (눈으로 볼 때)."""
    env = dict(os.environ)
    env["CRATE_FASTDDS_PROFILE"] = profile
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log = open(log_path, "w", encoding="utf-8")  # noqa: SIM115 — 프로세스가 끝날 때까지 연다
    return subprocess.Popen([str(PKG_ROOT / "isaac" / "run_crate_scene.sh"), "--ros", *(["--headless"] if headless else []), *args],
                            stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)


def stop_process(proc: subprocess.Popen, timeout: float = 30.0) -> None:
    if proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait(timeout=10)


def wait_log(log_path: Path, text: str, timeout: float, proc: subprocess.Popen | None = None, spin=None) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if log_path.exists() and text in log_path.read_text(encoding="utf-8", errors="replace"):
            return True
        if proc is not None and proc.poll() is not None:
            return False
        if spin is not None:
            spin(0.1)
        else:
            time.sleep(0.1)
    return False


class CrateTestClient:
    """명령 보내기·결과 받기. node는 부르는 쪽 rclpy 노드 (spin은 spin_fn으로)."""

    def __init__(self, node, spin_fn) -> None:
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        self._String = String
        q = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.node = node
        self.spin = spin_fn
        self.pub = node.create_publisher(String, CMD_TOPIC, q)
        self.results: dict[int, dict] = {}
        self.other: list[dict] = []
        node.create_subscription(String, RESULT_TOPIC, self._on_result, q)
        self.seq = 0

    def _on_result(self, m) -> None:
        try:
            r = json.loads(m.data)
        except ValueError:
            return
        if r.get("seq", -1) >= 0:
            self.results[int(r["seq"])] = r
        else:
            self.other.append(r)

    def wait_ready(self, timeout: float = 30.0) -> bool:
        """명령 구독자(Isaac)와 결과 발행자가 연결될 때까지."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.pub.get_subscription_count() > 0 and self.node.count_publishers(RESULT_TOPIC) > 0:
                self.spin(0.5)  # 연결 직후 첫 메시지 유실 방지
                return True
            self.spin(0.1)
        return False

    def send(self, cmd: dict, timeout: float = 20.0) -> dict | None:
        self.seq += 1
        cmd = dict(cmd, seq=self.seq)
        self.pub.publish(self._String(data=json.dumps(cmd)))
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.seq in self.results:
                r = self.results.pop(self.seq)
                r["_wall_sec"] = time.monotonic() - t0
                return r
            self.spin(0.05)
        return None

    def send_raw(self, text: str, timeout: float = 10.0) -> dict | None:
        n = len(self.other)
        self.pub.publish(self._String(data=text))
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if len(self.other) > n:
                return self.other[-1]
            self.spin(0.05)
        return None
