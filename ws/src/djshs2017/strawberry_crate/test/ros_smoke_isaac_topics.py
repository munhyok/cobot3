#!/usr/bin/env python3
"""Isaac 장면 ROS 2 발행 시험 (I2, 설계 4.3). pytest가 모으지 않도록 이름이 test_로 시작하지 않는다.

Isaac 장면(isaac/run_crate_scene.sh --ros --headless --berries 2,12,7)을 하위 프로세스로 띄우고,
토픽을 받아 이름·형식·주기·stamp·camera_info·정답 pose·상태 토픽·내용(T0, semantic)을 확인한다.

    source /opt/ros/jazzy/setup.bash && source <ws>/install/setup.bash
    python3 test/ros_smoke_isaac_topics.py                       # Fast DDS: config/fastdds_large_images.xml (A안)
    python3 test/ros_smoke_isaac_topics.py --profile bashrc      # ~/.ros/fastdds_whitelist.xml (B안)
    python3 test/ros_smoke_isaac_topics.py --profile /경로/프로필.xml

Isaac 시작에 1~2분 걸린다. 결과 마지막 줄 n/m 통과.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, PKG_ROOT / "isaac"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

PROFILES = {
    "large": str(PKG_ROOT / "config" / "fastdds_large_images.xml"),
    "bashrc": str(Path.home() / ".ros" / "fastdds_whitelist.xml"),
}
ROBOTS = ("robot_a", "robot_b")
EXPECT_POSE = {"robot_a": (1.0, 0.0), "robot_b": (-1.0, 0.0), "harvest": (0.0, 0.0)}  # crate_scene.py 기본값
BERRIES = "2,12,7"


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--profile", default="large", help="large / bashrc / 파일 경로")
    ap.add_argument("--duration", type=float, default=20.0, help="수신 시간 [벽시계 s]")
    ap.add_argument("--start-timeout", type=float, default=300.0, help="Isaac 첫 영상까지 기다릴 시간 [s]")
    return ap.parse_args()


ARGS = parse_args()
PROFILE = PROFILES.get(ARGS.profile, ARGS.profile)
os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = PROFILE  # rclpy를 불러오기 전에 (이 프로세스도 같은 프로필)

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from std_msgs.msg import Bool, Empty, String  # noqa: E402

import crate_ros_bridge as RB  # noqa: E402
import crate_scene_layout as L  # noqa: E402
from strawberry_crate.core.camera_model import CameraModel, Intrinsics  # noqa: E402
from strawberry_crate.core.floor_plane import check_empty_crate  # noqa: E402
from strawberry_crate.core.types import CrateGeometry  # noqa: E402
from strawberry_crate.frame_io import depth_to_m, image_to_array  # noqa: E402


def stamp_s(h) -> float:
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def recv_s(info) -> float:
    """DDS가 받은 시각 [s]. 파이썬 콜백이 밀려도 바뀌지 않는다 (콜백 안의 time.monotonic()은 밀린 만큼 늦음)."""
    return info["received_timestamp"] * 1e-9


def src_s(info) -> float:
    """발행 쪽(Isaac)이 보낸 시각 [s]."""
    return info["source_timestamp"] * 1e-9


class Probe(Node):
    def __init__(self) -> None:
        super().__init__("isaac_topics_probe")
        # (받은 시각, stamp, encoding, W, H, 보낸 시각)
        self.img: dict[tuple[str, str], list[tuple[float, float, str, int, int, float]]] = {}
        self.last: dict[tuple[str, str], Image] = {}
        self.info: dict[str, list[tuple[float, CameraInfo]]] = {r: [] for r in ROBOTS}
        self.clock: list[tuple[float, float, float]] = []  # (받은 시각, /clock, 보낸 시각)
        self.gt: dict[str, list[tuple[float, float, PoseStamped]]] = {n: [] for n in EXPECT_POSE}
        self.status: dict[tuple[str, str], bool] = {}
        self.labels: dict[str, str] = {}
        self.moved = {r: 0 for r in ROBOTS}
        q = qos_profile_sensor_data
        for r in ROBOTS:
            for kind, topic in RB.CAMERA_TOPICS.items():
                self.img[(r, kind)] = []
                self.create_subscription(Image, f"/{r}/{topic}",
                                         lambda m, i, k=(r, kind): self._on_img(k, m, i), q)
            self.create_subscription(CameraInfo, f"/{r}/{RB.CAMERA_INFO_TOPIC}",
                                     lambda m, i, k=r: self.info[k].append((recv_s(i), m)), q)
            self.create_subscription(String, f"/{r}/{RB.SEMANTIC_LABELS_TOPIC}",
                                     lambda m, k=r: self.labels.__setitem__(k, m.data), 10)
            for st in RB.STATUS_TOPICS:
                self.create_subscription(Bool, f"/{r}/{st}",
                                         lambda m, k=(r, st): self.status.__setitem__(k, bool(m.data)), 10)
            self.create_subscription(Empty, f"/{r}/mir_moved",
                                     lambda _m, k=r: self.moved.__setitem__(k, self.moved[k] + 1), 10)
        for n in EXPECT_POSE:
            self.create_subscription(PoseStamped, RB.GT_TOPIC.format(name=n),
                                     lambda m, i, k=n: self.gt[k].append((src_s(i), stamp_s(m.header), m)), q)
        self.create_subscription(Clock, "/clock", lambda m, i: self.clock.append(
            (recv_s(i), m.clock.sec + m.clock.nanosec * 1e-9, src_s(i))), q)

    def _on_img(self, key, m: Image, info) -> None:
        self.img[key].append((recv_s(info), stamp_s(m.header), m.encoding, m.width, m.height, src_s(info)))
        self.last[key] = m

    def reset(self) -> None:
        for v in self.img.values():
            v.clear()
        for v in self.info.values():
            v.clear()
        for v in self.gt.values():
            v.clear()
        self.clock.clear()

    def all_images(self) -> bool:
        return all(self.img[k] for k in self.img)


def clock_at(clock: list[tuple[float, float, float]], sent: float) -> float:
    """Isaac이 sent 시각 직전에 보낸 /clock 값 (보낸 시각 기준이라 받는 쪽 지연과 무관)."""
    best = None
    for _, c, s in sorted(clock, key=lambda x: x[2]):
        if s <= sent:
            best = c
        else:
            break
    return best if best is not None else float("nan")


def start_isaac(log_path: Path) -> subprocess.Popen:
    env = dict(os.environ)
    env["CRATE_FASTDDS_PROFILE"] = PROFILE
    cmd = [str(PKG_ROOT / "isaac" / "run_crate_scene.sh"), "--ros", "--headless", "--berries", BERRIES]
    log = open(log_path, "w", encoding="utf-8")  # noqa: SIM115 — 프로세스가 끝날 때까지 연다
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)


def stop_isaac(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=30)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait(timeout=10)


def main() -> int:
    results = []

    def check(name, ok, detail=""):
        results.append(bool(ok))
        print(f"{'PASS' if ok else 'FAIL'} {name} {detail}", flush=True)

    out = PKG_ROOT / "isaac" / "out"
    out.mkdir(parents=True, exist_ok=True)
    log_path = out / f"ros_smoke_isaac_{Path(PROFILE).stem}.log"
    print(f"Fast DDS 프로필: {PROFILE}\nROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}\nIsaac 로그: {log_path}",
          flush=True)
    proc = start_isaac(log_path)
    rclpy.init()
    node = Probe()
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < ARGS.start_timeout and not node.all_images():
            rclpy.spin_once(node, timeout_sec=0.2)
            if proc.poll() is not None:
                break
        check("Isaac 시작 → 영상 6개 모두 수신", node.all_images(),
              f"{time.monotonic() - t0:.0f} s, Isaac 종료 코드 {proc.poll()}")
        if not node.all_images():
            missing = [f"/{r}/{RB.CAMERA_TOPICS[k]}" for (r, k), v in node.img.items() if not v]
            print(f"  받지 못한 영상: {missing}")
            return 1
        # 물리 안정 구간(--settle-sec)은 벽시계 맞춤 없이 최대 속도로 돈다. Isaac이 "ROS 2 발행 중"(벽시계 맞춤 반복 시작)을
        # 찍은 뒤 3 s 더 받고 나서 잰다 (안정 구간이 섞이면 RTF·stamp 차이가 부풀려짐)
        t_loop = time.monotonic()
        while time.monotonic() - t_loop < 120 and "ROS 2 발행 중" not in log_path.read_text(encoding="utf-8",
                                                                                          errors="replace"):
            rclpy.spin_once(node, timeout_sec=0.05)
        print(f"  Isaac 벽시계 맞춤 시작: 첫 영상 뒤 {time.monotonic() - t_loop:.1f} s", flush=True)
        t_w = time.monotonic()
        while time.monotonic() - t_w < 3.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        node.reset()
        t1 = time.monotonic()
        while time.monotonic() - t1 < ARGS.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
        wall = time.monotonic() - t1
        n_cb = sum(len(v) for v in node.img.values())

        # 1. 토픽 이름·형식
        types = dict(node.get_topic_names_and_types())
        want = {"/clock": "rosgraph_msgs/msg/Clock"}
        for r in ROBOTS:
            for t in RB.CAMERA_TOPICS.values():
                want[f"/{r}/{t}"] = "sensor_msgs/msg/Image"
            want[f"/{r}/{RB.CAMERA_INFO_TOPIC}"] = "sensor_msgs/msg/CameraInfo"
            want[f"/{r}/{RB.SEMANTIC_LABELS_TOPIC}"] = "std_msgs/msg/String"
            for st in RB.STATUS_TOPICS:
                want[f"/{r}/{st}"] = "std_msgs/msg/Bool"
            want[f"/{r}/mir_moved"] = "std_msgs/msg/Empty"
        for n in EXPECT_POSE:
            want[RB.GT_TOPIC.format(name=n)] = "geometry_msgs/msg/PoseStamped"
        bad = {t: types.get(t) for t, ty in want.items() if ty not in types.get(t, [])}
        check("토픽 이름·형식", not bad, f"{len(want) - len(bad)}/{len(want)} {bad if bad else ''}")

        # 2. 주기 (stamp 기준 15 Hz) + 수신율·벽시계 Hz·RTF
        rates, recv = {}, {}
        for (r, k), v in node.img.items():
            st = sorted({s for _, s, *_ in v})
            span = st[-1] - st[0] if len(st) > 1 else float("nan")
            rates[(r, k)] = (len(st) - 1) / span if span > 0 else float("nan")
            recv[(r, k)] = len(st) / (span * 15.0 + 1) if span > 0 else 0.0
        for r in ROBOTS:
            st = sorted({stamp_s(m.header) for _, m in node.info[r]})
            span = st[-1] - st[0] if len(st) > 1 else float("nan")
            rates[(r, "camera_info")] = (len(st) - 1) / span if span > 0 else float("nan")
        ck = sorted(node.clock, key=lambda x: x[2])
        rtf = (ck[-1][1] - ck[0][1]) / (ck[-1][2] - ck[0][2]) if len(ck) > 1 else float("nan")
        wall_hz = {}
        for k, v in node.img.items():
            rt = sorted(x[0] for x in v)
            wall_hz[k] = (len(rt) - 1) / (rt[-1] - rt[0]) if len(rt) > 1 and rt[-1] > rt[0] else float("nan")
        ok = all(abs(v - 15.0) <= 0.5 for v in rates.values())
        check("주기 15 ± 0.5 Hz (stamp 기준)", ok,
              " ".join(f"{r[-1]}:{k[:5]} {v:.2f}" for (r, k), v in rates.items()))
        print(f"  벽시계 수신 Hz (DDS 받은 시각): " + " ".join(f"{r[-1]}:{k[:5]} {v:.2f}" for (r, k), v in wall_hz.items()))
        print(f"  수신율(받은 프레임 / stamp 구간의 15 Hz 프레임): "
              + " ".join(f"{r[-1]}:{k[:5]} {v * 100:.1f}%" for (r, k), v in recv.items()))
        lat = [x[0] - x[5] for v in node.img.values() for x in v]
        print(f"  RTF (/clock 증가 / Isaac 보낸 시각) {rtf:.3f}, 수신 {wall:.1f} s, 영상 콜백 {n_cb / wall:.1f}/s, "
              f"영상 전달 지연(받은 − 보낸) 중앙 {np.median(lat) * 1000:.1f} ms · 최대 {max(lat) * 1000:.1f} ms")
        check("수신율 ≥ 95%", all(v >= 0.95 for v in recv.values()), f"최소 {min(recv.values()) * 100:.1f}%")

        # 3. encoding·크기
        enc_want = {"rgb": "rgb8", "depth": "32FC1", "semantic_segmentation": "32SC1"}
        bad = {f"{r}/{k}": {x[2:5] for x in v} for (r, k), v in node.img.items()
               if {x[2:5] for x in v} != {(enc_want[k], 848, 480)}}
        check("encoding rgb8 / 32FC1 / 32SC1, 848 × 480", not bad, str(bad) if bad else "")

        # 4. camera_info K
        _, intr = L.intrinsics_from_cam_cfg(L.read_yaml(L.CONFIG_DIR / "crate_cam.yaml"))
        ks = {r: list(node.info[r][-1][1].k) if node.info[r] else None for r in ROBOTS}
        ok = all(k is not None and abs(k[0] - intr.fx) < 0.01 and abs(k[4] - intr.fy) < 0.01
                 and abs(k[2] - 423.5) < 0.01 and abs(k[5] - 239.5) < 0.01 for k in ks.values())
        check("camera_info K = 612.33 / 423.5 / 239.5", ok,
              " ".join(f"{r}: fx {k[0]:.3f} fy {k[4]:.3f} cx {k[2]} cy {k[5]}" for r, k in ks.items() if k))

        # 5. stamp: 같은 렌더의 세 영상이 같은 stamp. Isaac이 보낼 때의 /clock과 차이 (+ = 영상 stamp가 늦음)
        for r in ROBOTS:
            sets = [{round(s, 6) for _, s, *_ in node.img[(r, k)]} for k in RB.CAMERA_TOPICS]
            common = set.intersection(*sets)
            frac = len(common) / max(len(sets[0]), 1)
            check(f"{r} 컬러·깊이·semantic 같은 stamp", frac >= 0.9, f"공통 stamp {len(common)} / 컬러 {len(sets[0])}")
        d_img = np.array([x[1] - clock_at(node.clock, x[5]) for v in node.img.values() for x in v])
        d_gt = np.array([s - clock_at(node.clock, w) for v in node.gt.values() for w, s, _ in v])
        d_img, d_gt = d_img[np.isfinite(d_img)], d_gt[np.isfinite(d_gt)]
        diffs = np.abs(np.r_[d_img, d_gt])
        check("stamp − 보낼 때의 /clock < 0.1 s", diffs.size and diffs.max() < 0.1,
              f"영상 {d_img.min() * 1000:+.1f}~{d_img.max() * 1000:+.1f} ms (중앙 {np.median(d_img) * 1000:+.1f}, "
              f"0이 아닌 것 {np.mean(np.abs(d_img) > 1e-4) * 100:.1f}%), "
              f"정답 pose {d_gt.min() * 1000:+.1f}~{d_gt.max() * 1000:+.1f} ms ({diffs.size}개)")

        # 6. 정답 pose
        det = []
        ok = True
        for n, (ex, ey) in EXPECT_POSE.items():
            if not node.gt[n]:
                ok = False
                det.append(f"{n}: 없음")
                continue
            m = node.gt[n][-1][2]
            p = m.pose.position
            err = math.hypot(p.x - ex, p.y - ey)
            ok &= m.header.frame_id == "map" and err < 0.005 and abs(p.z) < 0.005
            det.append(f"{n}: {m.header.frame_id} ({p.x:+.4f}, {p.y:+.4f}, {p.z:+.4f}) 오차 {err * 1000:.2f} mm")
        check("정답 pose /sim/ground_truth/*/pose", ok, "; ".join(det))

        # 7. 상태 토픽
        vals = {f"{r}/{st}": node.status.get((r, st)) for r in ROBOTS for st in RB.STATUS_TOPICS}
        check("상태 토픽 = true (정지·상자 잠금·주행 잠금)", all(v is True for v in vals.values()), str(vals))
        check("정지 중 mir_moved 없음", all(v == 0 for v in node.moved.values()), str(node.moved))

        # 8. DDS를 거친 깊이 + 받은 K + YAML 장착 → 빈 robot_b 상자 T0
        cam_cfg = L.read_yaml(L.CONFIG_DIR / "crate_cam.yaml")
        crate = CrateGeometry(*L.crate_inner_from_config(L.read_yaml(L.CONFIG_DIR / "crate_type.yaml")))
        dm = node.last[("robot_b", "depth")]
        info = node.info["robot_b"][-1][1]
        depth = depth_to_m(dm.encoding, dm.height, dm.width, dm.step, dm.data, is_bigendian=bool(dm.is_bigendian))
        model = CameraModel(Intrinsics.from_k(list(info.k), info.width, info.height), L.camera_pose_seat(cam_cfg, "robot_b"))
        pts = model.backproject(depth)
        m_floor = (np.abs(pts[..., 0]) < crate.inner_x / 2 - 0.02) & (np.abs(pts[..., 1]) < crate.inner_y / 2 - 0.02) \
            & (np.abs(pts[..., 2]) < 0.015)
        fz = pts[..., 2][m_floor]
        rms = float(np.sqrt(np.mean(fz ** 2)))
        t0 = check_empty_crate(pts.reshape(-1, 3), crate, camera_position=model.position)
        walls = {w.name: round(w.shift * 1000, 2) for w in t0.walls if w.checked}
        check("ROS 깊이로 robot_b 빈 상자 T0", rms < 0.001 and t0.ok,
              f"바닥 z RMS {rms * 1000:.3f} mm (점 {fz.size}), T0 {t0.error_code or 'ok'}, 벽 밀림 mm {walls}")

        # 9. semantic: 라벨표의 strawberry id 픽셀이 robot_a 영상에 있음
        lab = {}
        try:
            raw = json.loads(node.labels.get("robot_a", "{}"))
            lab = {int(k): v.get("class") for k, v in raw.items() if k.isdigit() and isinstance(v, dict)}
        except (ValueError, AttributeError):
            pass
        ids = [k for k, v in lab.items() if v == "strawberry"]
        sm = node.last[("robot_a", "semantic_segmentation")]
        sem = image_to_array(sm.encoding, sm.height, sm.width, sm.step, sm.data, bool(sm.is_bigendian))
        n_px = int(np.isin(sem, ids).sum()) if ids else 0
        check("semantic 라벨표·딸기 픽셀 (robot_a)", bool(ids) and n_px > 0,
              f"라벨 {lab}, strawberry id {ids} → berry_semantic_ids, 딸기 픽셀 {n_px}")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        stop_isaac(proc)

    n_ok = sum(results)
    print(f"\n{n_ok}/{len(results)} 통과", flush=True)
    return 0 if n_ok == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
