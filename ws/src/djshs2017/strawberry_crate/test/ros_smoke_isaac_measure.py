#!/usr/bin/env python3
"""Isaac 장면 + 측정 노드 단독 시험 (I3, 설계 6.3 DV5). pytest가 모으지 않도록 이름이 test_로 시작하지 않는다.

Isaac(run_crate_scene.sh --ros --headless --berry-pool 40)을 띄우고, 노드는 mask_source마다
crate_system.launch.py로 다시 띄운다 (임시 설정 폴더, Fast DDS A안). 딸기는 /sim/crate_test/cmd로 놓고,
판정은 언제나 Isaac 정답(놓은 뒤 실제 위치)과 비교한다.

단계 (--phase, 쉼표)
    t0    빈 상자 A·B BASELINE, noise_k 0/3/5 → success, 구역 높이 ±5 mm
    t1    k마다 BASELINE → 배치 L1~L4 → PRE_SELECT 3번 → 명확 구역·명확 빈 구역 ±5 mm
    t2    PRE_SELECT → 놓기 → POST_PLACE: 목표 / 옆 구역 / 안 놓음 / 쌓기 → 정답과 같은 판정 (k = 3)
    fill  BASELINE → [RESERVE → 놓기 → POST_PLACE → COMMIT] → CRATE_FULL (k = 3)
    pose  crate_pose_provider: 패키지 설정(보고만)과 장면 값 설정 → 팔 기준 상자 위치 1 mm, 0.1°
    hsv   t1 배치의 컬러·semantic으로 HSV 마스크 IoU (보고만, 첫 mask_source 실행에서)

    source /opt/ros/jazzy/setup.bash && source <ws>/install/setup.bash
    python3 test/ros_smoke_isaac_measure.py                               # 전부 (15분 정도)
    python3 test/ros_smoke_isaac_measure.py --phase t0 --masks gt_semantic --ks 0

결과 마지막 줄 n/m 통과. 상세 JSON: isaac/out/i3/measure_<시각>.json
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, PKG_ROOT / "isaac", PKG_ROOT / "test"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import isaac_crate_client as IC  # noqa: E402

os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = IC.LARGE_PROFILE  # rclpy를 불러오기 전에

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import yaml  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue  # noqa: E402
from rcl_interfaces.srv import SetParameters  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from std_msgs.msg import Empty, String  # noqa: E402

from strawberry_crate.core.camera_model import Intrinsics  # noqa: E402
from strawberry_crate.crate_setup import load_crate_setup  # noqa: E402
from strawberry_crate.frame_io import image_to_array  # noqa: E402
from strawberry_crate_msgs.srv import MeasureCrate, ReserveSlot  # noqa: E402

M = MeasureCrate.Request
Z = ReserveSlot.Request
TOL = 0.005
ROBOT = "robot_a"
SHARE = Path(subprocess.run(["ros2", "pkg", "prefix", "strawberry_crate"], capture_output=True, text=True,
                            check=True).stdout.strip()) / "share" / "strawberry_crate"
LAYOUTS = {  # 이름 → 놓기 명령 목록 (구역, offset, on_top)
    "L1 구역 2·7·12에 하나씩": [(2, (0, 0), False), (7, (0, 0), False), (12, (0, 0), False)],
    "L2 구역 6에 둘 나란히": [(6, (-0.025, 0.0), False), (6, (0.025, 0.0), False)],
    "L3 구역 7에 쌓기": [(7, (0, 0), False), (7, (0, 0), True)],
    "L4 구역 7·8 경계": [(7, "edge+x", False)],
}


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--phase", default="t0,t1,t2,fill,pose,hsv")
    ap.add_argument("--masks", default="gt_semantic,hsv")
    ap.add_argument("--ks", default="0,3,5", help="t0·t1 noise_k")
    ap.add_argument("--repeats", type=int, default=3, help="t1 배치마다 PRE_SELECT 횟수")
    ap.add_argument("--fill-max", type=int, default=80)
    ap.add_argument("--gui", action="store_true", help="Isaac 창을 띄워 딸기가 놓이는 모습을 본다 (기본은 창 없이)")
    ap.add_argument("--step-delay", type=float, default=0.0, help="딸기를 놓은 뒤 기다리는 시간 [s] (--gui에서 눈으로 따라가기)")
    ap.add_argument("--pool", type=int, default=80, help="Isaac 딸기 풀 개수 (채우기가 CRATE_FULL 전에 바닥나지 않게)")
    return ap.parse_args()


# ---------------------------------------------------------------------------
# 도우미
# ---------------------------------------------------------------------------
def rpy_matrix(rpy) -> np.ndarray:
    r, p, y = (float(v) for v in rpy)
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def xyz_rpy(cfg) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(cfg.get("rpy_rad", [0, 0, 0]))
    t[:3, 3] = cfg["xyz_m"]
    return t


def pose_to_matrix(p) -> np.ndarray:
    x, y, z, w = p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w
    t = np.eye(4)
    t[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    t[:3, 3] = [p.position.x, p.position.y, p.position.z]
    return t


MIN_FRACTION = 0.2  # 딸기 꼭짓점의 이 비율 이상이 든 구역은 "그 구역에 있음"으로 인정 (경계에 걸친 딸기)


def expected_t2(target: int, placed: dict | None) -> tuple[str, int, set[int]]:
    """정답 → (기대 판정, 기대 구역, 인정 구역). placed = 놓은 딸기 정답 (안 놓았으면 None).

    기대 판정은 중심 구역 기준. 딸기가 두 구역에 걸치면 꼭짓점 비율 MIN_FRACTION 이상인 구역도 맞는 답으로 본다.
    """
    if placed is None or placed["zone"] < 0 and not placed.get("zone_fraction"):
        return "NOT_FOUND", -1, set()
    acc = {int(z) for z, f in placed.get("zone_fraction", {}).items() if f >= MIN_FRACTION}
    if placed["zone"] >= 0:
        acc.add(placed["zone"])
    if placed["zone"] == target:
        return "OCCUPIED", target, acc
    return "ROLLED", placed["zone"], acc


def judge_t2(target: int, placed: dict | None, res) -> str:
    """'correct' / 'conservative'(UNCERTAIN·QUARANTINED) / 'wrong'."""
    exp, _, acc = expected_t2(target, placed)
    got = res.placement_result if res is not None else ""
    if got in ("UNCERTAIN", "QUARANTINED"):
        return "conservative"
    if got == "NOT_FOUND":
        return "correct" if exp == "NOT_FOUND" else "wrong"
    if got == "OCCUPIED":
        return "correct" if target in acc else "wrong"
    if got == "ROLLED":
        return "correct" if res.detected_zone_index in acc and res.detected_zone_index != target else "wrong"
    return "wrong"


class Probe:
    def __init__(self, node, spin) -> None:
        self.node, self.spin = node, spin
        self.measure = {r: node.create_client(MeasureCrate, f"/{r}/measure_crate") for r in ("robot_a", "robot_b")}
        self.zone = node.create_client(ReserveSlot, "/farm/reserve_slot")
        self.ext = {r: node.create_publisher(Empty, f"/{r}/crate_external_placement", 10) for r in ("robot_a", "robot_b")}
        self.params = {r: node.create_client(SetParameters, f"/{r}/depth_noise_injector/set_parameters")
                       for r in ("robot_a", "robot_b")}
        self.n = 0
        self.frames: dict[str, list] = {"rgb": [], "sem": [], "depth": [], "clean": []}
        self.labels: dict[float, dict[int, str]] = {}
        self.poses: dict[str, PoseStamped] = {}
        self.pose_status: dict[str, str] = {}
        q = qos_profile_sensor_data
        node.create_subscription(Image, f"/{ROBOT}/crate_cam/color/image_raw", lambda m: self._img("rgb", m), q)
        node.create_subscription(Image, f"/{ROBOT}/crate_cam/semantic_segmentation", lambda m: self._img("sem", m), q)
        node.create_subscription(String, f"/{ROBOT}/crate_cam/semantic_labels", self._labels, 10)
        node.create_subscription(Image, f"/{ROBOT}/crate_cam/aligned_depth_to_color/image_raw",
                                 lambda m: self._img("depth", m), q)
        node.create_subscription(Image, f"/{ROBOT}/crate_cam/aligned_depth_to_color/image_raw_clean",
                                 lambda m: self._img("clean", m), q)
        node.create_subscription(PoseStamped, "/sim/ground_truth/harvest/pose",
                                 lambda m: self.poses.__setitem__("harvest", m), q)
        for r in ("robot_a", "robot_b"):
            node.create_subscription(PoseStamped, f"/{r}/crate_pose_in_arm", lambda m, k=r: self.poses.__setitem__(k, m), 10)
            node.create_subscription(String, f"/{r}/crate_pose_status",
                                     lambda m, k=r: self.pose_status.__setitem__(k, m.data), 10)

    def _img(self, kind, m) -> None:
        st = round(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 6)
        self.frames[kind].append((st, m))
        del self.frames[kind][:-8]

    def _labels(self, m) -> None:
        d = json.loads(m.data)
        ts = d.get("time_stamp", {})
        st = round(ts.get("sec", 0) + ts.get("nanosec", 0) * 1e-9, 6)
        self.labels[st] = {int(k): v.get("class") for k, v in d.items() if k.isdigit() and isinstance(v, dict)}
        for old in sorted(self.labels)[:-30]:
            del self.labels[old]

    def call(self, cli, req, timeout=30.0):
        if not cli.wait_for_service(timeout_sec=20.0):
            return None
        fut = cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            self.spin(0.02)
        return fut.result() if fut.done() else None

    def rid(self, tag: str) -> str:
        self.n += 1
        return f"i3-{tag}-{self.n}"

    def meas(self, robot, reason, crate_id, target=-1, tag="m"):
        return self.call(self.measure[robot], M(reason=reason, request_id=self.rid(tag), crate_id=crate_id,
                                                target_zone_index=target, timeout_sec=5.0))

    def fresh_pre_select(self, robot, crate_id):
        """손으로 놓은 것처럼 외부 적재 알림 → 저장된 높이맵 재사용 없이 새로 잰다."""
        self.ext[robot].publish(Empty())
        self.spin(0.3)
        return self.meas(robot, M.PRE_SELECT, crate_id, tag="t1")

    def set_k(self, k: float) -> bool:
        ok = True
        for r, cli in self.params.items():
            req = SetParameters.Request(parameters=[Parameter(name="k", value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(k)))])
            res = self.call(cli, req)
            ok &= res is not None and all(x.successful for x in res.results)
        self.spin(0.7)  # 바뀐 k로 만든 프레임만 남도록 (max_frame_age 0.5 s)
        return ok

    def depth_noise(self, timeout=3.0):
        """같은 stamp의 노이즈 깊이·깨끗한 깊이 → (차이 RMS mm, 노이즈 쪽 무효 비율)."""
        self.frames["depth"].clear()
        self.frames["clean"].clear()
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            clean = dict(self.frames["clean"])
            for s, m in reversed(self.frames["depth"]):
                if s in clean:
                    c = clean[s]
                    a = image_to_array(m.encoding, m.height, m.width, m.step, m.data).astype(float)
                    b = image_to_array(c.encoding, c.height, c.width, c.step, c.data).astype(float)
                    if m.encoding == "16UC1":
                        a *= 0.001
                    if c.encoding == "16UC1":
                        b *= 0.001
                    ok = np.isfinite(a) & (a > 0) & np.isfinite(b) & (b > 0)
                    d = np.abs(a - b)[ok]
                    # (|Δ| 중앙값 mm, 무효가 된 비율, |Δ| 95% mm) — RMS는 경계 튐 몇 점에 끌려가서 쓰지 않음
                    return (float(np.median(d) * 1000), float(1 - ok.sum() / max((b > 0).sum(), 1)),
                            float(np.percentile(d, 95) * 1000))
            self.spin(0.05)
        return None

    def frame_pair_after(self, t_sim: float, timeout=3.0):
        """t_sim 이후 stamp가 같은 컬러·semantic + 그 stamp의 라벨표."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            sem = {s: m for s, m in self.frames["sem"] if s >= t_sim}
            for s, m in reversed(self.frames["rgb"]):
                if s in sem and s in self.labels:
                    return m, sem[s], self.labels[s]
            self.spin(0.05)
        return None


def heights(res) -> np.ndarray:
    return np.array(res.map.zone_height_m, dtype=float) if res is not None else np.array([])


def compare_t1(h: np.ndarray, gt: dict) -> dict:
    """정답 구역 표와 측정 높이 비교."""
    out = {"berry": [], "empty": [], "unknown_berry": [], "unknown_empty": [], "boundary": []}
    for zs, g in gt["zones"].items():
        z = int(zs)
        v = h[z] if z < len(h) else float("nan")
        if not g["clear"]:
            out["boundary"].append((z, None if math.isnan(v) else v - g["height_m"]))
            continue
        kind = "berry" if g["berry"] >= 0 else "empty"
        if math.isnan(v):
            out[f"unknown_{kind}"].append(z)
        else:
            out[kind].append((z, v - g["height_m"]))
    return out


def worst(pairs) -> float:
    return max((abs(e) for _, e in pairs), default=0.0)


# ---------------------------------------------------------------------------
def main() -> int:  # noqa: C901 — 단계를 한 곳에서 차례로
    args = parse_args()
    phases = set(args.phase.split(","))
    masks = [m for m in args.masks.split(",") if m]
    ks = [float(k) for k in args.ks.split(",") if k]
    results: list[bool] = []
    record: dict = {"args": vars(args), "phases": {}}

    def check(name, ok, detail=""):
        results.append(bool(ok))
        print(f"{'PASS' if ok else 'FAIL'} {name} {detail}", flush=True)

    out_dir = PKG_ROOT / "isaac" / "out" / "i3"
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    isaac_log = out_dir / f"isaac_{stamp}.log"
    print(f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}, 단계 {sorted(phases)}, mask {masks}, k {ks}\n"
          f"Isaac 로그: {isaac_log}", flush=True)
    isaac = IC.start_isaac(["--berry-pool", str(args.pool), "--view-robot", ROBOT], isaac_log, headless=not args.gui)
    rclpy.init()
    node = rclpy.create_node("isaac_measure_probe")

    def spin(sec):
        t0 = time.monotonic()
        while True:
            rclpy.spin_once(node, timeout_sec=0.01)
            if time.monotonic() - t0 >= sec:
                break

    client = IC.CrateTestClient(node, spin)
    probe = Probe(node, spin)
    grid_setup = load_crate_setup(SHARE / "config", ROBOT)
    zones = grid_setup.grid.zones
    launch = None
    tmp = Path(tempfile.mkdtemp(prefix="i3_cfg_"))

    def place(robot, zone, off=(0, 0), on_top=False):
        if off == "edge+x":
            c7, c8 = zones[zone].cell, zones[zone + 1].cell
            off = (((c7.xmax + c8.xmin) / 2) - zones[zone].center[0], 0.0)
        rr = client.send({"op": "place", "robot": robot, "zone": zone, "offset": list(off), "on_top": on_top})
        if args.step_delay > 0:
            spin(args.step_delay)
        return rr

    def gt_now(robot=ROBOT):
        r = client.send({"op": "query", "robot": robot})
        return r["robots"][robot] if r else None

    def clear():
        r = client.send({"op": "clear"})
        return r is not None and r["ok"]

    def make_config(mask: str, straw_id: int) -> Path:
        d = tmp / mask
        if d.exists():
            shutil.rmtree(d)
        shutil.copytree(SHARE / "config", d)
        seg = yaml.safe_load((d / "crate_segmenter.yaml").read_text(encoding="utf-8"))
        seg["mask_source"] = mask
        seg["berry_semantic_ids"] = [straw_id]
        (d / "crate_segmenter.yaml").write_text(yaml.safe_dump(seg, allow_unicode=True, sort_keys=False), encoding="utf-8")
        return d

    def start_launch(cfg_dir: Path, mask: str) -> subprocess.Popen:
        log = open(out_dir / f"launch_{mask}_{stamp}.log", "w", encoding="utf-8")  # noqa: SIM115
        cmd = ["ros2", "launch", "strawberry_crate", "crate_system.launch.py", "sim:=true", "noise_k:=3.0",
               f"config_dir:={cfg_dir}", f"fastdds_profile:={IC.LARGE_PROFILE}", "pose_provider:=false"]
        return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def stop_launch(p: subprocess.Popen) -> None:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)  # launch에만 (그룹 전체에 보내면 노드가 두 번 받음)
            try:
                p.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait(timeout=10)

    try:
        ok = IC.wait_log(isaac_log, "ROS 2 발행 중", 300, isaac, spin) and client.wait_ready()
        check(f"Isaac 시작 (딸기 풀 {args.pool}, 명령 채널)", ok, f"Isaac 종료 코드 {isaac.poll()}")
        if not ok:
            return 1
        # strawberry semantic id: 딸기 하나를 놓고 같은 stamp 라벨표에서 읽는다 (설계 결정 A안)
        r = place(ROBOT, 7)
        pair = probe.frame_pair_after(r["sim_time"]) if r else None
        straw = [k for k, v in pair[2].items() if v == "strawberry"] if pair else []
        check("semantic 라벨표에서 strawberry id", len(straw) == 1, f"라벨 {pair[2] if pair else None}")
        straw_id = straw[0] if straw else 3
        clear()

        # ---- pose ----------------------------------------------------------
        if "pose" in phases:
            q = gt_now()
            seat_world = {k: np.array(v) for k, v in (client.send({"op": "query", "robot": ROBOT}) or {})
                          .get("crate_seat_world", {}).items()}
            pkg_path = SHARE / "config" / "crate_pose.yaml"  # 설치된 패키지 설정 그대로 (2026-12-11부터 장면 값)
            pkg_cfg = yaml.safe_load(pkg_path.read_text(encoding="utf-8"))
            seat_xyz = {r: pkg_cfg["robots"][r]["base_to_crate_seat"]["xyz_m"] for r in ("robot_a", "robot_b")}
            pose_rec = {}
            for label, path in ((f"패키지 crate_pose.yaml, base_to_crate_seat {seat_xyz['robot_a']}", pkg_path),):
                cfg = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
                probe.poses.pop("robot_a", None)
                probe.poses.pop("robot_b", None)
                lg = open(out_dir / f"pose_{stamp}.log", "a", encoding="utf-8")  # noqa: SIM115
                pp = subprocess.Popen(["ros2", "run", "strawberry_crate", "crate_pose_provider", "--ros-args",
                                       "-p", "use_sim_time:=true", "-p", f"config_file:={path}"],
                                      stdout=lg, stderr=subprocess.STDOUT, start_new_session=True)
                spin(2.0)  # 앞 실행에서 큐에 남은 메시지를 받아 버린다
                probe.poses.pop("robot_a", None)
                probe.poses.pop("robot_b", None)
                t0 = time.monotonic()
                while time.monotonic() - t0 < 20 and not ({"robot_a", "robot_b"} <= set(probe.poses)):
                    spin(0.1)
                spin(1.0)
                errs = {}
                for r in ("robot_a", "robot_b"):
                    if r not in probe.poses or "harvest" not in probe.poses:
                        errs[r] = None
                        continue
                    t_arm = pose_to_matrix(probe.poses["harvest"].pose) @ xyz_rpy(cfg["harvest_base_to_arm"])
                    expect = np.linalg.inv(t_arm) @ seat_world[r]
                    got = pose_to_matrix(probe.poses[r].pose)
                    d = np.linalg.inv(expect) @ got
                    errs[r] = (float(np.linalg.norm(got[:3, 3] - expect[:3, 3])) * 1000,
                               math.degrees(math.acos(float(np.clip((np.trace(d[:3, :3]) - 1) / 2, -1, 1)))),
                               (got[:3, 3] - expect[:3, 3]).round(4).tolist())
                os.killpg(pp.pid, signal.SIGINT)  # ros2 run + 노드 프로세스
                try:
                    pp.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(pp.pid, signal.SIGKILL)
                pose_rec[label] = {"errors": errs, "status": dict(probe.pose_status)}
                det = "; ".join(f"{r}: {'없음' if e is None else f'{e[0]:.2f} mm {e[1]:.3f}° 차이 {e[2]}'}"
                                for r, e in errs.items())
                check(f"팔 기준 상자 위치 = Isaac 정답 ({label})",
                      all(e is not None and e[0] < 1.0 and e[1] < 0.1 for e in errs.values()), det)
            record["phases"]["pose"] = pose_rec

        need_nodes = phases & {"t0", "t1", "t2", "fill", "hsv"}
        for mi, mask in enumerate(masks if need_nodes else []):
            cfg_dir = make_config(mask, straw_id)
            launch = start_launch(cfg_dir, mask)
            ready = all(probe.measure[r].wait_for_service(timeout_sec=30.0) for r in probe.measure) \
                and probe.zone.wait_for_service(timeout_sec=30.0)
            spin(2.0)
            check(f"[{mask}] 노드 launch (측정 A·B, 노이즈 주입, zone_manager)", ready,
                  f"설정 {cfg_dir.name}: mask_source={mask}, berry_semantic_ids=[{straw_id}]")
            if not ready:
                stop_launch(launch)
                continue
            rec = record["phases"].setdefault(f"mask_{mask}", {})

            # ---- t0 --------------------------------------------------------
            if "t0" in phases and mi == 0:
                clear()
                rows = []
                noise_rms = {}
                for k in ks:
                    k_ok = probe.set_k(k)
                    dn = probe.depth_noise()
                    noise_rms[k] = dn
                    print(f"  깊이 노이즈 k={k:g}: |노이즈 − 깨끗한 깊이| 중앙값 "
                          f"{dn[0] if dn else float('nan'):.3f} mm, 95% {dn[2] if dn else float('nan'):.2f} mm, "
                          f"무효 비율 {dn[1] * 100 if dn else float('nan'):.2f}%", flush=True)
                    for r in ("robot_a", "robot_b"):
                        res = probe.meas(r, M.BASELINE, f"crate-t0-{r}-{k:g}", tag="t0")
                        # BASELINE 높이는 같은 측정으로 만든 편향을 빼므로 0이다 → 빈 상자를 다시 재서 확인
                        pre = probe.fresh_pre_select(r, f"crate-t0-{r}-{k:g}") if res is not None and res.success else None
                        h = heights(pre)
                        valid = h[~np.isnan(h)]
                        ok = k_ok and res is not None and res.success and pre is not None and pre.success \
                            and not pre.map.reused and valid.size and np.abs(valid).max() <= TOL
                        rows.append({"k": k, "robot": r, "success": bool(res and res.success),
                                     "error": res.error_code if res else "응답 없음", "message": res.message if res else "",
                                     "pre_heights_mm": (h * 1000).round(2).tolist(),
                                     "max_abs_mm": float(np.abs(valid).max() * 1000) if valid.size else None,
                                     "unknown": int(np.isnan(h).sum())})
                        check(f"T0 BASELINE {r} k={k:g}", ok,
                              f"BASELINE {res.error_code or 'ok' if res else '응답 없음'} ({res.message if res else ''}), "
                              f"k 설정 {k_ok}; 다시 잰 빈 상자 |h| 최대 "
                              f"{np.abs(valid).max() * 1000 if valid.size else float('nan'):.2f} mm, "
                              f"UNKNOWN {int(np.isnan(h).sum())}, {pre.error_code if pre else '응답 없음'}")
                rec["t0"] = rows
                rec["depth_noise"] = {str(k): v for k, v in noise_rms.items()}
                vals = [(k, v[0]) for k, v in noise_rms.items() if v is not None]
                ok = len(vals) == len(ks) and all((v < 0.05) if k == 0 else (v > 0.1) for k, v in vals) \
                    and all(a[1] < b[1] for a, b in zip(sorted(vals), sorted(vals)[1:]))
                check("노이즈 주입이 k대로 들어감 (|image_raw − image_raw_clean| 중앙값)", ok,
                      ", ".join(f"k={k:g}: {v:.3f} mm" for k, v in sorted(vals)))

            # ---- t1 (+ hsv) ------------------------------------------------
            if "t1" in phases or ("hsv" in phases and mi == 0):
                t1_rows, hsv_rows = [], []
                hsv_seg = None
                for k in (ks if "t1" in phases else [3.0]):
                    probe.set_k(k)
                    clear()
                    crate = f"crate-t1-{mask}-{k:g}"
                    base = probe.meas(ROBOT, M.BASELINE, crate, tag="t1base")
                    if base is None or not base.success:
                        check(f"[{mask}] T1 k={k:g} BASELINE", False, base.error_code if base else "응답 없음")
                        continue
                    for name, cmds in LAYOUTS.items():
                        clear()
                        last = None
                        for zone, off, top in cmds:
                            last = place(ROBOT, zone, off, top)
                        gt = gt_now()
                        if "t1" in phases:
                            errs, unk_b, unk_e, bnd, raw = [], [], [], [], []
                            for i in range(args.repeats):
                                res = probe.fresh_pre_select(ROBOT, crate)
                                if res is None or not res.success or res.map.reused:
                                    errs.append(None)
                                    raw.append({"error": res.error_code if res else "응답 없음",
                                                "reused": bool(res and res.map.reused)})
                                    continue
                                cmp = compare_t1(heights(res), gt)
                                errs.append(cmp)
                                unk_b += cmp["unknown_berry"]
                                unk_e += cmp["unknown_empty"]
                                bnd += [e for _, e in cmp["boundary"] if e is not None]
                                raw.append({"heights_mm": (heights(res) * 1000).round(2).tolist(),
                                            "uncertain": res.map.uncertain, "berries": res.map.berry_instance_count})
                            good = [e for e in errs if e is not None]
                            wb = max((worst(e["berry"]) for e in good), default=float("nan"))
                            we = max((worst(e["empty"]) for e in good), default=float("nan"))
                            nb = sum(len(e["berry"]) for e in good)
                            ok = len(good) == args.repeats and (nb == 0 or wb <= TOL) and we <= TOL and not unk_b
                            gt_z = {z: round(g["height_m"] * 1000, 1) for z, g in gt["zones"].items() if g["berry"] >= 0}
                            report = check if nb > 0 else (lambda n, o, d: print(f"  (보고, 명확한 딸기 구역 없음) {n} {d}",
                                                                                  flush=True))
                            report(f"[{mask}] T1 k={k:g} {name}", ok,
                                  f"딸기 구역 최대 오차 {wb * 1000:.2f} mm ({nb}개), 빈 구역 최대 {we * 1000:.2f} mm, "
                                  f"딸기 구역 UNKNOWN {len(unk_b)}, 빈 구역 UNKNOWN {len(unk_e)}, "
                                  f"경계 구역 오차 {[round(e * 1000, 1) for e in bnd][:6]} mm, 정답 mm {gt_z}, "
                                  f"측정 {len(good)}/{args.repeats}")
                            t1_rows.append({"k": k, "layout": name, "gt": gt, "measures": raw,
                                            "max_berry_err_mm": wb * 1000, "max_empty_err_mm": we * 1000})
                        if "hsv" in phases and mi == 0 and k == (ks[0] if "t1" in phases else 3.0):
                            pair = probe.frame_pair_after(last["sim_time"]) if last else None
                            if pair is not None:
                                rgb_m, sem_m, lab = pair
                                if hsv_seg is None:
                                    hcfg = load_crate_setup(SHARE / "config", ROBOT)
                                    info = Intrinsics.from_k([612.3337640816779, 0, 423.5, 0, 612.3337640816779, 239.5, 0, 0, 1], 848, 480)
                                    cam = hcfg.camera(info)
                                    import copy as _c
                                    hc = _c.deepcopy(hcfg.segmenter_cfg)
                                    hc["mask_source"] = "hsv"
                                    from strawberry_crate.core.crate_segmenter import segmenter_from_config
                                    hsv_seg = segmenter_from_config(hc, cam, hcfg.crate)
                                rgb = image_to_array(rgb_m.encoding, rgb_m.height, rgb_m.width, rgb_m.step, rgb_m.data)
                                sem = image_to_array(sem_m.encoding, sem_m.height, sem_m.width, sem_m.step, sem_m.data)
                                sids = [k2 for k2, v in lab.items() if v == "strawberry"]
                                cids = [k2 for k2, v in lab.items() if v == "calyx"]
                                gtm = np.isin(sem, sids) & hsv_seg.opening
                                hm = hsv_seg.segment(rgb=rgb).mask
                                inter, union = int((gtm & hm).sum()), int((gtm | hm).sum())
                                hsv_rows.append({"layout": name, "iou": inter / union if union else float("nan"),
                                                 "precision": inter / hm.sum() if hm.sum() else float("nan"),
                                                 "recall": inter / gtm.sum() if gtm.sum() else float("nan"),
                                                 "gt_px": int(gtm.sum()), "hsv_px": int(hm.sum()),
                                                 "calyx_as_berry_px": int((hm & np.isin(sem, cids)).sum())})
                                np.save(out_dir / f"hsv_{stamp}_{len(hsv_rows)}_rgb.npy", rgb)
                                np.save(out_dir / f"hsv_{stamp}_{len(hsv_rows)}_sem.npy", sem)
                rec["t1"] = t1_rows
                if hsv_rows:
                    record["phases"]["hsv_iou"] = hsv_rows
                    for h in hsv_rows:
                        print(f"  (보고) HSV {h['layout']}: IoU {h['iou']:.3f}, 정밀도 {h['precision']:.3f}, "
                              f"재현율 {h['recall']:.3f}, 정답 {h['gt_px']} px, HSV {h['hsv_px']} px, "
                              f"꽃받침을 딸기로 {h['calyx_as_berry_px']} px", flush=True)

            # ---- t2 --------------------------------------------------------
            if "t2" in phases:
                probe.set_k(3.0)
                clear()
                crate = f"crate-t2-{mask}"
                base = probe.meas(ROBOT, M.BASELINE, crate, tag="t2base")
                rows = []
                # (이름, 목표, (놓을 구역, 쌓기) 또는 None, offset, 판정 확인 여부, 먼저 치우기)
                cases = [("목표 구역에 놓음", 7, (7, False), (0, 0), True, False),
                         ("옆 구역에 놓음", 2, (3, False), (0, 0), True, False),
                         ("안 놓음", 12, None, (0, 0), True, False),
                         ("쌓기", 7, (7, True), (0, 0), True, False),
                         # 옆자리 (I3 규칙): 구역 7에 첫째를 놓고, 같은 구역 옆 바닥에 둘째
                         ("옆자리 준비: 구역 7 첫째", 7, (7, False), (-0.025, 0.0), False, True),
                         ("옆자리: 구역 7 둘째", 7, (7, False), (0.025, 0.0), True, False)]
                for name, target, act, off, checked, clear_first in cases:
                    if clear_first:
                        clear()  # 치운 뒤에는 저장된 높이맵이 옛 딸기를 담고 있으므로 새로 잰다
                        pre = probe.fresh_pre_select(ROBOT, crate)
                    else:
                        pre = probe.meas(ROBOT, M.PRE_SELECT, crate, tag="t2pre")
                    placed = None
                    if act is not None:
                        rr = place(ROBOT, act[0], off, act[1])
                        placed = rr.get("placed") if rr else None
                    res = probe.meas(ROBOT, M.POST_PLACE, crate, target=target, tag="t2")
                    exp, exp_zone, acc = expected_t2(target, placed)
                    got = res.placement_result if res else "응답 없음"
                    verdict = judge_t2(target, placed, res)
                    ok = base is not None and base.success and pre is not None and pre.success and res is not None \
                        and verdict == "correct"
                    pl = (f"정답: 구역 {placed['zone']} (구역별 비율 {placed.get('zone_fraction')}), "
                          f"최저점 {placed['min_z_m'] * 1000:.1f} mm" if placed else "정답: 안 놓음")
                    detail = (f"{pl} → 기대 {exp}{'' if exp != 'ROLLED' else f' {exp_zone}'}; 결과 {got} "
                              f"구역 {res.detected_zone_index if res else None} (깊이 {res.depth_zone_index if res else None}, "
                              f"인스턴스 {res.instance_zone_index if res else None}) stacked {res.stacked if res else None} "
                              f"{res.error_code if res else ''} — {res.message if res else ''}")
                    if checked:
                        check(f"[{mask}] T2 {name} (목표 {target})", ok, detail)
                    else:
                        print(f"  (보고) [{mask}] T2 {name}: {verdict}; {detail}", flush=True)
                    rows.append({"case": name, "target": target, "placed": placed, "expected": exp, "result": got,
                                 "verdict": verdict, "message": res.message if res else "",
                                 "detected": res.detected_zone_index if res else None,
                                 "stacked": bool(res.stacked) if res else None})
                rec["t2"] = rows

            # ---- fill ------------------------------------------------------
            if "fill" in phases:
                probe.set_k(3.0)
                clear()
                crate = f"crate-fill-{mask}"
                base = probe.meas(ROBOT, M.BASELINE, crate, tag="fillbase")
                steps, wrong, cons, full, stale_run, n_side = [], 0, 0, False, 0, 0
                book_counts = [0] * len(zones)  # 시험이 COMMIT으로 보낸 구역별 개수 (장부가 세는 값과 같아야 함)
                last_status = None
                for it in range(args.fill_max):
                    rv = probe.call(probe.zone, Z(operation=Z.RESERVE, request_id=probe.rid("res"), task_id=f"fill-{it}",
                                                  robot_id=ROBOT, crate_id=crate, requested_slot_index=-1))
                    if rv is None:
                        break
                    last_status = rv.crate_after
                    if not rv.success:
                        if rv.error_code == "CRATE_FULL":
                            full = True
                            break
                        stale_run += 1
                        if stale_run > 3:
                            steps.append({"it": it, "reserve_error": rv.error_code})
                            break
                        probe.meas(ROBOT, M.PRE_SELECT, crate, tag="fillpre")
                        continue
                    stale_run = 0
                    zone = rv.slot_index
                    rr = place(ROBOT, zone)
                    if not rr or "POOL_EMPTY" in str(rr.get("error", "")):  # 풀 소진·응답 없음: 판정하지 않고 멈춤
                        steps.append({"it": it, "zone": zone, "place_error": rr.get("error") if rr else "응답 없음"})
                        print(f"    fill {it:2d}: 놓기 실패 {rr.get('error') if rr else '응답 없음'} → 채우기 중단", flush=True)
                        probe.call(probe.zone, Z(operation=Z.RELEASE, request_id=probe.rid("rel"), task_id=f"fill-{it}",
                                                 robot_id=ROBOT, crate_id=crate, reservation_token=rv.grant.token))
                        break
                    placed = rr.get("placed") if rr else None
                    res = probe.meas(ROBOT, M.POST_PLACE, crate, target=zone, tag="fillpost")
                    got = res.placement_result if res else "응답 없음"
                    exp, exp_zone, acc = expected_t2(zone, placed)
                    verdict = judge_t2(zone, placed, res)
                    cons += verdict == "conservative"
                    wrong += verdict == "wrong"
                    side = bool(res and got in ("OCCUPIED", "ROLLED") and res.depth_zone_index < 0)  # 옆자리 규칙만 이 경우
                    n_side += side
                    if got in ("OCCUPIED", "ROLLED"):
                        final = "OCCUPIED"
                    elif got in ("UNCERTAIN", "QUARANTINED"):
                        final = "QUARANTINED"
                    else:
                        final = ""
                    op = Z.COMMIT if final else Z.RELEASE
                    # COMMIT의 requested_slot_index = 실제 들어간 구역 (ROLLED면 판정 구역, 아니면 −1 = 예약 구역)
                    actual = int(res.detected_zone_index) if got == "ROLLED" else -1
                    cm = probe.call(probe.zone, Z(operation=op, request_id=probe.rid("com"), task_id=f"fill-{it}",
                                                  robot_id=ROBOT, crate_id=crate, reservation_token=rv.grant.token,
                                                  requested_slot_index=actual,
                                                  final_slot_state=final, quality_status="OK"))
                    if final == "OCCUPIED" and cm is not None and cm.success:
                        book_counts[zone if actual < 0 else actual] += 1
                    if cm is not None:
                        last_status = cm.crate_after
                    steps.append({"it": it, "zone": zone, "zone_height_mm": round(rv.slot_pose.pose.position.z * 1000, 1),
                                  "placed": placed, "result": got, "expected": exp, "verdict": verdict, "side": side,
                                  "detected": res.detected_zone_index if res else None,
                                  "commit": final or "RELEASE", "commit_ok": bool(cm and cm.success)})
                    print(f"    fill {it:2d}: 구역 {zone:2d} (높이 {rv.slot_pose.pose.position.z * 1000:5.1f} mm) → 정답 구역 "
                          f"{placed['zone'] if placed else None} 최저점 {placed['min_z_m'] * 1000 if placed else float('nan'):5.1f} mm, "
                          f"판정 {got} {res.detected_zone_index if res else ''}{' 옆자리' if side else ''} "
                          f"(기대 {exp}, 인정 구역 {sorted(acc)}) → {verdict}",
                          flush=True)
                gt = gt_now()
                n_in = len(gt["berries"]) if gt else 0
                layers = sum(1 for b in gt["berries"] if b["min_z_m"] > 0.010) if gt else 0
                zh = {z: round(g["height_m"] * 1000, 1) for z, g in gt["zones"].items()} if gt else {}
                st = last_status
                check(f"[{mask}] 채우기 → CRATE_FULL, 틀린 판정 0", base is not None and base.success and full and wrong == 0,
                      f"{len(steps)}번 놓기, CRATE_FULL {full}, 상자 안 딸기 {n_in}개 (위층 {layers}개), 틀린 판정 {wrong}, "
                      f"보수 판정(UNCERTAIN·QUARANTINED) {cons}, 옆자리 판정 {n_side}, loaded {st.loaded_count if st else None} "
                      f"격리 {st.quarantined_count if st else None} status {st.status if st else None}")
                true_counts = [0] * len(zones)
                for b in (gt["berries"] if gt else []):
                    if 0 <= b["zone"] < len(zones):
                        true_counts[b["zone"]] += 1
                print(f"  (보고) [{mask}] 수량: 장부 loaded {st.loaded_count if st else None} / capacity "
                      f"{st.capacity if st else None} / 상자 안 실제 딸기 {n_in} (격리 {st.quarantined_count if st else None})",
                      flush=True)
                print(f"  (보고) [{mask}] 구역별 개수 — 장부(COMMIT) {book_counts}, 정답(중심 구역) {true_counts}", flush=True)
                print(f"    정답 구역 높이 mm: {zh}", flush=True)
                rec["fill"] = {"steps": steps, "full": full, "wrong": wrong, "conservative": cons, "side": n_side,
                               "loaded": st.loaded_count if st else None, "capacity": st.capacity if st else None,
                               "book_zone_counts": book_counts, "true_zone_counts": true_counts,
                               "quarantined": st.quarantined_count if st else None,
                               "final_zone_heights_mm": zh, "berries_in_crate": n_in, "upper_layer": layers}

            stop_launch(launch)
            launch = None
    finally:
        if launch is not None:
            stop_launch(launch)
        node.destroy_node()
        rclpy.shutdown()
        IC.stop_process(isaac)
        shutil.rmtree(tmp, ignore_errors=True)
        path = out_dir / f"measure_{stamp}.json"
        path.write_text(json.dumps(record, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
        print(f"상세: {path}", flush=True)

    n_ok = sum(results)
    print(f"\n{n_ok}/{len(results)} 통과", flush=True)
    return 0 if n_ok == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
