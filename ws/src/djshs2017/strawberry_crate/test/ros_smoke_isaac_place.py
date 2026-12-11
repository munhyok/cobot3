#!/usr/bin/env python3
"""Isaac 딸기 놓기 명령 시험 (I3, 측정 노드 없이). pytest가 모으지 않도록 이름이 test_로 시작하지 않는다.

Isaac(run_crate_scene.sh --ros --headless --berry-pool 12)을 띄우고 /sim/crate_test/cmd로
조회·놓기·쌓기·다른 로봇·잘못된 명령·치우기를 보내 결과 JSON과 카메라 semantic 영상을 확인한다.

    source /opt/ros/jazzy/setup.bash && source <ws>/install/setup.bash
    python3 test/ros_smoke_isaac_place.py

Isaac 시작에 1~2분. 결과 마지막 줄 n/m 통과.
"""

from __future__ import annotations

import json
import math
import os
import sys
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
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from std_msgs.msg import String  # noqa: E402

import crate_scene_layout as L  # noqa: E402
from strawberry_crate.frame_io import image_to_array  # noqa: E402

POOL = 12
EXPECT_SEAT = {"robot_a": (1.0 - 0.004485, 0.0, 0.51), "robot_b": (-1.0 - 0.004485, 0.0, 0.51)}


def main() -> int:
    results = []

    def check(name, ok, detail=""):
        results.append(bool(ok))
        print(f"{'PASS' if ok else 'FAIL'} {name} {detail}", flush=True)

    log_path = PKG_ROOT / "isaac" / "out" / "ros_smoke_isaac_place.log"
    print(f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}\nIsaac 로그: {log_path}", flush=True)
    proc = IC.start_isaac(["--berry-pool", str(POOL)], log_path)
    rclpy.init()
    node = rclpy.create_node("isaac_place_probe")
    sem = {"robot_a": [], "robot_b": []}  # (stamp, {id: 픽셀 수})
    labels: dict[str, dict[float, dict[int, str]]] = {"robot_a": {}, "robot_b": {}}  # stamp → 라벨표
    straw_ids: set[int] = set()  # 실행 중 나온 strawberry id (바뀌는지)

    def on_sem(r, m):
        a = image_to_array(m.encoding, m.height, m.width, m.step, m.data, bool(m.is_bigendian))
        u, c = np.unique(a, return_counts=True)
        sem[r].append((round(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 6), dict(zip(u.tolist(), c.tolist()))))
        del sem[r][:-60]

    def on_labels(r, m):
        d = json.loads(m.data)
        ts = d.get("time_stamp", {})
        st = round(ts.get("sec", 0) + ts.get("nanosec", 0) * 1e-9, 6)
        tab = {int(k): v.get("class") for k, v in d.items() if k.isdigit() and isinstance(v, dict)}
        straw_ids.update(k for k, v in tab.items() if v == "strawberry")
        labels[r][st] = tab
        for old in sorted(labels[r])[:-60]:
            del labels[r][old]

    for r in sem:
        node.create_subscription(Image, f"/{r}/crate_cam/semantic_segmentation", lambda m, k=r: on_sem(k, m),
                                 qos_profile_sensor_data)
        node.create_subscription(String, f"/{r}/crate_cam/semantic_labels", lambda m, k=r: on_labels(k, m), 10)

    def spin(sec):
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            rclpy.spin_once(node, timeout_sec=0.02)

    def berry_px_after(r, t_sim):
        """결과 시각 이후 stamp의 semantic 프레임에서 딸기 픽셀 수. 라벨표는 같은 stamp 것 (없으면 None)."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:
            for st, counts in reversed(sem[r]):
                if st >= t_sim and st in labels[r]:
                    ids = [k for k, v in labels[r][st].items() if v == "strawberry"]
                    return sum(counts.get(k, 0) for k in ids)  # 라벨표에 strawberry가 없으면 0
            spin(0.05)
        return None

    client = IC.CrateTestClient(node, spin)
    try:
        ok = IC.wait_log(log_path, "ROS 2 발행 중", 300, proc, spin)
        check("Isaac 시작 (명령 채널)", ok and client.wait_ready(), f"Isaac 종료 코드 {proc.poll()}")
        if not ok:
            return 1

        # 1. 조회: 빈 상자, crate_seat 자세
        r = client.send({"op": "query", "robot": "robot_a"})
        z = r["robots"]["robot_a"]["zones"] if r else {}
        seat_err = {k: float(np.linalg.norm(np.array(r["crate_seat_world"][k])[:3, 3] - v)) * 1000
                    for k, v in EXPECT_SEAT.items()} if r else {}
        check("조회: 빈 상자·crate_seat world", r and r["ok"] and not r["robots"]["robot_a"]["berries"]
              and all(v["height_m"] == 0 and v["clear"] for v in z.values()) and max(seat_err.values()) < 1.0
              and r["pool_free"] == POOL,
              f"구역 {len(z)}개, seat 오차 mm {({k: round(v, 3) for k, v in seat_err.items()})}, 풀 {r and r['pool_free']}")

        # 2. 놓기: robot_a 구역 7
        r = client.send({"op": "place", "robot": "robot_a", "zone": 7})
        pl = r and r.get("placed")
        z7 = r and r["robots"]["robot_a"]["zones"]["7"]
        check("놓기 robot_a 구역 7", r and r["ok"] and pl and pl["zone"] == 7 and 0.015 < pl["top_z_m"] < 0.045
              and abs(z7["height_m"] - pl["top_z_m"]) < 1e-6 and z7["clear"],
              f"안정 {r and r['settle_sec']} s, 응답 {r and r['_wall_sec']:.1f} s, 딸기 {pl and pl['id']} 구역 {pl and pl['zone']}"
              f" 최고점 {pl and pl['top_z_m'] * 1000:.1f} mm 최저점 {pl and pl['min_z_m'] * 1000:.1f} mm")
        px = berry_px_after("robot_a", r["sim_time"]) if r else None
        check("카메라에 딸기 보임 (결과 이후 프레임)", px is not None and px > 0, f"딸기 픽셀 {px}")
        top7 = pl["top_z_m"] if pl else 0.0

        # 3. 두 번째 딸기 구역 2
        r = client.send({"op": "place", "robot": "robot_a", "zone": 2})
        pl = r and r.get("placed")
        check("놓기 robot_a 구역 2", r and r["ok"] and pl and pl["zone"] == 2 and len(r["robots"]["robot_a"]["berries"]) == 2,
              f"딸기 {pl and pl['id']} 구역 {pl and pl['zone']} 최고점 {pl and pl['top_z_m'] * 1000:.1f} mm")

        # 4. 쌓기: 구역 7 위
        r = client.send({"op": "place", "robot": "robot_a", "zone": 7, "on_top": True})
        pl = r and r.get("placed")
        stacked = pl and pl["min_z_m"] > 0.010
        check("쌓기 robot_a 구역 7 (명령 처리)", r and r["ok"] and pl is not None and r["support_z_m"] > 0.015,
              f"받침 높이 {r and r['support_z_m'] * 1000:.1f} mm, 결과: 구역 {pl and pl['zone']}, 최저점 "
              f"{pl and pl['min_z_m'] * 1000:.1f} mm → {'쌓임' if stacked else '굴러 내려옴'}, "
              f"구역 7 높이 {r and r['robots']['robot_a']['zones']['7']['height_m'] * 1000:.1f} mm (첫 딸기 {top7 * 1000:.1f})")

        # 5. 다른 로봇
        r = client.send({"op": "place", "robot": "robot_b", "zone": 0})
        check("놓기 robot_b 구역 0 (robot_a와 따로)", r and r["ok"] and len(r["robots"]["robot_b"]["berries"]) == 1
              and len(r["robots"]["robot_a"]["berries"]) == 3,
              f"robot_b 딸기 구역 {r and r['placed']['zone']}, robot_a {r and len(r['robots']['robot_a']['berries'])}개")

        # 6. 잘못된 명령
        bad = client.send_raw(json.dumps({"op": "place", "robot": "robot_a", "zone": 99}))
        check("잘못된 명령 거부", bad and not bad["ok"] and bad["error"].startswith("BAD_COMMAND"), str(bad and bad["error"]))

        # 7. robot_a만 치우기
        r = client.send({"op": "clear", "robot": "robot_a"})
        check("치우기 robot_a", r and r["ok"] and not r["robots"]["robot_a"]["berries"]
              and len(r["robots"]["robot_b"]["berries"]) == 1 and r["pool_free"] == POOL - 1,
              f"robot_a {r and len(r['robots']['robot_a']['berries'])}개, robot_b {r and len(r['robots']['robot_b']['berries'])}개, "
              f"풀 {r and r['pool_free']}")
        px = berry_px_after("robot_a", r["sim_time"]) if r else None
        check("치운 뒤 카메라에 딸기 없음 (결과 이후 프레임)", px == 0, f"딸기 픽셀 {px}")

        check("strawberry semantic id가 실행 내내 같음", len(straw_ids) == 1, f"나온 id {sorted(straw_ids)}")

        # 8. 전부 치우기
        r = client.send({"op": "clear"})
        check("전부 치우기", r and r["ok"] and r["pool_free"] == POOL
              and all(not v["berries"] for v in r["robots"].values()), f"풀 {r and r['pool_free']}")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        IC.stop_process(proc)

    n_ok = sum(results)
    print(f"\n{n_ok}/{len(results)} 통과", flush=True)
    return 0 if n_ok == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
