#!/usr/bin/env python3
"""URDF + Lula 설명 YAML → config/arm_<name>.yaml (팔 관절 체인, TCP, 충돌 구).

    python3 scripts/generate_arm_config.py --urdf <m0609_rg2.urdf> --description <m0609_robot_description.yaml>

입력 파일은 main 브랜치 isaac_ws/isaacpjt/M0609/ 에 있다 (robot/m0609_rg2.urdf, descriptor/m0609_robot_description.yaml).
그리퍼 링크의 충돌 구는 최대 개방(finger_joint = 0) 상태로 link_6 좌표에 옮겨 담는다.
"""

from __future__ import annotations

import argparse
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG_ROOT))

from strawberry_place.core.arm_kinematics import origin_matrix  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--urdf", required=True)
    ap.add_argument("--description", required=True)
    ap.add_argument("--base-link", default="base_link")
    ap.add_argument("--tip-link", default="link_6")
    ap.add_argument("--tcp-link", default="gripper_center")
    ap.add_argument("--name", default="m0609_rg2")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    root = ET.parse(args.urdf).getroot()
    by_child = {j.find("child").get("link"): j for j in root.findall("joint")}

    def floats(text: str | None, default: str) -> list[float]:
        return [float(v) for v in (text or default).split()]

    def joint_origin(j) -> np.ndarray:
        o = j.find("origin")
        return origin_matrix(floats(None if o is None else o.get("xyz"), "0 0 0"),
                             floats(None if o is None else o.get("rpy"), "0 0 0"))

    # 팔 체인: tip → base 로 거슬러 올라간다
    chain = []
    link = args.tip_link
    while link != args.base_link:
        j = by_child[link]
        chain.append(j)
        link = j.find("parent").get("link")
    chain.reverse()
    joints = []
    for j in chain:
        if j.get("type") == "fixed":
            raise SystemExit(f"팔 체인에 고정 관절이 있음: {j.get('name')}")
        o = j.find("origin")
        lim = j.find("limit")
        joints.append({
            "name": j.get("name"),
            "child_link": j.find("child").get("link"),
            "xyz": floats(None if o is None else o.get("xyz"), "0 0 0"),
            "rpy": floats(None if o is None else o.get("rpy"), "0 0 0"),
            "axis": floats(j.find("axis").get("xyz"), "0 0 1"),
            "lower": float(lim.get("lower")),
            "upper": float(lim.get("upper")),
            "velocity": float(lim.get("velocity")),
        })

    tcp = by_child[args.tcp_link]
    if tcp.find("parent").get("link") != args.tip_link:
        raise SystemExit(f"{args.tcp_link}의 부모가 {args.tip_link}가 아님")
    to = tcp.find("origin")

    # tip 아래 링크(그리퍼)의 tip 기준 자세: 움직이는 관절은 0 (최대 개방), mimic도 0
    def pose_in_tip(name: str) -> np.ndarray:
        m = np.eye(4)
        while name != args.tip_link:
            j = by_child[name]
            m = joint_origin(j) @ m  # 관절각 0 → 회전 없음
            name = j.find("parent").get("link")
        return m

    def under_tip(name: str) -> bool:
        while name in by_child:
            if name == args.tip_link:
                return True
            name = by_child[name].find("parent").get("link")
        return name == args.tip_link

    desc = yaml.safe_load(Path(args.description).read_text())
    arm_links = [args.base_link] + [j["child_link"] for j in joints]
    spheres: dict[str, list] = {n: [] for n in arm_links}
    for entry in desc.get("collision_spheres", []):
        for link_name, items in entry.items():
            if link_name in spheres:
                for s in items:
                    spheres[link_name].append([round(float(v), 5) for v in s["center"]] + [round(float(s["radius"]), 5)])
            elif under_tip(link_name):
                m = pose_in_tip(link_name)
                for s in items:
                    c = m[:3, :3] @ np.array(s["center"], dtype=float) + m[:3, 3]
                    spheres[args.tip_link].append([round(float(v), 5) for v in c] + [round(float(s["radius"]), 5)])
            else:
                print(f"경고: 체인 밖 링크의 충돌 구는 버림: {link_name}")

    out = {
        "name": args.name,
        "source": {"urdf": Path(args.urdf).name, "description": Path(args.description).name,
                   "gripper_state": "finger_joint = 0 (최대 개방)"},
        "base_link": args.base_link,
        "tcp_link": args.tcp_link,
        "joints": joints,
        "tcp": {"xyz": floats(None if to is None else to.get("xyz"), "0 0 0"),
                "rpy": floats(None if to is None else to.get("rpy"), "0 0 0")},
        # 링크별 충돌 구 [x, y, z, 반지름] (링크 좌표, m)
        "collision_spheres": spheres,
    }
    path = Path(args.out) if args.out else PKG_ROOT / "config" / f"arm_{args.name}.yaml"
    header = ("# 팔 관절 체인·TCP·충돌 구. scripts/generate_arm_config.py가 만든 파일 — 직접 고치지 말 것.\n"
              "# 단위 m, rad. 관절 변환 = T(xyz, rpy) · Rot(axis, q).\n")
    path.write_text(header + yaml.safe_dump(out, sort_keys=False, allow_unicode=True, default_flow_style=None))
    print(f"{path} : 관절 {len(joints)}개, 충돌 구 {sum(len(v) for v in spheres.values())}개")
    return 0


if __name__ == "__main__":
    sys.exit(main())
