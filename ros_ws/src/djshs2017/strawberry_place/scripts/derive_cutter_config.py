#!/usr/bin/env python3
"""config/arm_m0609_rg2.yaml(기본 RG2, 최대 개방) → config/arm_m0609_rg2_cutter.yaml (커터 개조 RG2, 놓기용).

    python3 scripts/derive_cutter_config.py

바꾸는 것
    - TCP를 파지 위치(패드 중심)로 옮긴다: link_6에서 z = 0.185 + 0.059 = 0.244 (닫힌 패드 중심, 문혁 m0609_kinematics.py와 같은 기준, Isaac 실측 0.2438)
      → 놓기 높이를 "파지 위치 높이"로 바로 쓸 수 있다
    - link_6에 붙은 손가락·너클 충돌 구(최대 개방 상태, z ≥ 0.13)를 뺀다
      → 손가락은 닫힌/조금 벌린 상태로 collision_world.ToolShape가 따로 넣는다 (최대 개방 구를 두면 상자 벽에 걸림)
팔 관절 체인과 그리퍼 몸통 구는 그대로다 (두 URDF의 팔 부분이 같다).
"""

from __future__ import annotations

from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parents[1] / "config"
GRASP_BEYOND_TCP = 0.059  # strawberry_crate/config/gripper_rg2.yaml grasp_beyond_tcp_m
FINGER_Z_MIN = 0.13  # link_6 좌표에서 이보다 손끝 쪽에 있는 구 = 손가락·너클


def main() -> int:
    cfg = yaml.safe_load((CONFIG / "arm_m0609_rg2.yaml").read_text(encoding="utf-8"))
    tip = "link_6"
    before = cfg["collision_spheres"][tip]
    cfg["collision_spheres"][tip] = [s for s in before if s[2] < FINGER_Z_MIN]
    cfg["tcp"]["xyz"][2] = round(cfg["tcp"]["xyz"][2] + GRASP_BEYOND_TCP, 5)
    cfg["name"] = "m0609_rg2_cutter"
    cfg["tcp_link"] = "grasp_point"
    cfg["source"] = {"base": "arm_m0609_rg2.yaml",
                     "gripper": "m0609_rg2_cutter_sponge_prismatic_nipper.urdf",
                     "tcp": "패드 중심 (닫힌 상태)", "removed_finger_spheres": len(before) - len(cfg["collision_spheres"][tip])}
    header = ("# 커터 개조 RG2용 팔 설정. scripts/derive_cutter_config.py가 만든 파일 — 직접 고치지 말 것.\n"
              "# TCP = 파지 위치(패드 중심). 손가락 충돌 구는 collision_world.ToolShape가 따로 넣는다.\n")
    out = CONFIG / "arm_m0609_rg2_cutter.yaml"
    out.write_text(header + yaml.safe_dump(cfg, sort_keys=False, allow_unicode=True, default_flow_style=None),
                   encoding="utf-8")
    print(f"{out.name}: TCP z {cfg['tcp']['xyz'][2]}, link_6 구 {len(before)} → {len(cfg['collision_spheres'][tip])}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
