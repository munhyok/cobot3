"""단독 테스트 공통: 경로 설정, 팔 모델, 시험용 상자 배치, 실행 도구."""

from __future__ import annotations

import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import numpy as np  # noqa: E402

from strawberry_place.core.arm_kinematics import ArmModel, solve_ik  # noqa: E402

ARM = ArmModel.load(PKG_ROOT / "config" / "arm_m0609_rg2_cutter.yaml")  # TCP = 파지 위치(패드 중심)
HOME = np.radians([0.0, 0.0, 90.0, 0.0, 90.0, 0.0])

# 시험 배치 (가정값): 실제 상자(안쪽 바닥 455 × 280, 깊이 75 mm)를 가로로 놓음 — 상자 긴 변(X)이 팔의 y 방향,
# 팔은 상자 +Y 쪽. 상자 바닥은 팔 베이스보다 0.044 m 아래. 팔 베이스 → 상자 중심 0.5775 m
# (Nova Carter 앞 끝 0.3625 + 간격 0.05 + 상자 바깥 폭의 절반 0.165).
INNER_X, INNER_Y, DEPTH = 0.455, 0.280, 0.075
CRATE_POSE = np.eye(4)
CRATE_POSE[:3, :3] = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]
CRATE_POSE[:3, 3] = (0.5775, 0.0, -0.044)
ZONE_CENTERS = [(x, y) for y in (-0.09, 0.0, 0.09) for x in (-0.18, -0.09, 0.0, 0.09, 0.18)]  # 5 × 3 = 15구역
OPEN_AXIS = "y"
Z_HOVER, Z_LOW = 0.170, 0.042  # 대기 파지 높이, 빈 구역 파지 높이


def harvest_q() -> np.ndarray:
    """수확 직후 자세 흉내: 옆(+y)을 보고 수평으로 뻗은 자세."""
    pose = np.eye(4)
    pose[:3, 0], pose[:3, 2] = (1, 0, 0), (0, 1, 0)
    pose[:3, 1] = np.cross(pose[:3, 2], pose[:3, 0])
    pose[:3, 3] = (0.1, 0.55, 0.35)
    r = solve_ik(ARM, pose, [np.radians([90, 0, 90, 0, 0, 0]), np.radians([90, 20, 80, 0, -10, 0])])
    assert r.success
    return r.q


def run_all(namespace: dict) -> int:
    tests = [(n, f) for n, f in sorted(namespace.items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL {name}: {e!r}")
    print(f"\n{len(tests) - failed}/{len(tests)} 통과")
    return 1 if failed else 0
