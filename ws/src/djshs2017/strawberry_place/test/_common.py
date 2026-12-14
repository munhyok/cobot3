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

# 시험 배치 (가정값): 실제 상자(안쪽 바닥 455 × 280, 깊이 77 mm)를 가로로 놓음 — 상자 긴 변(X)이 팔의 y 방향,
# 팔은 상자 +Y 쪽. 상자 바닥은 팔 베이스보다 0.044 m 아래. 팔 베이스 → 상자 중심 0.5775 m
# (앞 끝 0.3625 + 간격 0.05 + 상자 바깥 폭의 절반 0.165). ⚠ 이 가로 배치는 알고리즘 시험용 고정값이다 (설계는 아래 세로 배치).
# 장착 모델을 잰 값(앞 끝 0.3747, 높이 차 0.0513)은 세로 배치 crate_pose_long에만 반영했다 (2026-12-14)
INNER_X, INNER_Y, DEPTH = 0.455, 0.280, 0.077
CRATE_POSE = np.eye(4)
CRATE_POSE[:3, :3] = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]
CRATE_POSE[:3, 3] = (0.5775, 0.0, -0.044)
ZONE_CENTERS = [(x, y) for y in (-0.09, 0.0, 0.09) for x in (-0.18, -0.09, 0.0, 0.09, 0.18)]  # 5 × 3 = 15구역
OPEN_AXIS = "y"
Z_HOVER, Z_LOW = DEPTH + 0.065 + 0.030, 0.042  # 대기 파지 높이, 빈 구역 파지 높이
ZONE_PITCH = (0.09, 0.09)


def crate_pose_long(gap: float = 0.05) -> np.ndarray:
    """세로 배치 (가정값): 상자 긴 변(X)이 팔의 앞(x) 방향, 팔은 상자 −X 끝 쪽. 구역 id 4·9·14가 팔에서 가장 먼 열.

    팔 베이스 → 상자 중심 = 앞 끝 0.3747 + 간격 gap + 상자 바깥 길이의 절반 0.2625, 상자 안쪽 바닥은 팔 베이스보다 0.0513 아래.
    앞 끝 0.3747 = 팔 장착 0.234 + 구동 바퀴 앞 끝 0.1407, 팔 베이스 높이 0.5543 (world/robot/novacarter_m0609_mounted.usd를
    Isaac에서 잰 값, 2026-12-14). 적재 로봇 덱 윗면 0.50은 world/y_station의 설계값.
    """
    pose = np.eye(4)
    pose[:3, 3] = (0.3747 + gap + 0.2625, 0.0, -0.0513)
    return pose


LONG_SHOOT_EYES = ((-0.30, 0.0, 0.50), (-0.34, 0.0, 0.46), (-0.26, 0.0, 0.54))  # 세로 배치 촬영 위치 후보 (팔 쪽에서 내려다봄)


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
