"""plant_slots.py 확인 (./isaac_py.sh tests/check_plant_slots.py). 원본 모종은 읽기만 한다."""
import sys
from pathlib import Path

import numpy as np
from pxr import Usd

SA = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SA))
from placement_math import slot_frame  # noqa: E402
from plant_slots import (  # noqa: E402
    PLANT_DEFAULT,
    body_points,
    measure_calyx_to_top,
    read_slots,
    read_source_parts,
    stems_points,
    stub_far_end,
)

stage = Usd.Stage.Open(str(PLANT_DEFAULT))
slots = read_slots(stage)
assert len(slots) == 10, len(slots)
stems = stems_points(stage)
print(f"{'slot':12s} {'len mm':>7s} {'truss-calyx mm':>15s} {'stub r':>7s} {'stub h':>7s} axis")
for s in slots:
    assert 0.025 <= s.length <= 0.042, (s.name, s.length)
    assert abs(np.linalg.norm(s.axis) - 1) < 1e-9
    d = np.linalg.norm(s.truss_end - s.calyx_center)
    assert 0.004 <= d <= 0.034, (s.name, d)
    # truss_end 는 Stems 정점 중 하나
    assert np.min(np.linalg.norm(stems - s.truss_end, axis=1)) < 1e-9
    # top 은 꽃받침 쪽: 꽃받침 중심이 끝(tip)보다 top 에 가까움
    tip = s.top + s.axis * s.length
    assert np.linalg.norm(s.calyx_center - s.top) < np.linalg.norm(s.calyx_center - tip)
    # Body 점은 axis 방향으로 [0, length] 안
    proj = (body_points(stage, s.name) - s.top) @ s.axis
    assert proj.min() > -1e-6 and proj.max() < s.length + 1e-6
    # frame 은 top·axis 를 그대로
    np.testing.assert_allclose(s.frame, slot_frame(s.top, s.axis, 0.0), atol=1e-9)
    parts = read_source_parts(stage, s)
    assert abs(parts["stub_radius"] - 0.0013) < 1e-6 and abs(parts["stub_height"] - 0.0124) < 1e-6
    assert parts["calyx_material"] == "/Strawberry/Looks/Stem"
    # 자리 frame 기준 꽃받침 점을 다시 /Strawberry 로 → 원래 위치
    cp = parts["calyx_points"]
    back = (s.frame[:3, :3] @ cp.T).T + s.frame[:3, 3]
    assert abs(back.mean(0) - s.calyx_center).max() < 1e-6
    far = stub_far_end(stage, s)
    assert np.linalg.norm(far - s.calyx_center) > np.linalg.norm(s.top - s.calyx_center)
    assert (far - s.calyx_center) @ s.axis < 0  # 과육 반대쪽
    print(f"{s.name:12s} {s.length * 1000:7.1f} {d * 1000:15.1f} {parts['stub_radius']:7.4f} "
          f"{parts['stub_height']:7.4f} {np.round(s.axis, 2)}")
c2t = measure_calyx_to_top(slots)
assert 0.0 <= c2t <= 0.015, c2t
print(f"calyx_to_top = {c2t * 1000:.2f} mm")
print("OK")
