"""적재 슬롯 관리(CrateSlotManager) 및 MiR250 4베드 설정 단위 테스트."""

from pathlib import Path

import numpy as np

from integration_v2.crate_depth_finder import decode_depth_image_m, find_emptiest_crate_slot
from integration_v2.crate_slot_logic import CrateSlotManager
from integration_v2.zone_config import load_zone_plan


def test_crate_slot_manager_reserve_commit_full_reset() -> None:
    mgr = CrateSlotManager(exchange_threshold=3)
    assert mgr.state == 'EMPTY' and not mgr.is_full

    xs = []
    for k in range(3):
        ok, info = mgr.reserve_next()
        assert ok and info['slot_index'] == k
        xs.append(info['xyz_base'][0])
        ok_c, c_info = mgr.commit()
        assert ok_c and c_info['count'] == k + 1

    # 가까운 열부터 배치되는지 확인
    assert xs == sorted(xs)
    assert mgr.state == 'FULL' and mgr.is_full

    ok_full, full_info = mgr.reserve_next()
    assert not ok_full and full_info['full'] is True

    mgr.reset()
    assert mgr.state == 'EMPTY' and mgr.count == 0


def test_mir250_4bed_zones_config_loads_cleanly() -> None:
    cfg_path = Path(__file__).resolve().parents[1] / 'config' / 'zones_mir250_4bed.yaml'
    plan = load_zone_plan(str(cfg_path))
    assert len(plan.zones) == 12  # 2 aisles x 6 zones
    assert plan.zones[0].aisle_id == 'aisle1'
    assert plan.zones[-1].aisle_id == 'aisle2'
    assert plan.arm.harvest_tool_roll_deg == 0.0


def test_depth_empty_crate_finder_picks_lowest_cell() -> None:
    # Camera mounted at (0.94, 0.0, 0.46) looking straight down (-Z in base frame):
    # cam +X -> base +X, cam +Y -> base -Y, cam +Z -> base -Z
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.diag([1.0, -1.0, -1.0])
    T[:3, 3] = [0.94, 0.0, 0.46]

    h, w = 120, 160
    fx = fy = 200.0
    cx, cy = w / 2.0, h / 2.0

    # All cells occupied by berries at z_base = 0.10 m (depth = 0.36 m)
    # EXCEPT cell (2, 1) (x=+0.075, y=0.0) which is empty floor at z_base = 0.06 m (depth = 0.40 m)
    depth = np.full((h, w), 0.36, dtype=np.float32)
    us = np.arange(w, dtype=np.float32)
    vs = np.arange(h, dtype=np.float32)
    uu, vv = np.meshgrid(us, vs)
    x_at_36 = 0.94 + (uu - cx) * 0.36 / fx
    y_at_36 = 0.0 - (vv - cy) * 0.36 / fy
    empty_mask = (x_at_36 >= 0.94 + 0.0375) & (x_at_36 <= 0.94 + 0.1125) & (np.abs(y_at_36) <= 0.0375)
    depth[empty_mask] = 0.40

    decoded = decode_depth_image_m(h, w, '32FC1', depth.tobytes())
    assert decoded is not None and decoded.shape == (h, w)

    res = find_emptiest_crate_slot(
        decoded, fx, fy, cx, cy, T,
        crate_center_xyz=(0.94, 0.0, 0.06),
        rows=3, cols=3, spacing_x_m=0.075, spacing_y_m=0.075,
        release_height_m=0.060, stride=2,
    )
    assert res is not None
    target, diag = res
    assert diag['cell'] == (2, 1)
    assert abs(target[0] - (0.94 + 0.075)) < 1e-6
    assert abs(target[1] - 0.0) < 1e-6
    assert abs(target[2] - 0.12) < 0.01
