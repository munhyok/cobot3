"""zone_grid 단독 테스트 (설계 문서 3.1, 3.3, 9.2, 9.3).

ROS·colcon 설치 없이 이 파일 하나로 돌아간다.
    python3 test/test_zone_grid.py      # pytest 없이 실행
    python3 -m pytest test/test_zone_grid.py -q
"""

from __future__ import annotations

import itertools
import os
import sys
import tempfile
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import yaml  # noqa: E402

from strawberry_crate.core.error_codes import CRATE_TOO_SMALL  # noqa: E402
from strawberry_crate.core.types import CrateGeometry, GripperFootprint, Rect, ZoneGridParams  # noqa: E402
from strawberry_crate.core.zone_grid import (  # noqa: E402
    ZONE_GRID_MISMATCH,
    ZoneGridError,
    compute_grid_hash,
    fill_order,
    generate_zone_grid,
    load_zone_grid,
    save_zone_grid,
)

RG2 = GripperFootprint(half_open=0.0736, half_across=0.0428)
CRATE = CrateGeometry(inner_x=0.570, inner_y=0.370, depth=0.100)
SIZES = [(0.40, 0.30), (0.50, 0.35), (0.527, 0.37), (0.57, 0.37), (0.60, 0.40), (0.77, 0.55)]


def _grid(lx=0.570, ly=0.370, **params):
    return generate_zone_grid(CrateGeometry(lx, ly, 0.1), RG2, ZoneGridParams(**params))


def test_570x370_gives_15_zones_with_design_values():
    g = generate_zone_grid(CRATE, RG2)
    assert len(g.zones) == 15 and (g.n_cols, g.n_rows) == (5, 3)
    assert (g.open_axis, g.layout) == ("x", "odd")
    xs = sorted({z.center[0] for z in g.zones})
    ys = sorted({z.center[1] for z in g.zones})
    assert xs == [-0.18, -0.09, 0.0, 0.09, 0.18]
    assert ys == [-0.09, 0.0, 0.09]
    assert abs(g.margin[0] - 0.0836) < 1e-9 and abs(g.margin[1] - 0.0528) < 1e-9  # 충돌 띠 84 / 53 mm
    assert abs(g.slack[0] - 0.0214) < 1e-9 and abs(g.slack[1] - 0.0422) < 1e-9  # 9.1 표


def test_zone_counts_by_crate_size_table_3_1():
    expected = {(0.40, 0.30): 9, (0.50, 0.35): 15, (0.57, 0.37): 15, (0.60, 0.40): 16}
    for (lx, ly), n in expected.items():
        assert len(_grid(lx, ly).zones) == n, (lx, ly)
    assert _grid(0.60, 0.40).layout == "even"


def test_zone_counts_by_positioning_error_table_3_3():
    expected = {0.005: 15, 0.020: 15, 0.030: 9, 0.050: 8}
    for err, n in expected.items():
        assert len(_grid(positioning_error=err).zones) == n, err


def test_gripper_rotates_when_y_opening_leaves_more_slack():
    # 안쪽 Y 370 mm에서 개방 방향 Y의 여유는 11.4 mm (Y 기준). 개방 방향 X의 X 여유가
    # 그보다 작아지는 안쪽 X < 2 × (0.18 + 0.0836 + 0.0114) = 550 mm부터 Y로 돈다 (같은 15구역).
    assert (len(_grid(0.552).zones), _grid(0.552).open_axis) == (15, "x")
    assert (len(_grid(0.548).zones), _grid(0.548).open_axis) == (15, "y")
    # 개방 방향 X만으로는 527.2 mm 미만에서 3열이 되지만, Y로 돌리면 15구역 유지
    # (안쪽 X ≥ 465.6, 안쪽 Y ≥ 347.2 mm)
    assert len(_grid(0.526).zones) == 15
    assert len(_grid(0.466, 0.348).zones) == 15
    # 두 방향 모두 안 되면 줄어듦
    assert len(_grid(0.526, 0.345).zones) == 9


def test_collision_window_stays_inside_crate_minus_safety():
    for lx, ly in SIZES:
        g = _grid(lx, ly)
        s = g.params.safety_margin
        inner = Rect(-lx / 2 + s, lx / 2 - s, -ly / 2 + s, ly / 2 - s)
        for z in g.zones:
            assert inner.contains(z.collision), (lx, ly, z.id)
            hx, hy = g.gripper.half_extents(g.open_axis)
            assert abs(z.collision.width - 2 * (hx + s)) < 1e-9  # 157 × 96 mm (570 × 370)
            assert abs(z.collision.height - 2 * (hy + s)) < 1e-9


def test_centers_outside_band_and_cells_inside_crate():
    for lx, ly in SIZES:
        g = _grid(lx, ly)
        mx, my = g.margin
        w = g.params.wall_exclusion
        walls = Rect(-lx / 2 + w, lx / 2 - w, -ly / 2 + w, ly / 2 - w)
        for z in g.zones:
            assert abs(z.center[0]) <= lx / 2 - mx + 1e-9
            assert abs(z.center[1]) <= ly / 2 - my + 1e-9
            assert walls.contains(z.cell)
            assert z.cell.width > 0 and z.cell.height > 0


def test_grid_is_symmetric_about_crate_center():
    for lx, ly in SIZES:
        centers = {z.center for z in _grid(lx, ly).zones}
        assert centers == {(-x + 0.0, y) for x, y in centers}
        assert centers == {(x, -y + 0.0) for x, y in centers}


def test_cells_do_not_overlap():
    for lx, ly in SIZES:
        zones = _grid(lx, ly).zones
        for a, b in itertools.combinations(zones, 2):
            assert not a.cell.overlaps(b.cell), (lx, ly, a.id, b.id)


def test_zone_ids_are_row_major_from_minus_y_minus_x():
    g = generate_zone_grid(CRATE, RG2)
    assert [z.id for z in g.zones] == list(range(15))
    assert g.zones[0].center == (-0.18, -0.09)
    assert g.zones[14].center == (0.18, 0.09)


def test_fill_order_matches_table_9_3():
    g = generate_zone_grid(CRATE, RG2)
    # 로봇 A: 카메라 +Y, 팔 −X → 카메라에서 먼 줄(−Y)부터, 팔에서 먼 칸(+X)부터
    order_a = fill_order(g, camera_side=1, arm_side=-1)
    assert order_a == [4, 3, 2, 1, 0, 9, 8, 7, 6, 5, 14, 13, 12, 11, 10]
    # 로봇 B: 팔 +X → 같은 줄 안에서 좌우 반대
    order_b = fill_order(g, camera_side=1, arm_side=1)
    assert order_b == [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14]
    # 카메라 −Y → 줄 순서 반대
    assert fill_order(g, camera_side=-1, arm_side=-1)[:5] == [14, 13, 12, 11, 10]


def test_fill_order_far_column_first():
    """세로 배치: 팔에서 먼 열부터, 같은 열에서는 카메라에서 먼 칸부터."""
    g = generate_zone_grid(CRATE, RG2)
    order_a = fill_order(g, camera_side=1, arm_side=-1, far_column_first=True)  # 팔 −X → +X 열부터
    assert order_a == [4, 9, 14, 3, 8, 13, 2, 7, 12, 1, 6, 11, 0, 5, 10]
    order_b = fill_order(g, camera_side=1, arm_side=1, far_column_first=True)  # 팔 +X → −X 열부터
    assert order_b == [0, 5, 10, 1, 6, 11, 2, 7, 12, 3, 8, 13, 4, 9, 14]
    assert fill_order(g, camera_side=-1, arm_side=-1, far_column_first=True)[:3] == [14, 9, 4]


def test_fill_order_rejects_bad_side():
    g = generate_zone_grid(CRATE, RG2)
    for bad in (0, 2):
        try:
            fill_order(g, camera_side=bad, arm_side=1)
        except ValueError:
            continue
        raise AssertionError(f"camera_side={bad}를 받아들임")


def test_too_small_crate_raises_crate_too_small():
    try:
        _grid(0.15, 0.10)
    except ZoneGridError as e:
        assert e.code == CRATE_TOO_SMALL
    else:
        raise AssertionError("작은 상자에서 오류가 나지 않음")


def test_hash_is_stable_and_input_sensitive():
    h = compute_grid_hash(CRATE, RG2, ZoneGridParams())
    assert h == compute_grid_hash(CrateGeometry(0.570, 0.370, 0.100), RG2, ZoneGridParams())
    assert h != compute_grid_hash(CrateGeometry(0.569, 0.370, 0.100), RG2, ZoneGridParams())
    assert h != compute_grid_hash(CRATE, RG2, ZoneGridParams(pitch=0.10))


def test_save_load_round_trip_and_tamper_detection():
    g = generate_zone_grid(CRATE, RG2)
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "zones.yaml"
        save_zone_grid(g, path, "test_crate")
        loaded = load_zone_grid(path)
        assert loaded.grid_hash == g.grid_hash and loaded.zones == g.zones

        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        data["result"]["zones"][3]["center"][0] += 0.01  # 손으로 고친 파일
        path.write_text(yaml.safe_dump(data, allow_unicode=True), encoding="utf-8")
        try:
            load_zone_grid(path)
        except ZoneGridError as e:
            assert e.code == ZONE_GRID_MISMATCH
        else:
            raise AssertionError("수정된 YAML을 받아들임")


def test_invalid_inputs_rejected():
    for bad in (lambda: CrateGeometry(0, 0.37, 0.1), lambda: GripperFootprint(-0.07, 0.04),
                lambda: ZoneGridParams(pitch=0), lambda: ZoneGridParams(safety_margin=-0.001)):
        try:
            bad()
        except ValueError:
            continue
        raise AssertionError("잘못된 입력을 받아들임")


def _run_all() -> int:
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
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


if __name__ == "__main__":
    os.chdir(PKG_ROOT)
    sys.exit(_run_all())
