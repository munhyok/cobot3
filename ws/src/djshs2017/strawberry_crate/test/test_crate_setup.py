"""crate_setup 단독 테스트: 패키지 config/ 폴더를 읽어 측정 객체를 만든다 (ROS 없음).

    python3 test/test_crate_setup.py
    python3 -m pytest test/test_crate_setup.py -q
"""

from __future__ import annotations

import shutil
import sys
import tempfile
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import numpy as np  # noqa: E402

from strawberry_crate.core.camera_model import Intrinsics  # noqa: E402
from strawberry_crate.core.crate_measurement import MeasureParams  # noqa: E402
from strawberry_crate.core.zone_grid import ZoneGridError  # noqa: E402
from strawberry_crate.crate_setup import load_crate_setup  # noqa: E402

from strawberry_crate.core.types import CrateGeometry  # noqa: E402

CONFIG = PKG_ROOT / "config"


def test_loads_package_config_for_both_robots():
    for robot in ("robot_a", "robot_b"):
        s = load_crate_setup(CONFIG, robot)
        assert s.crate_type == "hs_multibox_525x330" and len(s.grid.zones) == 15
        assert s.crate == CrateGeometry(0.455, 0.280, 0.075) and s.grid.open_axis == "y"
        assert s.grid.grid_hash == "c70898a41a9c345c" and s.depth_scale == 0.001
        assert s.measure_params == MeasureParams()
        cam = s.camera()
        # 팔 쪽(+Y)에서 비스듬히 내려다보는 공칭 촬영 자세
        assert cam.intrinsics.width == 848 and np.allclose(cam.position, (0.0, 0.30, 0.50))
        corners = np.array([[sx * 0.2275, sy * 0.14, 0.0] for sx in (-1, 1) for sy in (-1, 1)])
        u, v, _ = cam.project(corners)
        assert np.all(cam.in_image(u, v))  # 상자 바닥 네 모서리가 화면 안
        seg = s.segmenter(cam)
        assert seg.source == "hsv" and seg.opening.shape == (480, 848)


def test_camera_info_intrinsics_override():
    s = load_crate_setup(CONFIG, "robot_a")
    cam = s.camera(Intrinsics.from_fov(640, 480, 69.4, 42.5))
    assert cam.intrinsics.width == 640


def test_mismatched_crate_size_is_rejected():
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        for f in CONFIG.glob("*.yaml"):
            shutil.copy(f, d / f.name)
        p = d / "crate_type.yaml"
        p.write_text(p.read_text(encoding="utf-8").replace("inner_x_m: 0.455", "inner_x_m: 0.445"), encoding="utf-8")
        try:
            load_crate_setup(d, "robot_a")
        except ZoneGridError as e:
            assert "다시 만들 것" in str(e)
        else:
            raise AssertionError("상자 치수가 다른 구역 YAML을 받아들임")


def test_unknown_robot_is_rejected():
    try:
        load_crate_setup(CONFIG, "robot_c")
    except ValueError:
        return
    raise AssertionError("없는 로봇을 받아들임")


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
    sys.exit(_run_all())
