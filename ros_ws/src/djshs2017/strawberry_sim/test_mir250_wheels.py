"""MiR250 바퀴 충돌체 단독 테스트.

    python3 test_mir250_wheels.py                     # numpy 만 (Isaac·ROS 불필요). USD 테스트는 pxr 가 없으면 건너뜀
    ~/isaacsim/python.sh test_mir250_wheels.py --isaac

확인하는 것: 바퀴 6개(캐스터 4 + 구동 2)의 충돌체만 구로 바뀌고(반지름·중심 그대로), 차체·보이는 모양은 URDF 그대로다.
이유는 mir250_asset.collision_geom 의 설명 참고 (원통이면 세워 둔 차체가 밀리고, 주행하면 돌거나 흘러간다. Isaac 실측).
"""

import os
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
if "--isaac" in sys.argv:
    from isaacsim import SimulationApp

    _app = SimulationApp({"headless": True})

import mir250_asset as ma  # noqa: E402

CASTERS = [f"{a}_caster_wheel_link" for a in ("fl", "fr", "bl", "br")]
DRIVES = ["left_wheel_link", "right_wheel_link"]


def test_collision_geom_only_changes_wheel_cylinders():
    tf = ma.make_tf((0.01, 0.02, 0.03), (1.5707963267948966, 0, 0))
    cyl = ma.Geom("cylinder", tf, (0.0625, 0.032))
    g = ma.collision_geom("fl_caster_wheel_link", cyl)
    assert g.kind == "sphere" and g.size == (0.0625,) and np.allclose(g.tf, tf)  # 반지름·중심 그대로 → 바닥 접점 높이가 같다
    for name in DRIVES:  # 구동 바퀴도 구로 (반지름·중심 그대로)
        d = ma.collision_geom(name, cyl)
        assert d.kind == "sphere" and d.size == (0.0625,) and np.allclose(d.tf, tf), name
    assert ma.collision_geom("left_wheel_link", cyl, drive_sphere=False) is cyl  # 끌 수 있다
    assert ma.collision_geom("fl_caster_wheel_link", cyl, drive_sphere=False).kind == "sphere"  # 서로 따로 켜고 끈다
    assert ma.collision_geom("left_wheel_link", cyl, caster_sphere=False).kind == "sphere"
    assert ma.collision_geom("fl_caster_rotation_link", cyl) is cyl  # 캐스터 받침은 바퀴가 아니다
    box = ma.Geom("box", tf, (0.1, 0.1, 0.1))
    assert ma.collision_geom("fl_caster_wheel_link", box) is box  # 원통만 바꾼다
    assert ma.collision_geom("fl_caster_wheel_link", cyl, caster_sphere=False) is cyl  # 끌 수 있다
    assert ma.DriveConfig().caster_sphere is True and ma.DriveConfig().drive_sphere is True


def test_urdf_wheels_touch_ground():
    """URDF 의 바퀴 6개는 원통이고 모두 바닥(z = 0)에 닿는다. 구로 바꿔도 가장 낮은 점은 같다."""
    if not ma.URDF_PATH.exists():
        print("  (mir_250.urdf 없음 → 건너뜀)")
        return
    robot = ma.merge_fixed_joints(ma.parse_urdf())
    for name in CASTERS + DRIVES:
        link = robot.links[name]
        assert len(link.collisions) == 1 and link.collisions[0].kind == "cylinder", name
        g = ma.collision_geom(name, link.collisions[0])
        assert g.kind == "sphere", name
        center_z = float((robot.link_tf(name) @ g.tf)[2, 3])
        assert abs(center_z - g.size[0]) < 1e-6, (name, center_z, g.size[0])  # 중심 높이 = 반지름
    for name, link in robot.links.items():  # 다른 링크의 충돌체는 그대로
        if name not in CASTERS + DRIVES:
            assert all(ma.collision_geom(name, g) is g for g in link.collisions), name


def test_usd_wheel_spheres_if_pxr():
    try:
        from pxr import Usd, UsdGeom, UsdPhysics
    except ImportError:
        print("  (pxr 없음 → USD 테스트 건너뜀. ~/isaacsim/python.sh test_mir250_wheels.py --isaac 로 실행)")
        return
    if not ma.URDF_PATH.exists():
        print("  (mir_250.urdf 없음 → 건너뜀)")
        return
    with tempfile.TemporaryDirectory() as d:
        out = Path(d) / "mir250.usd"
        ma.build_usd(out)
        st = Usd.Stage.Open(str(out))
        for name in CASTERS + DRIVES:
            col = st.GetPrimAtPath(f"/MiR250/{name}/collision_0")
            vis = st.GetPrimAtPath(f"/MiR250/{name}/visual_0")
            assert col.HasAPI(UsdPhysics.CollisionAPI) and vis.IsA(UsdGeom.Cylinder), name  # 보이는 모양은 원통
            want = 0.0625 if name in CASTERS else 0.1
            assert col.IsA(UsdGeom.Sphere) and abs(UsdGeom.Sphere(col).GetRadiusAttr().Get() - want) < 1e-9, name
        # caster_sphere=False, drive_sphere=False 면 URDF 그대로
        ma.build_usd(Path(d) / "cyl.usd", drive=ma.DriveConfig(caster_sphere=False, drive_sphere=False))
        st2 = Usd.Stage.Open(str(Path(d) / "cyl.usd"))
        assert all(st2.GetPrimAtPath(f"/MiR250/{n}/collision_0").IsA(UsdGeom.Cylinder) for n in CASTERS + DRIVES)
        # ensure_usd: USD 가 이 코드보다 오래됐으면 다시 만든다
        old = Path(d) / "old.usd"
        ma.build_usd(old, drive=ma.DriveConfig(caster_sphere=False))
        t = Path(ma.__file__).stat().st_mtime - 100
        os.utime(old, (t, t))
        ma.ensure_usd(old)
        st3 = Usd.Stage.Open(str(old))  # 스테이지를 변수로 잡아 둬야 prim 이 살아 있다
        assert st3.GetPrimAtPath(f"/MiR250/{CASTERS[0]}/collision_0").IsA(UsdGeom.Sphere)


if __name__ == "__main__":
    pick = [a for a in sys.argv[1:] if not a.startswith("--")]
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f) and (not pick or any(p in n for p in pick))]
    fails = 0
    for n, f in tests:
        try:
            f()
            print(f"PASS {n}")
        except Exception as e:  # noqa: BLE001
            fails += 1
            print(f"FAIL {n}: {type(e).__name__}: {e}")
    print("결과: 전부 통과" if not fails else f"결과: {fails}개 실패")
    sys.stdout.flush()
    os._exit(1 if fails else 0)
