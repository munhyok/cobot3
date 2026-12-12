"""(대안) Isaac Sim URDF Importer 로 MiR250 URDF 를 USD 로 바꾼다. 기본 경로는 mir250_asset.py (pxr 직접 변환).

실행: ~/isaacsim/python.sh mir250_isaac_import.py --out out/mir250_importer.usd

Importer 결과와 mir250_asset.py 결과를 비교하고 싶을 때 쓴다. 바퀴 관절 이름(left/right_wheel_joint)이 같아서
formation_drive.py --mir-usd out/mir250_importer.usd 로 그대로 바꿔 끼울 수 있다.
Isaac Sim 4.5 ~ 5.1 의 URDFCreateImportConfig / URDFParseAndImportFile 명령 기준. 6.x 는 Importer 가 바뀌었으므로
GUI(File > Import)로 변환한 뒤 아래 apply_wheel_drives() 와 같은 드라이브 값을 확인한다.
"""

import _paths  # noqa: F401  (world / machine / common 폴더를 import 경로에 추가)
import argparse
from pathlib import Path
from scene_paths import project_path

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
HERE = Path(__file__).resolve().parent
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--urdf", default=str(HERE / "third_party" / "mir_description" / "urdf" / "mir_250.urdf"))
ap.add_argument("--out", default=str(HERE / "out" / "mir250_importer.usd"))
args, _ = ap.parse_known_args()
args.urdf = str(project_path(args.urdf))
args.out = str(project_path(args.out))
if not Path(args.urdf).is_file():
    ap.error(f"URDF가 없습니다: {args.urdf}")

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True})

# ============================================================
# 2. Isaac 모듈 import (앱을 켠 뒤에)
# ============================================================
import omni.kit.commands  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.asset.importer.urdf")
simulation_app.update()

from pxr import Usd, UsdPhysics  # noqa: E402

# ============================================================
# 3. 상수
# ============================================================
WHEEL_DAMPING = 1.0e4  # N·m·s/deg, mir250_asset.DriveConfig 와 같은 값
WHEEL_MAX_FORCE = 400.0  # N·m


# ============================================================
# 4. 함수
# ============================================================
def _set(cfg, name: str, value) -> None:
    """ImportConfig 는 버전에 따라 속성 또는 set_* 메서드만 있다."""
    setter = getattr(cfg, f"set_{name}", None)
    if setter is not None:
        setter(value)
    else:
        setattr(cfg, name, value)


def apply_wheel_drives(usd_path: str) -> list[str]:
    """구동 바퀴만 속도 드라이브, 캐스터는 드라이브 없이 자유 회전."""
    stage = Usd.Stage.Open(usd_path)
    wheels = []
    for prim in stage.Traverse():
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        name = prim.GetName()
        if "wheel" in name and "caster" not in name:
            d = UsdPhysics.DriveAPI.Apply(prim, "angular")
            d.CreateTypeAttr("force")
            d.CreateStiffnessAttr(0.0)
            d.CreateDampingAttr(WHEEL_DAMPING)
            d.CreateMaxForceAttr(WHEEL_MAX_FORCE)
            wheels.append(name)
        elif prim.HasAPI(UsdPhysics.DriveAPI, "angular"):
            prim.RemoveAPI(UsdPhysics.DriveAPI, "angular")
    stage.GetRootLayer().Save()
    return wheels


def main() -> None:
    _, cfg = omni.kit.commands.execute("URDFCreateImportConfig")
    _set(cfg, "merge_fixed_joints", True)  # 레이저·IMU 같은 빈 링크를 base_link 에 합침
    _set(cfg, "fix_base", False)  # 이동 로봇
    _set(cfg, "import_inertia_tensor", True)
    _set(cfg, "convex_decomp", False)
    _set(cfg, "self_collision", False)
    _set(cfg, "create_physics_scene", False)
    _set(cfg, "make_default_prim", True)
    _set(cfg, "distance_scale", 1.0)
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    omni.kit.commands.execute(
        "URDFParseAndImportFile", urdf_path=args.urdf, import_config=cfg, dest_path=args.out, get_articulation_root=True
    )
    wheels = apply_wheel_drives(args.out)
    print(f"[mir250_isaac_import] {args.out} 생성, 구동 바퀴 {wheels}", flush=True)
    simulation_app.close()


if __name__ == "__main__":
    main()
