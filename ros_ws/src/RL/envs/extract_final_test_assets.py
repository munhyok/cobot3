"""Extract real assets (MiR250+outriggers+pedestal, Bed segment, Strawberry fruit) from final_test.usd."""

from __future__ import annotations

from pathlib import Path
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

RL_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = RL_DIR.parents[2]
WORLD_DIR = REPO_DIR / "world" / "integration"
FINAL_USD = WORLD_DIR / "final_test.usd"
C70_USD = WORLD_DIR / "final_test_c70.usd"
C80_USD = WORLD_DIR / "final_test_c80.usd"
C90_USD = WORLD_DIR / "final_test_c90.usd"
ASSETS_DIR = RL_DIR / "assets"
ASSETS_DIR.mkdir(parents=True, exist_ok=True)


def _export_mir250() -> None:
    out_path = ASSETS_DIR / "mir250_pedestal.usd"
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/MiR250")
    stage.SetDefaultPrim(root.GetPrim())
    root.GetPrim().GetReferences().AddReference(str(FINAL_USD), Sdf.Path("/World/MiR250"))
    # Re-center from (-1.5, 1.92, 0) to (0, 0, 0)
    xf = UsdGeom.Xformable(root.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.0))
    # Set outriggers to extended pose (-0.004 m)
    for name in ("outrigger_FL_joint", "outrigger_FR_joint", "outrigger_RL_joint", "outrigger_RR_joint"):
        jp = stage.GetPrimAtPath(f"/MiR250/{name}")
        if jp.IsValid():
            drive = UsdPhysics.DriveAPI.Get(jp, "linear")
            if drive:
                drive.GetTargetPositionAttr().Set(-0.004)
    stage.GetRootLayer().Save()
    print(f"[extract] saved {out_path}")


def _export_bed_segment() -> None:
    out_path = ASSETS_DIR / "bed_seg.usd"
    src_usd = C70_USD if C70_USD.exists() else FINAL_USD
    src_prim_path = Sdf.Path("/World/Farm/Row_02") if C70_USD.exists() else Sdf.Path("/World/Farm/Row_02_seg1")

    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/BedSeg")
    stage.SetDefaultPrim(root.GetPrim())
    offset = UsdGeom.Xform.Define(stage, "/BedSeg/CenterOffset")
    seg = UsdGeom.Xform.Define(stage, "/BedSeg/CenterOffset/Row")
    seg.GetPrim().GetReferences().AddReference(str(src_usd), src_prim_path)

    # Rotate +90 deg around Z so bed length (1.0 m) runs along Y in front of robot (+X)
    xf = UsdGeom.Xformable(seg.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddRotateZOp().Set(90.0)

    # Center Gutter at local XY=(0, 0) using BBoxCache so bed sits at exact BED_FRONT_X in scene_cfg
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    gutter = stage.GetPrimAtPath("/BedSeg/CenterOffset/Row/Gutter")
    target = gutter if gutter.IsValid() else seg.GetPrim()
    rng = bc.ComputeWorldBound(target).ComputeAlignedRange()
    cx = 0.5 * (float(rng.GetMin()[0]) + float(rng.GetMax()[0]))
    cy = 0.5 * (float(rng.GetMin()[1]) + float(rng.GetMax()[1]))
    oxf = UsdGeom.Xformable(offset.GetPrim())
    oxf.ClearXformOpOrder()
    oxf.AddTranslateOp().Set(Gf.Vec3d(-cx, -cy, 0.0))

    # Ensure Gutter and Substrate have collision enabled
    for sub in ("Gutter", "Substrate"):
        p = stage.GetPrimAtPath(f"/BedSeg/CenterOffset/Row/{sub}")
        if p.IsValid() and not p.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI.Apply(p)
    stage.GetRootLayer().Save()

    # Verify centered Gutter bounds
    bc_verify = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    vrng = bc_verify.ComputeWorldBound(target).ComputeAlignedRange()
    print(f"[extract] saved {out_path} (Gutter min={tuple(round(v,3) for v in vrng.GetMin())} max={tuple(round(v,3) for v in vrng.GetMax())})")


def _export_berry_variant(src_usd: Path, prim_path: str, out_name: str) -> None:
    out_path = ASSETS_DIR / out_name
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Fruit")
    stage.SetDefaultPrim(root.GetPrim())
    offset = UsdGeom.Xform.Define(stage, "/Fruit/CenterOffset")
    berry = UsdGeom.Xform.Define(stage, "/Fruit/CenterOffset/Model")
    berry.GetPrim().GetReferences().AddReference(str(src_usd), Sdf.Path(prim_path))
    xf = UsdGeom.Xformable(berry.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddRotateXOp().Set(180.0)  # 꼭지(Calyx/Stub)가 위(+Z), 딸기 끝이 아래(-Z)로 향하게 정렬

    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    rng = bc.ComputeWorldBound(berry.GetPrim()).ComputeAlignedRange()
    c = 0.5 * (rng.GetMin() + rng.GetMax())
    oxf = UsdGeom.Xformable(offset.GetPrim())
    oxf.ClearXformOpOrder()
    oxf.AddTranslateOp().Set(Gf.Vec3d(-float(c[0]), -float(c[1]), -float(c[2])))

    stage.GetRootLayer().Save()
    print(f"[extract] saved {out_path}")


def _export_real_berry() -> None:
    variants = [
        (C70_USD, "/World/Farm/Row_02/PlantsV2/Plant_00020/Strawberry/Plant/Variant/Truss_0/Fruit_0", "real_berry_c70.usd"),
        (C80_USD, "/World/Farm/Row_02/PlantsV2/Plant_00020/Strawberry/Plant/Variant/Truss_1/Fruit_1", "real_berry_c80.usd"),
        (C90_USD, "/World/Farm/Row_02/PlantsV2/Plant_00020/Strawberry/Plant/Variant/Truss_1/Fruit_0", "real_berry_c90.usd"),
    ]
    for src_usd, prim_path, out_name in variants:
        if src_usd.exists():
            _export_berry_variant(src_usd, prim_path, out_name)
    # Keep default real_berry_fruit.usd synced with c70
    if C70_USD.exists():
        _export_berry_variant(
            C70_USD,
            "/World/Farm/Row_02/PlantsV2/Plant_00020/Strawberry/Plant/Variant/Truss_0/Fruit_0",
            "real_berry_fruit.usd",
        )
    else:
        _export_berry_variant(
            FINAL_USD,
            "/World/Farm/Row_00/PlantsV2/Plant_00000/Strawberry/Plant/Variant/Truss_0/Fruit_0",
            "real_berry_fruit.usd",
        )


if __name__ == "__main__":
    _export_mir250()
    _export_bed_segment()
    _export_real_berry()
    app.close()
