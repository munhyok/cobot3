"""`isaac_ws/world/taewon_part_test/longbed_mir250_test.usd` 위에 비파괴 오버레이 레이어
`isaac_ws/world/longbed_mir250_integration.usda`를 생성한다.

수행 내용 (원본 `longbed_mir250_test.usd` 미수정):
  1. `/World/M0609` 그리퍼를 문혁 V-홈 스펀지 니퍼 USD로 교체 + D455 `+Y` 상단 정위치 보정
  2. 4개 베드 전체의 구버전 딸기 프림을 비활성화(`active = false`)하고,
     `isaac_ws/world/variants/v2/` 클러스터 딸기를 4베드 전체 양면에 배치 (`/World/Farm/Row_XX/PlantsV2/...`)
  3. Y-스테이션(상자 교환대) + 적재 로봇(`robot_a`: MiR250 + 덱 컨베이어 + 수확상자)을
     `isaac_ws/world/y_station/y_station_usd.py`로 결합하거나 별도 레이어로 참조

실행 (Isaac Sim Python):
    ~/isaacsim/python.sh ros_ws/src/integration/integration_v4/tools/build_mir250_world.py
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import random
import sys

from isaacsim import SimulationApp

_app = SimulationApp({"headless": True})

import yaml  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402

HERE = Path(__file__).resolve()
PKG_DIR = HERE.parents[1]
REPO_DIR = HERE.parents[5]
WORLD_DIR = REPO_DIR / "isaac_ws" / "world"  # v4: 월드는 isaac_ws/world 의 것을 쓴다
DEFAULT_ZONES = PKG_DIR / "config" / "zones_mir250_4bed.yaml"
DEFAULT_OUT = WORLD_DIR / "longbed_mir250_integration.usda"


def _parse_args():
    ap = argparse.ArgumentParser(description="Build longbed_mir250_integration.usda overlay")
    ap.add_argument("--zones", default=str(DEFAULT_ZONES))
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--trusses", type=int, default=2,
                    help="사용할 딸기 화방(갈래) 수 필터 (기본 2: *_t2_*.usd만 사용, 0이면 전체)")
    return ap.parse_args()


def _measure_variant_hang_angle_deg(usd_path: Path) -> float:
    """Measure the local XY direction (deg) where Fruit_* prims hang in a variant USD."""
    st = Usd.Stage.Open(str(usd_path))
    if st is None:
        return 0.0
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    xs, ys = [], []
    for prim in st.Traverse():
        if prim.GetName().startswith("Fruit_"):
            c = bbox.ComputeWorldBound(prim).ComputeCentroid()
            xs.append(float(c[0]))
            ys.append(float(c[1]))
    if not xs:
        return 0.0
    mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
    if math.hypot(mx, my) < 1e-4:
        return 0.0
    return math.degrees(math.atan2(my, mx))


def _discover_beds_and_old_berries(base_stage: Usd.Stage):
    """Inspect `longbed_mir250_test.usd` to find bed bounding boxes (planter only) and old strawberry prims."""
    bbox_cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
    )
    bed_boxes = []
    old_berry_paths = []

    for prim in base_stage.Traverse():
        path = str(prim.GetPath())
        name = prim.GetName()
        lname = name.lower()
        # Exclude materials (/Looks) and robot prims
        if "/Looks" in path or "/M0609" in path or "/MiR250" in path or "/NovaCarter" in path:
            continue
        # Detect legacy strawberry/fruit/plant prims
        if any(tok in lname for tok in ("strawberry", "berry", "fruit", "plant", "berries", "plants")):
            parent_name = prim.GetParent().GetName().lower() if prim.GetParent() else ""
            if not any(tok in parent_name for tok in ("strawberry", "berry", "fruit", "plant", "berries", "plants")):
                old_berry_paths.append(path)
        # Detect bed segments (Row_00 .. Row_19 or Bed_00 ..)
        if name.startswith("Row_") or name.startswith("Bed_"):
            # Compute bbox of planter/bed structure ONLY (exclude tall Plants/Berries/Looks children)
            combined = Gf.Range3d()
            for child in prim.GetChildren():
                cl = child.GetName().lower()
                if any(tok in cl for tok in ("plant", "berry", "berries", "strawberry", "fruit", "looks")):
                    continue
                crng = bbox_cache.ComputeWorldBound(child).ComputeAlignedRange()
                if not crng.IsEmpty():
                    combined.UnionWith(crng)
            if combined.IsEmpty():
                combined = bbox_cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if not combined.IsEmpty():
                mn, mx = combined.GetMin(), combined.GetMax()
                if (mx[0] - mn[0]) > 0.5:
                    bed_boxes.append(
                        (
                            name,
                            (float(mn[0]), float(mn[1]), float(mn[2])),
                            (float(mx[0]), float(mx[1]), float(mx[2])),
                        )
                    )

    bed_boxes.sort(key=lambda item: item[0])
    return bed_boxes, old_berry_paths


def main() -> None:
    args = _parse_args()
    cfg = yaml.safe_load(Path(args.zones).read_text(encoding="utf-8"))["zone_harvest"]
    usd_cfg = cfg["usd"]
    base_usd_rel = usd_cfg["base_usd"]
    base_usd_abs = (WORLD_DIR / base_usd_rel).resolve()
    if not base_usd_abs.is_file():
        raise SystemExit(f"Base USD not found: {base_usd_abs}")

    variants_dir = (WORLD_DIR / "variants" / "v2").resolve()
    pattern = f"strawberry_plant_s*_t{args.trusses}_*.usd" if args.trusses > 0 else "strawberry_plant_s*_t*.usd"
    variant_files = sorted(
        p for p in variants_dir.glob(pattern) if p.is_file()
    )
    if not variant_files:
        raise SystemExit(f"No v2 variant USDs found in {variants_dir} matching {pattern}")
    variant_hang_deg = {vf: _measure_variant_hang_angle_deg(vf) for vf in variant_files}
    print(
        f"[build_mir250_world] Selected {len(variant_files)} variant(s) ({pattern}), "
        f"sample local hang angle={variant_hang_deg[variant_files[0]]:+.1f} deg"
    )

    print(f"[build_mir250_world] Opening base stage: {base_usd_abs}")
    base_stage = Usd.Stage.Open(str(base_usd_abs))
    bed_boxes, old_berry_paths = _discover_beds_and_old_berries(base_stage)
    print(f"[build_mir250_world] Found {len(bed_boxes)} bed(s), {len(old_berry_paths)} legacy berry/plant prim(s)")

    # Measure /World/House/Floor top Z so YStationPad sits 100% flush with greenhouse floor (zero step at x=-3.0)
    floor_top_z = 0.0
    floor_prim = base_stage.GetPrimAtPath("/World/House/Floor")
    if floor_prim and floor_prim.IsValid():
        _fb_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        _fr = _fb_cache.ComputeWorldBound(floor_prim).ComputeAlignedRange()
        if not _fr.IsEmpty():
            floor_top_z = float(_fr.GetMax()[2])
    print(f"[build_mir250_world] Greenhouse floor top z={floor_top_z:.4f} m")

    # Fallback 4-bed geometry (1.30 m aisles at y=+1.92 and y=-1.92) if bed prim names differ
    if not bed_boxes:
        bed_boxes = [
            ("Row_00", (0.0, -3.12, 0.0), (5.0, -2.57, 0.90)),
            ("Row_01", (0.0, -1.27, 0.0), (5.0, -0.72, 0.90)),
            ("Row_02", (0.0, 0.72, 0.0), (5.0, 1.27, 0.90)),
            ("Row_03", (0.0, 2.57, 0.0), (5.0, 3.12, 0.90)),
        ]
        print("[build_mir250_world] Using default 4-bed 1.30m layout coordinates")

    out_path = Path(args.out).resolve()
    base_overlay_path = out_path.with_name(out_path.stem + "_base.usda")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    if base_overlay_path.exists():
        base_overlay_path.unlink()
    layer = Sdf.Layer.CreateNew(str(base_overlay_path))
    if layer is None:
        raise SystemExit(f"Failed to create layer: {base_overlay_path}")
    try:
        layer.subLayerPaths.append(base_usd_rel)
        stage = Usd.Stage.Open(layer)
        stage.SetMetadata("defaultPrim", "World")
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        stage.SetEditTarget(Usd.EditTarget(layer))

        # 1. Deactivate all legacy strawberry prims cleanly in the overlay layer
        for p in old_berry_paths:
            over = stage.OverridePrim(p)
            over.SetActive(False)

        # 2. Override /World/M0609 with V-groove prismatic nipper USD + clean +Y D455 mount
        m0609 = stage.OverridePrim("/World/M0609")
        m0609.GetReferences().ClearReferences()
        m0609.GetReferences().AddReference(usd_cfg["gripper_usd"])
        UsdGeom.Xform.Define(stage, "/World/M0609/base_link/m0609_base")

        d455 = stage.OverridePrim("/World/M0609/angle_bracket/realsense_d455")
        d455.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3, custom=False).Set(Gf.Vec3d(0.0, 0.045, 0.05))
        d455.CreateAttribute("xformOp:rotateZYX", Sdf.ValueTypeNames.Float3, custom=False).Set(Gf.Vec3f(-90.0, 0.0, -90.0))
        d455.CreateAttribute("xformOp:scale", Sdf.ValueTypeNames.Float3, custom=False).Set(Gf.Vec3f(1.0, 1.0, 1.0))
        d455.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray, custom=False).Set(
            ["xformOp:translate", "xformOp:rotateZYX", "xformOp:scale"]
        )

        opt = UsdGeom.Xform.Define(
            stage,
            "/World/M0609/angle_bracket/realsense_d455/RSD455/Camera_OmniVision_OV9782_Color/camera_color_optical_frame",
        )
        opt_prim = opt.GetPrim()
        opt_prim.CreateAttribute("xformOp:orient", Sdf.ValueTypeNames.Quatd, custom=False).Set(Gf.Quatd(0.0, 1.0, 0.0, 0.0))
        opt_prim.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray, custom=False).Set(["xformOp:orient"])

        # 3. Populate all 4 beds (both aisle-facing edges) with isaac_ws/world/variants/v2 clustered plants
        # Keep original Row_XX Xforms untouched; place new clusters in sibling Row_XX_V2/PlantsV2 scopes
        # and convert world coords through /World/Farm inverse transform for exact alignment.
        rng = random.Random(args.seed)
        spacing = float(usd_cfg.get("plant_spacing_m", 0.45))
        if base_stage.GetPrimAtPath("/World/Farm").IsValid():
            farm_prim = stage.OverridePrim("/World/Farm")
            xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
            farm_inv = xform_cache.GetLocalToWorldTransform(base_stage.GetPrimAtPath("/World/Farm")).GetInverse()
        else:
            farm_prim = UsdGeom.Scope.Define(stage, "/World/Farm").GetPrim()
            farm_inv = Gf.Matrix4d(1.0)
        _ = farm_prim
        total_plants = 0

        for row_idx, (row_name, mn, mx) in enumerate(bed_boxes):
            row_path = f"/World/Farm/Row_{row_idx:02d}_V2"
            plants_scope = f"{row_path}/PlantsV2"
            UsdGeom.Scope.Define(stage, row_path)
            UsdGeom.Scope.Define(stage, plants_scope)

            x_start = mn[0] + 0.25
            x_end = mx[0] - 0.25
            z_top = mx[2] + 0.01  # Bed soil top surface so trusses arch cleanly over the aisle edge
            if row_idx == 0:
                print(
                    f"[build_mir250_world] Sample bed {row_name}: "
                    f"x=[{mn[0]:.3f}, {mx[0]:.3f}], y=[{mn[1]:.3f}, {mx[1]:.3f}], z=[{mn[2]:.3f}, {mx[2]:.3f}] -> z_top={z_top:.3f}"
                )
            p_idx = 0
            x = x_start
            while x <= x_end + 1e-6:
                # Place plants right at both -Y and +Y rims, rotated so trusses hang OUTWARD into the aisle
                for edge_y, target_hang_deg in ((mn[1] + 0.015, -90.0), (mx[1] - 0.015, 90.0)):
                    vfile = rng.choice(variant_files)
                    yaw_deg = target_hang_deg - variant_hang_deg[vfile]
                    rel_ref = f"./variants/v2/{vfile.name}"
                    plant_path = f"{plants_scope}/Plant_{p_idx:04d}"
                    sb_path = f"{plant_path}/Strawberry"
                    UsdGeom.Xform.Define(stage, plant_path)
                    sb = UsdGeom.Xform.Define(stage, sb_path)
                    sb_prim = sb.GetPrim()
                    sb_prim.GetReferences().AddReference(rel_ref)
                    local_pt = farm_inv.Transform(Gf.Vec3d(float(x), float(edge_y), float(z_top)))
                    sb_prim.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3, custom=False).Set(local_pt)
                    sb_prim.CreateAttribute("xformOp:rotateZ", Sdf.ValueTypeNames.Float, custom=False).Set(float(yaw_deg))
                    sb_prim.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray, custom=False).Set(
                        ["xformOp:translate", "xformOp:rotateZ"]
                    )
                    p_idx += 1
                    total_plants += 1
                x += spacing

        layer.Save()
    except Exception:
        if base_overlay_path.exists():
            base_overlay_path.unlink()
        raise
    del stage, layer

    # 4. Layer Y-station + Dual Loader robots (front: /World/Robot, back: /World/Robot_back) on top
    y_station_dir = str((WORLD_DIR / "y_station").resolve())
    if y_station_dir not in sys.path:
        sys.path.insert(0, y_station_dir)
    import crate_asset  # noqa: E402
    import mir_deck_conveyor  # noqa: E402
    import y_station_usd  # noqa: E402
    from y_station_layout import YStationConfig, YStationLayout  # noqa: E402
    from y_station_usd import build_into_world  # noqa: E402

    # Use pre-built isaac_ws/world/y_station/assets/mir250.usd directly when present (avoids URDF rebuild fallback to plain box)
    prebuilt_mir = (WORLD_DIR / "y_station" / "assets" / "mir250.usd").resolve()
    if prebuilt_mir.is_file():
        mir_deck_conveyor.ensure_mir_usd = lambda _out_dir: prebuilt_mir

    raw_dock_xyz = tuple(float(v) for v in usd_cfg.get("y_station_dock_xyz", [-4.8, 1.92, 0.0]))
    dock_xyz = (raw_dock_xyz[0], raw_dock_xyz[1], floor_top_z)
    dock_yaw = float(usd_cfg.get("y_station_dock_yaw_deg", -90.0))
    station_pad = tuple(float(v) for v in usd_cfg.get("y_station_pad", [-6.5, -3.8, -3.0, 3.8]))
    cfg_ys = YStationConfig()
    mir_mode = "urdf" if prebuilt_mir.is_file() else "auto"
    info = build_into_world(
        out_path=str(out_path),
        world_usd=str(base_overlay_path),
        cfg=cfg_ys,
        dock_pos=dock_xyz,
        dock_yaw_deg=dock_yaw,
        mir=mir_mode,
        pad=station_pad,
    )

    # 5. Spawn second loader robot ('back': /World/Robot_back + /World/Crates/back_0) using same MiR250 + deck module
    # Place it away from Y-station dock initially so neither loader overlaps before run_full_cycle_sim aligns formation.
    back_dock_xyz = (dock_xyz[0] + 1.8, dock_xyz[1] + 1.6, dock_xyz[2])
    back_dock_yaw = 0.0
    st2 = Usd.Stage.Open(str(out_path))
    layout = YStationLayout(cfg_ys)
    layer_dir = str(out_path.parent)
    asset_dir = str((WORLD_DIR / "y_station" / "assets").resolve())
    mats = {
        "belt": UsdShade.Material(st2.GetPrimAtPath("/World/PhysMat/Belt")),
        "wall": UsdShade.Material(st2.GetPrimAtPath("/World/PhysMat/Wall")),
        "crate": UsdShade.Material(st2.GetPrimAtPath("/World/PhysMat/Crate")),
    }
    old_looks = y_station_usd.LOOKS_ROOT
    y_station_usd.LOOKS_ROOT = y_station_usd.WORLD_LOOKS_ROOT
    try:
        back_robot = mir_deck_conveyor.build_robot(
            st2, "/World/Robot_back", layout, back_dock_xyz, back_dock_yaw, mats,
            mir=mir_mode, layer_dir=layer_dir, asset_dir=asset_dir,
        )
        back_crate_pos = (
            back_dock_xyz[0] + float(layout.rest_x),
            back_dock_xyz[1],
            back_dock_xyz[2] + cfg_ys.lane_z + mir_deck_conveyor.LOCK_Z_OFFSET,
        )
        back_crate_path = "/World/Crates/back_0"
        back_made = crate_asset.add_crate(
            st2, back_crate_path, back_crate_pos, back_dock_yaw,
            cfg_ys.crate_mass, False, layer_dir,
            phys=mats["crate"], fallback_color=y_station_usd.LOOKS["empty"][0],
        )
        back_lock = UsdPhysics.FixedJoint.Define(st2, "/World/Robot_back/Lock")
        back_lock.CreateBody0Rel().SetTargets([back_robot["deck"]["prim"]])
        back_lock.CreateBody1Rel().SetTargets([back_crate_path])
        back_lock.CreateLocalPos0Attr(Gf.Vec3f(*map(float, mir_deck_conveyor.lock_local_pos(layout))))
        back_lock.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
        back_lock.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        back_lock.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        back_lock.CreateJointEnabledAttr(True)
        back_lock.CreateCollisionEnabledAttr(mir_deck_conveyor.LOCK_COLLISION_ENABLED)
        back_lock.CreateExcludeFromArticulationAttr(True)
        back_robot["lock"] = "/World/Robot_back/Lock"
    finally:
        y_station_usd.LOOKS_ROOT = old_looks
    st2.GetRootLayer().Save()
    del st2

    info["crates"]["back_0"] = back_crate_path
    info["crate_models"]["back_0"] = back_made["model"]
    info["loaders"] = {
        "front": {
            "role": "front",
            **info["robot"],
            "crate_id": info["full_on_robot"],
            "crate_prim": info["crates"][info["full_on_robot"]],
        },
        "back": {
            "role": "back",
            **back_robot,
            "crate_id": "back_0",
            "crate_prim": back_crate_path,
        },
    }

    # Start front loader robot with an EMPTY green crate so harvested strawberries visibly accumulate inside
    usda_txt = out_path.read_text(encoding="utf-8")
    if "./box/harvest_box_050_00.usd" in usda_txt:
        usda_txt = usda_txt.replace("./box/harvest_box_050_00.usd", "./box/harvest_box_empty.usd", 1)
        usda_txt = usda_txt.replace("float physics:mass = 3.4", "float physics:mass = 0.9", 1)
        out_path.write_text(usda_txt, encoding="utf-8")
    info_path = out_path.with_name(out_path.stem + "_info.json")
    info_path.write_text(json.dumps(info, ensure_ascii=False, indent=2), encoding="utf-8")
    print(
        f"[build_mir250_world] Saved {out_path} ({out_path.stat().st_size} bytes, "
        f"deactivated={len(old_berry_paths)} legacy prims, spawned={total_plants} v2 clustered plants, "
        f"Y-station + Dual Loaders [front=/World/Robot, back=/World/Robot_back] -> {info_path.name})"
    )


if __name__ == "__main__":
    try:
        main()
    finally:
        _app.close()
