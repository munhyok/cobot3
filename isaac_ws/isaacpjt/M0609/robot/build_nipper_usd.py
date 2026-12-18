"""Build m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd (Option A: 2-stage integrated nipper jaw).

Moves BOTH the slim Prismatic sponge pads (8x12x22 mm, 8 mm stroke) and the upper right-triangle
blades (Z = 56..78 mm, ΔY = 9.2 mm above pad center) forward onto the 2-stage asymmetric nipper
jaw (26 mm tapered working section + 14 mm half-cone wedge nose, total length 40 mm).

Usage:
  USD_LIBS=/home/ubuntu/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311
  PYTHONPATH="$USD_LIBS" LD_LIBRARY_PATH="$USD_LIBS/bin:$LD_LIBRARY_PATH" \
      /home/ubuntu/isaacsim/python.sh /home/ubuntu/cobot3_ws/isaacpjt/M0609/robot/build_nipper_usd.py
"""

from __future__ import annotations

import os
import shutil
import sys
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

ROBOT_DIR = Path(__file__).resolve().parent
if str(ROBOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROBOT_DIR))

from nipper_tip import generate_nipper_jaw_mesh, save_stl

SRC_USD = ROBOT_DIR / "m0609_rg2_cutter_d455_sponge_prismatic.usd"
DST_USD = ROBOT_DIR / "m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd"
ROOT = "/m0609_rg2_cutter"

# Option A (Slim) geometric parameters (in left_inner_finger local frame; mirrored in X for right)
# Slim jaw (rx: 9.5->7.4 mm, ry: 5.5->5.0 mm, r_tip: 1.2 mm) with inner wall at ±17.5 mm (1.12 mm clear of stem at q=1.165 rad).
# Slim pad (6.7x8.0x20.0 mm, stroke 6.5 mm) stays 100% enclosed inside jaw at all strokes with 0 air gap at rest!
NIPPER_LOCAL_POS_L = Gf.Vec3d(-0.0175, 0.0050, 0.0520)
NIPPER_LOCAL_POS_R = Gf.Vec3d(+0.0175, 0.0050, 0.0520)

PAD_SIZE = Gf.Vec3f(0.0067, 0.012, 0.020)  # 6.7mm thick x 12mm high x 20mm long (recessed 0.2mm into jaw at rest)
PAD_STROKE = 0.0065                        # 6.5mm outward prismatic compression (fully enclosed inside slim jaw!)
PAD_STIFFNESS = 850.0                      # N/m (~4.6 N clamp at q=1.165 rad)
PAD_LOCAL_POS_L = Gf.Vec3f(-0.02065, 0.0050, 0.0660)
PAD_LOCAL_POS_R = Gf.Vec3f(+0.02065, 0.0050, 0.0660)

BLADE_LOCAL_POS_L = Gf.Vec3f(-0.0138, 0.01210, 0.0560)
BLADE_LOCAL_POS_R = Gf.Vec3f(+0.0138, 0.01295, 0.0560)


def compute_child_root_translate(stage: Usd.Stage, parent_path: str, local_offset: Gf.Vec3d) -> Gf.Vec3d:
    parent = stage.GetPrimAtPath(parent_path)
    t_p = parent.GetAttribute("xformOp:translate").Get()
    q_p = parent.GetAttribute("xformOp:orient").Get()
    q_d = Gf.Quatd(float(q_p.GetReal()), Gf.Vec3d(*[float(c) for c in q_p.GetImaginary()]))
    return Gf.Vec3d(t_p) + q_d.Transform(Gf.Vec3d(local_offset))


def define_nipper_materials(stage: Usd.Stage):
    # Visual material: sky-blue brushed metallic steel
    vis_path = f"{ROOT}/Looks/NipperTipVisual"
    vis_mat = UsdShade.Material.Define(stage, vis_path)
    shader = UsdShade.Shader.Define(stage, f"{vis_path}/Shader")
    shader.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    shader.SetSourceAsset("OmniPBR.mdl", "mdl")
    shader.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
    shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.45, 0.70, 0.88))
    shader.CreateInput("metallic_constant", Sdf.ValueTypeNames.Float).Set(0.65)
    shader.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(0.25)
    shader.CreateInput("specular_level", Sdf.ValueTypeNames.Float).Set(0.55)
    out = shader.CreateOutput("out", Sdf.ValueTypeNames.Token)
    vis_mat.CreateSurfaceOutput("mdl").ConnectToSource(out)
    vis_mat.CreateDisplacementOutput("mdl").ConnectToSource(out)
    vis_mat.CreateVolumeOutput("mdl").ConnectToSource(out)

    # Low-friction physics material (mu = 0.15, combine = min) for smooth stem parting
    phys_path = f"{ROOT}/Looks/NipperTipLowFrictionPhysicsMaterial"
    phys_mat = UsdShade.Material.Define(stage, phys_path)
    pm_prim = phys_mat.GetPrim()
    pm_api = UsdPhysics.MaterialAPI.Apply(pm_prim)
    pm_api.CreateStaticFrictionAttr(0.15)
    pm_api.CreateDynamicFrictionAttr(0.12)
    pm_api.CreateRestitutionAttr(0.0)
    # Apply PhysxMaterialAPI schema name & combine modes without requiring omni.usd.schema.physx import
    schemas = list(pm_prim.GetMetadata("apiSchemas").prependedItems) if pm_prim.HasMetadata("apiSchemas") else []
    if "PhysxMaterialAPI" not in schemas:
        pm_prim.AddAppliedSchema("PhysxMaterialAPI")
    pm_prim.CreateAttribute("physxMaterial:frictionCombineMode", Sdf.ValueTypeNames.Token, False).Set("min")
    pm_prim.CreateAttribute("physxMaterial:restitutionCombineMode", Sdf.ValueTypeNames.Token, False).Set("min")

    return vis_mat, phys_mat


def add_nipper_jaw_mesh(
    stage: Usd.Stage,
    parent_finger_path: str,
    mesh_name: str,
    local_pos: Gf.Vec3d,
    flip_x: bool,
    vis_mat: UsdShade.Material,
    phys_mat: UsdShade.Material,
):
    verts, faces = generate_nipper_jaw_mesh(flip_x=flip_x)
    mesh_path = f"{parent_finger_path}/{mesh_name}"
    mesh = UsdGeom.Mesh.Define(stage, mesh_path)
    mesh.CreateDoubleSidedAttr(False)
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreatePointsAttr([Gf.Vec3f(float(v[0]), float(v[1]), float(v[2])) for v in verts])
    mesh.CreateFaceVertexCountsAttr([3] * len(faces))
    mesh.CreateFaceVertexIndicesAttr([int(idx) for tri in faces for idx in tri])
    vmin = verts.min(axis=0)
    vmax = verts.max(axis=0)
    mesh.CreateExtentAttr([
        Gf.Vec3f(float(vmin[0]), float(vmin[1]), float(vmin[2])),
        Gf.Vec3f(float(vmax[0]), float(vmax[1]), float(vmax[2])),
    ])

    xf = UsdGeom.Xformable(mesh.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(local_pos)

    prim = mesh.GetPrim()
    UsdPhysics.CollisionAPI.Apply(prim)
    mc = UsdPhysics.MeshCollisionAPI.Apply(prim)
    mc.CreateApproximationAttr("convexHull")
    prim.AddAppliedSchema("PhysxCollisionAPI")
    prim.CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float, False).Set(0.0004)
    prim.CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float, False).Set(0.0)

    mb = UsdShade.MaterialBindingAPI.Apply(prim)
    mb.Bind(vis_mat, bindingStrength=UsdShade.Tokens.strongerThanDescendants)
    mb.Bind(phys_mat, bindingStrength=UsdShade.Tokens.strongerThanDescendants, materialPurpose="physics")


def update_pad(
    stage: Usd.Stage,
    side: str,
    finger_path: str,
    pad_local_pos: Gf.Vec3f,
    lower_lim: float,
    upper_lim: float,
):
    pad_path = f"{ROOT}/{side}_grip_pad"
    joint_path = f"{ROOT}/joints/{side}_grip_pad_joint"

    # Update pad initial assembled pose & mass
    pad_prim = stage.GetPrimAtPath(pad_path)
    new_t = compute_child_root_translate(stage, finger_path, Gf.Vec3d(pad_local_pos))
    pad_prim.GetAttribute("xformOp:translate").Set(new_t)
    if pad_prim.HasAttribute("physics:mass"):
        pad_prim.GetAttribute("physics:mass").Set(0.006)

    # Update visual & collision box scale (8x12x22 mm)
    half = Gf.Vec3f(PAD_SIZE[0] * 0.5, PAD_SIZE[1] * 0.5, PAD_SIZE[2] * 0.5)
    for sub in ("visuals", "collisions"):
        sub_prim = stage.GetPrimAtPath(f"{pad_path}/{sub}")
        if sub_prim.IsValid():
            sub_prim.SetInstanceable(False)
        m0 = stage.GetPrimAtPath(f"{pad_path}/{sub}/mesh_0")
        if m0.IsValid():
            m0.GetAttribute("xformOp:scale").Set(PAD_SIZE)
        box = stage.GetPrimAtPath(f"{pad_path}/{sub}/mesh_0/box")
        if box.IsValid():
            box.GetAttribute("extent").Set([-half, half])

    # Update prismatic joint anchor, stroke & stiffness
    jp = stage.GetPrimAtPath(joint_path)
    jp.GetAttribute("physics:localPos0").Set(pad_local_pos)
    jp.GetAttribute("physics:lowerLimit").Set(float(lower_lim))
    jp.GetAttribute("physics:upperLimit").Set(float(upper_lim))
    if jp.HasAttribute("drive:linear:physics:stiffness"):
        jp.GetAttribute("drive:linear:physics:stiffness").Set(float(PAD_STIFFNESS))


def update_blade(stage: Usd.Stage, side: str, finger_path: str, blade_local_pos: Gf.Vec3f):
    blade_path = f"{ROOT}/{side}_triangle_blade"
    joint_path = f"{ROOT}/joints/{side}_triangle_blade_joint"

    blade_prim = stage.GetPrimAtPath(blade_path)
    new_t = compute_child_root_translate(stage, finger_path, Gf.Vec3d(blade_local_pos))
    blade_prim.GetAttribute("xformOp:translate").Set(new_t)

    jp = stage.GetPrimAtPath(joint_path)
    jp.GetAttribute("physics:localPos0").Set(blade_local_pos)


def main():
    # Regenerate STLs so visual assets stay 100% synced with USD mesh
    stl_dir = ROBOT_DIR / "rg2" / "meshes" / "visual"
    for side, flip in (("left", False), ("right", True)):
        v, f = generate_nipper_jaw_mesh(flip_x=flip)
        save_stl(str(stl_dir / f"{side}_nipper_tip.stl"), v, f)

    shutil.copy2(SRC_USD, DST_USD)
    stage = Usd.Stage.Open(str(DST_USD))
    root_layer = stage.GetRootLayer()

    # Update omni_layer authoring_layer metadata
    cld = dict(root_layer.customLayerData)
    if "omni_layer" in cld:
        ol = dict(cld["omni_layer"])
        ol["authoring_layer"] = f"./{DST_USD.name}"
        cld["omni_layer"] = ol
        root_layer.customLayerData = cld

    vis_mat, phys_mat = define_nipper_materials(stage)

    add_nipper_jaw_mesh(
        stage, f"{ROOT}/left_inner_finger", "left_nipper_tip", NIPPER_LOCAL_POS_L, False, vis_mat, phys_mat
    )
    add_nipper_jaw_mesh(
        stage, f"{ROOT}/right_inner_finger", "right_nipper_tip", NIPPER_LOCAL_POS_R, True, vis_mat, phys_mat
    )

    update_pad(stage, "left", f"{ROOT}/left_inner_finger", PAD_LOCAL_POS_L, 0.0, PAD_STROKE)
    update_pad(stage, "right", f"{ROOT}/right_inner_finger", PAD_LOCAL_POS_R, -PAD_STROKE, 0.0)

    update_blade(stage, "left", f"{ROOT}/left_inner_finger", BLADE_LOCAL_POS_L)
    update_blade(stage, "right", f"{ROOT}/right_inner_finger", BLADE_LOCAL_POS_R)

    root_layer.Save()
    print(f"Successfully built {DST_USD}")

    # Verification readout
    for name in (
        f"{ROOT}/left_inner_finger/left_nipper_tip",
        f"{ROOT}/right_inner_finger/right_nipper_tip",
        f"{ROOT}/left_grip_pad",
        f"{ROOT}/right_grip_pad",
        f"{ROOT}/left_triangle_blade",
        f"{ROOT}/right_triangle_blade",
        f"{ROOT}/joints/left_grip_pad_joint",
        f"{ROOT}/joints/right_grip_pad_joint",
        f"{ROOT}/joints/left_triangle_blade_joint",
        f"{ROOT}/joints/right_triangle_blade_joint",
    ):
        p = stage.GetPrimAtPath(name)
        info = []
        for a in ("xformOp:translate", "physics:localPos0", "physics:lowerLimit", "physics:upperLimit"):
            if p.HasAttribute(a):
                info.append(f"{a}={p.GetAttribute(a).Get()}")
        print(f"  {name}: {', '.join(info)}")


if __name__ == "__main__":
    main()
