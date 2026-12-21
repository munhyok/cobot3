"""Unit test runner for M0609 RG2 Cutter strawberry harvesting (3 sponges x 3 cutting modes + ROS2).

Examples:
  # 1) GUI single test (built-in 5-phase harvest sequence)
  /home/ubuntu/isaacsim/python.sh harvest_test/run_harvest_unit_test.py \
      --sponge prismatic --cut-mode conditional_joint

  # 2) GUI + ROS2 external controller mode (/joint_states pub, /joint_command sub)
  /home/ubuntu/isaacsim/python.sh harvest_test/run_harvest_unit_test.py \
      --sponge prismatic --cut-mode dynamic_split --ros2

  # 3) Offset / stem tilt stress test
  /home/ubuntu/isaacsim/python.sh harvest_test/run_harvest_unit_test.py \
      --sponge compliant --cut-mode dynamic_split --x-offset 0.004 --z-offset 0.005 --tilt-deg 15

  # 4) Full 3x3 headless automated benchmark (prints summary table + saves CSV)
  /home/ubuntu/isaacsim/python.sh harvest_test/run_harvest_unit_test.py --matrix --headless
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional

# Parse CLI args BEFORE SimulationApp so --headless takes effect immediately
def parse_args():
    p = argparse.ArgumentParser(description="M0609 Strawberry Harvest Unit Test")
    p.add_argument(
        "--sponge",
        choices=["prismatic", "prismatic_nipper", "compliant", "deformable"],
        default="prismatic_nipper",
        help="Sponge pad implementation variant (prismatic_nipper = prismatic + half-cone nipper tips)",
    )
    p.add_argument(
        "--cut-mode",
        choices=["conditional_joint", "dynamic_split", "breakable_joint"],
        default="conditional_joint",
        help="Stem cutting logic variant",
    )
    p.add_argument("--ros2", action="store_true", help="Enable ROS2 OmniGraph bridge (/joint_states, /joint_command)")
    p.add_argument(
        "--ros2-manual",
        action="store_true",
        help="With --ros2, skip built-in auto sequence and let external ROS2 node drive the robot",
    )
    p.add_argument("--headless", action="store_true", help="Run without GUI window")
    p.add_argument("--matrix", action="store_true", help="Run all 3x3 sponge x cut_mode combinations")
    p.add_argument("--x-offset", type=float, default=0.0, help="Strawberry stem X offset (m, approach axis)")
    p.add_argument("--y-offset", type=float, default=0.0, help="Strawberry stem Y offset (m, lateral axis)")
    p.add_argument("--z-offset", type=float, default=0.0, help="Strawberry stem Z offset (m, vertical axis)")
    p.add_argument(
        "--stem-flexibility",
        choices=["rigid", "medium", "soft"],
        default="medium",
        help="Stem bending compliance: rigid (FixedJoint), medium (realistic D6), soft (tender D6)",
    )
    p.add_argument(
        "--cluster",
        action="store_true",
        help="Enable multi-stem cluster parting test (spawns 4 flanking unripe stems + narrow nipper approach)",
    )
    p.add_argument(
        "--num-distractors",
        type=int,
        default=0,
        help="Number of flanking distractor stems (0, 2, or 4; overridden to 4 if --cluster is set)",
    )
    p.add_argument(
        "--approach-finger-rad",
        type=float,
        default=-1.0,
        help="Finger joint angle during approach (rad). Default: 0.90 in --cluster mode (17mm sponge channel + wedge parting), 0.0 otherwise",
    )
    p.add_argument("--tilt-deg", type=float, default=0.0, help="Stem tilt angle in deg (around world X)")
    p.add_argument("--fruit-mass", type=float, default=0.030, help="Strawberry mass in kg (default 0.030)")
    p.add_argument("--break-force", type=float, default=3.5, help="Mode 3 breakForce (N)")
    p.add_argument("--break-torque", type=float, default=0.025, help="Mode 3 breakTorque (N*m)")
    p.add_argument("--cut-angle", type=float, default=1.130, help="Mode 1/2 cut trigger finger_joint angle (rad)")
    p.add_argument(
        "--realistic-berry",
        action="store_true",
        help="Use Hoteasik realistic strawberry USD visual (world/strawberries/berry_000.usd) over physics collider",
    )
    p.add_argument(
        "--plant-variant",
        type=str,
        default="",
        help="Load a strawberry plant USD, path relative to world/variants/ (e.g. v1/strawberry_plant_s11_t2_00.usd)",
    )
    p.add_argument(
        "--enable-camera",
        action="store_true",
        help="Publish wrist D455 /rgb, /depth, /camera_info and /tf (base_link -> sim_camera) when --ros2 is set",
    )
    p.add_argument("--keep-open", action="store_true", help="Keep GUI open after auto test finishes")
    return p.parse_args()


ARGS = parse_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": ARGS.headless})

# Ensure local harvest_test modules are importable
THIS_DIR = Path(__file__).resolve().parent
M0609_DIR = (
    THIS_DIR.parent
    if (THIS_DIR.parent / "robot").is_dir()
    else THIS_DIR.parents[3] / "isaac_ws" / "isaacpjt" / "M0609"
)
ROBOT_DIR = M0609_DIR / "robot"
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import numpy as np
import omni.kit.commands
import omni.timeline
import omni.usd
from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver
from omni.physx import get_physx_interface
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

from cutting_modes import CutEvent, PlantVariantCutter, create_cutter
from ros2_bridge_setup import create_ros2_harvest_graph
from strawberry_rig import StrawberryRig

SPONGE_USDS = {
    "prismatic": str(ROBOT_DIR / "m0609_rg2_cutter_d455_sponge_prismatic.usd"),
    "prismatic_nipper": str(ROBOT_DIR / "m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd"),
    "compliant": str(ROBOT_DIR / "m0609_rg2_cutter_d455_sponge_compliant.usd"),
    "deformable": str(ROBOT_DIR / "m0609_rg2_cutter_d455_sponge_deformable.usd"),
}

ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
URDF_IK_PATH = str(ROBOT_DIR / "m0609_rg2.urdf")
DESC_IK_PATH = str(M0609_DIR / "descriptor" / "m0609_robot_description.yaml")

# Target horizontal approach orientation:
# Local +Z -> World +X (forward approach)
# Local +Y -> World +Z (UP so blades at +Y sit ABOVE sponge pads!)
# Local +X -> World +Y (fingers open/close horizontally along World Y)
APPROACH_QUAT_WXYZ = np.array([0.5, 0.5, 0.5, 0.5], dtype=float)

TCP_PRE_APPROACH = np.array([0.36, 0.00, 0.36], dtype=float)
TCP_APPROACH = np.array([0.46, 0.00, 0.36], dtype=float)
TCP_RETREAT = np.array([0.36, 0.00, 0.36], dtype=float)
TCP_CARRY = np.array([0.36, -0.22, 0.44], dtype=float)
BASKET_POS = np.array([0.36, -0.22, 0.05], dtype=float)


@dataclass
class TestMetrics:
    sponge: str
    cut_mode: str
    no_premature_cut: bool = True
    cut_success: bool = False
    cut_angle_rad: float = float("nan")
    cut_z_error_mm: float = float("nan")
    max_cut_speed_mps: float = 0.0
    hold_success: bool = False
    carry_slip_mm: float = float("nan")
    release_success: bool = False
    overall_pass: bool = False
    notes: str = ""


def solve_arm_waypoints() -> Dict[str, np.ndarray]:
    """Compute singularity-free IK joint targets (including Cartesian straight-line approach path)."""
    ik = LulaKinematicsSolver(robot_description_path=DESC_IK_PATH, urdf_path=URDF_IK_PATH)
    # Elbow-up warm start with joint_5 clearly away from 0 deg wrist singularity
    warm = np.radians([0.0, -25.0, 115.0, 0.0, 20.0, 90.0])

    waypoints = {}
    # 11-point Cartesian straight-line approach (1 cm steps) so gripper moves dead-straight along +X!
    approach_path = []
    for k in range(11):
        frac = k / 10.0
        pos = TCP_PRE_APPROACH * (1.0 - frac) + TCP_APPROACH * frac
        q, ok = ik.compute_inverse_kinematics("gripper_center", pos, APPROACH_QUAT_WXYZ, warm_start=warm)
        if not ok:
            raise RuntimeError(f"IK failed along approach step {k} at {pos}")
        q = np.array(q, dtype=float)
        approach_path.append(q)
        warm = q

    waypoints["pre_approach"] = approach_path[0]
    waypoints["approach_path"] = approach_path
    waypoints["approach"] = approach_path[-1]
    waypoints["retreat_path"] = list(reversed(approach_path))
    waypoints["retreat"] = approach_path[0]

    q_carry, ok = ik.compute_inverse_kinematics("gripper_center", TCP_CARRY, APPROACH_QUAT_WXYZ, warm_start=approach_path[0])
    if not ok:
        raise RuntimeError(f"IK failed for carry at {TCP_CARRY}")
    waypoints["carry"] = np.array(q_carry, dtype=float)
    return waypoints


def build_test_stage(sponge: str, cut_mode: str, stem_center: Optional[np.ndarray] = None, enable_ros2: bool = False):
    """Create a fresh GPU-dynamics stage referencing the selected sponge robot + strawberry rig."""
    usd_ctx = omni.usd.get_context()
    usd_ctx.new_stage()
    simulation_app.update()
    stage = usd_ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    # GPU PhysicsScene (120Hz TGS + CCD)
    scene = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr().Set(9.81)
    ps = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    ps.CreateEnableGPUDynamicsAttr().Set(True)
    ps.CreateBroadphaseTypeAttr().Set("GPU")
    ps.CreateSolverTypeAttr().Set("TGS")
    ps.CreateEnableCCDAttr().Set(True)
    ps.CreateEnableStabilizationAttr().Set(True)
    ps.CreateTimeStepsPerSecondAttr().Set(120)
    ps.CreateGpuMaxRigidContactCountAttr().Set(524288)
    ps.CreateGpuMaxRigidPatchCountAttr().Set(163840)
    ps.CreateGpuFoundLostPairsCapacityAttr().Set(262144)
    ps.CreateGpuTempBufferCapacityAttr().Set(16777216)
    ps.CreateGpuHeapCapacityAttr().Set(67108864)

    # Ground plane
    ground = UsdGeom.Cube.Define(stage, "/World/GroundPlane")
    ground.CreateSizeAttr().Set(1.0)
    gxf = UsdGeom.Xformable(ground.GetPrim())
    gxf.ClearXformOpOrder()
    gxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.025))
    gxf.AddScaleOp().Set(Gf.Vec3f(6.0, 6.0, 0.05))
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())

    # Light
    try:
        omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
    except Exception:
        pass

    # Reference the sponge robot USD under /World/m0609_rg2_cutter
    robot_root = "/World/m0609_rg2_cutter"
    robot_prim = stage.DefinePrim(robot_root, "Xform")
    robot_prim.GetReferences().AddReference(SPONGE_USDS[sponge])
    simulation_app.update()

    # Strengthen arm joint drives slightly for crisp trajectory tracking under horizontal reach
    arm_stiffness = {
        "joint_1": 1e5, "joint_2": 1e5, "joint_3": 8e4,
        "joint_4": 4e4, "joint_5": 2e4, "joint_6": 1e4,
    }
    arm_damping = {
        "joint_1": 3e3, "joint_2": 3e3, "joint_3": 2.5e3,
        "joint_4": 1.2e3, "joint_5": 6e2, "joint_6": 3e2,
    }
    for jname in ARM_JOINTS:
        jp = stage.GetPrimAtPath(f"{robot_root}/joints/{jname}")
        if jp.IsValid():
            jp.GetAttribute("drive:angular:physics:stiffness").Set(arm_stiffness[jname])
            jp.GetAttribute("drive:angular:physics:damping").Set(arm_damping[jname])

    rig = None
    plant_root = None
    if ARGS.plant_variant and stem_center is not None:
        variants_dir = THIS_DIR.parents[3] / "world" / "variants"
        variant_path = Path(ARGS.plant_variant)
        if not variant_path.is_file():
            variant_path = variants_dir / ARGS.plant_variant
        if not variant_path.is_file():
            raise FileNotFoundError(f"Plant variant USD not found: {variant_path}")

        plant_root = "/World/StrawberryPlant"
        plant_wrapper = UsdGeom.Xform.Define(stage, plant_root)
        pxf = UsdGeom.Xformable(plant_wrapper.GetPrim())
        pxf.ClearXformOpOrder()
        t_op = pxf.AddTranslateOp()
        t_op.Set(Gf.Vec3d(0.0, 0.0, 0.0))
        pxf.AddRotateZOp().Set(90.0)

        plant_asset_path = f"{plant_root}/Asset"
        plant_asset = stage.DefinePrim(plant_asset_path, "Xform")
        plant_asset.GetReferences().AddReference(str(variant_path))
        simulation_app.update()

        # Measure actual world-space center AFTER Z=90 deg rotation (without disturbing asset's own xformOps)
        var_prim = stage.GetPrimAtPath(f"{plant_asset_path}/Plant/Variant")
        bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        if var_prim.IsValid():
            berry_rng = bbox_cache.ComputeWorldBound(var_prim).ComputeAlignedRange()
            cluster_center = np.array(berry_rng.GetMidpoint(), dtype=float)
        else:
            berry_rng = bbox_cache.ComputeWorldBound(plant_asset).ComputeAlignedRange()
            cluster_center = np.array(berry_rng.GetMidpoint(), dtype=float)

        # Place berry cluster at x=0.51 so even front-most berries (x>=0.48) are 100% reachable with TCP_Z=0.244m
        desired_center = np.array([0.51, 0.00, 0.42], dtype=float) + np.array(
            [ARGS.x_offset, ARGS.y_offset, ARGS.z_offset], dtype=float
        )
        shift = desired_center - cluster_center
        t_op.Set(Gf.Vec3d(*shift))
        simulation_app.update()
        print(
            f"[PlantVariant] Loaded {variant_path.name} (original berries & pedicels preserved) "
            f"| cluster_center={np.round(desired_center, 3)}"
        )

        # Filter rigid blade-vs-plant collision so blades cut cleanly while sponge pads grip physically
        cg_blades = UsdPhysics.CollisionGroup.Define(stage, "/World/CollisionGroups/Blades")
        cg_blades.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets([
            Sdf.Path(f"{robot_root}/left_triangle_blade"),
            Sdf.Path(f"{robot_root}/right_triangle_blade"),
        ])
        cg_plant = UsdPhysics.CollisionGroup.Define(stage, "/World/CollisionGroups/StrawberryPlant")
        cg_plant.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets([Sdf.Path(plant_root)])
        cg_blades.CreateFilteredGroupsRel().SetTargets([Sdf.Path("/World/CollisionGroups/StrawberryPlant")])
    elif stem_center is not None:
        n_dist = 4 if ARGS.cluster else ARGS.num_distractors
        berry_usd = None
        dist_berry_usd = None
        if ARGS.realistic_berry:
            world_berries = THIS_DIR.parents[3] / "world" / "strawberries"
            cand_ripe = world_berries / "berry_000.usd"
            cand_unripe = world_berries / "berry_001.usd"
            if cand_ripe.is_file():
                berry_usd = str(cand_ripe)
            if cand_unripe.is_file():
                dist_berry_usd = str(cand_unripe)
            print(f"[RealisticBerry] ripe={berry_usd}, unripe={dist_berry_usd}")

        rig = StrawberryRig(
            stage=stage,
            cut_mode=cut_mode,
            stem_center_world=stem_center,
            fruit_mass=ARGS.fruit_mass,
            tilt_deg=ARGS.tilt_deg,
            stem_flexibility=ARGS.stem_flexibility,
            num_distractors=n_dist,
            break_force=ARGS.break_force,
            break_torque=ARGS.break_torque,
            basket_center=BASKET_POS,
            berry_usd_path=berry_usd,
            distractor_berry_usd_path=dist_berry_usd,
        )
        rig.build()

        # For software-triggered cutting modes (1 & 2), disable rigid blade-vs-stem collision
        # so the sharp blades pass cleanly through the stem without blocking or kicking it,
        # while sponge pads maintain 100% full physical gripping contact!
        # For Mode 3 (breakable_joint), keep blade collision ON for pure physical shear breaking.
        if cut_mode in ("conditional_joint", "dynamic_split"):
            cg_blades = UsdPhysics.CollisionGroup.Define(stage, "/World/CollisionGroups/Blades")
            cg_blades.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets([
                Sdf.Path(f"{robot_root}/left_triangle_blade"),
                Sdf.Path(f"{robot_root}/right_triangle_blade"),
            ])
            cg_stem = UsdPhysics.CollisionGroup.Define(stage, "/World/CollisionGroups/StrawberryRig")
            cg_stem.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets([
                Sdf.Path(rig.root_path),
            ])
            cg_blades.CreateFilteredGroupsRel().SetTargets([Sdf.Path("/World/CollisionGroups/StrawberryRig")])

    if enable_ros2:
        create_ros2_harvest_graph(
            robot_prim_path=robot_root,
            enable_camera=bool(ARGS.enable_camera or ARGS.realistic_berry or ARGS.plant_variant),
        )

    simulation_app.update()
    return stage, robot_root, rig, plant_root


def set_arm_and_finger_targets(stage: Usd.Stage, robot_root: str, q_arm_rad: np.ndarray, q_finger_rad: float):
    for jname, val_rad in zip(ARM_JOINTS, q_arm_rad):
        jp = stage.GetPrimAtPath(f"{robot_root}/joints/{jname}")
        jp.GetAttribute("drive:angular:physics:targetPosition").Set(math.degrees(float(val_rad)))
    fj = stage.GetPrimAtPath(f"{robot_root}/joints/finger_joint")
    fj.GetAttribute("drive:angular:physics:targetPosition").Set(math.degrees(float(q_finger_rad)))


def snapshot_robot_link_poses(stage: Usd.Stage, robot_root: str) -> Dict[str, tuple]:
    """Capture initial local translate/orient of every robot link for clean GUI Stop reset."""
    poses = {}
    root_prim = stage.GetPrimAtPath(robot_root)
    if not root_prim.IsValid():
        return poses
    for child in root_prim.GetChildren():
        if child.HasAttribute("xformOp:translate") and child.HasAttribute("xformOp:orient"):
            t = child.GetAttribute("xformOp:translate").Get()
            o = child.GetAttribute("xformOp:orient").Get()
            if t is not None and o is not None:
                poses[str(child.GetPath())] = (t, o)
    return poses


def reset_robot_to_initial_pose(stage: Usd.Stage, robot_root: str, initial_link_poses: Dict[str, tuple]):
    """Restore all robot joint drives/states and link poses back to exact initial configuration."""
    zero_v = Gf.Vec3f(0.0, 0.0, 0.0)
    joints_prim = stage.GetPrimAtPath(f"{robot_root}/joints")
    if joints_prim.IsValid():
        for jp in joints_prim.GetChildren():
            for attr_name in (
                "drive:angular:physics:targetPosition",
                "drive:angular:physics:targetVelocity",
                "state:angular:physics:position",
                "state:angular:physics:velocity",
                "drive:linear:physics:targetPosition",
                "drive:linear:physics:targetVelocity",
                "state:linear:physics:position",
                "state:linear:physics:velocity",
            ):
                if jp.HasAttribute(attr_name):
                    jp.GetAttribute(attr_name).Set(0.0)

    for prim_path, (t, o) in initial_link_poses.items():
        p = stage.GetPrimAtPath(prim_path)
        if not p.IsValid():
            continue
        p.GetAttribute("xformOp:translate").Set(t)
        p.GetAttribute("xformOp:orient").Set(o)
        if p.HasAttribute("physics:velocity"):
            p.GetAttribute("physics:velocity").Set(zero_v)
        if p.HasAttribute("physics:angularVelocity"):
            p.GetAttribute("physics:angularVelocity").Set(zero_v)


def get_pad_and_blade_world_midpoints(stage: Usd.Stage, robot_root: str, sponge: str):
    xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    l_blade = stage.GetPrimAtPath(f"{robot_root}/left_triangle_blade")
    r_blade = stage.GetPrimAtPath(f"{robot_root}/right_triangle_blade")
    lb = np.array(xf_cache.GetLocalToWorldTransform(l_blade).Transform(Gf.Vec3d(-0.007, 0.0, 0.011)), dtype=float)
    rb = np.array(xf_cache.GetLocalToWorldTransform(r_blade).Transform(Gf.Vec3d(0.007, 0.0, 0.011)), dtype=float)
    blade_mid = 0.5 * (lb + rb)

    if sponge == "deformable":
        # Use left/right inner finger + pad offset (-0.0195, 0.005, 0.042) / (+0.0195, 0.005, 0.042)
        lf = stage.GetPrimAtPath(f"{robot_root}/left_inner_finger")
        rf = stage.GetPrimAtPath(f"{robot_root}/right_inner_finger")
        lp = np.array(xf_cache.GetLocalToWorldTransform(lf).Transform(Gf.Vec3d(-0.0195, 0.005, 0.042)), dtype=float)
        rp = np.array(xf_cache.GetLocalToWorldTransform(rf).Transform(Gf.Vec3d(0.0195, 0.005, 0.042)), dtype=float)
    else:
        lp_prim = stage.GetPrimAtPath(f"{robot_root}/left_grip_pad")
        rp_prim = stage.GetPrimAtPath(f"{robot_root}/right_grip_pad")
        lp = np.array(xf_cache.GetLocalToWorldTransform(lp_prim).ExtractTranslation(), dtype=float)
        rp = np.array(xf_cache.GetLocalToWorldTransform(rp_prim).ExtractTranslation(), dtype=float)
    pad_mid = 0.5 * (lp + rp)
    return pad_mid, blade_mid


def calibrate_blade_world_center(waypoints: Dict[str, np.ndarray]) -> np.ndarray:
    """Dry-run prismatic robot to Q_APPROACH (q_finger=1.11 rad) to measure exact blade shear center."""
    stage, robot_root, _, _ = build_test_stage("prismatic", "conditional_joint", stem_center=None, enable_ros2=False)
    timeline = omni.timeline.get_timeline_interface()
    physx = get_physx_interface()
    dt = 1.0 / 120.0

    q0 = np.zeros(6)
    set_arm_and_finger_targets(stage, robot_root, q0, 0.0)
    timeline.play()

    for i in range(120):
        frac = min(1.0, (i + 1) / 90.0)
        set_arm_and_finger_targets(stage, robot_root, q0 * (1 - frac) + waypoints["approach"] * frac, 1.11 * frac)
        physx.update_simulation(dt, 0.0)
        physx.update_transformations(True, True, True, False)
        if i % 20 == 0:
            simulation_app.update()

    pad_mid, blade_mid = get_pad_and_blade_world_midpoints(stage, robot_root, "prismatic")
    print(f"[Calibrate @ Q_APPROACH] pad_mid={np.round(pad_mid, 4)}, blade_mid={np.round(blade_mid, 4)}, dZ_blade_above_pad={(blade_mid[2]-pad_mid[2])*1000:.1f} mm")
    timeline.stop()
    simulation_app.update()
    return blade_mid


def run_single_test(
    sponge: str,
    cut_mode: str,
    waypoints: Dict[str, np.ndarray],
    nominal_blade_center: np.ndarray,
    enable_ros2: bool = False,
    ros2_manual: bool = False,
) -> TestMetrics:
    # Choose approach aperture: 0.90 rad in cluster mode gives a 17mm clear channel between sponge pads
    # while positioning the half-cone outer wedges at ±[15.5, 26.5] mm to part flanking stems cleanly!
    n_dist = 4 if ARGS.cluster else ARGS.num_distractors
    if ARGS.approach_finger_rad >= 0.0:
        f_approach = float(ARGS.approach_finger_rad)
    else:
        f_approach = 0.90 if n_dist > 0 else 0.0

    print("\n" + "=" * 76)
    print(
        f"UNIT TEST | sponge={sponge} | cut_mode={cut_mode} | stem={ARGS.stem_flexibility} | "
        f"distractors={n_dist} (q_approach={f_approach:.2f}rad) | "
        f"offset=({ARGS.x_offset*1e3:.1f}, {ARGS.y_offset*1e3:.1f}, {ARGS.z_offset*1e3:.1f})mm | tilt={ARGS.tilt_deg:.1f}deg"
    )
    print("=" * 76)

    # Align stem center (where joint_seg_2 sits in Modes 1 & 3) to nominal_blade_center + user offsets
    stem_center = nominal_blade_center + np.array([ARGS.x_offset, ARGS.y_offset, ARGS.z_offset], dtype=float)

    stage, robot_root, rig, plant_root = build_test_stage(sponge, cut_mode, stem_center=stem_center, enable_ros2=enable_ros2)
    if plant_root is not None:
        cutter = PlantVariantCutter(
            stage,
            robot_root,
            plant_root=plant_root,
            cut_angle_rad=ARGS.cut_angle,
            stem_flexibility=ARGS.stem_flexibility,
        )
    else:
        cutter = create_cutter(stage, robot_root, rig, cut_mode, cut_angle_rad=ARGS.cut_angle)
    initial_robot_poses = snapshot_robot_link_poses(stage, robot_root)

    timeline = omni.timeline.get_timeline_interface()
    physx = get_physx_interface()
    dt = 1.0 / 120.0
    sim_time = 0.0
    stop_requested = False

    def reset_scene_to_initial():
        nonlocal sim_time
        sim_time = 0.0
        reset_robot_to_initial_pose(stage, robot_root, initial_robot_poses)
        if rig is not None:
            rig.reset()
        cutter.reset()
        print("[RESET] Simulation stopped -> robot & strawberry restored to initial pose.")

    def _on_timeline_event(event):
        nonlocal stop_requested
        if event.type == int(omni.timeline.TimelineEventType.STOP):
            stop_requested = True
            reset_scene_to_initial()

    timeline_sub = timeline.get_timeline_event_stream().create_subscription_to_pop_by_type(
        int(omni.timeline.TimelineEventType.STOP), _on_timeline_event
    )

    metrics = TestMetrics(sponge=sponge, cut_mode=cut_mode)

    def sim_step(render_every: int = 2, step_idx: int = 0):
        nonlocal sim_time
        if not timeline.is_playing():
            simulation_app.update()
            return None
        physx.update_simulation(dt, 0.0)
        physx.update_transformations(True, True, True, False)
        sim_time += dt
        ev = cutter.step(sim_time)
        if not ARGS.headless and (step_idx % render_every == 0):
            simulation_app.update()
        elif ARGS.headless and (step_idx % 20 == 0):
            simulation_app.update()
        return ev

    # ROS2 manual mode: start simulation and let external ROS2 node control everything
    if enable_ros2 and ros2_manual:
        print(
            "[ROS2 MANUAL] Simulation running. Send sensor_msgs/JointState to /joint_command.\n"
            "              Press Stop (■) in GUI to reset robot & strawberry back to initial pose; Play (▶) to run again."
        )
        timeline.play()
        step_i = 0
        try:
            while simulation_app.is_running():
                if timeline.is_playing():
                    ev = sim_step(render_every=1, step_idx=step_i)
                    if ev is not None:
                        print(f"  [CUT EVENT @ t={ev.sim_time:.2f}s] q={ev.finger_rad:.3f}rad z={ev.cut_world_z:.4f}m | {ev.detail}")
                    step_i += 1
                else:
                    simulation_app.update()
        except KeyboardInterrupt:
            pass
        timeline_sub = None
        timeline.stop()
        return metrics

    # Built-in 5-phase cutting strategy unit test
    q_zero = np.zeros(6)

    def run_auto_sequence(record_metrics: bool = True):
        nonlocal stop_requested
        stop_requested = False
        set_arm_and_finger_targets(stage, robot_root, q_zero, 0.0)
        if not timeline.is_playing():
            timeline.play()
            timeline.commit()
            simulation_app.update()

        def ramp_move(q_from, q_to, f_from, f_to, steps, phase_name) -> bool:
            for i in range(steps):
                if stop_requested or not timeline.is_playing() or not simulation_app.is_running():
                    return False
                frac = (i + 1) / float(steps)
                q_cmd = q_from * (1.0 - frac) + q_to * frac
                f_cmd = f_from * (1.0 - frac) + f_to * frac
                set_arm_and_finger_targets(stage, robot_root, q_cmd, f_cmd)
                ev = sim_step(step_idx=i)
                if ev is not None:
                    print(f"  [{phase_name}] CUT EVENT @ t={ev.sim_time:.2f}s q={ev.finger_rad:.3f}rad | {ev.detail}")
                    if record_metrics and phase_name in ("MoveToPreApproach", "Approach", "PreGrasp"):
                        metrics.no_premature_cut = False
                if record_metrics and phase_name == "Cut" and cutter.cut_event is not None:
                    spd = rig.get_active_fruit_speed()
                    if spd > metrics.max_cut_speed_mps:
                        metrics.max_cut_speed_mps = spd
            return True

        # Phase 0: Smoothly move from upright zero pose -> Pre-approach (set approach aperture)
        if not ramp_move(q_zero, waypoints["pre_approach"], 0.0, f_approach, steps=150, phase_name="MoveToPreApproach"):
            return None
        if not ramp_move(waypoints["pre_approach"], waypoints["pre_approach"], f_approach, f_approach, steps=30, phase_name="MoveToPreApproach"):
            return None

        # Phase 1: Cartesian straight-line horizontal approach (+X) — half-cone tips part flanking stems cleanly!
        app_path = waypoints["approach_path"]
        for k in range(len(app_path) - 1):
            if not ramp_move(app_path[k], app_path[k + 1], f_approach, f_approach, steps=15, phase_name="Approach"):
                return None
        if not ramp_move(waypoints["approach"], waypoints["approach"], f_approach, f_approach, steps=20, phase_name="Approach"):
            return None

        parting_mm = rig.get_distractor_outward_deflections_mm()
        if parting_mm:
            print(f"  [Approach] Distractor outward parting: {[round(v, 1) for v in parting_mm]} mm")

        # Phase 2: Two-stage grasp — Stage 1: slow pre-grasp to 1.06 rad + 0.2s settle
        fruit_rest_xy = rig.get_active_fruit_world_pos()[:2].copy()
        max_pregrasp_sway_mm = 0.0
        if not ramp_move(waypoints["approach"], waypoints["approach"], f_approach, 1.06, steps=90, phase_name="PreGrasp"):
            return None
        max_pregrasp_sway_mm = max(
            max_pregrasp_sway_mm,
            float(np.linalg.norm(rig.get_active_fruit_world_pos()[:2] - fruit_rest_xy) * 1000.0),
        )
        if not ramp_move(waypoints["approach"], waypoints["approach"], 1.06, 1.06, steps=24, phase_name="PreGrasp"):
            return None
        max_pregrasp_sway_mm = max(
            max_pregrasp_sway_mm,
            float(np.linalg.norm(rig.get_active_fruit_world_pos()[:2] - fruit_rest_xy) * 1000.0),
        )

        # Phase 3: Stage 2: shear closure 1.06 -> 1.165 rad + brief hold
        if not ramp_move(waypoints["approach"], waypoints["approach"], 1.06, 1.165, steps=90, phase_name="Cut"):
            return None
        if not ramp_move(waypoints["approach"], waypoints["approach"], 1.165, 1.165, steps=36, phase_name="Cut"):
            return None

        if record_metrics:
            if cutter.cut_event is not None:
                metrics.cut_success = True
                metrics.cut_angle_rad = cutter.cut_event.finger_rad
                _, blade_mid = get_pad_and_blade_world_midpoints(stage, robot_root, sponge)
                metrics.cut_z_error_mm = abs(cutter.cut_event.cut_world_z - blade_mid[2]) * 1000.0
            else:
                metrics.cut_success = False
                metrics.notes += "No cut triggered. "

        pad_mid_before_carry, _ = get_pad_and_blade_world_midpoints(stage, robot_root, sponge)
        fruit_before_carry = rig.get_active_fruit_world_pos()
        rel_before = fruit_before_carry - pad_mid_before_carry

        # Phase 4: Cartesian straight-line horizontal retreat (-X) then carry over harvest basket (hold 1.5s)
        ret_path = waypoints["retreat_path"]
        for k in range(len(ret_path) - 1):
            if not ramp_move(ret_path[k], ret_path[k + 1], 1.165, 1.165, steps=12, phase_name="Retreat"):
                return None
        if record_metrics and not metrics.cut_success and cutter.cut_event is not None:
            metrics.cut_success = True
            metrics.cut_angle_rad = cutter.cut_event.finger_rad
            _, blade_mid = get_pad_and_blade_world_midpoints(stage, robot_root, sponge)
            metrics.cut_z_error_mm = abs(cutter.cut_event.cut_world_z - blade_mid[2]) * 1000.0
            metrics.notes = "cut_at_retreat_pull"
        if not ramp_move(waypoints["retreat"], waypoints["carry"], 1.165, 1.165, steps=150, phase_name="Carry"):
            return None
        if not ramp_move(waypoints["carry"], waypoints["carry"], 1.165, 1.165, steps=60, phase_name="CarryHold"):
            return None

        pad_mid_after_carry, _ = get_pad_and_blade_world_midpoints(stage, robot_root, sponge)
        fruit_after_carry = rig.get_active_fruit_world_pos()
        rel_after = fruit_after_carry - pad_mid_after_carry

        # Phase 5: Open gripper above harvest basket -> release strawberry
        if not ramp_move(waypoints["carry"], waypoints["carry"], 1.165, 0.0, steps=60, phase_name="Release"):
            return None
        if not ramp_move(waypoints["carry"], waypoints["carry"], 0.0, 0.0, steps=150, phase_name="ReleaseDrop"):
            return None

        fruit_final = rig.get_active_fruit_world_pos()
        xy_to_basket = float(np.hypot(fruit_final[0] - BASKET_POS[0], fruit_final[1] - BASKET_POS[1]))

        if record_metrics:
            metrics.carry_slip_mm = float(np.linalg.norm(rel_after - rel_before) * 1000.0)
            metrics.hold_success = (
                metrics.cut_success
                and fruit_after_carry[2] > 0.30
                and abs(rel_after[2] - rel_before[2]) * 1000.0 < 20.0
            )
            metrics.release_success = (
                metrics.hold_success
                and fruit_final[2] < 0.15
                and xy_to_basket < 0.12
            )
            metrics.overall_pass = (
                metrics.no_premature_cut
                and metrics.cut_success
                and metrics.hold_success
                and metrics.release_success
                and metrics.max_cut_speed_mps < 0.8
            )
            print(
                f"  [SUMMARY] PASS={metrics.overall_pass} | stem={ARGS.stem_flexibility} (pregrasp_sway={max_pregrasp_sway_mm:.1f}mm) | "
                f"no_premature={metrics.no_premature_cut} | "
                f"cut={metrics.cut_success} (q={metrics.cut_angle_rad:.3f}rad, z_err={metrics.cut_z_error_mm:.1f}mm, v_max={metrics.max_cut_speed_mps:.2f}m/s) | "
                f"hold={metrics.hold_success} (slip={metrics.carry_slip_mm:.1f}mm, z_carry={fruit_after_carry[2]:.3f}m) | "
                f"release={metrics.release_success} (z_end={fruit_final[2]:.3f}m, dist_basket={xy_to_basket*1000:.1f}mm)"
            )
        else:
            print(f"  [REPLAY DONE] cut={cutter.cut_event is not None}, fruit_end_z={fruit_final[2]:.3f}m")
        return True

    run_auto_sequence(record_metrics=True)

    if not ARGS.headless and ARGS.keep_open:
        print(
            "GUI kept open (--keep-open).\n"
            "  - Press Stop (■) to reset robot & strawberry to initial pose.\n"
            "  - Press Play (▶) again after Stop to replay the 5-phase harvest sequence.\n"
            "  - Close Isaac Sim window to exit."
        )
        waiting_for_replay = not timeline.is_playing()
        while simulation_app.is_running():
            if not timeline.is_playing():
                waiting_for_replay = True
                simulation_app.update()
            elif waiting_for_replay:
                waiting_for_replay = False
                print("\n[REPLAY] Play pressed -> re-running 5-phase harvest sequence from initial pose...")
                run_auto_sequence(record_metrics=False)
            else:
                simulation_app.update()

    timeline_sub = None
    timeline.stop()
    simulation_app.update()
    return metrics


def print_and_save_matrix(results: List[TestMetrics]):
    print("\n" + "=" * 100)
    print("3x3 HARVEST UNIT TEST MATRIX SUMMARY")
    print("=" * 100)
    header = f"{'Sponge':<11} | {'Cut Mode':<18} | {'PASS':<5} | {'NoPrem':<6} | {'CutQ(rad)':<9} | {'CutV(m/s)':<9} | {'Slip(mm)':<8} | {'Hold':<5} | {'Rel':<5}"
    print(header)
    print("-" * len(header))
    for r in results:
        print(
            f"{r.sponge:<11} | {r.cut_mode:<18} | {str(r.overall_pass):<5} | {str(r.no_premature_cut):<6} | "
            f"{r.cut_angle_rad:<9.3f} | {r.max_cut_speed_mps:<9.2f} | {r.carry_slip_mm:<8.1f} | "
            f"{str(r.hold_success):<5} | {str(r.release_success):<5}"
        )

    csv_path = THIS_DIR / "benchmark_results.csv"
    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow([
            "sponge", "cut_mode", "overall_pass", "no_premature_cut", "cut_success",
            "cut_angle_rad", "cut_z_error_mm", "max_cut_speed_mps",
            "hold_success", "carry_slip_mm", "release_success", "notes",
        ])
        for r in results:
            w.writerow([
                r.sponge, r.cut_mode, r.overall_pass, r.no_premature_cut, r.cut_success,
                f"{r.cut_angle_rad:.4f}", f"{r.cut_z_error_mm:.2f}", f"{r.max_cut_speed_mps:.3f}",
                r.hold_success, f"{r.carry_slip_mm:.2f}", r.release_success, r.notes,
            ])
    print(f"\nSaved CSV report: {csv_path}")


if __name__ == "__main__":
    waypoints = solve_arm_waypoints()
    nominal_blade_center = calibrate_blade_world_center(waypoints)

    if ARGS.matrix:
        results = []
        for sp in ("prismatic", "compliant", "deformable"):
            for cm in ("conditional_joint", "dynamic_split", "breakable_joint"):
                res = run_single_test(sp, cm, waypoints, nominal_blade_center, enable_ros2=ARGS.ros2, ros2_manual=False)
                results.append(res)
        print_and_save_matrix(results)
    else:
        run_single_test(
            ARGS.sponge,
            ARGS.cut_mode,
            waypoints,
            nominal_blade_center,
            enable_ros2=ARGS.ros2,
            ros2_manual=ARGS.ros2_manual,
        )

    simulation_app.close()
