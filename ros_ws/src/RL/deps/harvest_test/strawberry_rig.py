"""Hanging strawberry + stem test fixture for harvesting unit tests.

Supports 3 cutting topologies:
  1. conditional_joint : 4-segment stem with unbreakable FixedJoints (disabled by software trigger)
  2. dynamic_split     : single stem hanging from anchor, dynamically swapped at exact blade height Z
  3. breakable_joint   : 4-segment stem with PhysX breakForce/breakTorque FixedJoints
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade


def _create_simple_material(stage: Usd.Stage, path: str, color_rgb: Tuple[float, float, float], roughness: float = 0.7):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/Shader")
    shader.SetSourceAsset("OmniPBR.mdl", "mdl")
    shader.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
    shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color_rgb))
    shader.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(roughness)
    mat.CreateSurfaceOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")
    return mat


def _create_plant_physics_material(stage: Usd.Stage, path: str, static_f=1.0, dynamic_f=0.9):
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr().Set(static_f)
    api.CreateDynamicFrictionAttr().Set(dynamic_f)
    api.CreateRestitutionAttr().Set(0.0)
    papi = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
    papi.CreateFrictionCombineModeAttr().Set("max")
    papi.CreateRestitutionCombineModeAttr().Set("min")
    return mat


def _bind_visual(prim: Usd.Prim, mat: UsdShade.Material):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.strongerThanDescendants)


def _bind_physics(prim: Usd.Prim, mat: UsdShade.Material):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.strongerThanDescendants, "physics")


def _apply_tight_collision(prim: Usd.Prim, phys_mat: Optional[UsdShade.Material] = None, contact_offset=0.001):
    UsdPhysics.CollisionAPI.Apply(prim)
    pc = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    pc.CreateContactOffsetAttr().Set(contact_offset)
    pc.CreateRestOffsetAttr().Set(0.0)
    if phys_mat is not None:
        _bind_physics(prim, phys_mat)


@dataclass
class CuttableJointInfo:
    joint_path: str
    upper_body_path: str
    lower_body_path: str
    local_anchor_upper: Gf.Vec3f
    local_anchor_lower: Gf.Vec3f
    nominal_world_z: float


@dataclass
class StrawberryRig:
    stage: Usd.Stage
    cut_mode: str
    stem_center_world: np.ndarray
    stem_radius: float = 0.0016
    stem_length: float = 0.064       # 64 mm total stem length
    fruit_radius: float = 0.015      # 15 mm strawberry capsule radius
    fruit_mass: float = 0.030        # 30 g strawberry
    tilt_deg: float = 0.0            # optional stem tilt around X (tilts in Y-Z plane)
    stem_flexibility: str = "medium" # "rigid" | "medium" | "soft"
    num_distractors: int = 0         # number of flanking unripe stems for multi-stem parting test (0, 2, or 4)
    break_force: float = 3.5         # Mode 3: N
    break_torque: float = 0.025      # Mode 3: N*m
    berry_usd_path: Optional[str] = None             # Optional realistic ripe berry USD visual (Hoteasik asset)
    distractor_berry_usd_path: Optional[str] = None  # Optional realistic unripe berry USD visual
    spawn_basket: bool = True
    hide_anchor: bool = False

    root_path: str = "/World/StrawberryRig"
    cuttable_joints: List[CuttableJointInfo] = field(default_factory=list)
    stem_segment_paths: List[str] = field(default_factory=list)
    distractor_paths: List[str] = field(default_factory=list)
    distractor_initial_y: List[float] = field(default_factory=list)
    fruit_prim_path: str = ""
    active_fruit_prim_path: str = ""
    anchor_prim_path: str = ""
    basket_center: np.ndarray = field(default_factory=lambda: np.array([0.36, -0.22, 0.05]))

    # Mode 2 dynamic-split pre-spawned pool prims
    whole_prim_path: str = ""
    hang_joint_path: str = ""
    upper_stub_path: str = ""
    lower_harvested_path: str = ""
    is_split: bool = False

    # Initial pose snapshots for clean GUI Stop -> Reset
    _initial_poses: dict = field(default_factory=dict)
    _all_joint_paths: List[str] = field(default_factory=list)

    def build(self):
        UsdGeom.Xform.Define(self.stage, self.root_path)

        mat_stem = _create_simple_material(self.stage, f"{self.root_path}/MatStem", (0.18, 0.55, 0.18), 0.75)
        mat_fruit = _create_simple_material(self.stage, f"{self.root_path}/MatFruit", (0.85, 0.10, 0.12), 0.45)
        mat_branch = _create_simple_material(self.stage, f"{self.root_path}/MatBranch", (0.35, 0.25, 0.14), 0.90)
        mat_basket = _create_simple_material(self.stage, f"{self.root_path}/MatBasket", (0.25, 0.35, 0.55), 0.80)
        phys_plant = _create_plant_physics_material(self.stage, f"{self.root_path}/PhysMatPlant")

        # Top anchor (plant branch) sits at top of stem
        cx, cy, cz = [float(v) for v in self.stem_center_world]
        top_z = cz + self.stem_length * 0.5
        self.anchor_prim_path = f"{self.root_path}/plant_anchor"
        anchor = UsdGeom.Cube.Define(self.stage, self.anchor_prim_path)
        anchor.CreateSizeAttr().Set(1.0)
        axf = UsdGeom.Xformable(anchor.GetPrim())
        axf.ClearXformOpOrder()
        axf.AddTranslateOp().Set(Gf.Vec3d(cx, cy, top_z + 0.012))
        axf.AddScaleOp().Set(Gf.Vec3f(0.025, 0.12, 0.020))
        _bind_visual(anchor.GetPrim(), mat_branch)
        _apply_tight_collision(anchor.GetPrim(), phys_plant)
        arb = UsdPhysics.RigidBodyAPI.Apply(anchor.GetPrim())
        arb.CreateKinematicEnabledAttr().Set(True)

        # Build harvest basket (optional when spawning multiple rigs in one scene)
        if self.spawn_basket:
            self._build_basket(mat_basket)

        if self.cut_mode in ("conditional_joint", "breakable_joint"):
            self._build_segmented_rig(mat_stem, mat_fruit, phys_plant)
        elif self.cut_mode == "dynamic_split":
            self._build_dynamic_split_rig(mat_stem, mat_fruit, phys_plant)
        else:
            raise ValueError(f"Unknown cut_mode: {self.cut_mode}")

        if self.num_distractors > 0:
            mat_unripe = _create_simple_material(self.stage, f"{self.root_path}/MatUnripeFruit", (0.52, 0.78, 0.28), 0.55)
            self._build_distractor_stems(mat_stem, mat_unripe, phys_plant)

    def _attach_realistic_berry_visual(
        self,
        parent_path: str,
        collider_prim: Usd.Prim,
        calyx_local_z: float,
        berry_usd_path: str,
        mat_calyx: UsdShade.Material,
        scale: float = 1.0,
    ) -> None:
        """Replace capsule visual with Hoteasik realistic berry USD while keeping physics collider active.

        Hoteasik berry USD frame: origin = calyx/shoulder center, +Z = toward tip (downward when hanging).
        Rotating 180 deg around X flips +Z downward so the berry hangs naturally from calyx_local_z.
        """
        UsdGeom.Imageable(collider_prim).CreatePurposeAttr(UsdGeom.Tokens.guide)

        vis_path = f"{parent_path}/fruit_visual"
        vis_xf = UsdGeom.Xform.Define(self.stage, vis_path)
        vxf = UsdGeom.Xformable(vis_xf.GetPrim())
        vxf.ClearXformOpOrder()
        vxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, float(calyx_local_z)))
        vxf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Quatf(0.0, 1.0, 0.0, 0.0))
        if abs(scale - 1.0) > 1e-4:
            vxf.AddScaleOp().Set(Gf.Vec3f(scale, scale, scale))
        vis_xf.GetPrim().GetReferences().AddReference(str(berry_usd_path))

        # Small green calyx cap at shoulder so YOLO-Pose sees distinct green calyx between stem and fruit
        calyx = UsdGeom.Cone.Define(self.stage, f"{parent_path}/calyx_visual")
        calyx.CreateRadiusAttr().Set(0.011 * scale)
        calyx.CreateHeightAttr().Set(0.006 * scale)
        calyx.CreateAxisAttr().Set("Z")
        cxf = UsdGeom.Xformable(calyx.GetPrim())
        cxf.ClearXformOpOrder()
        cxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, float(calyx_local_z + 0.001 * scale)))
        _bind_visual(calyx.GetPrim(), mat_calyx)

    def _build_basket(self, mat_basket: UsdShade.Material):
        broot = "/World/HarvestBasket"
        UsdGeom.Xform.Define(self.stage, broot)
        bx, by, bz = [float(v) for v in self.basket_center]
        w, d, h, t = 0.18, 0.18, 0.06, 0.008
        parts = [
            ("floor", (bx, by, bz - h * 0.5), (w, d, t)),
            ("wall_px", (bx + w * 0.5, by, bz), (t, d, h)),
            ("wall_nx", (bx - w * 0.5, by, bz), (t, d, h)),
            ("wall_py", (bx, by + d * 0.5, bz), (w, t, h)),
            ("wall_ny", (bx, by - d * 0.5, bz), (w, t, h)),
        ]
        for pname, pos, scale in parts:
            cube = UsdGeom.Cube.Define(self.stage, f"{broot}/{pname}")
            cube.CreateSizeAttr().Set(1.0)
            xf = UsdGeom.Xformable(cube.GetPrim())
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
            xf.AddScaleOp().Set(Gf.Vec3f(*scale))
            _bind_visual(cube.GetPrim(), mat_basket)
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())

    def _tilt_quat(self) -> Gf.Quatf:
        if abs(self.tilt_deg) < 1e-6:
            return Gf.Quatf(1.0, 0.0, 0.0, 0.0)
        rot = Gf.Rotation(Gf.Vec3d(1.0, 0.0, 0.0), float(self.tilt_deg))
        q = rot.GetQuat()
        im = q.GetImaginary()
        return Gf.Quatf(float(q.GetReal()), float(im[0]), float(im[1]), float(im[2]))

    def _axis_down_vec(self) -> np.ndarray:
        rad = math.radians(self.tilt_deg)
        # Rotation around +X maps (0,0,-1) -> (0, sin(rad), -cos(rad))
        return np.array([0.0, math.sin(rad), -math.cos(rad)], dtype=float)

    def _bending_drive_params(self, single_top_joint: bool = False) -> Optional[Tuple[float, float]]:
        """Return (stiffness_Nm_per_deg, damping_Nms_per_deg) for D6 bending joints, or None if rigid."""
        if self.stem_flexibility == "rigid":
            return None
        # Real strawberry pedicel EI ~ 1e-4 .. 4e-4 N*m^2 -> k_rad = EI / L_seg
        # USD angular drive units are N*m / deg (divide by 57.296)
        if self.stem_flexibility == "medium":
            k_deg, d_deg = 0.00045, 0.00006
        elif self.stem_flexibility == "soft":
            k_deg, d_deg = 0.00014, 0.00003
        else:
            raise ValueError(f"Unknown stem_flexibility: {self.stem_flexibility}")
        if single_top_joint:
            # 1 cantilever joint vs 4 serial joints -> ~1/3 stiffness for matching tip compliance
            return k_deg / 3.0, d_deg / 2.5
        return k_deg, d_deg

    def _create_stem_joint(
        self,
        j_path: str,
        body0: str,
        body1: str,
        local_pos0: Gf.Vec3f,
        local_pos1: Gf.Vec3f,
        local_rot0: Gf.Quatf,
        local_rot1: Gf.Quatf,
        break_force: float,
        break_torque: float,
        single_top_joint: bool = False,
    ):
        """Create either a rigid FixedJoint or a realistic bending-compliant D6 Joint."""
        bend = self._bending_drive_params(single_top_joint=single_top_joint)
        if bend is None:
            j = UsdPhysics.FixedJoint.Define(self.stage, j_path)
        else:
            k_deg, d_deg = bend
            j = UsdPhysics.Joint.Define(self.stage, j_path)
            # Lock translation (no rubber-band stretching) and axial twist
            for axis in ("transX", "transY", "transZ", "rotZ"):
                lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), axis)
                lim.CreateLowAttr().Set(1.0)
                lim.CreateHighAttr().Set(-1.0)
            # Allow bending in rotX & rotY with spring-damper restoring torque
            for axis in ("rotX", "rotY"):
                lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), axis)
                lim.CreateLowAttr().Set(-45.0)
                lim.CreateHighAttr().Set(45.0)
                drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), axis)
                drv.CreateTypeAttr().Set("force")
                drv.CreateTargetPositionAttr().Set(0.0)
                drv.CreateTargetVelocityAttr().Set(0.0)
                drv.CreateStiffnessAttr().Set(float(k_deg))
                drv.CreateDampingAttr().Set(float(d_deg))
                drv.CreateMaxForceAttr().Set(2.0)

        j.CreateBody0Rel().SetTargets([Sdf.Path(body0)])
        j.CreateBody1Rel().SetTargets([Sdf.Path(body1)])
        j.CreateLocalPos0Attr().Set(local_pos0)
        j.CreateLocalPos1Attr().Set(local_pos1)
        j.CreateLocalRot0Attr().Set(local_rot0)
        j.CreateLocalRot1Attr().Set(local_rot1)
        j.CreateCollisionEnabledAttr().Set(False)
        j.CreateBreakForceAttr().Set(float(break_force))
        j.CreateBreakTorqueAttr().Set(float(break_torque))
        return j

    def _build_segmented_rig(self, mat_stem, mat_fruit, phys_plant):
        """4-segment stem (16mm each) + 30g strawberry fruit rigidly attached to bottom segment."""
        n_seg = 4
        seg_len = self.stem_length / n_seg  # 16 mm
        cx, cy, cz = [float(v) for v in self.stem_center_world]
        top_pos = np.array([cx, cy, cz + self.stem_length * 0.5], dtype=float)
        down = self._axis_down_vec()
        q_tilt = self._tilt_quat()

        is_breakable = self.cut_mode == "breakable_joint"
        bf = float(self.break_force) if is_breakable else 3.4e38
        bt = float(self.break_torque) if is_breakable else 3.4e38

        prev_body = self.anchor_prim_path
        prev_local_pos = Gf.Vec3f(0.0, 0.0, -0.012)  # bottom of anchor cube (unscaled local: wait, anchor has scale!)
        # Note: PhysicsJoint localPos0 is in UNSCALED frame of body0? In USD Physics, localPos is scaled by body scale!
        # Better: attach to anchor at (0, 0, -0.5) in scaled cube frame = bottom face, OR make anchor an Xform with child Cube!
        # Let's avoid scale-on-RigidBody issues completely by using localPos0 = (0, 0, -0.5) ONLY if scale is on child!
        # Fix anchor: put scale on child geom or keep anchor scale=(1,1,1)! Let's refactor anchor right here:
        self._convert_anchor_to_unscaled_xform(mat_branch_pos=(cx, cy, top_pos[2] + 0.012), phys_plant=phys_plant)
        prev_local_pos = Gf.Vec3f(0.0, 0.0, -0.012)

        for i in range(n_seg):
            seg_center = top_pos + down * (seg_len * (i + 0.5))
            seg_path = f"{self.root_path}/stem_seg_{i}"
            xf_prim = UsdGeom.Xform.Define(self.stage, seg_path)
            xf = UsdGeom.Xformable(xf_prim.GetPrim())
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(*seg_center))
            xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(q_tilt)

            UsdPhysics.RigidBodyAPI.Apply(xf_prim.GetPrim())
            prb = PhysxSchema.PhysxRigidBodyAPI.Apply(xf_prim.GetPrim())
            prb.CreateLinearDampingAttr().Set(1.5)
            prb.CreateAngularDampingAttr().Set(2.0)
            prb.CreateSolverPositionIterationCountAttr().Set(32)
            prb.CreateSolverVelocityIterationCountAttr().Set(4)

            mass_api = UsdPhysics.MassAPI.Apply(xf_prim.GetPrim())
            # Put fruit visually & physically as part of bottom segment (or separate body joined below)
            mass_api.CreateMassAttr().Set(0.002 if i < n_seg - 1 else 0.002)

            cyl = UsdGeom.Cylinder.Define(self.stage, f"{seg_path}/geom")
            cyl.CreateRadiusAttr().Set(self.stem_radius)
            cyl.CreateHeightAttr().Set(seg_len)
            cyl.CreateAxisAttr().Set("Z")
            _bind_visual(cyl.GetPrim(), mat_stem)
            _apply_tight_collision(cyl.GetPrim(), phys_plant)

            # Joint connecting prev_body -> seg_path (Fixed if rigid, D6 bending spring-damper if medium/soft)
            j_path = f"{self.root_path}/joint_seg_{i}"
            # Keep anchor joint (i=0) unbreakable so cut happens inside the stem
            j_bf = 3.4e38 if i == 0 else bf
            j_bt = 3.4e38 if i == 0 else bt
            self._create_stem_joint(
                j_path=j_path,
                body0=prev_body,
                body1=seg_path,
                local_pos0=prev_local_pos,
                local_pos1=Gf.Vec3f(0.0, 0.0, float(seg_len * 0.5)),
                local_rot0=q_tilt if i == 0 else Gf.Quatf(1, 0, 0, 0),
                local_rot1=Gf.Quatf(1, 0, 0, 0),
                break_force=j_bf,
                break_torque=j_bt,
                single_top_joint=False,
            )
            if i > 0:
                joint_z = float((top_pos + down * (seg_len * i))[2])
                self.cuttable_joints.append(
                    CuttableJointInfo(
                        joint_path=j_path,
                        upper_body_path=prev_body,
                        lower_body_path=seg_path,
                        local_anchor_upper=prev_local_pos,
                        local_anchor_lower=Gf.Vec3f(0.0, 0.0, float(seg_len * 0.5)),
                        nominal_world_z=joint_z,
                    )
                )

            self.stem_segment_paths.append(seg_path)
            self._initial_poses[seg_path] = (Gf.Vec3d(*seg_center), q_tilt)
            self._all_joint_paths.append(j_path)
            prev_body = seg_path
            prev_local_pos = Gf.Vec3f(0.0, 0.0, float(-seg_len * 0.5))

        # Strawberry fruit body rigidly fixed below bottom stem segment
        fruit_half_z = self.fruit_radius + 0.005
        fruit_center = top_pos + down * (self.stem_length + fruit_half_z)
        self.fruit_prim_path = f"{self.root_path}/strawberry_fruit"
        self.active_fruit_prim_path = self.fruit_prim_path
        f_xf = UsdGeom.Xform.Define(self.stage, self.fruit_prim_path)
        xf = UsdGeom.Xformable(f_xf.GetPrim())
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*fruit_center))
        xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(q_tilt)

        UsdPhysics.RigidBodyAPI.Apply(f_xf.GetPrim())
        prb = PhysxSchema.PhysxRigidBodyAPI.Apply(f_xf.GetPrim())
        prb.CreateLinearDampingAttr().Set(0.5)
        prb.CreateAngularDampingAttr().Set(1.0)
        m = UsdPhysics.MassAPI.Apply(f_xf.GetPrim())
        m.CreateMassAttr().Set(self.fruit_mass)

        cap = UsdGeom.Capsule.Define(self.stage, f"{self.fruit_prim_path}/geom")
        cap.CreateRadiusAttr().Set(self.fruit_radius)
        cap.CreateHeightAttr().Set(0.010)
        cap.CreateAxisAttr().Set("Z")
        _bind_visual(cap.GetPrim(), mat_fruit)
        _apply_tight_collision(cap.GetPrim(), phys_plant, contact_offset=0.002)

        jf = UsdPhysics.FixedJoint.Define(self.stage, f"{self.root_path}/joint_fruit")
        jf.CreateBody0Rel().SetTargets([Sdf.Path(prev_body)])
        jf.CreateBody1Rel().SetTargets([Sdf.Path(self.fruit_prim_path)])
        jf.CreateLocalPos0Attr().Set(prev_local_pos)
        jf.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, float(fruit_half_z)))
        jf.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
        jf.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        jf.CreateCollisionEnabledAttr().Set(False)
        jf.CreateBreakForceAttr().Set(3.4e38)
        jf.CreateBreakTorqueAttr().Set(3.4e38)
        self._initial_poses[self.fruit_prim_path] = (Gf.Vec3d(*fruit_center), q_tilt)
        self._all_joint_paths.append(f"{self.root_path}/joint_fruit")

    def _convert_anchor_to_unscaled_xform(self, mat_branch_pos, phys_plant):
        """Ensure plant_anchor rigid body has scale=(1,1,1) so joint localPos is exact meters."""
        old_mat = UsdShade.Material.Get(self.stage, f"{self.root_path}/MatBranch")
        self.stage.RemovePrim(self.anchor_prim_path)
        axf_prim = UsdGeom.Xform.Define(self.stage, self.anchor_prim_path)
        axf = UsdGeom.Xformable(axf_prim.GetPrim())
        axf.ClearXformOpOrder()
        axf.AddTranslateOp().Set(Gf.Vec3d(*mat_branch_pos))
        arb = UsdPhysics.RigidBodyAPI.Apply(axf_prim.GetPrim())
        arb.CreateKinematicEnabledAttr().Set(True)

        if not self.hide_anchor:
            cube = UsdGeom.Cube.Define(self.stage, f"{self.anchor_prim_path}/geom")
            cube.CreateSizeAttr().Set(1.0)
            cxf = UsdGeom.Xformable(cube.GetPrim())
            cxf.ClearXformOpOrder()
            cxf.AddScaleOp().Set(Gf.Vec3f(0.025, 0.12, 0.020))
            _bind_visual(cube.GetPrim(), old_mat)
            _apply_tight_collision(cube.GetPrim(), phys_plant)

    def _build_dynamic_split_rig(self, mat_stem, mat_fruit, phys_plant):
        """Single intact stem+fruit body + pre-spawned split pair (upper_stub & lower_harvested)."""
        cx, cy, cz = [float(v) for v in self.stem_center_world]
        top_pos = np.array([cx, cy, cz + self.stem_length * 0.5], dtype=float)
        down = self._axis_down_vec()
        q_tilt = self._tilt_quat()

        self._convert_anchor_to_unscaled_xform(mat_branch_pos=(cx, cy, top_pos[2] + 0.012), phys_plant=phys_plant)

        # Whole strawberry (stem + fruit compound rigid body, centered at stem center)
        whole_center = top_pos + down * (self.stem_length * 0.5)
        self.whole_prim_path = f"{self.root_path}/whole_strawberry"
        self.fruit_prim_path = self.whole_prim_path
        self.active_fruit_prim_path = self.whole_prim_path
        self.stem_segment_paths = [self.whole_prim_path]
        self._initial_poses[self.whole_prim_path] = (Gf.Vec3d(*whole_center), q_tilt)

        w_xf = UsdGeom.Xform.Define(self.stage, self.whole_prim_path)
        xf = UsdGeom.Xformable(w_xf.GetPrim())
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*whole_center))
        xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(q_tilt)

        UsdPhysics.RigidBodyAPI.Apply(w_xf.GetPrim())
        prb = PhysxSchema.PhysxRigidBodyAPI.Apply(w_xf.GetPrim())
        prb.CreateLinearDampingAttr().Set(1.0)
        prb.CreateAngularDampingAttr().Set(1.5)
        prb.CreateSolverPositionIterationCountAttr().Set(32)
        prb.CreateSolverVelocityIterationCountAttr().Set(4)
        m = UsdPhysics.MassAPI.Apply(w_xf.GetPrim())
        m.CreateMassAttr().Set(self.fruit_mass + 0.008)
        m.CreateCenterOfMassAttr().Set(Gf.Vec3f(0.0, 0.0, float(-(self.stem_length * 0.5 + self.fruit_radius) * 0.8)))

        cyl = UsdGeom.Cylinder.Define(self.stage, f"{self.whole_prim_path}/stem_geom")
        cyl.CreateRadiusAttr().Set(self.stem_radius)
        cyl.CreateHeightAttr().Set(self.stem_length)
        cyl.CreateAxisAttr().Set("Z")
        _bind_visual(cyl.GetPrim(), mat_stem)
        _apply_tight_collision(cyl.GetPrim(), phys_plant)

        cap = UsdGeom.Capsule.Define(self.stage, f"{self.whole_prim_path}/fruit_geom")
        cap.CreateRadiusAttr().Set(self.fruit_radius)
        cap.CreateHeightAttr().Set(0.010)
        cap.CreateAxisAttr().Set("Z")
        sxf = UsdGeom.Xformable(cap.GetPrim())
        sxf.ClearXformOpOrder()
        sxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, float(-(self.stem_length * 0.5 + self.fruit_radius + 0.005))))
        _bind_visual(cap.GetPrim(), mat_fruit)
        _apply_tight_collision(cap.GetPrim(), phys_plant, contact_offset=0.002)
        if self.berry_usd_path:
            self._attach_realistic_berry_visual(
                parent_path=self.whole_prim_path,
                collider_prim=cap.GetPrim(),
                calyx_local_z=float(-self.stem_length * 0.5),
                berry_usd_path=self.berry_usd_path,
                mat_calyx=mat_stem,
            )

        self.hang_joint_path = f"{self.root_path}/hang_joint"
        self._all_joint_paths.append(self.hang_joint_path)
        self._create_stem_joint(
            j_path=self.hang_joint_path,
            body0=self.anchor_prim_path,
            body1=self.whole_prim_path,
            local_pos0=Gf.Vec3f(0.0, 0.0, -0.012),
            local_pos1=Gf.Vec3f(0.0, 0.0, float(self.stem_length * 0.5)),
            local_rot0=q_tilt,
            local_rot1=Gf.Quatf(1, 0, 0, 0),
            break_force=3.4e38,
            break_torque=3.4e38,
            single_top_joint=True,
        )

        # Pre-spawned upper_stub (kinematic, parked with collision disabled until split)
        self.upper_stub_path = f"{self.root_path}/upper_stub"
        u_xf = UsdGeom.Xform.Define(self.stage, self.upper_stub_path)
        uxf = UsdGeom.Xformable(u_xf.GetPrim())
        uxf.ClearXformOpOrder()
        uxf.AddTranslateOp().Set(Gf.Vec3d(cx, cy, top_pos[2]))
        uxf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(q_tilt)
        urb = UsdPhysics.RigidBodyAPI.Apply(u_xf.GetPrim())
        urb.CreateKinematicEnabledAttr().Set(True)
        urb.CreateRigidBodyEnabledAttr().Set(False)
        UsdGeom.Imageable(u_xf.GetPrim()).MakeInvisible()

        ucyl = UsdGeom.Cylinder.Define(self.stage, f"{self.upper_stub_path}/stem_geom")
        ucyl.CreateRadiusAttr().Set(self.stem_radius)
        ucyl.CreateHeightAttr().Set(1.0)
        ucyl.CreateAxisAttr().Set("Z")
        ucxf = UsdGeom.Xformable(ucyl.GetPrim())
        ucxf.ClearXformOpOrder()
        ucxf.AddScaleOp().Set(Gf.Vec3f(1.0, 1.0, 0.02))
        _bind_visual(ucyl.GetPrim(), mat_stem)
        _apply_tight_collision(ucyl.GetPrim(), phys_plant)
        ucyl.GetPrim().GetAttribute("physics:collisionEnabled").Set(False)

        # Pre-spawned lower_harvested (disabled at start; enabled in-place at exact cut height -> zero teleport velocity!)
        self.lower_harvested_path = f"{self.root_path}/lower_harvested"
        l_xf = UsdGeom.Xform.Define(self.stage, self.lower_harvested_path)
        lxf = UsdGeom.Xformable(l_xf.GetPrim())
        lxf.ClearXformOpOrder()
        lxf.AddTranslateOp().Set(Gf.Vec3d(cx, cy, cz - self.stem_length * 0.5 - self.fruit_radius - 0.005))
        lxf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(q_tilt)
        lrb = UsdPhysics.RigidBodyAPI.Apply(l_xf.GetPrim())
        lrb.CreateKinematicEnabledAttr().Set(False)
        lrb.CreateRigidBodyEnabledAttr().Set(False)
        lprb = PhysxSchema.PhysxRigidBodyAPI.Apply(l_xf.GetPrim())
        lprb.CreateLinearDampingAttr().Set(1.0)
        lprb.CreateAngularDampingAttr().Set(1.5)
        lprb.CreateSolverPositionIterationCountAttr().Set(32)
        lprb.CreateSolverVelocityIterationCountAttr().Set(4)
        lm = UsdPhysics.MassAPI.Apply(l_xf.GetPrim())
        lm.CreateMassAttr().Set(self.fruit_mass + 0.004)
        UsdGeom.Imageable(l_xf.GetPrim()).MakeInvisible()

        # Stem child (will be positioned/resized at split time; origin of lower_harvested = fruit center)
        lcyl = UsdGeom.Cylinder.Define(self.stage, f"{self.lower_harvested_path}/stem_geom")
        lcyl.CreateRadiusAttr().Set(self.stem_radius)
        lcyl.CreateHeightAttr().Set(0.036)
        lcyl.CreateAxisAttr().Set("Z")
        lcxf = UsdGeom.Xformable(lcyl.GetPrim())
        lcxf.ClearXformOpOrder()
        lcxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, float(self.fruit_radius + 0.005 + 0.018)))
        _bind_visual(lcyl.GetPrim(), mat_stem)
        _apply_tight_collision(lcyl.GetPrim(), phys_plant)
        lcyl.GetPrim().GetAttribute("physics:collisionEnabled").Set(False)

        lcap = UsdGeom.Capsule.Define(self.stage, f"{self.lower_harvested_path}/fruit_geom")
        lcap.CreateRadiusAttr().Set(self.fruit_radius)
        lcap.CreateHeightAttr().Set(0.010)
        lcap.CreateAxisAttr().Set("Z")
        _bind_visual(lcap.GetPrim(), mat_fruit)
        _apply_tight_collision(lcap.GetPrim(), phys_plant, contact_offset=0.002)
        lcap.GetPrim().GetAttribute("physics:collisionEnabled").Set(False)
        if self.berry_usd_path:
            self._attach_realistic_berry_visual(
                parent_path=self.lower_harvested_path,
                collider_prim=lcap.GetPrim(),
                calyx_local_z=float(self.fruit_radius + 0.005),
                berry_usd_path=self.berry_usd_path,
                mat_calyx=mat_stem,
            )

    def split_at_world_z(self, cut_z: float) -> Tuple[float, float]:
        """Mode 2: dynamically split whole_strawberry at exact world Z height."""
        if self.is_split:
            return 0.0, 0.0
        self.is_split = True

        whole_prim = self.stage.GetPrimAtPath(self.whole_prim_path)
        hang_prim = self.stage.GetPrimAtPath(self.hang_joint_path)
        upper_prim = self.stage.GetPrimAtPath(self.upper_stub_path)
        lower_prim = self.stage.GetPrimAtPath(self.lower_harvested_path)

        # Read live world transform & velocity of intact whole_strawberry
        xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        w_mat = xf_cache.GetLocalToWorldTransform(whole_prim)
        w_pos = np.array(w_mat.ExtractTranslation(), dtype=float)
        w_rot = w_mat.ExtractRotationQuat()
        w_im = w_rot.GetImaginary()
        w_quatf = Gf.Quatf(float(w_rot.GetReal()), float(w_im[0]), float(w_im[1]), float(w_im[2]))

        # Stem local +Z axis in world coordinates
        stem_up = np.array(w_mat.TransformDir(Gf.Vec3d(0.0, 0.0, 1.0)), dtype=float)
        stem_up /= max(np.linalg.norm(stem_up), 1e-9)

        fruit_half_z = self.fruit_radius + 0.005
        top_world = w_pos + stem_up * (self.stem_length * 0.5)
        bot_world = w_pos - stem_up * (self.stem_length * 0.5)
        fruit_world = bot_world - stem_up * fruit_half_z

        # Project cut_z onto stem axis
        if abs(stem_up[2]) > 1e-3:
            s_from_bot = (cut_z - bot_world[2]) / stem_up[2]
        else:
            s_from_bot = self.stem_length * 0.5
        lower_len = float(np.clip(s_from_bot, 0.008, self.stem_length - 0.008))
        upper_len = float(self.stem_length - lower_len)

        # Inherit velocity
        lin_vel = whole_prim.GetAttribute("physics:velocity").Get() or Gf.Vec3f(0, 0, 0)
        ang_vel = whole_prim.GetAttribute("physics:angularVelocity").Get() or Gf.Vec3f(0, 0, 0)

        # Disable & hide intact whole_strawberry cleanly (zero velocity kick!)
        hang_prim.GetAttribute("physics:jointEnabled").Set(False)
        whole_prim.GetAttribute("physics:rigidBodyEnabled").Set(False)
        for child_name in ("stem_geom", "fruit_geom"):
            cp = self.stage.GetPrimAtPath(f"{self.whole_prim_path}/{child_name}")
            if cp.IsValid():
                cp.GetAttribute("physics:collisionEnabled").Set(False)
        UsdGeom.Imageable(whole_prim).MakeInvisible()

        # Position & enable upper_stub (stays kinematic at plant top)
        upper_center = top_world - stem_up * (upper_len * 0.5)
        upper_prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*upper_center))
        upper_prim.GetAttribute("xformOp:orient").Set(w_quatf)
        ucyl = self.stage.GetPrimAtPath(f"{self.upper_stub_path}/stem_geom")
        ucyl.GetAttribute("xformOp:scale").Set(Gf.Vec3f(1.0, 1.0, upper_len))
        ucyl.GetAttribute("physics:collisionEnabled").Set(True)
        upper_prim.GetAttribute("physics:rigidBodyEnabled").Set(True)
        UsdGeom.Imageable(upper_prim).MakeVisible()

        # Position & enable lower_harvested in-place (zero teleport impulse!)
        lcyl = self.stage.GetPrimAtPath(f"{self.lower_harvested_path}/stem_geom")
        lcyl.GetAttribute("height").Set(lower_len)
        lcyl.GetAttribute("xformOp:translate").Set(Gf.Vec3d(0.0, 0.0, float(fruit_half_z + lower_len * 0.5)))
        lcyl.GetAttribute("physics:collisionEnabled").Set(True)
        lcap = self.stage.GetPrimAtPath(f"{self.lower_harvested_path}/fruit_geom")
        lcap.GetAttribute("physics:collisionEnabled").Set(True)

        lower_prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*fruit_world))
        lower_prim.GetAttribute("xformOp:orient").Set(w_quatf)
        lower_prim.GetAttribute("physics:velocity").Set(lin_vel)
        lower_prim.GetAttribute("physics:angularVelocity").Set(ang_vel)
        lower_prim.GetAttribute("physics:rigidBodyEnabled").Set(True)
        UsdGeom.Imageable(lower_prim).MakeVisible()

        self.active_fruit_prim_path = self.lower_harvested_path
        return upper_len, lower_len

    def _build_distractor_stems(self, mat_stem, mat_unripe, phys_plant):
        """Spawn flanking flexible unripe stems around the target stem to test nipper parting."""
        cx, cy, cz = [float(v) for v in self.stem_center_world]
        top_z = cz + self.stem_length * 0.5
        fruit_half_z = self.fruit_radius + 0.005

        # (dx_approach, dy_lateral, dz_top, stem_len) relative to target stem
        # Stems are densely clustered (±18mm & ±28mm Y at gripper height), while stem lengths are
        # staggered like a real strawberry truss so the berries themselves do NOT interpenetrate at spawn!
        offsets = [
            (-0.012, +0.018, 0.002, 0.088),  # front-left flanking stem (berry hangs lower)
            (-0.012, -0.018, 0.002, 0.088),  # front-right flanking stem (berry hangs lower)
            (+0.004, +0.030, -0.002, 0.064), # mid-left neighbor stem (30mm clear)
            (+0.004, -0.030, -0.002, 0.064), # mid-right neighbor stem (30mm clear)
        ][: self.num_distractors]

        # Distractors should always be flexible (at least medium) so the nipper tips can realistically part them
        saved_flex = self.stem_flexibility
        if self.stem_flexibility == "rigid":
            self.stem_flexibility = "medium"

        for idx, (dx, dy, dz, d_len) in enumerate(offsets):
            d_path = f"{self.root_path}/distractor_stem_{idx}"
            d_cx = cx + dx
            d_cy = cy + dy
            d_cz = (top_z + dz) - d_len * 0.5
            d_xf = UsdGeom.Xform.Define(self.stage, d_path)
            xf = UsdGeom.Xformable(d_xf.GetPrim())
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(d_cx, d_cy, d_cz))
            xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Quatf(1, 0, 0, 0))

            UsdPhysics.RigidBodyAPI.Apply(d_xf.GetPrim())
            prb = PhysxSchema.PhysxRigidBodyAPI.Apply(d_xf.GetPrim())
            prb.CreateLinearDampingAttr().Set(1.0)
            prb.CreateAngularDampingAttr().Set(1.5)
            prb.CreateSolverPositionIterationCountAttr().Set(32)
            prb.CreateSolverVelocityIterationCountAttr().Set(4)
            m = UsdPhysics.MassAPI.Apply(d_xf.GetPrim())
            m.CreateMassAttr().Set(0.022)  # slightly smaller unripe berry (22g)
            m.CreateCenterOfMassAttr().Set(Gf.Vec3f(0.0, 0.0, float(-(d_len * 0.5 + 0.016) * 0.75)))

            cyl = UsdGeom.Cylinder.Define(self.stage, f"{d_path}/stem_geom")
            cyl.CreateRadiusAttr().Set(self.stem_radius)
            cyl.CreateHeightAttr().Set(d_len)
            cyl.CreateAxisAttr().Set("Z")
            _bind_visual(cyl.GetPrim(), mat_stem)
            _apply_tight_collision(cyl.GetPrim(), phys_plant)

            cap = UsdGeom.Capsule.Define(self.stage, f"{d_path}/fruit_geom")
            cap.CreateRadiusAttr().Set(0.011)
            cap.CreateHeightAttr().Set(0.008)
            cap.CreateAxisAttr().Set("Z")
            cxf = UsdGeom.Xformable(cap.GetPrim())
            cxf.ClearXformOpOrder()
            cxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, float(-(d_len * 0.5 + 0.015))))
            _bind_visual(cap.GetPrim(), mat_unripe)
            _apply_tight_collision(cap.GetPrim(), phys_plant, contact_offset=0.002)
            if self.distractor_berry_usd_path:
                self._attach_realistic_berry_visual(
                    parent_path=d_path,
                    collider_prim=cap.GetPrim(),
                    calyx_local_z=float(-d_len * 0.5),
                    berry_usd_path=self.distractor_berry_usd_path,
                    mat_calyx=mat_stem,
                    scale=0.72,
                )

            j_path = f"{self.root_path}/joint_distractor_{idx}"
            self._create_stem_joint(
                j_path=j_path,
                body0=self.anchor_prim_path,
                body1=d_path,
                local_pos0=Gf.Vec3f(float(dx), float(dy), float(-0.012 + dz)),
                local_pos1=Gf.Vec3f(0.0, 0.0, float(d_len * 0.5)),
                local_rot0=Gf.Quatf(1, 0, 0, 0),
                local_rot1=Gf.Quatf(1, 0, 0, 0),
                break_force=3.4e38,
                break_torque=3.4e38,
                single_top_joint=True,
            )

            self.distractor_paths.append(d_path)
            self.distractor_initial_y.append(d_cy)
            self._initial_poses[d_path] = (Gf.Vec3d(d_cx, d_cy, d_cz), Gf.Quatf(1, 0, 0, 0))
            self._all_joint_paths.append(j_path)

        self.stem_flexibility = saved_flex

    def get_distractor_outward_deflections_mm(self) -> List[float]:
        """Measure outward lateral deflection (mm) of each distractor stem away from target Y."""
        if not self.distractor_paths:
            return []
        xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        cy = float(self.stem_center_world[1])
        out = []
        for path, y0 in zip(self.distractor_paths, self.distractor_initial_y):
            p = self.stage.GetPrimAtPath(path)
            if not p.IsValid():
                continue
            pos = xf_cache.GetLocalToWorldTransform(p).ExtractTranslation()
            sign = 1.0 if (y0 - cy) >= 0.0 else -1.0
            out.append(float((pos[1] - y0) * sign * 1000.0))
        return out

    def reset(self):
        """Restore strawberry rig & joints back to exact initial un-cut pose (called on GUI Stop)."""
        zero_v = Gf.Vec3f(0.0, 0.0, 0.0)

        if self.cut_mode in ("conditional_joint", "breakable_joint"):
            for prim_path, (pos, quat) in self._initial_poses.items():
                p = self.stage.GetPrimAtPath(prim_path)
                if not p.IsValid():
                    continue
                p.GetAttribute("xformOp:translate").Set(pos)
                p.GetAttribute("xformOp:orient").Set(quat)
                if p.HasAttribute("physics:velocity"):
                    p.GetAttribute("physics:velocity").Set(zero_v)
                if p.HasAttribute("physics:angularVelocity"):
                    p.GetAttribute("physics:angularVelocity").Set(zero_v)
            for j_path in self._all_joint_paths:
                jp = self.stage.GetPrimAtPath(j_path)
                if jp.IsValid() and jp.HasAttribute("physics:jointEnabled"):
                    jp.GetAttribute("physics:jointEnabled").Set(True)
            self.active_fruit_prim_path = self.fruit_prim_path

        elif self.cut_mode == "dynamic_split":
            self.is_split = False
            self.active_fruit_prim_path = self.whole_prim_path

            # Hide & disable split pair
            for pool_path, children in (
                (self.upper_stub_path, ("stem_geom",)),
                (self.lower_harvested_path, ("stem_geom", "fruit_geom")),
            ):
                pp = self.stage.GetPrimAtPath(pool_path)
                if pp.IsValid():
                    pp.GetAttribute("physics:rigidBodyEnabled").Set(False)
                    if pp.HasAttribute("physics:velocity"):
                        pp.GetAttribute("physics:velocity").Set(zero_v)
                    if pp.HasAttribute("physics:angularVelocity"):
                        pp.GetAttribute("physics:angularVelocity").Set(zero_v)
                    UsdGeom.Imageable(pp).MakeInvisible()
                    for c in children:
                        cp = self.stage.GetPrimAtPath(f"{pool_path}/{c}")
                        if cp.IsValid():
                            cp.GetAttribute("physics:collisionEnabled").Set(False)

            # Restore intact whole_strawberry + hang_joint
            wp = self.stage.GetPrimAtPath(self.whole_prim_path)
            if wp.IsValid() and self.whole_prim_path in self._initial_poses:
                pos, quat = self._initial_poses[self.whole_prim_path]
                wp.GetAttribute("xformOp:translate").Set(pos)
                wp.GetAttribute("xformOp:orient").Set(quat)
                wp.GetAttribute("physics:velocity").Set(zero_v)
                wp.GetAttribute("physics:angularVelocity").Set(zero_v)
                wp.GetAttribute("physics:rigidBodyEnabled").Set(True)
                for c in ("stem_geom", "fruit_geom"):
                    cp = self.stage.GetPrimAtPath(f"{self.whole_prim_path}/{c}")
                    if cp.IsValid():
                        cp.GetAttribute("physics:collisionEnabled").Set(True)
                UsdGeom.Imageable(wp).MakeVisible()

            hp = self.stage.GetPrimAtPath(self.hang_joint_path)
            if hp.IsValid():
                hp.GetAttribute("physics:jointEnabled").Set(True)

        # Always restore distractor flanking stems (if present)
        for d_path in self.distractor_paths:
            dp = self.stage.GetPrimAtPath(d_path)
            if dp.IsValid() and d_path in self._initial_poses:
                pos, quat = self._initial_poses[d_path]
                dp.GetAttribute("xformOp:translate").Set(pos)
                dp.GetAttribute("xformOp:orient").Set(quat)
                if dp.HasAttribute("physics:velocity"):
                    dp.GetAttribute("physics:velocity").Set(zero_v)
                if dp.HasAttribute("physics:angularVelocity"):
                    dp.GetAttribute("physics:angularVelocity").Set(zero_v)

    def get_active_fruit_world_pos(self) -> np.ndarray:
        prim = self.stage.GetPrimAtPath(self.active_fruit_prim_path)
        xf = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(prim)
        if self.cut_mode == "dynamic_split" and not self.is_split:
            # whole_strawberry origin is stem center; fruit is below by (stem_length/2 + fruit_half_z)
            p = xf.Transform(Gf.Vec3d(0.0, 0.0, -(self.stem_length * 0.5 + self.fruit_radius + 0.005)))
            return np.array(p, dtype=float)
        return np.array(xf.ExtractTranslation(), dtype=float)

    def get_active_fruit_speed(self) -> float:
        prim = self.stage.GetPrimAtPath(self.active_fruit_prim_path)
        v = prim.GetAttribute("physics:velocity").Get()
        if v is None:
            return 0.0
        return float(np.linalg.norm([v[0], v[1], v[2]]))
