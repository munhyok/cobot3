"""Cutting logic implementations (Modes 1, 2, 3) for the M0609 RG2 Cutter gripper."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from strawberry_rig import StrawberryRig


@dataclass
class CutEvent:
    sim_time: float
    finger_rad: float
    cut_world_z: float
    detail: str


class BaseCutter:
    def __init__(
        self,
        stage: Usd.Stage,
        robot_root: str,
        rig: StrawberryRig,
        cut_angle_rad: float = 1.135,
    ):
        self.stage = stage
        self.robot_root = robot_root
        self.rig = rig
        self.cut_angle_rad = cut_angle_rad
        self.cut_event: Optional[CutEvent] = None

        self._finger_joint = stage.GetPrimAtPath(f"{robot_root}/joints/finger_joint")
        self._l_blade = stage.GetPrimAtPath(f"{robot_root}/left_triangle_blade")
        self._r_blade = stage.GetPrimAtPath(f"{robot_root}/right_triangle_blade")

    def get_finger_rad(self) -> float:
        deg = self._finger_joint.GetAttribute("state:angular:physics:position").Get()
        return math.radians(float(deg)) if deg is not None else 0.0

    def get_blade_midpoint_world(self) -> np.ndarray:
        """Compute exact midpoint of left & right blade cutting edges in world frame."""
        xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        # Blade hypotenuse midpoint in each blade's local frame (from blade.py / URDF comments):
        # left_blade: (-0.007, 0.0, 0.011), right_blade: (+0.007, 0.0, 0.011)
        l_mat = xf_cache.GetLocalToWorldTransform(self._l_blade)
        r_mat = xf_cache.GetLocalToWorldTransform(self._r_blade)
        lp = np.array(l_mat.Transform(Gf.Vec3d(-0.007, 0.0, 0.011)), dtype=float)
        rp = np.array(r_mat.Transform(Gf.Vec3d(0.007, 0.0, 0.011)), dtype=float)
        return 0.5 * (lp + rp)

    def reset(self):
        """Clear recorded cut event so cutting can trigger again after simulation Stop/Reset."""
        self.cut_event = None

    def step(self, sim_time: float) -> Optional[CutEvent]:
        raise NotImplementedError


class ConditionalJointCutter(BaseCutter):
    """Mode 1: Disables the stem FixedJoint inside the Blade Shear Zone once finger_joint >= cut_angle_rad."""

    def __init__(self, stage, robot_root, rig, cut_angle_rad: float = 1.135):
        super().__init__(stage, robot_root, rig, cut_angle_rad)

    def step(self, sim_time: float) -> Optional[CutEvent]:
        if self.cut_event is not None:
            return None

        q_rad = self.get_finger_rad()
        if q_rad < self.cut_angle_rad:
            return None

        blade_mid = self.get_blade_midpoint_world()
        xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())

        best_joint = None
        best_dist = 1e9
        best_pos = None

        for jinfo in self.rig.cuttable_joints:
            lower_prim = self.stage.GetPrimAtPath(jinfo.lower_body_path)
            l_mat = xf_cache.GetLocalToWorldTransform(lower_prim)
            j_world = np.array(l_mat.Transform(Gf.Vec3d(jinfo.local_anchor_lower)), dtype=float)
            diff = j_world - blade_mid
            # Inside blade shear zone: radial XY <= 22mm, Z <= 16mm
            xy_dist = math.hypot(diff[0], diff[1])
            z_dist = abs(diff[2])
            if xy_dist <= 0.022 and z_dist <= 0.016:
                d = float(np.linalg.norm(diff))
                if d < best_dist:
                    best_dist = d
                    best_joint = jinfo
                    best_pos = j_world

        if best_joint is not None:
            j_prim = self.stage.GetPrimAtPath(best_joint.joint_path)
            j_prim.GetAttribute("physics:jointEnabled").Set(False)
            self.cut_event = CutEvent(
                sim_time=sim_time,
                finger_rad=q_rad,
                cut_world_z=float(best_pos[2]),
                detail=f"disabled {best_joint.joint_path} (blade_dist={best_dist*1000:.1f}mm)",
            )
            return self.cut_event
        return None


class DynamicSplitCutter(BaseCutter):
    """Mode 2: Dynamically splits the intact stem at the exact world Z of the crossing blades."""

    def __init__(self, stage, robot_root, rig, cut_angle_rad: float = 1.135):
        super().__init__(stage, robot_root, rig, cut_angle_rad)

    def step(self, sim_time: float) -> Optional[CutEvent]:
        if self.cut_event is not None:
            return None

        q_rad = self.get_finger_rad()
        if q_rad < self.cut_angle_rad:
            return None

        blade_mid = self.get_blade_midpoint_world()
        whole_prim = self.stage.GetPrimAtPath(self.rig.whole_prim_path)
        xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        w_mat = xf_cache.GetLocalToWorldTransform(whole_prim)

        # Transform blade_mid into stem local frame to check stem intersection
        local_pt = w_mat.GetInverse().Transform(Gf.Vec3d(*blade_mid))
        radial_dist = math.hypot(local_pt[0], local_pt[1])
        half_len = self.rig.stem_length * 0.5

        if radial_dist <= 0.018 and abs(local_pt[2]) <= half_len + 0.004:
            upper_len, lower_len = self.rig.split_at_world_z(float(blade_mid[2]))
            self.cut_event = CutEvent(
                sim_time=sim_time,
                finger_rad=q_rad,
                cut_world_z=float(blade_mid[2]),
                detail=f"dynamic split upper={upper_len*1000:.1f}mm lower={lower_len*1000:.1f}mm",
            )
            return self.cut_event
        return None


class BreakableJointCutter(BaseCutter):
    """Mode 3: Pure physics breakForce/breakTorque cutter (monitors joint separation only)."""

    def __init__(self, stage, robot_root, rig, cut_angle_rad: float = 1.135, sep_threshold: float = 0.0025):
        super().__init__(stage, robot_root, rig, cut_angle_rad)
        self.sep_threshold = sep_threshold

    def step(self, sim_time: float) -> Optional[CutEvent]:
        if self.cut_event is not None:
            return None

        xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        for jinfo in self.rig.cuttable_joints:
            u_prim = self.stage.GetPrimAtPath(jinfo.upper_body_path)
            l_prim = self.stage.GetPrimAtPath(jinfo.lower_body_path)
            u_pos = np.array(
                xf_cache.GetLocalToWorldTransform(u_prim).Transform(Gf.Vec3d(jinfo.local_anchor_upper)),
                dtype=float,
            )
            l_pos = np.array(
                xf_cache.GetLocalToWorldTransform(l_prim).Transform(Gf.Vec3d(jinfo.local_anchor_lower)),
                dtype=float,
            )
            sep = float(np.linalg.norm(u_pos - l_pos))
            if sep > self.sep_threshold:
                q_rad = self.get_finger_rad()
                self.cut_event = CutEvent(
                    sim_time=sim_time,
                    finger_rad=q_rad,
                    cut_world_z=float(0.5 * (u_pos[2] + l_pos[2])),
                    detail=f"physics break at {jinfo.joint_path} (sep={sep*1000:.1f}mm)",
                )
                return self.cut_event
        return None


def create_cutter(stage: Usd.Stage, robot_root: str, rig: StrawberryRig, cut_mode: str, cut_angle_rad: float = 1.135) -> BaseCutter:
    if cut_mode == "conditional_joint":
        return ConditionalJointCutter(stage, robot_root, rig, cut_angle_rad=cut_angle_rad)
    elif cut_mode == "dynamic_split":
        return DynamicSplitCutter(stage, robot_root, rig, cut_angle_rad=cut_angle_rad)
    elif cut_mode == "breakable_joint":
        return BreakableJointCutter(stage, robot_root, rig, cut_angle_rad=cut_angle_rad)
    raise ValueError(f"Unknown cut_mode: {cut_mode}")


class MultiDynamicSplitCutter(BaseCutter):
    """Runs DynamicSplitCutter across multiple StrawberryRig instances (clustered plant)."""

    def __init__(
        self,
        stage: Usd.Stage,
        robot_root: str,
        rigs: list[StrawberryRig],
        cut_angle_rad: float = 1.130,
    ):
        super().__init__(stage, robot_root, rig=None, cut_angle_rad=cut_angle_rad)
        self.rigs = list(rigs)
        self._cutters = [
            DynamicSplitCutter(stage, robot_root, rig, cut_angle_rad=cut_angle_rad)
            for rig in self.rigs
        ]

    def reset(self):
        super().reset()
        for rig, cutter in zip(self.rigs, self._cutters):
            rig.reset()
            cutter.reset()

    def step(self, sim_time: float) -> Optional[CutEvent]:
        for cutter in self._cutters:
            ev = cutter.step(sim_time)
            if ev is not None:
                self.cut_event = ev
                return ev
        return None


class PlantVariantCutter(BaseCutter):
    """Applies D6 flexible hanging physics + real Stalk mesh dynamic_split directly onto
    Hoteasik v2 world/variants/v1 USDs (`Variant/Truss_{t}/Fruit_{j}` + `Variant/Truss_{t}/Stalk`).

    Original variant visuals, curved stalks, calyxes, and berries are preserved; no synthetic stems are spawned.
    """

    def __init__(
        self,
        stage: Usd.Stage,
        robot_root: str,
        plant_root: str = "/World/StrawberryPlant",
        cut_angle_rad: float = 1.130,
        shear_radius_m: float = 0.045,
        stalk_split_radius_m: float = 0.025,
        stem_flexibility: str = "medium",
    ):
        super().__init__(stage, robot_root, rig=None, cut_angle_rad=cut_angle_rad)
        self.plant_root = plant_root
        self.shear_radius_m = shear_radius_m
        self.stalk_split_radius_m = stalk_split_radius_m
        self.stem_flexibility = stem_flexibility
        self._slots: dict[str, dict] = {}
        self._stalk_originals: dict[str, dict] = {}
        self._cut_slots: set[str] = set()
        self._setup_existing_variant_physics()

    def _discover_fruits(self, variant_prim: Usd.Prim) -> list[tuple[Usd.Prim, Optional[str]]]:
        """Discover (fruit_prim, stalk_or_pedicel_path) pairs for v2 Truss_*/Fruit_* (and v1 fallback)."""
        found: list[tuple[Usd.Prim, Optional[str]]] = []
        for child in variant_prim.GetChildren():
            cname = child.GetName()
            if cname.startswith("Truss_"):
                stalk_path = f"{child.GetPath()}/Stalk"
                stalk_valid = self.stage.GetPrimAtPath(stalk_path).IsValid()
                for fchild in child.GetChildren():
                    if fchild.GetName().startswith("Fruit_"):
                        found.append((fchild, stalk_path if stalk_valid else None))
            elif not cname.endswith("_Pedicel"):
                ped_path = f"{variant_prim.GetPath()}/{cname}_Pedicel"
                ped_valid = self.stage.GetPrimAtPath(ped_path).IsValid()
                found.append((child, ped_path if ped_valid else None))
        return found

    def _setup_existing_variant_physics(self) -> None:
        variant_prim = self.stage.GetPrimAtPath(f"{self.plant_root}/Asset/Plant/Variant")
        if not variant_prim.IsValid():
            variant_prim = self.stage.GetPrimAtPath(f"{self.plant_root}/Plant/Variant")
        if not variant_prim.IsValid():
            print(f"[PlantVariantCutter] Warning: Variant prim not found under {self.plant_root}")
            return

        # Shared kinematic anchor for D6 hanging joints (invisible, no collision)
        anchor_path = "/World/PlantVariantPhysics/anchor"
        UsdGeom.Xform.Define(self.stage, "/World/PlantVariantPhysics")
        anchor_xf = UsdGeom.Xform.Define(self.stage, anchor_path)
        axf = UsdGeom.Xformable(anchor_xf.GetPrim())
        axf.ClearXformOpOrder()
        axf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.0))
        arb = UsdPhysics.RigidBodyAPI.Apply(anchor_xf.GetPrim())
        arb.CreateKinematicEnabledAttr().Set(True)

        # High-friction physics material for grip contact
        phys_mat = UsdShade.Material.Define(self.stage, "/World/PlantVariantPhysics/PhysMat")
        pm_api = UsdPhysics.MaterialAPI.Apply(phys_mat.GetPrim())
        pm_api.CreateStaticFrictionAttr().Set(1.2)
        pm_api.CreateDynamicFrictionAttr().Set(1.0)
        pm_api.CreateRestitutionAttr().Set(0.0)
        ppm_api = PhysxSchema.PhysxMaterialAPI.Apply(phys_mat.GetPrim())
        ppm_api.CreateFrictionCombineModeAttr().Set("max")

        xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        # Rubbery compliance so half-cone nipper tips smoothly push & part flanking stems
        k_deg, d_deg = (0.00025, 0.000045) if self.stem_flexibility == "medium" else (0.00010, 0.000025)

        fruits = self._discover_fruits(variant_prim)
        for idx, (fruit_prim, stalk_path) in enumerate(fruits):
            slot_path = str(fruit_prim.GetPath())
            slot_uid = f"{fruit_prim.GetParent().GetName()}_{fruit_prim.GetName()}_{idx}"

            # Snapshot Stalk mesh once per Truss (points + topology) for elastic bending & clean reset
            if stalk_path and stalk_path not in self._stalk_originals:
                sp = self.stage.GetPrimAtPath(stalk_path)
                if sp.IsValid() and sp.IsA(UsdGeom.Mesh):
                    sm = UsdGeom.Mesh(sp)
                    pts = sm.GetPointsAttr().Get()
                    fvc = sm.GetFaceVertexCountsAttr().Get()
                    fvi = sm.GetFaceVertexIndicesAttr().Get()
                    if pts and fvc and fvi:
                        stalk_to_world = xf_cache.GetLocalToWorldTransform(sp)
                        pts_local = np.array([[float(p[0]), float(p[1]), float(p[2])] for p in pts], dtype=float)
                        pts_world = np.array([stalk_to_world.Transform(Gf.Vec3d(p)) for p in pts], dtype=float)
                        self._stalk_originals[stalk_path] = {
                            "points_local": pts_local,
                            "points_world": pts_world,
                            "world_to_stalk": stalk_to_world.GetInverse(),
                            "counts": list(fvc),
                            "indices": list(fvi),
                        }

            # Read fruit world transform (origin = calyx/shoulder; local +Z points toward berry tip)
            slot_world_mat = xf_cache.GetLocalToWorldTransform(fruit_prim)
            slot_local_mat = UsdGeom.Xformable(fruit_prim).GetLocalTransformation(Usd.TimeCode.Default())

            # Junction where Stub meets Stalk (~16 mm above calyx) — tracked for rubbery cantilever mesh bending
            stub_prim = self.stage.GetPrimAtPath(f"{slot_path}/Stub")
            if stub_prim.IsValid():
                stub_h = float(stub_prim.GetAttribute("height").Get() or 0.014)
                junction_local_z = -(stub_h + 0.002)
            else:
                junction_local_z = -0.016
            junction_world = np.array(slot_world_mat.Transform(Gf.Vec3d(0.0, 0.0, junction_local_z)), dtype=float)

            # D6 joint pivot sits higher at the upper branch fork (~55 mm above calyx) so the whole pedicel swings & bends!
            bend_len = 0.055
            pivot_world = np.array(slot_world_mat.Transform(Gf.Vec3d(0.0, 0.0, junction_local_z - bend_len)), dtype=float)

            # Apply dynamic RigidBody directly to existing Fruit_{j} (held by D6 joint until cut)
            rb = UsdPhysics.RigidBodyAPI.Apply(fruit_prim)
            rb.CreateKinematicEnabledAttr().Set(False)
            rb.CreateRigidBodyEnabledAttr().Set(True)
            prb = PhysxSchema.PhysxRigidBodyAPI.Apply(fruit_prim)
            prb.CreateLinearDampingAttr().Set(2.0)
            prb.CreateAngularDampingAttr().Set(2.5)
            prb.CreateSolverPositionIterationCountAttr().Set(32)
            prb.CreateSolverVelocityIterationCountAttr().Set(4)
            mass = UsdPhysics.MassAPI.Apply(fruit_prim)
            mass.CreateMassAttr().Set(0.030)

            # Guide capsule collider for fruit body (+Z = calyx -> tip)
            fcol = UsdGeom.Capsule.Define(self.stage, f"{slot_path}/fruit_collider")
            fcol.CreateRadiusAttr().Set(0.014)
            fcol.CreateHeightAttr().Set(0.012)
            fcol.CreateAxisAttr().Set("Z")
            fxf = UsdGeom.Xformable(fcol.GetPrim())
            fxf.ClearXformOpOrder()
            fxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.018))
            UsdGeom.Imageable(fcol.GetPrim()).CreatePurposeAttr(UsdGeom.Tokens.guide)
            UsdPhysics.CollisionAPI.Apply(fcol.GetPrim())
            fpc = PhysxSchema.PhysxCollisionAPI.Apply(fcol.GetPrim())
            fpc.CreateContactOffsetAttr().Set(0.002)
            fpc.CreateRestOffsetAttr().Set(0.0)
            UsdShade.MaterialBindingAPI.Apply(fcol.GetPrim()).Bind(
                phys_mat, UsdShade.Tokens.strongerThanDescendants, "physics"
            )

            # Guide stem collider along existing Stub/pedicel (-Z above calyx, 55 mm) for nipper parting & sponge grip
            scol = UsdGeom.Cylinder.Define(self.stage, f"{slot_path}/stem_collider")
            scol.CreateRadiusAttr().Set(0.0022)
            scol.CreateHeightAttr().Set(0.055)
            scol.CreateAxisAttr().Set("Z")
            sxf = UsdGeom.Xformable(scol.GetPrim())
            sxf.ClearXformOpOrder()
            sxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.0275))
            UsdGeom.Imageable(scol.GetPrim()).CreatePurposeAttr(UsdGeom.Tokens.guide)
            UsdPhysics.CollisionAPI.Apply(scol.GetPrim())
            spc = PhysxSchema.PhysxCollisionAPI.Apply(scol.GetPrim())
            spc.CreateContactOffsetAttr().Set(0.001)
            spc.CreateRestOffsetAttr().Set(0.0)
            UsdShade.MaterialBindingAPI.Apply(scol.GetPrim()).Bind(
                phys_mat, UsdShade.Tokens.strongerThanDescendants, "physics"
            )

            # D6 flexible hanging joint anchored at upper pedicel pivot -> Fruit_{j}
            # Use unique plant_tag scope so multiple plants in one world never overwrite each other's joints!
            plant_tag = self.plant_root.strip("/").replace("/", "_")
            joint_scope = f"/World/PlantVariantPhysics/{plant_tag}"
            UsdGeom.Scope.Define(self.stage, joint_scope)
            j_path = f"{joint_scope}/joint_{slot_uid}"
            if self.stem_flexibility == "rigid":
                j = UsdPhysics.FixedJoint.Define(self.stage, j_path)
            else:
                j = UsdPhysics.Joint.Define(self.stage, j_path)
                for axis in ("transX", "transY", "transZ", "rotZ"):
                    lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), axis)
                    lim.CreateLowAttr().Set(1.0)
                    lim.CreateHighAttr().Set(-1.0)
                for axis in ("rotX", "rotY"):
                    lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), axis)
                    lim.CreateLowAttr().Set(-35.0)
                    lim.CreateHighAttr().Set(35.0)
                    drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), axis)
                    drv.CreateTypeAttr().Set("force")
                    drv.CreateTargetPositionAttr().Set(0.0)
                    drv.CreateTargetVelocityAttr().Set(0.0)
                    drv.CreateStiffnessAttr().Set(k_deg)
                    drv.CreateDampingAttr().Set(d_deg)
                    drv.CreateMaxForceAttr().Set(2.0)

            pivot_in_slot = slot_world_mat.GetInverse().Transform(Gf.Vec3d(*pivot_world))
            slot_rot = slot_world_mat.ExtractRotationQuat()
            im = slot_rot.GetImaginary()
            q_slot = Gf.Quatf(float(slot_rot.GetReal()), float(im[0]), float(im[1]), float(im[2]))
            j.CreateBody0Rel().SetTargets([Sdf.Path(anchor_path)])
            j.CreateBody1Rel().SetTargets([Sdf.Path(slot_path)])
            j.CreateLocalPos0Attr().Set(Gf.Vec3f(*pivot_world))
            j.CreateLocalPos1Attr().Set(Gf.Vec3f(*pivot_in_slot))
            j.CreateLocalRot0Attr().Set(q_slot)
            j.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
            j.CreateCollisionEnabledAttr().Set(False)
            j.CreateBreakForceAttr().Set(3.4e38)
            j.CreateBreakTorqueAttr().Set(3.4e38)

            # Precompute cantilever bending weights for Stalk vertices belonging to this fruit's pedicel
            bend_vidx = np.array([], dtype=int)
            bend_weights = np.array([], dtype=float)
            if stalk_path and stalk_path in self._stalk_originals:
                pts_w = self._stalk_originals[stalk_path]["points_world"]
                dx = pts_w[:, 0] - junction_world[0]
                dy = pts_w[:, 1] - junction_world[1]
                dz = pts_w[:, 2] - junction_world[2]
                xy_d = np.hypot(dx, dy)
                mask = (xy_d <= 0.016) & (dz >= -0.008) & (dz <= bend_len)
                bend_vidx = np.nonzero(mask)[0]
                if bend_vidx.size > 0:
                    s = np.clip(dz[bend_vidx] / bend_len, 0.0, 1.0)
                    # Smooth quadratic cantilever beam profile: 1.0 at Stub junction -> 0.0 at upper fork
                    bend_weights = (1.0 - s) ** 2

            self._slots[slot_path] = {
                "name": slot_uid,
                "joint_path": j_path,
                "stalk_path": stalk_path,
                "orig_local_mat": slot_local_mat,
                "pivot_local_z": junction_local_z,
                "pivot_world_init": junction_world.copy(),
                "bend_vidx": bend_vidx,
                "bend_weights": bend_weights,
            }

        print(
            f"[PlantVariantCutter] Applied D6 physics + local Stalk dynamic_split to "
            f"{len(self._slots)} existing fruit(s) across {len(self._stalk_originals)} truss stalk(s)"
        )

    def _split_stalk_local_at_world_z(
        self, slot_path: str, stalk_path: str, blade_mid: np.ndarray, cut_world_z: float
    ) -> None:
        """Locally split only the cut fruit's pedicel faces from Truss_{t}/Stalk at cut_world_z.

        Faces within `stalk_split_radius_m` horizontally of `blade_mid` and below `cut_world_z`
        are removed from the shared Truss Stalk and attached to `Fruit_{j}/lower_pedicel_split`,
        leaving all other fruits' pedicels on the same truss intact!
        """
        stalk_prim = self.stage.GetPrimAtPath(stalk_path)
        slot_prim = self.stage.GetPrimAtPath(slot_path)
        if not (stalk_prim.IsValid() and stalk_prim.IsA(UsdGeom.Mesh) and slot_prim.IsValid()):
            return

        smesh = UsdGeom.Mesh(stalk_prim)
        pts = smesh.GetPointsAttr().Get()
        counts = smesh.GetFaceVertexCountsAttr().Get()
        indices = smesh.GetFaceVertexIndicesAttr().Get()
        if not pts or not counts or not indices:
            return

        xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        stalk_to_world = xf_cache.GetLocalToWorldTransform(stalk_prim)
        slot_to_world = xf_cache.GetLocalToWorldTransform(slot_prim)
        world_to_slot = slot_to_world.GetInverse()

        # Restrict split strictly to THIS fruit's own pedicel column (calyx -> cut_world_z, radius <= 10 mm)
        calyx_world = np.array(slot_to_world.ExtractTranslation(), dtype=float)
        z_min = float(calyx_world[2]) - 0.005

        pts_w = np.array([stalk_to_world.Transform(Gf.Vec3d(p)) for p in pts], dtype=float)
        keep_counts, keep_indices = [], []
        lower_counts, lower_indices = [], []

        cursor = 0
        for c in counts:
            face = indices[cursor : cursor + c]
            cursor += c
            face_pts = pts_w[list(face)]
            face_center = np.mean(face_pts, axis=0)
            xy_dist = math.hypot(face_center[0] - calyx_world[0], face_center[1] - calyx_world[1])
            if xy_dist <= 0.010 and z_min <= face_center[2] < cut_world_z:
                lower_counts.append(c)
                lower_indices.extend(face)
            else:
                keep_counts.append(c)
                keep_indices.extend(face)

        if keep_counts:
            smesh.GetFaceVertexCountsAttr().Set(keep_counts)
            smesh.GetFaceVertexIndicesAttr().Set(keep_indices)
        else:
            UsdGeom.Imageable(stalk_prim).MakeInvisible()

        if lower_counts:
            lower_path = f"{slot_path}/lower_pedicel_split"
            lmesh = UsdGeom.Mesh.Define(self.stage, lower_path)
            pts_slot = [Gf.Vec3f(*world_to_slot.Transform(Gf.Vec3d(*pw))) for pw in pts_w]
            lmesh.CreatePointsAttr(pts_slot)
            lmesh.CreateFaceVertexCountsAttr(lower_counts)
            lmesh.CreateFaceVertexIndicesAttr(lower_indices)
            lmesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
            mat_binding = UsdShade.MaterialBindingAPI(stalk_prim).GetDirectBinding()
            if mat_binding and mat_binding.GetMaterial():
                UsdShade.MaterialBindingAPI.Apply(lmesh.GetPrim()).Bind(mat_binding.GetMaterial())

    def reset(self):
        super().reset()
        self._cut_slots.clear()
        zero_v = Gf.Vec3f(0.0, 0.0, 0.0)
        for slot_path, info in self._slots.items():
            prim = self.stage.GetPrimAtPath(slot_path)
            j_prim = self.stage.GetPrimAtPath(info["joint_path"])
            if j_prim.IsValid():
                j_prim.GetAttribute("physics:jointEnabled").Set(True)
            if prim.IsValid():
                xf = UsdGeom.Xformable(prim)
                xf.ClearXformOpOrder()
                xf.AddTransformOp().Set(info["orig_local_mat"])
                if prim.HasAttribute("physics:velocity"):
                    prim.GetAttribute("physics:velocity").Set(zero_v)
                if prim.HasAttribute("physics:angularVelocity"):
                    prim.GetAttribute("physics:angularVelocity").Set(zero_v)
            lower_split = self.stage.GetPrimAtPath(f"{slot_path}/lower_pedicel_split")
            if lower_split.IsValid():
                self.stage.RemovePrim(lower_split.GetPath())
        for stalk_path, orig in self._stalk_originals.items():
            sp = self.stage.GetPrimAtPath(stalk_path)
            if sp.IsValid() and sp.IsA(UsdGeom.Mesh):
                sm = UsdGeom.Mesh(sp)
                sm.GetPointsAttr().Set([Gf.Vec3f(*p) for p in orig["points_local"]])
                sm.GetFaceVertexCountsAttr().Set(orig["counts"])
                sm.GetFaceVertexIndicesAttr().Set(orig["indices"])
                UsdGeom.Imageable(sp).MakeVisible()

    def _update_elastic_stalk_bending(self, xf_cache: UsdGeom.XformCache) -> None:
        """Deform each Truss Stalk mesh smoothly like a rubber cantilever to follow bent fruits."""
        by_stalk: dict[str, list[tuple[dict, np.ndarray]]] = {}
        for slot_path, info in self._slots.items():
            if slot_path in self._cut_slots:
                continue
            sp = info["stalk_path"]
            if not sp or info["bend_vidx"].size == 0:
                continue
            prim = self.stage.GetPrimAtPath(slot_path)
            if not prim.IsValid():
                continue
            mat = xf_cache.GetLocalToWorldTransform(prim)
            cur_pivot = np.array(mat.Transform(Gf.Vec3d(0.0, 0.0, info["pivot_local_z"])), dtype=float)
            delta_w = cur_pivot - info["pivot_world_init"]
            disp = float(np.linalg.norm(delta_w))
            if 0.0003 < disp <= 0.06:
                by_stalk.setdefault(sp, []).append((info, delta_w))

        for stalk_path, entries in by_stalk.items():
            orig = self._stalk_originals.get(stalk_path)
            if orig is None:
                continue
            sp = self.stage.GetPrimAtPath(stalk_path)
            if not (sp.IsValid() and sp.IsA(UsdGeom.Mesh)):
                continue
            pts_w = orig["points_world"].copy()
            for info, delta_w in entries:
                vidx = info["bend_vidx"]
                w = info["bend_weights"][:, None]
                pts_w[vidx] += w * delta_w[None, :]
            inv_mat = orig["world_to_stalk"]
            # Convert world points back to Stalk local frame
            R_inv = np.array(
                [
                    [inv_mat[0][0], inv_mat[1][0], inv_mat[2][0]],
                    [inv_mat[0][1], inv_mat[1][1], inv_mat[2][1]],
                    [inv_mat[0][2], inv_mat[1][2], inv_mat[2][2]],
                ],
                dtype=float,
            )
            t_inv = np.array([inv_mat[3][0], inv_mat[3][1], inv_mat[3][2]], dtype=float)
            pts_local = pts_w @ R_inv.T + t_inv[None, :]
            UsdGeom.Mesh(sp).GetPointsAttr().Set([Gf.Vec3f(*p) for p in pts_local])

    def step(self, sim_time: float) -> Optional[CutEvent]:
        xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        self._update_elastic_stalk_bending(xf_cache)

        q_rad = self.get_finger_rad()
        if q_rad < self.cut_angle_rad:
            return None

        blade_mid = self.get_blade_midpoint_world()

        best_slot = None
        best_dist = 1e9

        for slot_path in self._slots:
            if slot_path in self._cut_slots:
                continue
            prim = self.stage.GetPrimAtPath(slot_path)
            if not prim.IsValid():
                continue
            mat = xf_cache.GetLocalToWorldTransform(prim)
            stem_pt = np.array(mat.Transform(Gf.Vec3d(0.0, 0.0, -0.020)), dtype=float)
            dist = float(np.linalg.norm(stem_pt - blade_mid))
            if dist <= self.shear_radius_m and dist < best_dist:
                best_dist = dist
                best_slot = slot_path

        if best_slot is not None:
            info = self._slots[best_slot]
            j_prim = self.stage.GetPrimAtPath(info["joint_path"])
            if j_prim.IsValid():
                j_prim.GetAttribute("physics:jointEnabled").Set(False)
            if info["stalk_path"]:
                self._split_stalk_local_at_world_z(best_slot, info["stalk_path"], blade_mid, float(blade_mid[2]))
            self._cut_slots.add(best_slot)
            self.cut_event = CutEvent(
                sim_time=sim_time,
                finger_rad=q_rad,
                cut_world_z=float(blade_mid[2]),
                detail=f"dynamic_split {info['name']} at z={blade_mid[2]:.4f}m (dist={best_dist*1000:.1f}mm)",
            )
            return self.cut_event
        return None
