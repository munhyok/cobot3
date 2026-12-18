"""RL 시연용 월드에 '밀리는 물리 잎' 가림을 추가한 월드를 만든다.

입력 월드(기본 `world/integration/final_test_rl.usd`, `final_test_v3.usd` 복사본)는 수정하지 않고,
같은 폴더에 새 파일(기본 `final_test_rl_leaf.usd`)로 저장한다. 같은 폴더에 저장하므로 상대 참조 경로가 그대로 유효하다.

잎 구성 (`/World/LeafOcclusion`):
  - 모든 베드(`/World/Farm/*/PlantsV2/*`)의 식물마다 딸기 `--leaves-per-plant` 개를 무작위로 골라,
    그 딸기의 통로 쪽 앞(`--front-min`~`--front-max` m)에 삼출엽(작은잎 3장) 1장을 둔다.
  - 잎자루 뿌리는 거터 윗면의 통로 쪽 모서리. 잎 1장 = 강체 1개, 키네마틱 앵커와 D6 관절로 연결.
    rotX·rotY 는 스프링 구동(±`--max-swing-deg`), 나머지 축은 잠금 → 그리퍼로 밀면 휘고 놓으면 돌아온다.
  - 잎은 중력을 끈다 (스프링 목표 자세 = 만든 자세 그대로 유지, 처짐 없음).
  - 충돌: 잎끼리·`/World/Farm`(베드·식물·딸기)과는 필터, 로봇(그리퍼·칼날 등)과만 충돌한다.

실행 (ROS 를 source 하지 않은 터미널):
    ~/isaacsim/python.sh ros_ws/src/integration/RL/tools/build_leaf_occlusion_world.py
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import random

from isaacsim import SimulationApp

_app = SimulationApp({"headless": True})

from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt  # noqa: E402

HERE = Path(__file__).resolve()
REPO_DIR = HERE.parents[5]
WORLD_DIR = REPO_DIR / "world" / "integration"
DEFAULT_IN = WORLD_DIR / "final_test_rl.usd"
DEFAULT_OUT = WORLD_DIR / "final_test_rl_leaf.usd"

LEAF_ROOT = "/World/LeafOcclusion"
FARM_ROOT = "/World/Farm"
BERRY_CENTER_LOCAL_Z = 0.018  # Fruit_* 원점(꽃받침) → 과실 중심 (+Z 가 과실 끝 방향, cutting_modes 와 동일)


def _parse_args():
    ap = argparse.ArgumentParser(description="Build leaf-occlusion world (physics leaves) from final_test_rl.usd")
    ap.add_argument("--src", default=str(DEFAULT_IN))
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--leaves-per-plant", type=int, default=2)
    ap.add_argument("--front-min", type=float, default=0.035, help="딸기 중심 → 잎 중심 통로 방향 최소 거리 (m)")
    ap.add_argument("--front-max", type=float, default=0.060, help="딸기 중심 → 잎 중심 통로 방향 최대 거리 (m)")
    ap.add_argument("--max-out", type=float, default=0.25, help="거터 모서리 → 잎 중심 통로 방향 최대 거리 (m)")
    ap.add_argument("--leaf-mass", type=float, default=0.008, help="잎 1장 질량 (kg)")
    ap.add_argument("--stiffness", type=float, default=4.0e-4, help="잎자루 스프링 강성 (N·m/deg)")
    ap.add_argument("--damping", type=float, default=4.0e-5, help="잎자루 스프링 감쇠 (N·m·s/deg)")
    ap.add_argument("--max-swing-deg", type=float, default=70.0)
    return ap.parse_args()


# ---------------------------------------------------------------- 기하

def _leaflet_points(cx: float, cz: float, angle: float, length: float, width: float, cup: float, n: int = 28):
    """잎 평면(local XZ, 법선 +Y) 위 톱니 타원 작은잎. 원점에서 angle 방향(아래 기준)으로 뻗는다."""
    ux, uz = math.sin(angle), -math.cos(angle)   # 길이 방향 (angle=0 → -Z, 아래)
    vx, vz = -uz, ux                              # 폭 방향
    mx, mz = cx + ux * length * 0.5, cz + uz * length * 0.5
    ring = []
    for i in range(n):
        t = 2.0 * math.pi * i / n
        serr = 1.0 + 0.06 * (1 if i % 2 == 0 else -1)   # 톱니
        a = 0.5 * length * math.cos(t)
        b = 0.5 * width * math.sin(t) * serr
        x = mx + ux * a + vx * b
        z = mz + uz * a + vz * b
        y = cup * (b / (0.5 * width)) ** 2              # 가운데 맥을 따라 살짝 오목
        ring.append(Gf.Vec3f(x, y, z))
    center = Gf.Vec3f(mx, 0.0, mz)
    return center, ring


def _trifoliate_mesh(stage, path: str, rng: random.Random):
    """작은잎 3장 메시 (원점 = 잎자루 끝, 잎은 -Z 로 늘어짐). 반환: (메시, 반폭, 길이)."""
    pts, counts, idx = [], [], []
    lengths = []
    for ang_deg in (-42.0, 0.0, 42.0):
        L = rng.uniform(0.050, 0.065) * (1.0 if ang_deg == 0.0 else 0.88)
        W = L * rng.uniform(0.62, 0.72)
        center, ring = _leaflet_points(0.0, -0.004, math.radians(ang_deg + rng.uniform(-6, 6)), L, W,
                                       cup=rng.uniform(0.002, 0.005))
        base = len(pts)
        pts.append(center)
        pts.extend(ring)
        n = len(ring)
        for i in range(n):
            counts.append(3)
            idx.extend([base, base + 1 + i, base + 1 + (i + 1) % n])
        lengths.append(L)
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray(pts))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray(counts))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray(idx))
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateSubdivisionSchemeAttr("none")
    xs = [p[0] for p in pts]
    zs = [p[2] for p in pts]
    mesh.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(min(xs), -0.006, min(zs)), Gf.Vec3f(max(xs), 0.006, max(zs))]))
    return mesh, max(abs(min(xs)), abs(max(xs))), -min(zs)


def _rot_from_axes(x_ax: Gf.Vec3d, y_ax: Gf.Vec3d, z_ax: Gf.Vec3d) -> Gf.Quatf:
    m = Gf.Matrix3d(x_ax[0], x_ax[1], x_ax[2],
                    y_ax[0], y_ax[1], y_ax[2],
                    z_ax[0], z_ax[1], z_ax[2])
    q = m.ExtractRotation().GetQuat()   # 행벡터 규약: 행 = 로컬 축의 부모 좌표
    im = q.GetImaginary()
    return Gf.Quatf(float(q.GetReal()), float(im[0]), float(im[1]), float(im[2]))


def _blade_frame(outward: Gf.Vec3d, yaw: float, tilt: float):
    """잎 평면 축: Y = 통로 쪽 법선, Z = 위, X = Y×Z 오른손. yaw(수평 회전)·tilt(잎 법선이 위로 기우는 각)."""
    up = Gf.Vec3d(0, 0, 1)
    c, s = math.cos(yaw), math.sin(yaw)
    n = Gf.Vec3d(outward[0] * c - outward[1] * s, outward[0] * s + outward[1] * c, 0.0).GetNormalized()
    x_ax = Gf.Cross(n, up).GetNormalized()
    # x 축 기준으로 tilt 회전
    ct, st = math.cos(tilt), math.sin(tilt)
    y_ax = n * ct + up * st
    z_ax = up * ct - n * st
    return x_ax, y_ax, z_ax


def _cylinder_between(stage, path: str, p0: Gf.Vec3d, p1: Gf.Vec3d, radius: float):
    """부모(강체) 로컬 좌표 p0→p1 원기둥 (axis Z)."""
    d = p1 - p0
    L = d.GetLength()
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(radius)
    cyl.CreateHeightAttr(L)
    cyl.CreateAxisAttr("Z")
    cyl.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(-radius, -radius, -L / 2), Gf.Vec3f(radius, radius, L / 2)]))
    z = d.GetNormalized()
    ref = Gf.Vec3d(1, 0, 0) if abs(z[0]) < 0.9 else Gf.Vec3d(0, 1, 0)
    x = Gf.Cross(ref, z).GetNormalized()
    y = Gf.Cross(z, x)
    xf = UsdGeom.Xformable(cyl.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set((p0 + p1) * 0.5)
    xf.AddOrientOp().Set(_rot_from_axes(x, y, z))
    return cyl, L


# ---------------------------------------------------------------- 월드 조사

def _collect_plants(stage):
    """식물마다 (식물 경로, 거터 범위(y_min, y_max, z_top), 과실 중심 월드 좌표 목록)."""
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    out = []
    farm = stage.GetPrimAtPath(FARM_ROOT)
    for row in farm.GetChildren():
        gutter = row.GetChild("Gutter")
        pv2 = row.GetChild("PlantsV2")
        if not (gutter and gutter.IsValid() and pv2 and pv2.IsValid()):
            continue
        g = bbc.ComputeWorldBound(gutter).ComputeAlignedRange()
        g_info = (float(g.GetMin()[1]), float(g.GetMax()[1]), float(g.GetMax()[2]))
        for pl in pv2.GetChildren():
            berries = []
            for pr in Usd.PrimRange(pl):
                if pr.GetName().startswith("Fruit_") and pr.IsA(UsdGeom.Xformable):
                    m = cache.GetLocalToWorldTransform(pr)
                    berries.append(Gf.Vec3d(m.Transform(Gf.Vec3d(0.0, 0.0, BERRY_CENTER_LOCAL_Z))))
            if berries:
                out.append((str(pl.GetPath()), g_info, berries))
    return out


# ---------------------------------------------------------------- 잎 생성

def _define_material(stage) -> UsdShade.Material:
    mat = UsdShade.Material.Define(stage, f"{LEAF_ROOT}/Looks/LeafMat")
    sh = UsdShade.Shader.Define(stage, f"{LEAF_ROOT}/Looks/LeafMat/Surface")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.16, 0.42, 0.12))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.55)
    sh.CreateInput("specularColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.08, 0.10, 0.06))
    sh.CreateInput("useSpecularWorkflow", Sdf.ValueTypeNames.Int).Set(1)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")

    pmat = UsdShade.Material.Define(stage, f"{LEAF_ROOT}/Looks/LeafPhysMat")
    pm = UsdPhysics.MaterialAPI.Apply(pmat.GetPrim())
    pm.CreateStaticFrictionAttr(0.6)
    pm.CreateDynamicFrictionAttr(0.5)
    pm.CreateRestitutionAttr(0.0)
    return mat, pmat


def _apply_collider(prim, pmat, contact_offset=0.002):
    UsdPhysics.CollisionAPI.Apply(prim)
    pc = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    pc.CreateContactOffsetAttr(contact_offset)
    pc.CreateRestOffsetAttr(0.0)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(pmat, UsdShade.Tokens.strongerThanDescendants, "physics")


def build(args) -> None:
    src, out = Path(args.src), Path(args.out)
    if not src.is_file():
        raise SystemExit(f"입력 월드 없음: {src}")
    if out.resolve() == src.resolve():
        raise SystemExit("--out 이 --src 와 같으면 원본을 덮어쓴다. 다른 경로를 지정할 것.")
    if out.parent.resolve() != src.parent.resolve():
        print(f"[leaf] 주의: 출력 폴더가 입력과 다르면 상대 참조가 깨질 수 있음 ({out.parent})")

    stage = Usd.Stage.Open(str(src))
    if stage.GetPrimAtPath(LEAF_ROOT).IsValid():
        raise SystemExit(f"입력 월드에 이미 {LEAF_ROOT} 가 있음: 잎 없는 월드를 입력으로 줄 것")
    stage.SetEditTarget(Usd.EditTarget(stage.GetRootLayer()))
    rng = random.Random(args.seed)

    plants = _collect_plants(stage)
    if not plants:
        raise SystemExit("식물(/World/Farm/*/PlantsV2/*)을 찾지 못함")

    UsdGeom.Xform.Define(stage, LEAF_ROOT)
    mat, pmat = _define_material(stage)

    anchor_path = f"{LEAF_ROOT}/anchor"
    anchor = UsdGeom.Xform.Define(stage, anchor_path)
    UsdPhysics.RigidBodyAPI.Apply(anchor.GetPrim()).CreateKinematicEnabledAttr(True)
    UsdGeom.Scope.Define(stage, f"{LEAF_ROOT}/Joints")
    UsdGeom.Scope.Define(stage, f"{LEAF_ROOT}/Leaves")

    n_leaf = 0
    leaf_paths = []
    zs = []
    for pi, (plant_path, (gy0, gy1, gz_top), berries) in enumerate(plants):
        gy_c = 0.5 * (gy0 + gy1)
        k = min(args.leaves_per_plant, len(berries))
        for bi, berry in enumerate(rng.sample(berries, k)):
            side = 1.0 if berry[1] >= gy_c else -1.0
            outward = Gf.Vec3d(0.0, side, 0.0)
            edge_y = gy1 if side > 0 else gy0

            # 잎 중심: 딸기 앞(통로 쪽) + 흔들림
            front = rng.uniform(args.front_min, args.front_max)
            center = berry + outward * front + Gf.Vec3d(rng.uniform(-0.02, 0.02), 0.0, rng.uniform(-0.015, 0.015))
            out_dist = (center[1] - edge_y) * side
            if out_dist > args.max_out:
                center = Gf.Vec3d(center[0], edge_y + side * args.max_out, center[2])
            if out_dist < 0.02:
                center = Gf.Vec3d(center[0], edge_y + side * 0.02, center[2])

            yaw = math.radians(rng.uniform(-30.0, 30.0))
            tilt = math.radians(rng.uniform(-10.0, 25.0))
            x_ax, y_ax, z_ax = _blade_frame(outward, yaw, tilt)

            body_path = f"{LEAF_ROOT}/Leaves/Leaf_{n_leaf:04d}"
            body = UsdGeom.Xform.Define(stage, body_path)
            # 강체 원점 = 잎자루 뿌리(관절 위치), 회전 없음
            pivot = Gf.Vec3d(center[0] + rng.uniform(-0.04, 0.04), edge_y + side * 0.005, gz_top + 0.008)
            bxf = UsdGeom.Xformable(body.GetPrim())
            bxf.ClearXformOpOrder()
            bxf.AddTranslateOp().Set(pivot)

            # 잎 평면 (원점 = 잎자루 끝 = 잎 윗부분)
            blade_path = f"{body_path}/Blade"
            blade = UsdGeom.Xform.Define(stage, blade_path)
            mesh, half_w, length = _trifoliate_mesh(stage, f"{blade_path}/Mesh", rng)
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
            blade_top_world = center + z_ax * (0.5 * length)
            if blade_top_world[2] > pivot[2] - 0.03:   # 잎자루가 위로 솟지 않게
                shift = blade_top_world[2] - (pivot[2] - 0.03)
                center = center - Gf.Vec3d(0, 0, shift)
                blade_top_world = blade_top_world - Gf.Vec3d(0, 0, shift)
            blade_top_local = blade_top_world - pivot
            blxf = UsdGeom.Xformable(blade.GetPrim())
            blxf.ClearXformOpOrder()
            blxf.AddTranslateOp().Set(blade_top_local)
            blxf.AddOrientOp().Set(_rot_from_axes(x_ax, y_ax, z_ax))

            # 잎 충돌체: 얇은 상자 (guide = 렌더링 안 함)
            col = UsdGeom.Cube.Define(stage, f"{blade_path}/collider")
            col.CreateSizeAttr(1.0)
            cxf = UsdGeom.Xformable(col.GetPrim())
            cxf.ClearXformOpOrder()
            cxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.5 * length))
            cxf.AddScaleOp().Set(Gf.Vec3f(2.0 * half_w * 0.85, 0.004, length * 0.95))
            UsdGeom.Imageable(col.GetPrim()).CreatePurposeAttr(UsdGeom.Tokens.guide)
            _apply_collider(col.GetPrim(), pmat)

            # 잎자루 (보이는 원기둥 + 같은 모양 충돌체)
            pet, pet_len = _cylinder_between(stage, f"{body_path}/Petiole", Gf.Vec3d(0.0), blade_top_local, 0.0018)
            UsdShade.MaterialBindingAPI.Apply(pet.GetPrim()).Bind(mat)
            _apply_collider(pet.GetPrim(), pmat, contact_offset=0.001)

            # 강체 (중력 끔: 스프링 목표 자세 유지)
            rb = UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
            rb.CreateRigidBodyEnabledAttr(True)
            rb.CreateKinematicEnabledAttr(False)
            UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(args.leaf_mass)
            prb = PhysxSchema.PhysxRigidBodyAPI.Apply(body.GetPrim())
            prb.CreateDisableGravityAttr(True)
            prb.CreateLinearDampingAttr(1.0)
            prb.CreateAngularDampingAttr(2.0)
            prb.CreateSolverPositionIterationCountAttr(16)
            prb.CreateSolverVelocityIterationCountAttr(2)

            # D6 관절: 앵커(키네마틱, 원점) ↔ 잎 강체, 잎자루 뿌리에서 rotX·rotY 스프링
            j = UsdPhysics.Joint.Define(stage, f"{LEAF_ROOT}/Joints/joint_{n_leaf:04d}")
            for axis in ("transX", "transY", "transZ", "rotZ"):
                lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), axis)
                lim.CreateLowAttr(1.0)
                lim.CreateHighAttr(-1.0)   # low > high = 잠금
            for axis in ("rotX", "rotY"):
                lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), axis)
                lim.CreateLowAttr(-args.max_swing_deg)
                lim.CreateHighAttr(args.max_swing_deg)
                drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), axis)
                drv.CreateTypeAttr("force")
                drv.CreateTargetPositionAttr(0.0)
                drv.CreateTargetVelocityAttr(0.0)
                drv.CreateStiffnessAttr(args.stiffness)
                drv.CreateDampingAttr(args.damping)
                drv.CreateMaxForceAttr(1.0)
            j.CreateBody0Rel().SetTargets([Sdf.Path(anchor_path)])
            j.CreateBody1Rel().SetTargets([Sdf.Path(body_path)])
            j.CreateLocalPos0Attr(Gf.Vec3f(*pivot))
            j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
            j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
            j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
            j.CreateCollisionEnabledAttr(False)

            leaf_paths.append(body_path)
            zs.append(center[2])
            n_leaf += 1

    # 충돌 그룹: 잎 ↔ 잎, 잎 ↔ 농장(베드·식물·딸기) 필터
    cg_leaf = UsdPhysics.CollisionGroup.Define(stage, f"{LEAF_ROOT}/CollisionGroups/Leaves")
    cg_leaf.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets([Sdf.Path(f"{LEAF_ROOT}/Leaves")])
    cg_farm = UsdPhysics.CollisionGroup.Define(stage, f"{LEAF_ROOT}/CollisionGroups/Farm")
    cg_farm.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets([Sdf.Path(FARM_ROOT)])
    cg_leaf.CreateFilteredGroupsRel().SetTargets([cg_leaf.GetPath(), cg_farm.GetPath()])

    stage.GetRootLayer().Export(str(out))
    print(f"[leaf] 식물 {len(plants)}개, 잎 {n_leaf}장 (식물당 최대 {args.leaves_per_plant}장, seed={args.seed})")
    print(f"[leaf] 잎 중심 높이 {min(zs):.3f} ~ {max(zs):.3f} m")
    print(f"[leaf] 저장: {out}")


if __name__ == "__main__":
    import traceback
    try:
        build(_parse_args())
    except SystemExit as exc:
        print(f"[leaf] 중단: {exc}")
    except Exception:
        traceback.print_exc()
    finally:
        import sys
        sys.stdout.flush()
        _app.close()
