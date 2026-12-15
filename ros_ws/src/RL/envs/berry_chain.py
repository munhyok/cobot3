"""합성 탄성 줄기 체인 USD 생성 + 실제 품종 USD 에서 줄기 길이·기울기 측정 (pxr, Isaac Sim 안에서 실행).

체인 1개 = 고정점(anchor) + 캡슐 링크 4개 (revolute 스프링 조인트, 축 X·Y 번갈아) + 타원체 과실 (고정 조인트).
고정점(anchor)이 아티큘레이션 루트이며, 월드 고정은 Isaac Lab 스폰 시 fix_root_link=True 로 한다. 결과: RL/assets/berry_chain_{i:03d}.usd (생성물).

실행 (사용자, cwd = ros_ws/src/RL):
    ~/isaacsim/python.sh envs/berry_chain.py --measure ~/Desktop/cobot3/world/integration/final_test.usd --build 32
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

RL_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = RL_DIR.parents[2]
for _p in (RL_DIR / "deps", RL_DIR):
    if str(_p) in sys.path:
        sys.path.remove(str(_p))
    sys.path.insert(0, str(_p))

import numpy as np  # noqa: E402
import yaml  # noqa: E402

from hrl_harvest.berry_chain_params import (  # noqa: E402
    ChainParams,
    chain_direction,
    sample_chain_variants,
    stem_metrics,
    tilt_quat_wxyz,
)
from hrl_harvest.berry_stats import stem_stats, write_stats  # noqa: E402

ASSETS_DIR = RL_DIR / "assets"
STATS_PATH = RL_DIR / "configs" / "berry_stats.yaml"
CHAIN_ROOT = "/Chain"
STEM_COLOR = (0.25, 0.55, 0.20)
FRUIT_COLOR = (0.80, 0.08, 0.08)


# ----------------------------------------------------------------------------
# 측정: Truss_*/Fruit_* + Truss_*/Stalk (또는 Fruit_*/Stalk)
# ----------------------------------------------------------------------------
def _world_points(mesh_prim, xf_cache) -> np.ndarray:
    from pxr import UsdGeom

    pts = UsdGeom.Mesh(mesh_prim).GetPointsAttr().Get()
    if not pts:
        return np.zeros((0, 3))
    # TODO(verify-isaaclab): Gf.Matrix4d -> np.array 변환 (pxr 버퍼 프로토콜). 행벡터 규약: [p,1] @ M
    m = np.array(xf_cache.GetLocalToWorldTransform(mesh_prim), dtype=float)
    p = np.asarray(pts, dtype=float).reshape(-1, 3)
    return p @ m[:3, :3] + m[3, :3]


def measure_stem_stats(stage_path: Path) -> dict:
    """final_test.usd 의 딸기마다 줄기 길이·기울기 (stem_metrics 근사) -> {"length", "tilt_deg"} p5/p95."""
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.Open(str(stage_path))
    if stage is None:
        raise FileNotFoundError(f"USD 를 열 수 없습니다: {stage_path}")
    xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    lengths, tilts, n_fruit, n_skip = [], [], 0, 0
    # TODO(verify-isaaclab): 월드가 인스턴싱을 쓰면 인스턴스 프록시까지 순회해야 한다 (TraverseInstanceProxies).
    for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
        if not prim.GetName().startswith("Truss_"):
            continue
        truss_stalk = prim.GetChild("Stalk")
        truss_pts = (_world_points(truss_stalk, xf_cache)
                     if truss_stalk.IsValid() and truss_stalk.IsA(UsdGeom.Mesh) else None)
        for fruit in prim.GetChildren():
            if not fruit.GetName().startswith("Fruit_"):
                continue
            n_fruit += 1
            own = fruit.GetChild("Stalk")
            pts = (_world_points(own, xf_cache)
                   if own.IsValid() and own.IsA(UsdGeom.Mesh) else truss_pts)
            if pts is None or len(pts) == 0:
                n_skip += 1
                continue
            calyx = np.array(xf_cache.GetLocalToWorldTransform(fruit), dtype=float)[3, :3]  # 원점 = 꽃받침
            m = stem_metrics(calyx, pts)
            if m is None:
                n_skip += 1
                continue
            lengths.append(m[0])
            tilts.append(m[1])
    print(f"[berry_chain] 측정: 딸기 {n_fruit}개, 사용 {len(lengths)}개, 건너뜀 {n_skip}개")
    if len(lengths) < 2:
        raise RuntimeError(f"줄기 측정 표본이 부족합니다 ({len(lengths)}개): {stage_path}")
    return stem_stats(lengths, tilts)


# ----------------------------------------------------------------------------
# 생성
# ----------------------------------------------------------------------------
def _quatf(q_wxyz):
    from pxr import Gf

    return Gf.Quatf(float(q_wxyz[0]), float(q_wxyz[1]), float(q_wxyz[2]), float(q_wxyz[3]))


def _rigid_body(stage, path: str, pos, q, mass: float):
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

    xf = UsdGeom.Xform.Define(stage, path)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in pos]))
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(_quatf(q))
    prim = xf.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr().Set(float(mass))
    prb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
    prb.CreateLinearDampingAttr().Set(1.5)   # strawberry_rig 값
    prb.CreateAngularDampingAttr().Set(2.0)
    return prim


def _collider(prim, contact_offset: float = 0.001):
    from pxr import PhysxSchema, UsdPhysics

    UsdPhysics.CollisionAPI.Apply(prim)
    pc = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    pc.CreateContactOffsetAttr().Set(contact_offset)
    pc.CreateRestOffsetAttr().Set(0.0)


def _joint_frames(joint, body0: str, body1: str, pos0, pos1):
    from pxr import Gf, Sdf

    if body0:
        joint.CreateBody0Rel().SetTargets([Sdf.Path(body0)])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(body1)])
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in pos0]))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(*[float(v) for v in pos1]))
    joint.CreateLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    joint.CreateCollisionEnabledAttr().Set(False)


def write_chain_usd(p: ChainParams, out: Path, fruit_usd: Path | None = None) -> Path:
    """ChainParams 1개 -> USD 파일 1개."""
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        out.unlink()  # 생성물이라 다시 만든다
    stage = Usd.Stage.CreateNew(str(out))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)

    root = UsdGeom.Xform.Define(stage, CHAIN_ROOT).GetPrim()
    stage.SetDefaultPrim(root)
    for k, v in (("stem_length", p.stem_length), ("tilt_deg", p.tilt_deg),
                 ("tilt_azimuth_deg", p.tilt_azimuth_deg), ("stiffness", p.stiffness),
                 ("damping", p.damping), ("fruit_length", p.fruit_length),
                 ("fruit_radius", p.fruit_radius), ("fruit_mass", p.fruit_mass)):
        root.CreateAttribute(f"hrl:{k}", Sdf.ValueTypeNames.Double, custom=True).Set(float(v))

    q = tilt_quat_wxyz(p.tilt_deg, p.tilt_azimuth_deg)
    d = chain_direction(p.tilt_deg, p.tilt_azimuth_deg)
    L = p.link_length

    # 고정점 = 아티큘레이션 루트 링크. 월드 고정 조인트는 USD 에 쓰지 않는다: body0 없는 조인트의 localPos0 는
    # 월드 좌표라 환경마다 다른 위치에 스폰하면 원점으로 끌려간다. Isaac Lab 이 스폰할 때 fix_root_link=True 로 만든다.
    anchor = f"{CHAIN_ROOT}/anchor"
    anchor_prim = _rigid_body(stage, anchor, (0.0, 0.0, 0.0), q, mass=0.01)
    UsdGeom.Sphere.Define(stage, f"{anchor}/visual").CreateRadiusAttr().Set(0.003)
    UsdPhysics.ArticulationRootAPI.Apply(anchor_prim)
    art = PhysxSchema.PhysxArticulationAPI.Apply(anchor_prim)
    art.CreateSolverPositionIterationCountAttr().Set(32)
    art.CreateSolverVelocityIterationCountAttr().Set(4)
    art.CreateEnabledSelfCollisionsAttr().Set(False)

    prev, prev_pos = anchor, (0.0, 0.0, 0.0)
    for i in range(p.n_links):
        link = f"{CHAIN_ROOT}/link_{i}"
        _rigid_body(stage, link, d * (L * (i + 0.5)), q, mass=p.link_mass)
        cap = UsdGeom.Capsule.Define(stage, f"{link}/geom")
        cap.CreateAxisAttr().Set("Z")
        cap.CreateRadiusAttr().Set(float(p.link_radius))
        cap.CreateHeightAttr().Set(float(max(L - 2.0 * p.link_radius, 1e-4)))
        cap.CreateDisplayColorAttr().Set([Gf.Vec3f(*STEM_COLOR)])
        _collider(cap.GetPrim())

        j = UsdPhysics.RevoluteJoint.Define(stage, f"{CHAIN_ROOT}/joint_{i}")
        j.CreateAxisAttr().Set("X" if i % 2 == 0 else "Y")
        j.CreateLowerLimitAttr().Set(-float(p.joint_limit_deg))
        j.CreateUpperLimitAttr().Set(float(p.joint_limit_deg))
        _joint_frames(j, prev, link, prev_pos, (0.0, 0.0, 0.5 * L))
        drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
        drv.CreateTypeAttr().Set("force")
        drv.CreateTargetPositionAttr().Set(0.0)
        drv.CreateTargetVelocityAttr().Set(0.0)
        drv.CreateStiffnessAttr().Set(float(p.stiffness))
        drv.CreateDampingAttr().Set(float(p.damping))
        drv.CreateMaxForceAttr().Set(2.0)  # strawberry_rig 값
        prev, prev_pos = link, (0.0, 0.0, -0.5 * L)

    # 과실: real_berry_c70/c80/c90.usd (없으면 real_berry_fruit.usd) 우선 사용, 없으면 타원체 구 폴백
    fruit = f"{CHAIN_ROOT}/fruit"
    half = 0.5 * p.fruit_length
    _rigid_body(stage, fruit, d * (p.stem_length + half), q, mass=p.fruit_mass)
    real_fruit_usd = fruit_usd if fruit_usd is not None else (out.parent / "real_berry_fruit.usd")
    if real_fruit_usd.exists():
        vis = UsdGeom.Xform.Define(stage, f"{fruit}/visual")
        vis.GetPrim().GetReferences().AddReference(str(real_fruit_usd))
        vis.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.0))
    else:
        vis = UsdGeom.Sphere.Define(stage, f"{fruit}/visual")
        vis.CreateRadiusAttr().Set(1.0)
        vis.AddScaleOp().Set(Gf.Vec3f(float(p.fruit_radius), float(p.fruit_radius), float(half)))
        vis.CreateDisplayColorAttr().Set([Gf.Vec3f(*FRUIT_COLOR)])
    col = UsdGeom.Capsule.Define(stage, f"{fruit}/collision")
    col.CreateAxisAttr().Set("Z")
    col.CreateRadiusAttr().Set(float(p.fruit_radius))
    col.CreateHeightAttr().Set(float(max(p.fruit_length - 2.0 * p.fruit_radius, 1e-4)))
    UsdGeom.Imageable(col.GetPrim()).CreatePurposeAttr(UsdGeom.Tokens.guide)
    _collider(col.GetPrim(), contact_offset=0.002)
    _joint_frames(UsdPhysics.FixedJoint.Define(stage, f"{CHAIN_ROOT}/fruit_joint"),
                  prev, fruit, prev_pos, (0.0, 0.0, half))

    stage.GetRootLayer().Save()
    return out


def build_berry_chain_usd(out_dir: Path, n_variants: int, stats: dict, seed: int) -> list[Path]:
    out_dir = Path(out_dir)
    fruit_variants = [
        out_dir / name
        for name in ("real_berry_c70.usd", "real_berry_c80.usd", "real_berry_c90.usd")
        if (out_dir / name).exists()
    ]
    if not fruit_variants and (out_dir / "real_berry_fruit.usd").exists():
        fruit_variants = [out_dir / "real_berry_fruit.usd"]
    params = sample_chain_variants(stats, n_variants, seed)
    return [
        write_chain_usd(
            p,
            out_dir / f"berry_chain_{i:03d}.usd",
            fruit_usd=(fruit_variants[i % len(fruit_variants)] if fruit_variants else None),
        )
        for i, p in enumerate(params)
    ]


# ----------------------------------------------------------------------------
# CLI
# ----------------------------------------------------------------------------
def _resolve(path: str) -> Path:
    p = Path(path).expanduser()
    if not p.is_absolute() and not p.exists() and (REPO_DIR / p).exists():
        p = REPO_DIR / p  # 저장소 루트 기준 상대경로 허용 (world/integration/final_test.usd)
    return p.resolve()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--measure", type=str, default=None, help="줄기 측정할 USD (final_test.usd)")
    ap.add_argument("--build", type=int, default=0, help="생성할 체인 변형 수")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--stats", type=str, default=str(STATS_PATH))
    ap.add_argument("--out", type=str, default=str(ASSETS_DIR))
    args = ap.parse_args(argv)
    if not args.measure and args.build <= 0:
        ap.error("--measure 또는 --build 중 하나 이상 필요")

    from isaacsim import SimulationApp  # pxr 는 앱을 켠 뒤에만 import 가능

    app = SimulationApp({"headless": True})
    try:
        stats_path = Path(args.stats)
        if args.measure:
            stage_path = _resolve(args.measure)
            stem = measure_stem_stats(stage_path)
            write_stats(stem, stats_path, section="stem")
            print(f"[berry_chain] stem = {stem} -> {stats_path}")
        if args.build > 0:
            stats = yaml.safe_load(stats_path.read_text()) or {}
            paths = build_berry_chain_usd(Path(args.out), args.build, stats, args.seed)
            print(f"[berry_chain] 체인 {len(paths)}개 생성: {paths[0].name} ~ {paths[-1].name} ({args.out})")
    finally:
        app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
