"""Isaac 물리로 딸기를 하나씩 놓아 상자를 채우는 시험. zone_selector 가 고른 구역에 떨어뜨리고 가득 참까지 기록한다.

    ~/isaacsim/python.sh isaac/fill_sim.py --mode measured --seed 0 --max-berries 180 --stop-at-full
    ~/isaacsim/python.sh isaac/fill_sim.py --mode measured --stop-at-full --gui      # 창으로 보기 (느림)

결과: 터미널의 [fill] 줄과 --out JSONL (기본 isaac/out/fill/fill_<mode>_s<seed>.jsonl).

    --mode true      : 구역 선택에 위에서 내려다본 실제 높이를 넣는다 (측정 오차 없음)
    --mode measured  : 카메라 자세에서 본 합성 깊이 → height_map 으로 잰 높이를 넣는다
두 경우 모두 매 단계 실제 값과 측정 값을 함께 기록한다.
⚠ 가정값: 놓는 자세(딸기 축 수직 ±15°, 가장 낮은 점 = 구역 최고 높이 + 10 mm), 위치 오차 σ 3 mm, 밀도 950 kg/m³,
          마찰은 PhysX 기본값. 가득 참 이후에도 --max-berries 까지 채움 비율이 가장 낮은 구역에 계속 놓는다 (비교용).
"""
import argparse, json, os, sys, time
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--mode", choices=("true", "measured"), required=True)
ap.add_argument("--seed", type=int, default=0)
ap.add_argument("--max-berries", type=int, default=150)
ap.add_argument("--eye", type=float, nargs=3, default=(-0.30, 0.0, 0.50))
ap.add_argument("--out", default=None, help="기본 isaac/out/fill/fill_<mode>_s<seed>.jsonl")
ap.add_argument("--gui", action="store_true")
ap.add_argument("--zone-full-height", type=float, default=None)
ap.add_argument("--fill-ref-height", type=float, default=None)
ap.add_argument("--stop-at-full", action="store_true")
args = ap.parse_args()
if args.out is None:
    args.out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out", "fill", f"fill_{args.mode}_s{args.seed}.jsonl")
os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)

from isaacsim import SimulationApp
app = SimulationApp({"headless": not args.gui})

HERE = os.path.dirname(os.path.abspath(__file__))
P = os.path.dirname(HERE)
sys.path[:0] = [P, P + "/test"]
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.prims import RigidPrim
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics
from strawberry_crate.crate_setup import load_crate_setup
from strawberry_crate.core.camera_model import CameraModel, look_at
from strawberry_crate.core.depth_filter import spatial_median3
from strawberry_crate.core.euler import isaac_pose_to_matrix, matrix_to_isaac_orientation
from strawberry_crate.core.floor_plane import fit_floor_plane
from strawberry_crate.core.height_map import HeightMapper
from strawberry_crate.core.zone_selector import FULL, SELECTED, ZoneSelector, params_from_config
from synthetic_scene import CrateScene, _render_full

def log(*a):
    print("[fill]", *a, flush=True)

BOX = os.path.abspath(os.path.join(P, "..", "..", "..", "..", "world", "box"))  # 팀 상자·딸기 USD
FLOOR_T = 0.003
HZ = 120.0
S = load_crate_setup(P + "/config", "robot_a")
GRID, CRATE = S.grid, S.crate
MAPPER = HeightMapper(GRID)
rb = S.selector_cfg["robots"]["robot_a"]
import dataclasses
_sp = params_from_config(S.selector_cfg)
if args.zone_full_height is not None:
    _sp = dataclasses.replace(_sp, zone_full_height=args.zone_full_height)
if args.fill_ref_height is not None:
    _sp = dataclasses.replace(_sp, fill_ref_height=args.fill_ref_height)
SEL = ZoneSelector.for_robot(GRID, rb["camera_side"], rb["arm_side"], _sp,
                             bool(S.selector_cfg.get("far_column_first", False)))
CAM = CameraModel(S.camera().intrinsics, look_at(tuple(args.eye), (0, 0, 0)))
SCENE = CrateScene(CRATE.inner_x, CRATE.inner_y, CRATE.depth, wall_t=0.0185, base_z=-FLOOR_T)
BOX_DEPTH, _, _ = _render_full(CAM, SCENE, ())
_pts0 = CAM.backproject(spatial_median3(BOX_DEPTH))
PLANE = fit_floor_plane(_pts0, CRATE)
BIAS = MAPPER.zone_bias(_pts0, PLANE, CAM.position, np.zeros(BOX_DEPTH.shape, bool))
rng = np.random.default_rng(args.seed)

# ---- 장면 ------------------------------------------------------------------
world = World(stage_units_in_meters=1.0, physics_dt=1.0 / HZ, rendering_dt=1.0 / 30.0)
stage = omni.usd.get_context().get_stage()
UsdGeom.Xform.Define(stage, "/World")
box = UsdGeom.Xform.Define(stage, "/World/Box")
box.GetPrim().GetReferences().AddReference(f"{BOX}/harvest_box_empty.usd")
g = UsdGeom.Cube.Define(stage, "/World/Ground")
g.CreateSizeAttr(1.0)
gx = UsdGeom.Xformable(g)
gx.AddTranslateOp().Set(Gf.Vec3d(3.0, 0.0, -0.05)); gx.AddScaleOp().Set(Gf.Vec3f(12.0, 6.0, 0.1))
UsdPhysics.CollisionAPI.Apply(g.GetPrim())
UsdLux.DomeLight.Define(stage, "/World/Dome").CreateIntensityAttr(800.0)

names = [b["lowpoly"] for b in json.load(open(f"{BOX}/box.json"))["berries"]]
UsdGeom.Xform.Define(stage, "/World/berries")
N = args.max_berries

def sample_tris(tris, spacing=0.0004):
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    n = np.maximum(1, np.ceil(area / spacing ** 2).astype(int))
    idx = np.repeat(np.arange(len(tris)), n)
    u, v = rng.random(len(idx)), rng.random(len(idx))
    f = u + v > 1; u[f], v[f] = 1 - u[f], 1 - v[f]
    return np.vstack([a[idx] + u[:, None] * (b[idx] - a[idx]) + v[:, None] * (c[idx] - a[idx]), tris.reshape(-1, 3)])

shape_cache = {}
berries = []
paths = []
for i in range(N):
    nm = names[int(rng.integers(len(names)))]
    path = f"/World/berries/b_{i:03d}"
    x = UsdGeom.Xform.Define(stage, path)
    x.GetPrim().GetReferences().AddReference(f"{BOX}/{nm}")
    body = stage.GetPrimAtPath(path + "/Body")
    if nm not in shape_cache:
        m = UsdGeom.Mesh(body)
        pts = np.array(m.GetPointsAttr().Get(), float)
        cnt = np.array(m.GetFaceVertexCountsAttr().Get()); idx = np.array(m.GetFaceVertexIndicesAttr().Get())
        assert (cnt == 3).all(), "삼각형 메시가 아님"
        tris = pts[idx].reshape(-1, 3, 3)
        vol = abs(np.einsum("ij,ij->i", tris[:, 0], np.cross(tris[:, 1], tris[:, 2])).sum()) / 6.0
        shape_cache[nm] = (pts, sample_tris(tris), vol)
    pts, dense, vol = shape_cache[nm]
    UsdPhysics.CollisionAPI.Apply(body)
    UsdPhysics.MeshCollisionAPI.Apply(body).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
    body.AddAppliedSchema("PhysxCollisionAPI")
    body.CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float).Set(0.0005)
    body.CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float).Set(0.0)
    bp = x.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(bp)
    UsdPhysics.MassAPI.Apply(bp).CreateMassAttr(float(vol * 950.0))
    bp.AddAppliedSchema("PhysxRigidBodyAPI")
    bp.CreateAttribute("physxRigidBody:linearDamping", Sdf.ValueTypeNames.Float).Set(0.3)
    bp.CreateAttribute("physxRigidBody:angularDamping", Sdf.ValueTypeNames.Float).Set(2.0)
    bp.CreateAttribute("physxRigidBody:solverPositionIterationCount", Sdf.ValueTypeNames.Int).Set(16)
    x.AddTranslateOp().Set(Gf.Vec3d(2.0 + 0.07 * (i % 30), -0.5 + 0.07 * (i // 30), 0.001))  # 주차 (상자 밖)
    berries.append({"pts": pts, "dense": dense, "mass": vol * 950.0, "name": nm})
    paths.append(path)
log(f"딸기 풀 {N}개, 평균 질량 {np.mean([b['mass'] for b in berries])*1e3:.1f} g, 종류 {len(shape_cache)}")

world.reset()
view = RigidPrim(paths, name="fill_berries")
view.initialize()
for _ in range(60):
    world.step(render=args.gui)

placed = []  # 놓은 딸기 번호

def poses(idx):
    pos, ori = view.get_world_poses(indices=np.array(idx))
    return [isaac_pose_to_matrix(p, o) for p, o in zip(np.asarray(pos), np.asarray(ori))]

def cloud():
    """놓은 딸기의 표면 점 (crate_seat: 안쪽 바닥 z = 0), 상자 안에 있는 딸기 수, 밖으로 나간 수."""
    if not placed:
        return np.zeros((0, 3)), 0, 0
    out, n_in, n_out = [], 0, 0
    for i, t in zip(placed, poses(placed)):
        c = t[:3, 3]
        inside = abs(c[0]) < 0.250 and abs(c[1]) < 0.155 and c[2] > 0.0
        n_in += inside; n_out += not inside
        if inside:
            p = berries[i]["dense"] @ t[:3, :3].T + t[:3, 3]
            p[:, 2] -= FLOOR_T
            out.append(p)
    return (np.vstack(out) if out else np.zeros((0, 3))), n_in, n_out

def truth(pts):
    b = MAPPER.params.bin_size
    g = np.zeros(MAPPER.ny * MAPPER.nx)
    if len(pts):
        ix = np.floor((pts[:, 0] - MAPPER.origin[0]) / b).astype(int); iy = np.floor((pts[:, 1] - MAPPER.origin[1]) / b).astype(int)
        ok = (ix >= 0) & (ix < MAPPER.nx) & (iy >= 0) & (iy < MAPPER.ny)
        np.maximum.at(g, iy[ok] * MAPPER.nx + ix[ok], pts[ok, 2])
    g = g.reshape(MAPPER.ny, MAPPER.nx)
    zmax = np.array([g[m].max() for m in MAPPER.cell_masks])
    zmean = np.array([np.where(g[m] >= MAPPER.params.min_fill_height, g[m], 0).mean() for m in MAPPER.cell_masks])
    return zmax, zmean

def measure(pts):
    depth = BOX_DEPTH.copy(); mask = np.zeros(depth.shape, bool)
    if len(pts):
        u, v, z = CAM.project(pts)
        ui, vi = np.round(u).astype(int), np.round(v).astype(int)
        W, H = CAM.intrinsics.width, CAM.intrinsics.height
        ok = (z > 0) & (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
        d = np.full(H * W, np.inf)
        np.minimum.at(d, vi[ok] * W + ui[ok], z[ok])
        d = d.reshape(H, W)
        mask = d < np.where(np.isnan(depth), np.inf, depth)
        depth = np.where(mask, d, depth)
    hm = MAPPER.compute(CAM.backproject(spatial_median3(depth)), PLANE, CAM.position, mask, BIAS)
    return hm.zone_height, hm.zone_mean_height

def settle(max_s=4.0, min_s=0.5):
    """놓은 딸기 전부가 0.1 s 동안 위치 0.1 mm·자세 0.002(쿼터니언 성분) 미만으로 움직이면 정지로 본다. 걸린 시간 [s]."""
    prev, k, win = None, 0, int(0.1 * HZ)
    while k < max_s * HZ:
        for _ in range(win):
            world.step(render=args.gui)
        k += win
        pos, ori = view.get_world_poses(indices=np.array(placed))
        cur = (np.asarray(pos), np.asarray(ori))
        if prev is not None and k >= min_s * HZ and np.abs(cur[0] - prev[0]).max() < 0.0001 \
                and np.minimum(np.abs(cur[1] - prev[1]), np.abs(cur[1] + prev[1])).max() < 0.002:
            break
        prev = cur
    return k / HZ

def drop(i, zid, z_ref):
    cx, cy = GRID.zones[zid].center
    xy = np.array([cx, cy]) + np.clip(rng.normal(0, 0.003, 2), -0.008, 0.008)
    tilt, az, spin = np.radians(rng.uniform(0, 15)), rng.uniform(0, 2 * np.pi), rng.uniform(0, 2 * np.pi)
    def rz(a): return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    ry = np.array([[np.cos(tilt), 0, np.sin(tilt)], [0, 1, 0], [-np.sin(tilt), 0, np.cos(tilt)]])
    r = rz(az) @ ry @ rz(spin)
    r = r @ np.diag([1.0, -1.0, -1.0])  # 줄기를 잡고 매달린 자세: 꼭지(메시 z 낮은 끝)가 위, 뾰족한 끝이 아래
    p = berries[i]["pts"] @ r.T
    c = p.mean(0)
    t = np.eye(4); t[:3, :3] = r
    t[:3, 3] = [xy[0] - c[0], xy[1] - c[1], FLOOR_T + max(z_ref, 0.0) + 0.010 - p[:, 2].min()]
    view.set_world_poses(positions=np.array([t[:3, 3]]), orientations=np.array([matrix_to_isaac_orientation(t)]), indices=np.array([i]))
    view.set_velocities(np.zeros((1, 6)), indices=np.array([i]))

full_at = None
t0 = time.time()
with open(args.out, "w") as fo:
    for n in range(N + 1):
        pts, n_in, n_out = cloud()
        tmax, tmean = truth(pts)
        mmax, mmean = measure(pts)
        hin, min_ = (tmax, tmean) if args.mode == "true" else (mmax, mmean)
        res = SEL.select(hin, min_)
        if res.status == FULL and full_at is None:
            full_at = n
            log(f"== 가득 참: {n}개 놓은 뒤 (상자 안 {n_in}, 밖 {n_out}), 이유 {sorted(set(res.reasons.values()))}")
        rec = {"n": n, "in": int(n_in), "out": int(n_out), "status": res.status, "zone": res.zone_id,
               "reasons": {str(k): v for k, v in res.reasons.items()},
               "tmax": tmax.round(5).tolist(), "tmean": tmean.round(5).tolist(),
               "mmax": np.asarray(mmax).round(5).tolist(), "mmean": np.asarray(mmean).round(5).tolist(),
               "fill_true": SEL.crate_fill(tmean), "fill_meas": SEL.crate_fill(mmean), "full_at": full_at}
        if n == N or (args.stop_at_full and res.status == FULL):
            fo.write(json.dumps(rec) + "\n"); break
        if res.status == SELECTED:
            zid, zref = res.zone_id, res.place_point[2]
        else:  # 가득 참·판정 불가 이후: 평균이 가장 낮은(아는) 구역에 계속 놓는다 (비교용)
            m = np.where(np.isnan(min_), np.inf, min_)
            zid = int(np.argmin(m)); zref = float(np.nan_to_num(hin[zid], nan=SEL.params.blind_zone_height))
        rec["placed_zone"] = zid
        drop(n, zid, zref)
        placed.append(n)
        rec["settle_s"] = settle()
        fo.write(json.dumps(rec) + "\n"); fo.flush()
        if n % 10 == 0:
            log(f"n={n:3d} {res.status:9s} 구역 {zid:2d} | 실제 평균 {tmean.mean()*1e3:5.1f} 최고 {tmax.max()*1e3:5.1f} | "
                f"측정 평균 {np.nanmean(mmean)*1e3:5.1f} 최고 {np.nanmax(mmax)*1e3:5.1f} | 밖 {n_out} | {time.time()-t0:.0f}s")
log(f"끝: 가득 참 시점 {full_at}, 총 {time.time()-t0:.0f} s")
app.close()
