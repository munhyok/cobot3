"""Isaac Sim 상자 측정 장면 (설계 6.3 DV3, 7.3): MiR250 A·B + 상판 + 상자 + 마스트 + 상자 카메라 + 딸기.

    ~/isaacsim/python.sh isaac/crate_scene.py                              # GUI로 장면 열기
    ~/isaacsim/python.sh isaac/crate_scene.py --check --headless           # 완료 기준 자동 확인 (PASS/FAIL, n/m)
    ~/isaacsim/python.sh isaac/crate_scene.py --check --headless --berries 2,12,7,7
    ~/isaacsim/python.sh isaac/crate_scene.py --prefill floor100 --settle-sec 5 --view-robot robot_a   # 미리 채운 상자
    ~/isaacsim/python.sh isaac/crate_scene.py --cam-yaml /tmp/cam_0p7.yaml --check --headless   # 마스트 0.7 m
    isaac/run_crate_scene.sh --ros [--headless]                              # ROS 2 발행 (I2, 환경 변수는 래퍼가 맞춤)

구성 (r = robot_a, robot_b)
    /World/<r>                        로봇 위치 (base_link 원점 = 구동 바퀴 축 아래 바닥)
      /MiR250                         팀 URDF로 만든 USD articulation (--mir box면 800×580×300 키네마틱 상자)
        /base_link/crate_module       상단 컨베이어 모듈 (collider)
        /base_link/crate_seat         원점 = 상자 안쪽 바닥면 중심, X = MiR 길이 방향, Z = 위
          /crate/{floor,wall_*}       파랑 collider, 벽 안쪽 면 = ±inner/2
          /mast/{pole,bracket,camera_body}
          /crate_cam                  USD Camera (crate_cam.yaml 장착값, 수평 69.4°, 848×480)
    /World/berries/berry_<n>/{body,calyx,collision}   강체, semantic: strawberry / calyx

상자·마스트·카메라는 MiR base_link 강체의 자식이다 (= 상자 잠금 상태, MiR와 함께 움직임).
카메라 장착값은 crate_cam.yaml이 유일한 기준이다 (측정 노드가 이 YAML로 역투영).
--ros: 카메라 영상·camera_info·정답 pose·/clock·임시 상태 토픽을 발행한다 (crate_ros_bridge.py, 설계 4.3).
렌더는 1/15 s(15 Hz), 물리는 1/60 s. 수확 로봇은 I4 전까지 없으므로 --harvest-pose 자리의 표시용 Xform 자세를 낸다 ⚠
--ros --berry-pool N: 딸기 N개를 상자 밖 주차 구역에 만들어 두고, /sim/crate_test/cmd 명령으로 상자에 놓거나 치운다
(crate_test_control.py, I3). --berries로 처음 넣는 딸기도 이 풀에서 쓴다.

Isaac에서 print는 flush=True로 한다 (SimulationApp.close()가 버퍼를 비우지 않고 종료함).
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PKG_DIR = HERE.parent
# 저장소 루트 = world/house 와 machine 이 함께 있는 폴더 (폴더 깊이에 의존하지 않음)
REPO_DIR = next((p for p in HERE.parents if (p / "world" / "house").is_dir() and (p / "machine").is_dir()), PKG_DIR.parent)
SIM_DIRS = (REPO_DIR / "world" / "house", REPO_DIR / "machine" / "mir250")  # 팀원 모듈 (import만, 수정하지 않음)
for p in (HERE, PKG_DIR, *SIM_DIRS):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import crate_scene_layout as L  # noqa: E402


PHYSICS_HZ = 60.0
RENDER_HZ = 15.0  # 카메라 발행 주기 = 렌더 주기 (D435 15 fps 가정)


def log(*a) -> None:
    print(*a, flush=True)


# ---------------------------------------------------------------------------
# 인자
# ---------------------------------------------------------------------------
def _pose3(s: str) -> tuple[float, float, float]:
    v = [float(t) for t in s.split(",")]
    if len(v) != 3:
        raise argparse.ArgumentTypeError("x,y,yaw_deg 세 값")
    return (v[0], v[1], v[2])


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robots", default="robot_a,robot_b", help="만들 로봇 (쉼표)")
    ap.add_argument("--robot-a-pose", type=_pose3, default=(1.0, 0.0, 0.0), help="x,y,yaw_deg (base_link)")
    ap.add_argument("--robot-b-pose", type=_pose3, default=(-1.0, 0.0, 0.0), help="x,y,yaw_deg (base_link)")
    ap.add_argument("--mir", choices=("urdf", "box"), default="urdf", help="urdf: 팀 MiR250 USD, box: 대체 상자")
    ap.add_argument("--module-h", type=float, default=L.MODULE_H, help="컨베이어 상판 모듈 높이 [m] (미정, 설계 7.2)")
    ap.add_argument("--crate-offset-x", type=float, default=0.0, help="상자 중심의 차체 중심 대비 X [m]")
    ap.add_argument("--floor-thickness", type=float, default=0.010, help="상자 바닥 판 두께 [m]")
    ap.add_argument("--crate-outer", type=float, nargs=2, default=(0.600, 0.400), metavar=("X", "Y"))
    ap.add_argument("--mast-height", type=float, default=None, help="카메라 높이 (crate_seat z). 기본 = YAML 값")
    ap.add_argument("--mast-side", type=int, choices=(-1, 1), default=None, help="+1 = +Y, −1 = −Y. 기본 = YAML 값")
    ap.add_argument("--cam-yaml", default=str(L.CONFIG_DIR / "crate_cam.yaml"))
    ap.add_argument("--allow-yaml-mismatch", action="store_true",
                    help="--mast-height/--mast-side가 YAML과 달라도 장면을 만든다 (충돌 검사용, 측정 노드와 불일치)")
    ap.add_argument("--berries", default="", help="딸기를 떨어뜨릴 구역 번호 (예: 2,12,7,7 — 같은 번호 반복 = 쌓기)")
    ap.add_argument("--prefill", default="", choices=("",) + tuple(L.PREFILL_PRESETS),
                    help="미리 채운 상자 샘플: floor70(바닥 70 %%), floor100(한 층), layer1_half2(한 층 + 2층 절반), "
                         "slope(−X 쪽 2층, +X 쪽 바닥). --seed로 배치가 정해진다. --berry-pool은 여기에 더해 만든다")
    ap.add_argument("--berry-robot", default="robot_a", help="딸기를 넣을 로봇 (--berries, --prefill)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--settle-sec", type=float, default=3.0, help="물리 안정 시간 [s]")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--check", action="store_true", help="완료 기준 자동 확인 후 종료")
    ap.add_argument("--out-dir", default=str(HERE / "out" / "check"))
    ap.add_argument("--ros", action="store_true", help="ROS 2 발행 (I2). run_crate_scene.sh로 띄울 것")
    ap.add_argument("--harvest-pose", type=_pose3, default=(0.0, 0.0, 0.0),
                    help="수확 로봇 임시 자세 x,y,yaw_deg (I4 전까지 표시용 Xform) ⚠")
    ap.add_argument("--motion-locked", choices=("true", "false"), default="true", help="/<r>/motion_locked 값")
    ap.add_argument("--no-realtime", action="store_true", help="--ros 실행 중 벽시계에 맞춰 기다리지 않음")
    ap.add_argument("--duration", type=float, default=0.0, help="--ros 실행 시간 [시뮬레이션 s], 0 = 창을 닫을 때까지")
    ap.add_argument("--view-robot", default="", help="창 모드에서 시점을 이 로봇의 상자 위로 옮긴다 (예: robot_a)")
    ap.add_argument("--berry-pool", type=int, default=0,
                    help="--ros에서 명령으로 놓을 딸기 수 (주차 구역에 미리 만듦, I3)")
    ap.add_argument("--hold-sec", type=float, default=0.6,
                    help="명령 처리 뒤 결과를 내기 전에 더 렌더할 시간 [s] (측정 노드 max_frame_age보다 길게)")
    return ap.parse_args(argv)


def effective_cam_cfg(args) -> tuple[dict, list[str]]:
    """장면에 실제로 쓸 카메라 설정과 경고. YAML과 인자가 다르면 거부(또는 --allow-yaml-mismatch로 덮어씀)."""
    cam_cfg = L.read_yaml(args.cam_yaml)
    warnings = []
    for r in args.robot_list:
        try:
            L.check_mount_args(cam_cfg, r, args.mast_height, args.mast_side)
        except L.LayoutError as e:
            if not args.allow_yaml_mismatch:
                raise
            warnings.append(f"⚠ {r}: {e} — 장면은 인자 값으로 만듦 (측정 노드 YAML과 다름)")
            m = L.mount_cfg(cam_cfg, r)
            if m.get("mode", "look_at") != "look_at":
                raise L.LayoutError(f"{r}: --allow-yaml-mismatch는 look_at 장착만 지원") from e
            eye = list(map(float, m["eye_m"]))
            if args.mast_height is not None:
                eye[2] = args.mast_height
            if args.mast_side is not None:
                eye[1] = abs(eye[1]) * args.mast_side
            cam_cfg = copy.deepcopy(cam_cfg)
            cam_cfg["robots"][r]["mount"]["eye_m"] = eye
    return cam_cfg, warnings


# ---------------------------------------------------------------------------
# 수학
# ---------------------------------------------------------------------------
def rot_z(deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def pose_matrix(r: np.ndarray, t) -> np.ndarray:
    m = np.eye(4)
    m[:3, :3] = r
    m[:3, 3] = np.asarray(t, dtype=float)
    return m


def parking_xy(n: int) -> tuple[float, float]:
    """딸기 풀 주차 자리 (world xy): 로봇 사이 앞쪽 바닥, 상자 카메라 시야 밖."""
    return (-0.45 + 0.1 * (n % 10), 3.0 + 0.1 * (n // 10))


def rot_angle_deg(r: np.ndarray) -> float:
    return math.degrees(math.acos(float(np.clip((np.trace(r) - 1) / 2, -1.0, 1.0))))


# ---------------------------------------------------------------------------
# 메인 (Isaac)
# ---------------------------------------------------------------------------
def main(argv=None) -> int:
    args = parse_args(argv)
    args.robot_list = [r.strip() for r in args.robots.split(",") if r.strip()]
    try:
        cam_cfg, warnings = effective_cam_cfg(args)
    except L.LayoutError as e:
        log(f"장면 거부: {e}")
        return 2
    for w in warnings:
        log(w)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": args.headless})
    if args.ros:
        from isaacsim.core.utils.extensions import enable_extension

        if not enable_extension("isaacsim.ros2.bridge"):
            log("FAIL isaacsim.ros2.bridge 확장을 켜지 못함")
            app.close()
            return 2
        app.update()
    try:
        return _run(app, args, cam_cfg)
    finally:
        app.close()


def _run(app, args, cam_cfg) -> int:  # noqa: C901 (장면 구성 + 확인을 한 곳에)
    import omni.replicator.core as rep
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import XFormPrim
    from isaacsim.core.utils.semantics import add_labels
    from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

    from strawberry_crate.core.camera_model import CameraModel
    from strawberry_crate.core.euler import isaac_pose_to_matrix, matrix_to_isaac_orientation
    from strawberry_crate.core.floor_plane import check_empty_crate
    from strawberry_crate.core.types import CrateGeometry
    from strawberry_crate.core.zone_grid import load_zone_grid

    crate_cfg = L.read_yaml(L.CONFIG_DIR / "crate_type.yaml")
    inner = L.crate_inner_from_config(crate_cfg)
    grid = load_zone_grid(L.CONFIG_DIR / f"zones_{crate_cfg['crate_type']}.yaml")
    lens, intr = L.intrinsics_from_cam_cfg(cam_cfg)

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / PHYSICS_HZ, rendering_dt=1.0 / RENDER_HZ)
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    world.scene.add_default_ground_plane()

    # ---- USD 도우미 --------------------------------------------------------
    def gf_matrix(m: np.ndarray) -> Gf.Matrix4d:
        return Gf.Matrix4d(*np.asarray(m, dtype=float).T.flatten().tolist())  # USD는 행벡터 규칙

    def np_matrix(g) -> np.ndarray:
        return np.array(g, dtype=float).T

    def set_matrix(prim, m: np.ndarray) -> None:
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(gf_matrix(m))

    mats: dict[str, UsdShade.Material] = {}

    def material(name: str, color, roughness=0.6, display_color=False) -> UsdShade.Material:
        if name in mats:
            return mats[name]
        path = f"/World/Looks/{name}"
        mat = UsdShade.Material.Define(stage, path)
        sh = UsdShade.Shader.Define(stage, f"{path}/Surface")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
        if display_color:
            rd = UsdShade.Shader.Define(stage, f"{path}/DisplayColor")
            rd.CreateIdAttr("UsdPrimvarReader_float3")
            rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("displayColor")
            rd.CreateInput("fallback", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(*color))
            out = rd.CreateOutput("result", Sdf.ValueTypeNames.Float3)
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(out)
        else:
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        mat.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput("surface", Sdf.ValueTypeNames.Token))
        mats[name] = mat
        return mat

    def cube(path: str, box: L.Box, mat, mass: float | None = None, collider: bool = True):
        c = UsdGeom.Cube.Define(stage, path)
        c.CreateSizeAttr(1.0)
        r = np.eye(3) if box.rotation is None else np.asarray(box.rotation)
        xf = UsdGeom.Xformable(c.GetPrim())
        xf.AddTransformOp().Set(gf_matrix(pose_matrix(r, box.center)))
        xf.AddScaleOp().Set(Gf.Vec3f(*map(float, box.size)))
        c.CreateDisplayColorAttr([Gf.Vec3f(0.5, 0.5, 0.5)])
        UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(mat)
        if collider:
            UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        if mass is not None:
            UsdPhysics.MassAPI.Apply(c.GetPrim()).CreateMassAttr(float(mass))
        return c

    def mesh(path: str, md, mat, z_offset: float = 0.0, double_sided=False):
        m = UsdGeom.Mesh.Define(stage, path)
        pts = np.asarray(md.points, np.float32).copy()
        pts[:, 2] += z_offset
        m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts))
        m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.asarray(md.face_vertex_counts, np.int32)))
        m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.asarray(md.face_vertex_indices, np.int32)))
        m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        m.CreateDoubleSidedAttr(double_sided)
        if md.normals is not None:
            m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.asarray(md.normals, np.float32)))
            m.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        if md.colors is not None:
            m.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex).Set(Vt.Vec3fArray.FromNumpy(np.asarray(md.colors, np.float32)))
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        m.CreateExtentAttr([Gf.Vec3f(*map(float, lo)), Gf.Vec3f(*map(float, hi))])
        UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
        return m, pts

    blue = material("crate_blue", (0.10, 0.28, 0.80))  # 빨강·초록과 대비, 검정 금지 (설계 8.5 ①)
    grey = material("module_grey", (0.45, 0.47, 0.50))
    dark = material("mast_dark", (0.12, 0.12, 0.13))
    mir_mat = material("mir_box", (0.22, 0.24, 0.27))

    # ---- 조명 -------------------------------------------------------------
    UsdGeom.Xform.Define(stage, "/World/Lights")
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
    dome.CreateIntensityAttr(250.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(900.0)
    sun.CreateAngleAttr(1.0)
    UsdGeom.Xformable(sun.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(35.0, 15.0, 0.0))

    # ---- MiR USD ----------------------------------------------------------
    mir_usd = None
    if args.mir == "urdf":
        import mir250_asset  # 팀원 모듈

        mir_usd = mir250_asset.ensure_usd(HERE / "out" / "mir250.usd")
        log(f"MiR250 USD: {mir_usd}")

    poses = {"robot_a": args.robot_a_pose, "robot_b": args.robot_b_pose}
    robots: dict[str, dict] = {}
    for r in args.robot_list:
        x, y, yaw = poses.get(r, (0.0, 0.0, 0.0))
        p = L.SceneParams(robot=r, inner=inner, outer_xy=tuple(args.crate_outer),
                          floor_thickness=args.floor_thickness, module_h=args.module_h,
                          crate_offset_x=args.crate_offset_x, cam_cfg=cam_cfg)
        root = f"/World/{r}"
        rx = UsdGeom.Xform.Define(stage, root)
        UsdGeom.Xformable(rx.GetPrim()).AddTransformOp().Set(gf_matrix(pose_matrix(rot_z(yaw), (x, y, 0.0))))
        mir_path = f"{root}/MiR250"
        if mir_usd is not None:
            mx = UsdGeom.Xform.Define(stage, mir_path)
            mx.GetPrim().GetReferences().AddReference(str(mir_usd))
            mx.ClearXformOpOrder()
            stage.Load(mx.GetPath())
            base = f"{mir_path}/base_link"
            if not stage.GetPrimAtPath(base).IsValid():
                log(f"FAIL {r}: MiR USD에 base_link 없음 → --mir box로 다시 시도")
                return 2
        else:
            UsdGeom.Xform.Define(stage, mir_path)
            base = f"{mir_path}/base_link"
            bx = UsdGeom.Xform.Define(stage, base)
            UsdPhysics.RigidBodyAPI.Apply(bx.GetPrim()).CreateKinematicEnabledAttr(True)
            cube(f"{base}/chassis", L.Box("chassis", (L.MIR_BODY_CENTER_X, 0.0, L.MIR_TOP_Z / 2),
                                          (L.MIR_BODY_LEN, L.MIR_BODY_WID, L.MIR_TOP_Z)), mir_mat, mass=97.0)

        cube(f"{base}/crate_module", L.module_box(p), grey, mass=20.0)
        seat = f"{base}/crate_seat"
        set_matrix(UsdGeom.Xform.Define(stage, seat).GetPrim(), L.seat_in_base(p))
        UsdGeom.Xform.Define(stage, f"{seat}/crate")
        crate_mass = {"floor": 1.0}
        for b in L.crate_boxes(p):
            cube(f"{seat}/crate/{b.name}", b, blue, mass=crate_mass.get(b.name, 0.25))
        UsdGeom.Xform.Define(stage, f"{seat}/mast")
        for b, mass in zip(L.mast_boxes(p), (1.0, 0.1, 0.07)):
            cube(f"{seat}/mast/{b.name}", b, dark, mass=mass)
        cam_path = f"{seat}/crate_cam"
        cam = UsdGeom.Camera.Define(stage, cam_path)
        set_matrix(cam.GetPrim(), L.optical_to_usd_camera(L.camera_pose_seat(cam_cfg, r)))
        cam.CreateFocalLengthAttr(float(lens.focal_length))
        cam.CreateHorizontalApertureAttr(float(lens.h_aperture))
        cam.CreateVerticalApertureAttr(float(lens.v_aperture))
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 20.0))
        cam.CreateProjectionAttr(UsdGeom.Tokens.perspective)
        robots[r] = {"params": p, "base": base, "seat": seat, "cam": cam_path, "mir": mir_path}

    # ---- 수확 로봇 임시 자세 (I4 전까지, 충돌 없음) ⚠ ----------------------
    hx, hy, hyaw = args.harvest_pose
    harvest = UsdGeom.Xform.Define(stage, "/World/harvest")
    set_matrix(harvest.GetPrim(), pose_matrix(rot_z(hyaw), (hx, hy, 0.0)))
    cube("/World/harvest/marker", L.Box("marker", (0.0, 0.0, 0.01), (0.30, 0.20, 0.02)),
         material("harvest_marker", (0.9, 0.6, 0.1)), collider=False)

    # ---- 딸기 -------------------------------------------------------------
    # 풀: 처음 len(berry_list)개는 --berry-robot 상자의 구역 위에서 떨어뜨리고, 나머지는 주차 구역(상자 밖, 카메라 시야 밖)
    berries_gt = []  # 처음 넣은 딸기 (정답 JSON·--check)
    pool: list[dict] = []  # 모든 딸기 (명령 제어)
    berry_list = L.parse_berries(args.berries, len(grid.zones))
    prefill = L.prefill_points(inner[:2], args.prefill, seed=args.seed) if args.prefill else []
    n_init = len(berry_list) + len(prefill)  # 처음부터 상자에 넣는 딸기
    n_pool = len(prefill) + max(len(berry_list), args.berry_pool if args.ros else 0)
    if n_init and args.berry_robot not in robots:
        log(f"FAIL --berry-robot {args.berry_robot}가 --robots에 없음")
        return 2
    if n_pool:
        import crate_test_control as TC
        import strawberry_mesh as sm  # 팀원 모듈

        rng = np.random.default_rng(args.seed)
        berry_mat = material("berry_vertex", (0.7, 0.05, 0.05), roughness=0.35, display_color=True)
        calyx_mat = material("calyx_green", tuple(sm.CALYX_GREEN), roughness=0.7)
        cache = UsdGeom.XformCache()
        t_world_seat = None
        if n_init:
            t_world_seat = np_matrix(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(robots[args.berry_robot]["seat"])))
        centers = {z.id: z.center for z in grid.zones}
        spawns = L.berry_spawn_points(centers, berry_list) if berry_list else []
        spawns += [(L.nearest_zone(centers, float(q[0]), float(q[1])), q) for q in prefill]  # 아래 단계부터
        UsdGeom.Xform.Define(stage, "/World/berries")
        for n in range(n_pool):
            shape = sm.random_shape(rng)
            ripeness = float(rng.uniform(0.85, 0.98))
            body_md = sm.make_fruit_mesh(shape, ripeness)
            calyx_md = sm.make_calyx_mesh(rng, shape.radius)
            coll_md = sm.make_fruit_collision_mesh(shape)
            # 옆으로 누운 자세: x축으로 70~110° + 무작위 yaw
            tilt = math.radians(float(rng.uniform(70, 110)))
            rot_x = np.array([[1, 0, 0], [0, math.cos(tilt), -math.sin(tilt)], [0, math.sin(tilt), math.cos(tilt)]])
            r_seat = rot_z(float(rng.uniform(0, 360))) @ rot_x
            path = f"/World/berries/berry_{n:02d}"
            bx = UsdGeom.Xform.Define(stage, path)
            _, body_pts = mesh(f"{path}/body", body_md, berry_mat)
            body_pts = body_pts.astype(float)
            if n < len(spawns):
                zid, pos_seat = spawns[n]
                center_local = np.array([0.0, 0.0, -shape.length / 2])
                set_matrix(bx.GetPrim(), t_world_seat @ pose_matrix(r_seat, pos_seat - r_seat @ center_local))
                loc = args.berry_robot
            else:
                zid, loc = -1, None
                set_matrix(bx.GetPrim(), TC.place_transform(body_pts, r_seat, parking_xy(n), 0.002))
            mesh(f"{path}/calyx", calyx_md, calyx_mat, double_sided=True)
            coll, _ = mesh(f"{path}/collision", coll_md, berry_mat)
            coll.CreatePurposeAttr(UsdGeom.Tokens.guide)
            coll.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
            UsdPhysics.CollisionAPI.Apply(coll.GetPrim())
            UsdPhysics.MeshCollisionAPI.Apply(coll.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
            cp = coll.GetPrim()
            cp.AddAppliedSchema("PhysxCollisionAPI")
            cp.CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float).Set(0.0005)
            cp.CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float).Set(0.0)
            UsdPhysics.RigidBodyAPI.Apply(bx.GetPrim())
            UsdPhysics.MassAPI.Apply(bx.GetPrim()).CreateMassAttr(float(sm.fruit_mass(shape)))
            bp = bx.GetPrim()
            bp.AddAppliedSchema("PhysxRigidBodyAPI")
            bp.CreateAttribute("physxRigidBody:linearDamping", Sdf.ValueTypeNames.Float).Set(0.3)
            bp.CreateAttribute("physxRigidBody:angularDamping", Sdf.ValueTypeNames.Float).Set(2.0)
            bp.CreateAttribute("physxRigidBody:solverPositionIterationCount", Sdf.ValueTypeNames.Int).Set(16)
            add_labels(stage.GetPrimAtPath(f"{path}/body"), ["strawberry"], instance_name="class")
            add_labels(stage.GetPrimAtPath(f"{path}/calyx"), ["calyx"], instance_name="class")
            b = {"path": path, "spawn_zone": zid, "points": body_pts, "ref": TC.reference_points(body_pts),
                 "radius_m": shape.radius,
                 "length_m": shape.length, "ripeness": ripeness, "loc": loc}
            pool.append(b)
            if n < len(spawns):
                berries_gt.append(b)
        if berry_list:
            log(f"딸기 {len(berry_list)}개 → {args.berry_robot} 구역 {berry_list}")
        if prefill:
            log(f"미리 채우기 {args.prefill} (seed {args.seed}): 딸기 {len(prefill)}개 → {args.berry_robot}, "
                f"높이 단계 {len({round(float(q[2]), 4) for q in prefill})}개 (--settle-sec {args.settle_sec})")
        if n_pool > n_init:
            log(f"딸기 풀 {n_pool - n_init}개 (주차 구역, 명령으로 놓음)")

    # ---- 카메라 렌더 (확인용 주석기) ---------------------------------------
    annot = {}
    render_products = {}
    if args.check or args.ros:
        for r, info in robots.items():
            render_products[r] = rep.create.render_product(info["cam"], (lens.width, lens.height))
    if args.check:
        for r, info in robots.items():
            rp = render_products[r]
            a = {"rgb": rep.AnnotatorRegistry.get_annotator("rgb"),
                 "depth": rep.AnnotatorRegistry.get_annotator("distance_to_image_plane"),
                 "sem": rep.AnnotatorRegistry.get_annotator("semantic_segmentation", init_params={"colorize": False})}
            for an in a.values():
                an.attach([rp])
            annot[r] = a

    # ---- ROS 2 발행 (I2) ---------------------------------------------------
    publisher = None
    if args.ros:
        import crate_ros_bridge as RB
        from isaacsim.core.simulation_manager import SimulationManager

        for r in robots:
            RB.build_camera_graph(r, render_products[r].path)
        RB.build_clock_graph()
        pose_cfg = L.read_yaml(L.CONFIG_DIR / "crate_pose.yaml")
        still = RB.StillParams(float(pose_cfg.get("still_window_sec", 0.5)),
                               float(pose_cfg.get("still_translation_m", 0.005)),
                               float(pose_cfg.get("still_rotation_deg", 0.3)))
        publisher = RB.CrateRosPublisher(list(robots), list(robots) + ["harvest"], intr,
                                         motion_locked=args.motion_locked == "true", still=still)
        log(f"ROS 2 발행: 로봇 {list(robots)}, 정답 pose {list(robots) + ['harvest']}, "
            f"camera_info K fx {intr.fx:.3f} cx {intr.cx} cy {intr.cy}")

    channel = None
    if publisher is not None and pool:
        channel = TC.CommandChannel(publisher.node)
        log(f"딸기 놓기 명령: {TC.CMD_TOPIC} → {TC.RESULT_TOPIC} (풀 {len(pool)}개)")

    # ---- 물리 시작 ---------------------------------------------------------
    world.reset()
    xf_view = {r: XFormPrim(info["base"]) for r, info in robots.items()}
    if not args.headless and args.view_robot in robots:  # 창 모드: 상자를 비스듬히 내려다보는 시점
        from isaacsim.core.utils.viewports import set_camera_view
        vx, vy, _ = poses[args.view_robot]
        set_camera_view(eye=[vx + 0.75, vy - 0.85, 1.45], target=[vx, vy, 0.55], camera_prim_path="/OmniverseKit_Persp")
        log(f"시점: {args.view_robot} 상자 위 (--view-robot)")
    t_harvest = pose_matrix(rot_z(hyaw), (hx, hy, 0.0))
    render = args.check or args.ros or not args.headless

    def step() -> None:
        world.step(render=render)
        if publisher is not None:
            poses = {r: base_world(r) for r in robots}
            poses["harvest"] = t_harvest
            publisher.publish(SimulationManager.get_simulation_time(), poses)

    def base_world(r: str) -> np.ndarray:
        pos, ori = xf_view[r].get_world_poses(usd=False)
        return isaac_pose_to_matrix(np.asarray(pos)[0], np.asarray(ori)[0])

    def seat_world(r: str) -> np.ndarray:
        return base_world(r) @ L.seat_in_base(robots[r]["params"])

    n_settle = max(1, int(args.settle_sec * RENDER_HZ))
    z_hist: dict[str, list[float]] = {r: [] for r in robots}
    for k in range(n_settle):
        step()
        if k in (n_settle // 2, n_settle - 1):
            for r in robots:
                z_hist[r].append(float(base_world(r)[2, 3]))

    # 딸기 정답 (안정된 뒤): 몸체 mesh 최고점의 crate_seat z, 그 점의 구역
    gt_out = []
    if berries_gt:
        t_ws = seat_world(args.berry_robot)
        view = XFormPrim([b["path"] for b in berries_gt])
        pos, ori = view.get_world_poses(usd=False)
        cells = {z.id: z.cell.as_list() for z in grid.zones}
        for b, pp, oo in zip(berries_gt, np.asarray(pos), np.asarray(ori)):
            t_wb = isaac_pose_to_matrix(pp, oo)
            pts_seat = (np.linalg.inv(t_ws) @ t_wb @ np.c_[b["points"], np.ones(len(b["points"]))].T).T[:, :3]
            top = pts_seat[np.argmax(pts_seat[:, 2])]
            centroid = pts_seat.mean(axis=0)
            gt_out.append({"path": b["path"], "spawn_zone": b["spawn_zone"],
                           "zone": L.zone_of_point(cells, float(centroid[0]), float(centroid[1])),
                           "top_z_m": float(top[2]), "top_xy_m": [float(top[0]), float(top[1])],
                           "centroid_m": [float(v) for v in centroid], "min_z_m": float(pts_seat[:, 2].min()),
                           "radius_m": b["radius_m"], "length_m": b["length_m"], "ripeness": b["ripeness"]})
        zone_top: dict[int, float] = {}
        for g in gt_out:
            if g["zone"] >= 0:
                zone_top[g["zone"]] = max(zone_top.get(g["zone"], 0.0), g["top_z_m"])
        n_out = sum(g["zone"] < 0 for g in gt_out)
        n_up = sum(g["min_z_m"] > 0.010 for g in gt_out)
        log(f"상자 안 딸기 {len(gt_out) - n_out}개 (밖으로 나감 {n_out}개, 다른 딸기 위 {n_up}개), 구역별 개수 "
            f"{[sum(g['zone'] == z.id for g in gt_out) for z in grid.zones]}, 구역 최고점 mm "
            f"{[round(zone_top.get(z.id, 0.0) * 1000) for z in grid.zones]}")
        for g in gt_out[:20 if len(gt_out) > 30 else None]:
            log(f"  {g['path'].split('/')[-1]}: 떨어뜨린 구역 {g['spawn_zone']} → 구역 {g['zone']}, "
                f"최고점 z {g['top_z_m'] * 1000:.1f} mm, 최저점 z {g['min_z_m'] * 1000:.1f} mm")
        out_dir = Path(args.out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        gt_path = out_dir / f"{args.berry_robot}_berries_gt.json"
        gt_path.write_text(json.dumps({"robot": args.berry_robot, "prefill": args.prefill, "seed": args.seed, "frame": f"{args.berry_robot}/crate_seat",
                                       "berries": gt_out, "zone_top_z_m": {str(k): v for k, v in sorted(zone_top.items())}},
                                      ensure_ascii=False, indent=2), encoding="utf-8")
        log(f"딸기 정답: {gt_path}")

    for r, info in robots.items():
        t = L.seat_in_base(info["params"])
        log(f"{r}: base_link → crate_seat xyz {np.round(t[:3, 3], 6).tolist()} (crate_pose.yaml base_to_crate_seat)")

    # ---- 딸기 놓기 명령 처리 (I3) -----------------------------------------
    cmd_state: dict = {}
    if channel is not None:
        from isaacsim.core.prims import RigidPrim

        berry_view = RigidPrim([b["path"] for b in pool], name="crate_test_berries")
        berry_view.initialize()
        # base_link → crate_seat: 장면 USD에서 읽은 값 (레이아웃 계산값을 다시 쓰지 않음) × 물리의 base_link 자세
        xc = UsdGeom.XformCache()
        seat_local = {r: np.linalg.inv(np_matrix(xc.GetLocalToWorldTransform(stage.GetPrimAtPath(info["base"]))))
                      @ np_matrix(xc.GetLocalToWorldTransform(stage.GetPrimAtPath(info["seat"])))
                      for r, info in robots.items()}
        for r in robots:
            log(f"{r}: USD base_link → crate_seat xyz {np.round(seat_local[r][:3, 3], 6).tolist()}")
        cells = {z.id: z.cell.as_list() for z in grid.zones}
        place_rng = np.random.default_rng(args.seed + 1000)

        def berry_points_seat(r: str) -> tuple[list[int], list[np.ndarray]]:
            idx = [i for i, b in enumerate(pool) if b["loc"] == r]
            if not idx:
                return [], []
            pos, ori = berry_view.get_world_poses(indices=np.array(idx))
            t_sw = np.linalg.inv(seat_world_fabric(r))
            out = []
            for i, pp, oo in zip(idx, np.asarray(pos), np.asarray(ori)):
                t = t_sw @ isaac_pose_to_matrix(pp, oo)
                pts = pool[i]["points"]
                out.append((t[:3, :3] @ pts.T).T + t[:3, 3])
            return idx, out

        def seat_world_fabric(r: str) -> np.ndarray:
            return base_world(r) @ seat_local[r]

        def teleport(i: int, t_world: np.ndarray) -> None:
            berry_view.set_world_poses(positions=np.array([t_world[:3, 3]]),
                                       orientations=np.array([matrix_to_isaac_orientation(t_world)]),
                                       indices=np.array([i]))
            berry_view.set_velocities(np.zeros((1, 6)), indices=np.array([i]))

        def crate_state(r: str) -> dict:
            idx, pts = berry_points_seat(r)
            berries = []
            for i, p in zip(idx, pts):
                bs = TC.berry_summary(p, cells)
                bs.update(id=i, path=pool[i]["path"], radius_m=pool[i]["radius_m"], length_m=pool[i]["length_m"])
                berries.append(bs)
            zt = TC.zone_truth(pts, cells)
            for z in zt.values():
                if z["berry"] >= 0:
                    z["berry"] = idx[z["berry"]]
            return {"berries": berries, "zones": {str(k): v for k, v in zt.items()}}

        def start_cmd(text: str, now: float) -> None:
            try:
                c = TC.parse_cmd(text, list(robots), len(grid.zones))
            except TC.CmdError as e:
                channel.publish({"seq": -1, "ok": False, "error": f"BAD_COMMAND: {e}", "raw": text[:200]})
                log(f"  명령 거부: {e}")
                return
            c["t0"], c["placed"], c["error"] = now, None, ""
            if c["op"] == "place":
                r = c["robot"]
                free = [i for i, b in enumerate(pool) if b["loc"] is None]
                if not free:
                    c["error"] = "POOL_EMPTY"
                else:
                    i = free[0]
                    z = grid.zones[c["zone"]]
                    _, pts = berry_points_seat(r)
                    target = (z.center[0] + c["offset"][0], z.center[1] + c["offset"][1])
                    if c["on_top"]:
                        top = TC.zone_truth(pts, {c["zone"]: cells[c["zone"]]})[c["zone"]]
                        if top["top_xy_m"] is None:
                            c["error"] = "NOTHING_TO_STACK_ON"
                        else:
                            target = tuple(top["top_xy_m"])
                    if not c["error"]:
                        base_z = TC.support_height(pts, target, pool[i]["radius_m"] + 0.01)
                        t_seat = TC.place_transform(pool[i]["points"], TC.lying_rotation(place_rng), target,
                                                    base_z + c["drop_m"])
                        teleport(i, seat_world_fabric(r) @ t_seat)
                        pool[i]["loc"] = r
                        c["placed"] = i
                        c["target_xy_m"], c["support_z_m"] = [float(target[0]), float(target[1])], base_z
            elif c["op"] == "clear":
                for i, b in enumerate(pool):
                    if b["loc"] is not None and (c["robot"] is None or b["loc"] == c["robot"]):
                        lying = np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]])  # x축 90°
                        teleport(i, TC.place_transform(b["points"], lying, parking_xy(i), 0.003))
                        b["loc"] = None
            c["tracker"] = TC.SettleTracker(now)
            c["hold_until"] = None
            cmd_state.update(cur=c)
            log(f"  명령 {c['seq']} {c['op']} {c.get('robot') or ''} "
                f"{('구역 ' + str(c['zone'])) if c['op'] == 'place' else ''}{(' ' + c['error']) if c['error'] else ''}")

        def poll_cmd(now: float) -> None:
            channel.spin()
            c = cmd_state.get("cur")
            if c is None:
                if channel.queue:
                    start_cmd(channel.queue.popleft(), now)
                return
            if c["hold_until"] is None:
                watch = [i for i, b in enumerate(pool) if b["loc"] is not None]
                if watch:
                    pos, ori = berry_view.get_world_poses(indices=np.array(watch))
                    ref = np.stack([(isaac_pose_to_matrix(pp, oo)[:3, :3] @ pool[i]["ref"].T).T + pp
                                    for i, pp, oo in zip(watch, np.asarray(pos), np.asarray(ori))])
                else:
                    ref = np.zeros((0, 3, 3))
                st = "settled" if c["op"] == "query" or c["error"] else c["tracker"].update(now, ref)
                if st == "settling":
                    return
                if st == "timeout":
                    log(f"    안정 시간 초과: 딸기 {watch}, 최근 {c['tracker'].p.window_sec} s 이동 "
                        f"{c['tracker'].last_motion_m * 1000:.2f} mm")
                c["settle_status"], c["settle_sec"] = st, now - c["t0"]
                c["hold_until"] = now + (0.0 if c["op"] == "query" or c["error"] else args.hold_sec)
            if now < c["hold_until"] - 1e-9:
                return
            res = {"seq": c["seq"], "op": c["op"], "robot": c["robot"], "ok": not c["error"] and c["settle_status"] == "settled",
                   "error": c["error"] or ("SETTLE_TIMEOUT" if c["settle_status"] == "timeout" else ""),
                   "settle_sec": round(c["settle_sec"], 3), "sim_time": now,
                   "robots": {r: crate_state(r) for r in robots},
                   "crate_seat_world": {r: seat_world_fabric(r).tolist() for r in robots},
                   "pool_free": sum(b["loc"] is None for b in pool)}
            if c["op"] == "place":
                res.update(zone=c["zone"], offset=c["offset"], on_top=c["on_top"],
                           target_xy_m=c.get("target_xy_m"), support_z_m=c.get("support_z_m"))
                if c["placed"] is not None:
                    res["placed"] = next(b for b in res["robots"][c["robot"]]["berries"] if b["id"] == c["placed"])
            channel.publish(res)
            pl = res.get("placed")
            log(f"  결과 {c['seq']}: ok {res['ok']} {res['error']} 안정 {res['settle_sec']:.2f} s"
                + (f", 딸기 {pl['id']} → 구역 {pl['zone']} 최고점 {pl['top_z_m'] * 1000:.1f} mm" if pl else ""))
            cmd_state.clear()

    if not args.check:
        if args.ros:
            log(f"ROS 2 발행 중 ({'벽시계 맞춤' if not args.no_realtime else '최대 속도'}"
                f"{f', {args.duration:.0f} s' if args.duration > 0 else ''}). 창을 닫거나 Ctrl+C로 끝낸다.")
        else:
            log("GUI 실행 중. 창을 닫으면 끝난다.")
        import time as _time

        # 벽시계 맞춤은 stamp·/clock과 같은 시계(SimulationManager)로 한다 (시험에서 world.current_time과 같은 값).
        # 물리 안정 구간(위 settle)은 맞춤 없이 최대 속도로 돈다
        sim_clock = SimulationManager.get_simulation_time if args.ros else (lambda: world.current_time)
        wall0, sim0, phys0, n = _time.monotonic(), sim_clock(), world.current_time, 0
        wall_start = wall0  # 로그용 (wall0은 뒤처지면 다시 잡힘)
        while app.is_running():
            step()
            n += 1
            sim_el = sim_clock() - sim0
            if channel is not None:
                poll_cmd(sim_clock())
            if args.ros and args.duration > 0 and sim_el >= args.duration:
                break
            if args.ros and not args.no_realtime:
                ahead = sim_el - (_time.monotonic() - wall0)
                if ahead > 0:
                    _time.sleep(ahead)
                elif ahead < -0.1:  # 뒤처지면 따라잡지 않고 기준을 다시 잡는다 (몰아서 발행하면 RTF > 1이 됨)
                    wall0 = _time.monotonic() - sim_el
            if args.ros and n % int(RENDER_HZ * 10) == 0:
                wall_el = _time.monotonic() - wall_start
                log(f"  시뮬레이션 {sim_el:.1f} s / 벽시계 {wall_el:.1f} s (RTF {sim_el / max(wall_el, 1e-6):.2f}), "
                    f"world.current_time {world.current_time - phys0:.1f} s, mir_stopped {publisher.stopped}")
        if publisher is not None:
            publisher.close()
        return 0

    # =======================================================================
    # 완료 기준 확인 (I1)
    # =======================================================================
    results: list[tuple[bool, str, str]] = []

    def report(ok: bool, name: str, detail: str = "") -> None:
        results.append((ok, name, detail))
        log(f"{'PASS' if ok else 'FAIL'} {name} {detail}")

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    for _ in range(int(2 * RENDER_HZ)):  # 주석기에 최신 프레임이 들어오도록 (2 s)
        step()

    cache = UsdGeom.XformCache()
    crate_geom = CrateGeometry(*inner)
    summary: dict = {"lens": {"focal_mm": lens.focal_length, "h_aperture_mm": lens.h_aperture,
                              "v_aperture_mm": lens.v_aperture, "fx": intr.fx, "fy": intr.fy,
                              "cx": intr.cx, "cy": intr.cy, "hfov_deg": intr.hfov_deg, "vfov_deg": intr.vfov_deg},
                     "robots": {}}
    for r, info in robots.items():
        p = info["params"]
        rs: dict = {}
        summary["robots"][r] = rs
        # 1. 장면·물리 안정
        missing = [q for q in (info["base"], info["seat"], info["cam"], f"{info['seat']}/crate/floor",
                               f"{info['seat']}/mast/pole") if not stage.GetPrimAtPath(q).IsValid()]
        dz = abs(z_hist[r][-1] - z_hist[r][0]) if len(z_hist[r]) == 2 else float("nan")
        tw = base_world(r)
        tilt = math.degrees(math.acos(float(np.clip(tw[2, 2], -1, 1))))
        rs.update(base_z_m=float(tw[2, 3]), base_tilt_deg=tilt, settle_dz_m=dz)
        report(not missing and dz < 0.002 and tilt < 0.5, f"{r} 장면·MiR 안정",
               f"없는 prim {missing}, base z {tw[2, 3] * 1000:.1f} mm, 마지막 {args.settle_sec / 2:.1f} s 변화 "
               f"{dz * 1000:.2f} mm, 기울기 {tilt:.3f}°")

        # 2. 안쪽 바닥 = crate_seat z 0, 벽 안쪽 면 (USD에 실제로 만들어진 prim 기준)
        t_seat_usd = np_matrix(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(info["seat"])))
        inv_seat = np.linalg.inv(t_seat_usd)
        unit = np.array([[sx, sy, sz, 1.0] for sx in (-.5, .5) for sy in (-.5, .5) for sz in (-.5, .5)])

        def box_in_seat(path: str) -> np.ndarray:
            m = np_matrix(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path)))
            return (inv_seat @ m @ unit.T).T[:, :3]

        floor_top = box_in_seat(f"{info['seat']}/crate/floor")[:, 2].max()
        faces = {"+x": box_in_seat(f"{info['seat']}/crate/wall_px")[:, 0].min(),
                 "-x": box_in_seat(f"{info['seat']}/crate/wall_nx")[:, 0].max(),
                 "+y": box_in_seat(f"{info['seat']}/crate/wall_py")[:, 1].min(),
                 "-y": box_in_seat(f"{info['seat']}/crate/wall_ny")[:, 1].max()}
        expect = {"+x": inner[0] / 2, "-x": -inner[0] / 2, "+y": inner[1] / 2, "-y": -inner[1] / 2}
        face_err = max(abs(faces[k] - expect[k]) for k in faces)
        rs.update(floor_top_m=float(floor_top), wall_face_err_m=float(face_err))
        report(abs(floor_top) < 0.001 and face_err < 0.001, f"{r} 안쪽 바닥 = crate_seat z 0",
               f"바닥 윗면 {floor_top * 1000:+.3f} mm, 벽 안쪽 면 최대 오차 {face_err * 1000:.3f} mm")

        # 3. 카메라 장착 = YAML
        t_cam_usd = np_matrix(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(info["cam"])))
        t_seat_opt = L.usd_camera_to_optical(inv_seat @ t_cam_usd)
        t_yaml = L.camera_pose_seat(cam_cfg, r)
        dpos = float(np.linalg.norm(t_seat_opt[:3, 3] - t_yaml[:3, 3]))
        dang = rot_angle_deg(t_seat_opt[:3, :3].T @ t_yaml[:3, :3])
        rs.update(cam_pos_err_m=dpos, cam_ang_err_deg=dang, cam_eye_m=t_yaml[:3, 3].tolist())
        report(dpos < 0.001 and dang < 0.05, f"{r} 카메라 장착 = crate_cam.yaml",
               f"위치 오차 {dpos * 1000:.3f} mm, 각도 오차 {dang:.4f}°, eye {np.round(t_yaml[:3, 3], 4).tolist()}")

        # 렌더 결과
        a = annot[r]
        rgb = np.asarray(a["rgb"].get_data())
        depth = np.asarray(a["depth"].get_data())
        sem_raw = a["sem"].get_data()
        sem = np.asarray(sem_raw["data"]) if isinstance(sem_raw, dict) else np.asarray(sem_raw)
        id_to_labels = sem_raw.get("info", {}).get("idToLabels", {}) if isinstance(sem_raw, dict) else {}
        _save_images(out_dir, r, rgb, depth, sem)

        # 4. 깊이 형식과 중앙값
        ok_shape = depth.shape == (lens.height, lens.width)
        eye = t_yaml[:3, 3]
        expect_center = float(np.linalg.norm(eye - np.zeros(3))) if np.allclose(
            L.mount_cfg(cam_cfg, r).get("target_m", [0, 0, 0]), 0) else float("nan")
        h, w = lens.height, lens.width
        center = float(np.median(depth[h // 2 - 1:h // 2 + 1, w // 2 - 1:w // 2 + 1])) if ok_shape else float("nan")
        has_berries = bool(berries_gt) and r == args.berry_robot
        rs.update(depth_dtype=str(depth.dtype), depth_shape=list(depth.shape), depth_center_m=center,
                  depth_center_expected_m=expect_center)
        center_ok = True if has_berries else abs(center - expect_center) < 0.002  # 딸기가 있으면 중앙이 가려질 수 있음
        report(ok_shape and depth.dtype == np.float32 and center_ok,
               f"{r} 깊이 distance_to_image_plane",
               f"{depth.dtype} {depth.shape}, 중앙 {center:.4f} m (예상 {expect_center:.4f} m"
               f"{', 딸기가 있어 비교 안 함' if has_berries else ''}), 유효 {np.isfinite(depth).mean() * 100:.1f}%")

        # semantic 라벨 (BACKGROUND·UNLABELLED가 아닌 픽셀 = 딸기·꽃받침)
        labels = {int(k): (v.get("class") if isinstance(v, dict) else str(v)) for k, v in id_to_labels.items()}
        object_ids = [k for k, v in labels.items() if v not in ("BACKGROUND", "UNLABELLED")]
        labelled = np.isin(sem, object_ids) if (object_ids and sem.shape == depth.shape) else np.zeros(depth.shape, bool)
        near_obj = labelled.copy()
        for _ in range(3):  # 3 px 넓힘 (경계 픽셀 제외)
            g = near_obj.copy()
            g[1:] |= near_obj[:-1]
            g[:-1] |= near_obj[1:]
            g[:, 1:] |= near_obj[:, :-1]
            g[:, :-1] |= near_obj[:, 1:]
            near_obj = g

        # 5. 패키지 코드로 역투영 (YAML 장착 + 렌즈 K) → 바닥 z, T0 점검
        model = CameraModel(intr, t_yaml)
        if ok_shape:
            pts = model.backproject(np.where(np.isfinite(depth), depth, np.nan))
            m_floor = (np.abs(pts[..., 0]) < inner[0] / 2 - 0.02) & (np.abs(pts[..., 1]) < inner[1] / 2 - 0.02) \
                & (np.abs(pts[..., 2]) < 0.015) & ~near_obj
            fz = pts[..., 2][m_floor]
            rms = float(np.sqrt(np.mean(fz ** 2))) if fz.size else float("nan")
            rs.update(floor_points=int(fz.size), floor_rms_m=rms, floor_mean_m=float(np.mean(fz)) if fz.size else None)
            report(fz.size > 1000 and rms < 0.001, f"{r} 역투영 바닥 z",
                   f"점 {fz.size}개, z RMS {rms * 1000:.3f} mm, 평균 {np.mean(fz) * 1000:+.3f} mm")
            if berries_gt and r == args.berry_robot:
                log(f"SKIP {r} T0 점검 (딸기가 있는 상자)")
            else:
                t0 = check_empty_crate(pts.reshape(-1, 3), crate_geom, camera_position=model.position)
                walls = {wc.name: (round(wc.shift * 1000, 2), round(wc.angle_deg, 3), wc.n_points, wc.checked)
                         for wc in t0.walls}
                rs.update(t0_ok=t0.ok, t0_error=t0.error_code, t0_message=t0.message, t0_walls=walls,
                          t0_plane_rms_m=t0.plane.rms if t0.plane else None,
                          t0_offset_m=t0.plane.offset if t0.plane else None,
                          t0_tilt_deg=t0.plane.tilt_deg if t0.plane else None)
                report(t0.ok, f"{r} T0 점검 (check_empty_crate)",
                       f"{t0.error_code or 'ok'} {t0.message}; 평면 RMS "
                       f"{(t0.plane.rms * 1000) if t0.plane else float('nan'):.3f} mm, "
                       f"벽(밀림 mm, 각도°, 점, 점검) {walls}")

        # 6. 테두리 모서리가 화면 안 (YAML 장착 + 렌즈 K로 투영, 겹쳐 그린 그림 저장)
        corners = L.rim_corners(p)
        rim = np.vstack([corners["rim_inner"], corners["rim_outer"]])
        u, v, _ = model.project(rim)
        inside = model.in_image(u, v)
        uf, vf, _ = model.project(corners["floor"])
        margin = float(np.min(np.minimum.reduce([u + 0.5, w - 0.5 - u, v + 0.5, h - 0.5 - v])))
        rs.update(rim_inside=int(inside.sum()), rim_margin_px=margin,
                  floor_corners_inside=int(model.in_image(uf, vf).sum()))
        _save_overlay(out_dir, r, rgb, np.c_[u, v], np.c_[uf, vf])
        report(bool(np.all(inside)), f"{r} 테두리 모서리 8점 화면 안 (마스트 {eye[2]:.2f} m)",
               f"{int(inside.sum())}/8, 최소 여유 {margin:.1f} px, 바닥 모서리 {int(model.in_image(uf, vf).sum())}/4")

        # 7. semantic (딸기가 있는 로봇만)
        if has_berries:
            berry_ids = [k for k, v in labels.items() if v == "strawberry"]
            calyx_ids = [k for k, v in labels.items() if v == "calyx"]
            berry_px = np.isin(sem, berry_ids) if berry_ids else np.zeros(sem.shape, bool)
            n_berry = int(berry_px.sum())
            rs.update(semantic_labels=labels, berry_semantic_ids=berry_ids, berry_pixels=n_berry,
                      sem_dtype=str(sem.dtype))
            report(bool(berry_ids) and bool(calyx_ids) and set(berry_ids).isdisjoint(calyx_ids) and n_berry > 0,
                   f"{r} semantic strawberry / calyx",
                   f"라벨 {labels}, 딸기 id {berry_ids}, 딸기 픽셀 {n_berry}, dtype {sem.dtype}")

            # 8. 정답 딸기 중심을 YAML 장착 + 렌즈 K로 투영 → 그 자리에 딸기 픽셀 (영상 좌우·상하 뒤집힘 검출.
            #    빈 상자는 X 대칭이라 바닥·T0 점검만으로는 좌우 뒤집힘을 못 잡는다)
            hits, detail = 0, []
            for g in gt_out:
                uu, vv, _ = model.project(np.asarray(g["centroid_m"]))
                ui, vi = int(round(float(uu))), int(round(float(vv)))
                win = berry_px[max(vi - 4, 0):vi + 5, max(ui - 4, 0):ui + 5]
                hit = bool(win.size and win.any())
                hits += hit
                detail.append(f"{g['path'].split('/')[-1]}→({ui},{vi}){'○' if hit else '×'}")
            rs.update(berry_projection_hits=hits)
            report(hits == len(gt_out), f"{r} 정답 딸기 위치 투영 = semantic 딸기 픽셀",
                   f"{hits}/{len(gt_out)} {' '.join(detail)}")

    summary["results"] = [{"ok": ok, "name": n, "detail": d} for ok, n, d in results]
    (out_dir / "check_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2, default=float),
                                                encoding="utf-8")
    n_ok = sum(ok for ok, _, _ in results)
    log(f"영상·요약: {out_dir}")
    log(f"{n_ok}/{len(results)} 통과")
    return 0 if n_ok == len(results) else 1


def _save_images(out_dir: Path, r: str, rgb: np.ndarray, depth: np.ndarray, sem: np.ndarray) -> None:
    from PIL import Image

    if rgb.ndim == 3 and rgb.shape[2] >= 3:
        Image.fromarray(np.ascontiguousarray(rgb[..., :3]).astype(np.uint8)).save(out_dir / f"{r}_rgb.png")
    np.save(out_dir / f"{r}_depth.npy", depth.astype(np.float32))
    d = np.where(np.isfinite(depth), depth, np.nan)
    if np.isfinite(d).any():
        lo, hi = np.nanpercentile(d, 1), np.nanpercentile(d, 99)
        g = np.clip((d - lo) / max(hi - lo, 1e-6), 0, 1)
        Image.fromarray((np.nan_to_num(1 - g) * 255).astype(np.uint8)).save(out_dir / f"{r}_depth.png")
    if sem.ndim == 2:
        np.save(out_dir / f"{r}_semantic.npy", sem)
        rng = np.random.default_rng(1)
        lut = rng.integers(40, 255, size=(int(sem.max()) + 1, 3), dtype=np.uint8)
        lut[0] = 0
        Image.fromarray(lut[sem.astype(np.int64)]).save(out_dir / f"{r}_semantic.png")


def _save_overlay(out_dir: Path, r: str, rgb: np.ndarray, rim_uv: np.ndarray, floor_uv: np.ndarray) -> None:
    from PIL import Image, ImageDraw

    if not (rgb.ndim == 3 and rgb.shape[2] >= 3):
        return
    h, w = rgb.shape[:2]
    pad = 80  # 화면 밖 점도 보이게 여백
    canvas = Image.new("RGB", (w + 2 * pad, h + 2 * pad), (40, 40, 40))
    canvas.paste(Image.fromarray(np.ascontiguousarray(rgb[..., :3]).astype(np.uint8)), (pad, pad))
    dr = ImageDraw.Draw(canvas)
    dr.rectangle([pad - 1, pad - 1, pad + w, pad + h], outline=(255, 255, 255))
    for uv, color in ((rim_uv, (255, 230, 0)), (floor_uv, (0, 255, 120))):
        for uu, vv in uv:
            if np.isfinite(uu) and np.isfinite(vv):
                x, y = uu + pad, vv + pad
                dr.ellipse([x - 4, y - 4, x + 4, y + 4], outline=color, width=2)
    canvas.save(out_dir / f"{r}_corners.png")


if __name__ == "__main__":
    sys.exit(main())
