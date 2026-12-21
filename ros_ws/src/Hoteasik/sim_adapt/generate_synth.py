"""온실 합성 데이터 생성 (Isaac, headless): 도메인 무작위화 + 자동 라벨 (박스, ripe/unripe, 키포인트 3개).

모드
  train / val : 장면(scene)마다 모종 배치를 섞고 조명·딸기 색/광택·거터·바닥 색을 바꾼 뒤, 무작위 통로·정지 x(연속)·
                운용 관측 자세 주변(위치 ±5 cm, 각도 ±10°)에서 --views 장씩 찍는다. 이름 syn_<split>_<장면>_<시점>.
                시점의 70 %는 보이는 딸기 하나로 0.07~0.6 m 까지 다가가 찍는다 (실사 박스 크기 분포를 덮기 위해).
                **운용 시험셋(원래 모종 배치·운용 시점)과 겹치지 않게** 모종 배치는 항상 다시 섞는다.
                --view-mode aim (학습 v2): 다가가지 않고, 운용 시점에서 줌 전 한 장으로 보이는 딸기(가림 ≤ 0.3, 화면 안)
                하나를 골라 카메라 위치는 그대로 겨누고 초점거리를 늘려 표준 딸기 축이 --aim-px (로그 균등) 가 되게 찍는다
                (색 보정 렌더 berry_color/v2_final_render 와 같은 방식). 보이는 딸기가 없으면 운용 시점 그대로.
  test        : 운용 시험셋 288장 (greenhouse_views, 원래 배치, 무작위화 없음) 을 키포인트 포함으로 다시 만든다. 이름 sim_….
                원래 배치도 train 처럼 새 prim 경로(Strawberry_fixed)에 놓는다 (자리마다 원래 변형 이름을 --variants-dir 에서).

라벨: Ultralytics pose 형식 `cls cx cy w h  sx sy sv  cx cy cv  tx ty tv` (정규화, 보임 0/1/2).
  박스 = Replicator bounding_box_2d_tight (보이는 픽셀, 70 % 넘게 가려지거나 4 px 미만 제외 — sim_capture_math.yolo_rows).
  키포인트 = 딸기 prim 좌표의 [줄기 점, 꼭지, 끝점] (synth_math.berry_keypoints_local) 을 카메라로 투영,
  보임 = 깊이 영상(distance_to_image_plane) 비교 (synth_math.kpt_flags).
실사 픽셀은 쓰지 않는다 (무작위 범위만 실사 통계 real_stats.json 에 맞춤).

출력: <out>/images/<split>/*.png, labels/<split>/*.txt, sim_synth.yaml (train/val, kpt_shape), meta_<split>.csv, vis/<split>/

실행: ./run_generate.sh --mode train --scenes 150 --views 20
"""

from pathlib import Path
import argparse
import csv
import json
import os
import sys

_parser = argparse.ArgumentParser()
_parser.add_argument("--mode", choices=["train", "val", "test"], required=True)
_parser.add_argument("--scenes", type=int, default=150, help="train/val: 장면 수 (장면마다 모종 배치·조명·재질을 다시 뽑음)")
_parser.add_argument("--views", type=int, default=20, help="train/val: 장면당 시점 수")
_parser.add_argument("--seed", type=int, default=None, help="기본 train 0, val 1000")
_parser.add_argument("--limit", type=int, default=None, help="test: 시점 수 제한 (점검용)")
_parser.add_argument("--out", default=None, help="기본 $D/datasets/sim_synth (test 는 $D/datasets/sim_greenhouse_kpt)")
_parser.add_argument("--rt-subframes", type=int, default=16)
_parser.add_argument("--vis-every", type=int, default=10, help="이 간격마다 라벨 그린 확인 이미지")
# 학습 v2 (착색 7단계, ripeness_v2/). 옵션이 없으면 v1 과 똑같다.
_parser.add_argument("--label-mode", choices=["v1", "v2"], default="v1", help="v1 ripe/unripe, v2 착색 7단계")
_parser.add_argument("--stages", default=None, help="v2: stages_v2.json (r40 … r90)")
_parser.add_argument("--berries-json", default=None, help="라벨용 berries.json (기본 world/strawberries/berries.json)")
_parser.add_argument("--variants-dir", default=None,
                     help="모종 변형 폴더 (기본 world/variants/v2). 주면 월드의 variants/v2 참조도 세션 안에서만 이 폴더로 바꾼다")
_parser.add_argument("--view-mode", choices=["approach", "aim"], default="approach",
                     help="train/val 시점: approach = 딸기로 다가감 (v1), aim = 운용 위치에서 겨눠 확대 (색 보정 렌더처럼)")
_parser.add_argument("--aim-px", type=float, nargs=2, default=[70.0, 180.0],
                     help="aim: 표준 딸기 축 픽셀 범위 (로그 균등). 실사 ripe 축 중앙값 123 px")
ARGS, _ = _parser.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage, open_stage  # noqa: E402
from omni.kit.viewport.utility import get_active_viewport  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "domain_gap"))
import isaac_capture_utils as icu  # noqa: E402
from greenhouse_views import ZONES_YAML, base_pose, build_views, load_zone_plan, scan_poses_rad  # noqa: E402
from sim_capture_math import ripe_by_berry_file, yolo_rows  # noqa: E402
sys.path.insert(0, str(HERE.parent / "isaac" / "strawberry_asset" / "color_calib"))
from calib_math import aim_pose, focal_scale, pick_visible  # noqa: E402
from synth_math import (APPROACH_AIM_JITTER_M, APPROACH_PROB, MAX_DARK_FRACTION, Randomizer,  # noqa: E402
                        berry_keypoints_local, class_names_by_file, dark_fraction, fixed_variant_files, intrinsics, kpt_flags,
                        look_at, pose_row, project)

WORLD_USD = icu.COBOT3_DIR / "world" / "1m_test_v2_zones.usda"
VARIANTS_DIR = Path(ARGS.variants_dir).expanduser().resolve() if ARGS.variants_dir else icu.COBOT3_DIR / "world" / "variants" / "v2"
VARIANTS_JSON = VARIANTS_DIR / "variants.json"
LAYOUT_USD = icu.COBOT3_DIR / "world" / "1m_test_v2.usd"  # 모종 변형(./variants/v2/…)을 참조하는 월드 레이어
BERRIES_JSON = Path(ARGS.berries_json).expanduser() if ARGS.berries_json else icu.BERRIES_JSON
if ARGS.label_mode == "v2":
    sys.path.insert(0, str(HERE.parent / "ripeness_v2"))
    from stages import CLASS_NAMES, load_bounds, names_yaml  # noqa: E402
    if not ARGS.stages:
        raise SystemExit("--label-mode v2 에는 --stages stages_v2.json 이 필요하다")
    BOUNDS = load_bounds(ARGS.stages)
    icu.CLASS_ID = {n: i for i, n in enumerate(CLASS_NAMES)}  # 이 프로세스 안에서만 (bbox_dicts · draw_vis 가 씀)
    icu.NAMES = dict(enumerate(CLASS_NAMES))
    # BGR: c90 빨강 · c80 주황 · c70 노랑 · c60 분홍 · c50 보라 · c40 하늘 · u40 초록
    icu.VIS_COLOR = {0: (0, 0, 255), 1: (0, 128, 255), 2: (0, 220, 255), 3: (180, 105, 255), 4: (200, 0, 140),
                     5: (255, 200, 0), 6: (0, 200, 0)}
    NAMES_YAML = names_yaml()
else:
    BOUNDS = None
    NAMES_YAML = "names:\n  0: ripe\n  1: unripe\n"
AIM_JITTER_M = 0.01   # aim: 겨누는 점을 딸기 중심에서 이만큼 흔들어 늘 정중앙에 있지 않게
AIM_MAX_ZOOM = 12.0   # aim: 초점거리 배율 상한 (먼 딸기를 과하게 키우지 않게)
_LAYOUT_HOLD = []  # 세션 안에서 바꾼 레이어를 붙잡아 둔다 (저장하지 않음)


def retarget_layout() -> int:
    """--variants-dir 를 줬으면 월드 레이어의 variants/v2/X.usd 참조를 그 폴더의 X.usd (절대 경로) 로 바꾼다. 저장 안 함."""
    if not ARGS.variants_dir:
        return 0
    lay = Sdf.Layer.FindOrOpen(str(LAYOUT_USD))
    n = 0
    for ref in list(lay.GetExternalReferences()):
        if "variants/v2/" in ref:
            lay.UpdateExternalReference(ref, str(VARIANTS_DIR / Path(ref).name))
            n += 1
    _LAYOUT_HOLD.append(lay)
    return n
ROBOT_PRIM_PATH = "/World/M0609"
CARTER_PRIM_PATH = "/World/NovaCarter"
LINK6_PRIM_PATH = f"{ROBOT_PRIM_PATH}/link_6"
CAMERA_PRIM_PATH = f"{ROBOT_PRIM_PATH}/angle_bracket/realsense_d455/RSD455/Camera_OmniVision_OV9782_Color"
FARM_PRIM_PATH = "/World/Farm"
GAP_CAMERA_PATH = "/World/GapCamera"
SURFACE_MATERIALS = ("Gutter", "Soil", "Floor")      # 무작위 밝기를 줄 재질 이름
SURFACE_JITTER = 0.15                                 # ±15 %
MIN_EYE_CLEARANCE_M = 0.05                            # 다가간 카메라와 (목표 아닌) 다른 딸기 중심 사이 최소 거리 (0.10 이면 송이 속 딸기에 거의 못 다가감)
NEAR_BED_M = 1.5                                      # 다가갈 딸기: 운용 카메라에서 이 거리 안 (맞은편 베드 딸기는 시선이 막히기 쉬움)


# ============================================================
# 장면 무작위화
# ============================================================
def plant_slots(stage) -> list[Usd.Prim]:
    """온실 모종 자리 (…/PlantsV2/Plant_*/Strawberry)."""
    out = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath(FARM_PRIM_PATH)):
        if prim.GetName() == "Strawberry" and prim.GetParent().GetParent().GetName() == "PlantsV2":  # 원래 모종 (자리)
            out.append(prim)
    if not out:
        raise SystemExit("온실 모종 자리를 못 찾음 (/World/Farm/Row_*/PlantsV2/Plant_*/Strawberry)")
    return out


def assign_plants(stage, slots, files: list[Path], tag: str) -> None:
    """모종 자리마다 원래 모종을 끄고, 형제 prim `Strawberry_<tag>` 에 새 변형을 같은 자리(로컬 변환)로 놓는다.

    같은 경로에서 참조만 바꾸면 렌더러(Fabric)가 Truss_k/Fruit_j 처럼 경로가 겹치는 prim 의 위치를 갱신하지 않아
    화면 속 딸기와 USD 기준 키포인트가 어긋난다 (점검에서 확인). 그래서 장면마다 새 경로를 쓰고 이전 장면 prim 은 지운다.
    """
    for prim, f in zip(slots, files):
        parent = prim.GetParent()
        for old in parent.GetChildren():
            if old.GetName().startswith("Strawberry_"):
                stage.RemovePrim(old.GetPath())
        local = UsdGeom.Xformable(prim).GetLocalTransformation()
        prim.SetActive(False)
        new = UsdGeom.Xform.Define(stage, parent.GetPath().AppendChild(f"Strawberry_{tag}"))
        new.AddTransformOp().Set(local)
        new.GetPrim().GetReferences().AddReference(str(f))


def classify_lights(light_attrs):
    """(sun, others) — 태양 = DistantLight. 나머지(하늘 DomeLight, LED)는 세기 배율만."""
    sun = [(a, b) for a, b in light_attrs if a.GetPrim().IsA(UsdLux.DistantLight)]
    sky = [(a, b) for a, b in light_attrs if a.GetPrim().IsA(UsdLux.DomeLight)]
    led = [(a, b) for a, b in light_attrs if (a, b) not in sun and (a, b) not in sky]
    return sun, sky, led


def set_sun_direction(prim: Usd.Prim, yaw_deg: float, elev_deg: float) -> None:
    """DistantLight 는 자기 −Z 방향으로 비춘다 → +Z 를 해 쪽(위)으로 돌린다."""
    y, e = np.radians(yaw_deg), np.radians(elev_deg)
    to_sun = np.array([np.cos(e) * np.cos(y), np.cos(e) * np.sin(y), np.sin(e)])
    rot = Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*to_sun.tolist()))
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(rot.GetQuat()))


def apply_light(light, rz: dict) -> None:
    sun, sky, led = light
    for attrs, key in ((sun, "sun_scale"), (sky, "sky_scale"), (led, "led_scale")):
        for attr, base in attrs:
            attr.Set(base * rz[key])
            api = UsdLux.LightAPI(attr.GetPrim())
            api.CreateEnableColorTemperatureAttr().Set(True)
            api.CreateColorTemperatureAttr().Set(rz["color_temp"])
    for attr, _ in sun:
        set_sun_direction(attr.GetPrim(), rz["sun_yaw_deg"], rz["sun_elev_deg"])


def surface_shaders(stage) -> list[tuple[Usd.Attribute, Gf.Vec3f]]:
    """거터·흙·바닥 UsdPreviewSurface 의 diffuseColor 와 원래 값."""
    out = []
    for prim in stage.Traverse():
        if prim.IsA(UsdShade.Material) and prim.GetName() in SURFACE_MATERIALS:
            for child in prim.GetChildren():
                inp = UsdShade.Shader(child).GetInput("diffuseColor")
                if inp and inp.Get() is not None:
                    out.append((inp.GetAttr(), Gf.Vec3f(inp.Get())))
    return out


def berry_prims(stage) -> list[Usd.Prim]:
    out = []
    it = iter(Usd.PrimRange(stage.GetPrimAtPath(FARM_PRIM_PATH)))
    for prim in it:
        if prim.GetName() == "Berry" and "/Variant/" in str(prim.GetPath()):
            it.PruneChildren()
            out.append(prim)
    return out


def set_berry_material(berry: Usd.Prim, tint, clearcoat: float) -> None:
    shader = UsdShade.Shader(berry.GetPrimAtPath("Looks/BerryMat/Shader"))
    if not shader:
        raise SystemExit(f"딸기 셰이더 없음: {berry.GetPath()}/Looks/BerryMat/Shader")
    shader.CreateInput("diffuse_tint", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*tint))
    shader.CreateInput("clearcoat_weight", Sdf.ValueTypeNames.Float).Set(float(clearcoat))
    # 실측 분포 딸기는 클리어코트를 끄고(--clearcoat 0) 만들므로, 무작위 광택이 보이게 켜 준다
    shader.CreateInput("enable_clearcoat", Sdf.ValueTypeNames.Bool).Set(bool(clearcoat > 0))


# ============================================================
# 키포인트
# ============================================================
class BerryGeometry:
    """열매 파일별 끝점 z (Body 메시 extent 최댓값) 캐시 + calyx_to_top."""

    def __init__(self):
        self.calyx_to_top = float(json.loads(VARIANTS_JSON.read_text())["calyx_to_top"])
        self._tip = {}

    def local_kpts(self, berry: Usd.Prim) -> np.ndarray:
        f = icu.berry_file(berry)
        if f not in self._tip:
            ext = UsdGeom.Mesh(berry.GetChild("Body")).GetExtentAttr().Get()
            if not ext:
                raise SystemExit(f"딸기 Body extent 없음: {berry.GetPath()}")
            self._tip[f] = float(ext[1][2])
        return berry_keypoints_local(self.calyx_to_top, self._tip[f])


def world_kpts(berry: Usd.Prim, geo: BerryGeometry) -> np.ndarray:
    M = icu.usd_world_matrix(berry)
    local = geo.local_kpts(berry)
    return (np.c_[local, np.ones(3)] @ M.T)[:, :3]


def labelled_rows(box_data: dict, depth_img, T_cam, K, W, H, stage, geo):
    """bbox 출력 + 깊이 → pose 행 목록 (박스 제외 기준은 yolo_rows). (행, 제외 수)."""
    id_to_label = {int(k): v.get("class", "") if isinstance(v, dict) else str(v)
                   for k, v in box_data["info"]["idToLabels"].items()}
    paths = box_data["info"]["primPaths"]
    rows, dropped = [], 0
    for b, path in zip(box_data["data"], paths):
        label = id_to_label.get(int(b["semanticId"]), "")
        if label not in icu.CLASS_ID:
            continue
        box = dict(cls=icu.CLASS_ID[label], x_min=int(b["x_min"]), y_min=int(b["y_min"]),
                   x_max=int(b["x_max"]) + 1, y_max=int(b["y_max"]) + 1, occlusion=float(b["occlusionRatio"]))
        kept = yolo_rows([box], W, H)
        if not kept:
            dropped += 1
            continue
        uv, depth = project(T_cam, K, world_kpts(stage.GetPrimAtPath(path), geo))
        rows.append(pose_row(kept[0], uv, kpt_flags(uv, depth, depth_img, W, H), W, H))
    return rows, dropped


def draw_pose_vis(bgr, rows, W, H):
    img = icu.draw_vis(bgr, [r[:5] for r in rows], W, H)
    colors = ((255, 255, 0), (255, 0, 255), (0, 255, 255))  # 줄기 점 하늘, 꼭지 보라, 끝점 노랑 (BGR)
    for r in rows:
        for k in range(3):
            x, y, v = r[5 + 3 * k: 8 + 3 * k]
            if v:
                icu.cv2.circle(img, (int(x * W), int(y * H)), 3 if v == 2 else 2, colors[k], -1 if v == 2 else 1)
    return img


def write_yaml(out: Path) -> None:
    (out / "sim_synth.yaml").write_text(
        f"path: {out}\ntrain: images/train\nval: images/val\ntest: images/val\n"
        "kpt_shape: [3, 3]\nflip_idx: [0, 1, 2]\n" + NAMES_YAML)


def write_test_yaml(out: Path) -> None:
    (out / "sim_greenhouse_kpt.yaml").write_text(
        f"path: {out}\ntrain: images/test  # 학습 안 함. Ultralytics 가 train 키를 요구해서만 둔다\n"
        "val: images/test\ntest: images/test\nkpt_shape: [3, 3]\nflip_idx: [0, 1, 2]\n" + NAMES_YAML)


# ============================================================
# 시점
# ============================================================
def op_camera(rz: Randomizer, plan, t_link6_cam, fk):
    """무작위 통로·방향·정지 x(연속)·운용 관측 자세 + 흔들기 → (카메라 자세, 설명)."""
    zone = rz.choice(list(plan.zones))
    side = rz.choice(list(zone.sides))
    seg = plan.raw["segments"]
    x = rz.uniform(float(seg["berry_x_min_m"]), float(seg["berry_x_max_m"]))
    q = rz.choice(scan_poses_rad(plan.arm, side))
    T = rz.camera_jitter(base_pose(x, zone.stop_y, zone.yaw_rad) @ fk(q) @ t_link6_cam)
    return T, f"{zone.aisle_id}:{side}:x{x:.2f}"


def random_camera(rz: Randomizer, plan, t_link6_cam, fk, berry_centers: np.ndarray, K, W, H):
    """무작위 통로·방향·정지 x(연속)·운용 관측 자세 + 흔들기 → (카메라 자세, 설명, 대체 자세 또는 None).

    대체 자세 = 다가가기 전 운용 시점. 다가간 화면이 검으면(MAX_DARK_FRACTION) 이것으로 다시 찍는다.

    APPROACH_PROB 확률로, 그 시점에 보이는 딸기 하나를 골라 같은 시선 방향으로 APPROACH_RANGE_M 거리까지 다가간다
    (운용 카메라에서 그 딸기까지 시선이 트여 있으므로 그 선분 위는 비어 있다).
    """
    T, where = op_camera(rz, plan, t_link6_cam, fk)
    if rz.uniform(0, 1) >= APPROACH_PROB or not len(berry_centers):
        return T, where, None
    uv, depth = project(T, K, berry_centers)
    seen = np.flatnonzero((depth > 0) & (depth < NEAR_BED_M) & (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H))
    if not len(seen):
        return T, where, None
    ti = rz.choice(list(seen))
    target = berry_centers[ti]
    d = rz.approach_distance()
    ray = target - T[:3, 3]
    if np.linalg.norm(ray) <= d:
        return T, where, None
    eye = target - ray / np.linalg.norm(ray) * d
    others = np.delete(berry_centers, ti, axis=0)
    if len(others) and np.min(np.linalg.norm(others - eye, axis=1)) < MIN_EYE_CLEARANCE_M:
        return T, where, None  # 카메라 바로 앞에 다른 딸기가 걸리면 화면을 덮는 검은 덩어리가 된다 (점검에서 확인)
    aim = target + np.array([rz.uniform(-1, 1) for _ in range(3)]) * APPROACH_AIM_JITTER_M
    return look_at(eye, aim), f"{where}:near{d:.2f}", T


def berry_centers_world(stage, geo: "BerryGeometry") -> np.ndarray:
    """현재 장면 딸기의 월드 중심 (꼭지~끝점 가운데)."""
    pts = [world_kpts(b, geo)[1:].mean(axis=0) for b in berry_prims(stage)]
    return np.asarray(pts).reshape(-1, 3)


def main() -> None:
    data_root = Path(os.environ.get("STRAWBERRY_ML_DATA", Path.home() / "strawberry_ml")).expanduser()
    test = ARGS.mode == "test"
    default_out = data_root / "datasets" / ("sim_synth_v2" if ARGS.label_mode == "v2"
                                            else "sim_greenhouse_kpt" if test else "sim_synth")
    out = Path(ARGS.out).expanduser() if ARGS.out else default_out
    split = "test" if test else ARGS.mode
    img_dir, lab_dir, vis_dir = out / "images" / split, out / "labels" / split, out / "vis" / split
    for d in (img_dir, lab_dir, vis_dir):
        d.mkdir(parents=True, exist_ok=True)
    seed = ARGS.seed if ARGS.seed is not None else (1000 if ARGS.mode == "val" else 0)

    ripe_map = ripe_by_berry_file(BERRIES_JSON)
    label_map = class_names_by_file(json.loads(BERRIES_JSON.read_text())["berries"], BOUNDS)
    variants = sorted(VARIANTS_DIR.glob("strawberry_plant_*.usd"))
    plan = load_zone_plan(str(ZONES_YAML))
    geo = BerryGeometry()

    if ARGS.variants_dir:
        print(f"모종 변형: {VARIANTS_DIR} (월드 참조 {retarget_layout()}개를 세션 안에서만 바꿈)")
    open_stage(str(WORLD_USD))
    stage = get_current_stage()
    W, H = icu.render_resolution(stage)
    src_cam = UsdGeom.Camera(stage.GetPrimAtPath(CAMERA_PRIM_PATH))
    K = intrinsics(src_cam.GetFocalLengthAttr().Get(), src_cam.GetHorizontalApertureAttr().Get(), W, H)
    t_link6_cam = icu.link6_to_camera(stage, LINK6_PRIM_PATH, CAMERA_PRIM_PATH)
    fk = icu.make_fk()
    cam = icu.make_camera(stage, CAMERA_PRIM_PATH, GAP_CAMERA_PATH)
    icu.deactivate_graphs(stage)
    get_active_viewport().camera_path = GAP_CAMERA_PATH
    for path in (ROBOT_PRIM_PATH, CARTER_PRIM_PATH):
        if stage.GetPrimAtPath(path):
            stage.GetPrimAtPath(path).SetActive(False)
    light = classify_lights(icu.lights(stage))
    print(f"장면 | 해상도 {W}x{H} fx {K[0]:.1f} | 조명 해 {len(light[0])} 하늘 {len(light[1])} LED {len(light[2])}")
    surfaces = surface_shaders(stage)
    slots = plant_slots(stage)
    print(f"장면 | 모종 자리 {len(slots)} | 표면 재질 {len(surfaces)}")

    rp = rep.create.render_product(GAP_CAMERA_PATH, (W, H))
    rgb_ann = rep.AnnotatorRegistry.get_annotator("rgb")
    box_ann = rep.AnnotatorRegistry.get_annotator("bounding_box_2d_tight", init_params={"semanticTypes": ["class"]})
    depth_ann = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    for ann in (rgb_ann, box_ann, depth_ann):
        ann.attach(rp)

    def prepare_scene():
        farm = stage.GetPrimAtPath(FARM_PRIM_PATH)
        shown = icu.visible_original_fruits(farm)
        if shown:
            raise SystemExit(f"원래 모종 열매가 보임 {len(shown)}개: {shown[:3]} …")
        return icu.label_berries(farm, label_map)

    def render(T):
        icu.set_pose(cam, T)
        rep.orchestrator.step(rt_subframes=ARGS.rt_subframes, delta_time=0.0)
        return icu.rgba_to_bgr(rgb_ann.get_data())

    def shoot(stem: str, T: np.ndarray, k: int, meta, extra: list, fallback=None, K_shot=None):
        K_shot = K if K_shot is None else K_shot
        bgr = render(T)
        if fallback is not None and dark_fraction(bgr) > MAX_DARK_FRACTION:
            T, extra = fallback, [*extra[:1], f"{extra[1]}:dark->op", *extra[2:]]
            bgr = render(T)
        rows, dropped = labelled_rows(box_ann.get_data(), np.asarray(depth_ann.get_data()), T, K_shot, W, H, stage, geo)
        icu.write_sample(img_dir, lab_dir, stem, bgr, [])
        (lab_dir / f"{stem}.txt").write_text("".join(" ".join(
            (str(v) if isinstance(v, int) else f"{v:.6f}") for v in r) + "\n" for r in rows))
        if k % ARGS.vis_every == 0:
            icu.cv2.imwrite(str(vis_dir / f"{stem}.png"), draw_pose_vis(bgr, rows, W, H))
        n_vis = sum(1 for r in rows for j in range(3) if r[7 + 3 * j] == 2)
        meta.writerow([stem, *extra, *np.round(T[:3, 3], 4), len(rows), dropped, n_vis])
        return len(rows)

    focal_attr = cam.GetFocalLengthAttr()
    f0 = float(focal_attr.Get())
    h_ap = float(cam.GetHorizontalApertureAttr().Get())
    fx0 = intrinsics(f0, h_ap, W, H)[0]
    lengths = [float(b["length"]) for b in json.loads(BERRIES_JSON.read_text())["berries"] if b.get("length")]
    L_ref = float(np.median(lengths)) if lengths else 0.035
    if ARGS.view_mode == "aim":
        print(f"시점 | aim: 표준 딸기 길이 {L_ref * 1000:.1f} mm 축 {ARGS.aim_px[0]:.0f}~{ARGS.aim_px[1]:.0f} px (줌 전 fx {fx0:.1f})")

    def aim_view(rz, T_op, centers, path_idx):
        """운용 시점 줌 전 한 장 → 보이는 딸기 하나를 겨눠 확대한 (자세, 설명, K). 없으면 운용 시점 그대로."""
        focal_attr.Set(f0)
        render(T_op)
        data = box_ann.get_data()
        rows = [(str(p), float(b["occlusionRatio"]), int(b["x_min"]), int(b["y_min"]), int(b["x_max"]) + 1, int(b["y_max"]) + 1)
                for b, p in zip(data["data"], data["info"]["primPaths"])]
        pick = pick_visible(rows, path_idx, W, H, 1, rz.rng)
        if not pick:
            return T_op, ":op", K
        j = pick[0]
        depth = float(np.linalg.norm(centers[j] - T_op[:3, 3]))
        px = float(np.exp(rz.uniform(np.log(ARGS.aim_px[0]), np.log(ARGS.aim_px[1]))))
        scale = float(np.clip(focal_scale(depth, fx0, L_ref, px), 1.0, AIM_MAX_ZOOM))
        aim = centers[j] + np.array([rz.uniform(-1, 1) for _ in range(3)]) * AIM_JITTER_M
        focal_attr.Set(f0 * scale)
        return aim_pose(T_op, aim), f":aim{px:.0f}px:z{scale:.2f}", intrinsics(f0 * scale, h_ap, W, H)

    meta_path = out / f"meta_{split}.csv"
    with open(meta_path, "w", newline="") as fm:
        meta = csv.writer(fm)
        k = 0
        if test:
            write_test_yaml(out)
            meta.writerow(["stem", "zone", "side", "pose", "light", "x", "y", "z", "n_gt", "n_dropped", "n_kpt_visible"])
            # 원래 배치(자리마다 같은 변형 이름)를 새 prim 경로에 다시 놓는다. 같은 경로에서 참조만 바꾸면 렌더러가
            # 바뀌기 전 딸기를 그려 라벨(새 딸기 세트)과 화면이 어긋난다 (2026-12-15 sim_synth_v2/test 에서 확인).
            files = fixed_variant_files([[r.assetPath for spec in s.GetPrimStack()
                                          for r in spec.referenceList.GetAddedOrExplicitItems() if r.assetPath]
                                         for s in slots], VARIANTS_DIR)
            missing = sorted({str(f) for f in files if not f.exists()})
            if missing:
                raise SystemExit(f"변형 파일이 없다: {missing[:3]} …")
            assign_plants(stage, slots, files, "fixed")
            print(f"장면 | 원래 배치 {len(files)}자리 → {VARIANTS_DIR} | 열매 라벨 {prepare_scene()}")
            base = [(a, b) for group in light for a, b in group]
            views = build_views()[:ARGS.limit] if ARGS.limit else build_views()
            for v in views:
                icu.set_light_scale(base, v.light)
                T = v.t_world_base @ fk(v.joints_rad) @ t_link6_cam
                n = shoot(v.stem, T, k, meta, [v.zone_id, v.side, v.pose_index, v.light])
                k += 1
                print(f"촬영 | {k}/{len(views)} {v.stem} 정답 {n}")
        else:
            write_yaml(out)
            meta.writerow(["stem", "scene", "where", "light_json", "x", "y", "z", "n_gt", "n_dropped", "n_kpt_visible"])
            for s in range(ARGS.scenes):
                rz = Randomizer(seed * 100003 + s)
                assign_plants(stage, slots, rz.plant_assignment(len(slots), variants), f"s{s:04d}")
                n_berries = prepare_scene()
                for berry in berry_prims(stage):
                    t = rz.berry_tint(ripe_map[icu.berry_file(berry)])
                    set_berry_material(berry, t["tint"], t["clearcoat"])
                for attr, base in surfaces:
                    attr.Set(Gf.Vec3f(*(np.asarray(base) * rz.uniform(1 - SURFACE_JITTER, 1 + SURFACE_JITTER)).tolist()))
                lz = rz.light()
                apply_light(light, lz)
                centers = berry_centers_world(stage, geo)
                path_idx = {str(b.GetPath()): i for i, b in enumerate(berry_prims(stage))}
                for vi in range(ARGS.views):
                    stem = f"syn_{split}_{s:04d}_{vi:02d}"
                    if ARGS.view_mode == "aim":
                        T_op, where = op_camera(rz, plan, t_link6_cam, fk)
                        T, how, K_shot = aim_view(rz, T_op, centers, path_idx)
                        n = shoot(stem, T, k, meta, [s, where + how, json.dumps(lz)], None, K_shot)
                        focal_attr.Set(f0)
                    else:
                        T, where, fallback = random_camera(rz, plan, t_link6_cam, fk, centers, K, W, H)
                        n = shoot(stem, T, k, meta, [s, where, json.dumps(lz)], fallback)
                    k += 1
                print(f"장면 | {s + 1}/{ARGS.scenes} 열매 {n_berries} 마지막 시점 정답 {n}")
    rep.orchestrator.wait_until_complete()
    print(f"완료 | {out} ({k}장)")


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
