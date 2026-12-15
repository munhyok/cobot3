"""Isaac 시뮬 정답 세트 캡처 (카메라만, headless): 모종 변형마다 시점 8장 + YOLO 정답.

- 장면: isaac/world/strawberry_view_world.usd 에서 로봇·원래 모종을 끄고, 모종 변형 하나를 (PLANT_X, 0, PLANT_Z) 에 세운다.
- 카메라: 로봇 VIEW_DEG 자세에서 D455 컬러 카메라가 있던 자리에 새 카메라 /World/GapCamera 를 둔다
  (자세 = FK(link_6) · 장착 변환, strawberry_plants_world.py 와 같은 계산. 그 파일은 import 하면 앱이 떠서 식만 옮겼다).
  렌즈 속성은 원래 카메라 prim 에서 복사하고, 해상도는 월드의 카메라 ROS 그래프에서 읽는다.
- 그리퍼 가림은 일부러 뺀다: 학습 실사 사진에도 그리퍼가 없어서 순수한 실사↔시뮬 차이만 재기 위해서다.
- 정답: 변형의 열매 prim(.../Variant/Truss_k/Fruit_j/Berry) 에 berries.json 의 ripe 로 class 라벨 → Replicator bounding_box_2d_tight.
  원래 모종의 열매가 하나라도 보이면 (정답 없는 딸기가 됨) 멈춘다.
- 출력: <out>/images/test/<stem>.png, labels/test/<stem>.txt, sim_gap.yaml, capture_meta.csv, vis/<stem>.png

공용 Isaac 함수는 isaac_capture_utils.py (sim_adapt/capture_greenhouse.py 와 같이 씀).

실행: ./run_capture.sh [--seed 0] [--shard i/N] [--limit K] [--out 폴더]
"""

from pathlib import Path
import argparse
import csv
import os
import sys

_parser = argparse.ArgumentParser()
_parser.add_argument("--seed", type=int, default=0, help="시점·조명 난수 seed")
_parser.add_argument("--shard", default=None, help="i/N: 모종 변형을 N 개로 나눈 것 중 i 번째 (0 기반)")
_parser.add_argument("--limit", type=int, default=None, help="변형 수 제한 (점검용)")
_parser.add_argument("--out", default=None, help="출력 폴더 (기본 $STRAWBERRY_ML_DATA/datasets/sim_gap)")
_parser.add_argument("--rt-subframes", type=int, default=16, help="시점마다 렌더 부프레임 수 (RTX 수렴)")
ARGS, _ = _parser.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage, open_stage  # noqa: E402
from omni.kit.viewport.utility import get_active_viewport  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import isaac_capture_utils as icu  # noqa: E402
from sim_capture_math import image_stem, ripe_by_berry_file, shard, view_poses, yolo_rows  # noqa: E402

# ============================================================
# 상수 (strawberry_plants_world.py 와 같은 값)
# ============================================================
HOTEASIK_DIR = Path(__file__).resolve().parents[1]
COBOT3_DIR = HOTEASIK_DIR.parents[2]
WORLD_USD = HOTEASIK_DIR / "isaac" / "world" / "strawberry_view_world.usd"
VARIANTS_DIR = COBOT3_DIR / "world" / "variants" / "v2"

ROBOT_PRIM_PATH = "/World/m0609_rg2_d455"
LINK6_PRIM_PATH = f"{ROBOT_PRIM_PATH}/link_6"
CAMERA_PRIM_PATH = f"{ROBOT_PRIM_PATH}/angle_bracket/realsence_d455/RSD455/Camera_OmniVision_OV9782_Color"
ORIGINAL_PLANT_PRIM_PATH = "/World/Strawberry"
PLANT_PRIM_PATH = "/World/Plants/Plant_0"
GAP_CAMERA_PATH = "/World/GapCamera"
PLANT_X = 0.85
PLANT_Z = 0.6
VIEW_DEG = [0, 0, 90, 0, 0, 90]


def place_variant(stage, path: Path):
    """원본 place_plants 와 같은 방식으로 변형을 Plant_0 에 참조해 세운다."""
    plant = UsdGeom.Xform.Define(stage, PLANT_PRIM_PATH)
    plant.GetPrim().GetReferences().AddReference(str(path))
    ops = [op for op in plant.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeTranslate]
    (ops[0] if ops else plant.AddTranslateOp()).Set(Gf.Vec3d(PLANT_X, 0.0, PLANT_Z))
    return plant.GetPrim()


def main() -> None:
    data_root = Path(os.environ.get("STRAWBERRY_ML_DATA", Path.home() / "strawberry_ml")).expanduser()
    out = Path(ARGS.out).expanduser() if ARGS.out else data_root / "datasets" / "sim_gap"
    img_dir, lab_dir, vis_dir = out / "images" / "test", out / "labels" / "test", out / "vis"
    for d in (img_dir, lab_dir, vis_dir):
        d.mkdir(parents=True, exist_ok=True)

    all_variants = sorted(VARIANTS_DIR.glob("strawberry_plant_*.usd"))
    variants = shard(all_variants, ARGS.shard)
    if ARGS.limit is not None:
        variants = variants[:ARGS.limit]
    order = {p.name: i for i, p in enumerate(all_variants)}
    ripe_map = ripe_by_berry_file(icu.BERRIES_JSON)

    open_stage(str(WORLD_USD))
    stage = get_current_stage()
    W, H = icu.render_resolution(stage)
    # 로봇은 월드 원점·회전 없음 (원본 월드 모종 0 과 같음)
    t_world_cam = icu.make_fk()(np.radians(VIEW_DEG)) @ icu.link6_to_camera(stage, LINK6_PRIM_PATH, CAMERA_PRIM_PATH)
    print(f"카메라 | 월드 위치 {np.round(t_world_cam[:3, 3], 4)} m")
    cam = icu.make_camera(stage, CAMERA_PRIM_PATH, GAP_CAMERA_PATH)
    # 로봇 카메라를 쓰는 ROS 그래프·뷰포트가 로봇을 끈 뒤 오류를 내지 않게: 그래프를 끄고 뷰포트는 새 카메라로
    icu.deactivate_graphs(stage)
    get_active_viewport().camera_path = GAP_CAMERA_PATH
    stage.GetPrimAtPath(ROBOT_PRIM_PATH).SetActive(False)
    stage.GetPrimAtPath(ORIGINAL_PLANT_PRIM_PATH).SetActive(False)
    light_attrs = icu.lights(stage)

    rp = rep.create.render_product(GAP_CAMERA_PATH, (W, H))
    rgb_ann = rep.AnnotatorRegistry.get_annotator("rgb")
    box_ann = rep.AnnotatorRegistry.get_annotator("bounding_box_2d_tight", init_params={"semanticTypes": ["class"]})
    rgb_ann.attach(rp)
    box_ann.attach(rp)

    icu.dataset_yaml(out, "sim_gap")
    meta_path = out / f"capture_meta{'_' + ARGS.shard.replace('/', 'of') if ARGS.shard else ''}.csv"
    with open(meta_path, "w", newline="") as fm:
        meta = csv.writer(fm)
        meta.writerow(["stem", "variant", "view", "light", "x", "y", "z", "qw", "qx", "qy", "qz", "n_gt", "n_dropped"])
        for vi, path in enumerate(variants):
            plant = place_variant(stage, path)
            shown = icu.visible_original_fruits(plant)
            if shown:
                raise SystemExit(f"원래 모종 열매가 보임 (정답 없는 딸기가 됨) — {path.name}: {shown[:5]} …")
            n_berries = icu.label_berries(plant, ripe_map)
            print(f"모종 | {vi + 1}/{len(variants)} {path.name} (열매 {n_berries})")
            for view, (T, light) in enumerate(view_poses(t_world_cam, ARGS.seed + order[path.name])):
                icu.set_pose(cam, T)
                icu.set_light_scale(light_attrs, light)
                rep.orchestrator.step(rt_subframes=ARGS.rt_subframes, delta_time=0.0)
                boxes = icu.bbox_dicts(box_ann.get_data())
                rows = yolo_rows(boxes, W, H)
                stem = image_stem(path.name, view)
                bgr = icu.rgba_to_bgr(rgb_ann.get_data())
                icu.write_sample(img_dir, lab_dir, stem, bgr, rows)
                if view == 0:
                    icu.cv2.imwrite(str(vis_dir / f"{stem}.png"), icu.draw_vis(bgr, rows, W, H))
                meta.writerow([stem, path.name, view, light, *np.round(T[:3, 3], 5),
                               *[round(v, 6) for v in icu.pose_quat(T)], len(rows), len(boxes) - len(rows)])
                print(f"촬영 | {stem} 조명 {light} 정답 {len(rows)} (제외 {len(boxes) - len(rows)})")
            stage.RemovePrim(PLANT_PRIM_PATH)
    icu.set_light_scale(light_attrs, 1.0)
    rep.orchestrator.wait_until_complete()
    print(f"완료 | {out}")


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
