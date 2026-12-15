"""온실 운용 화면 캡처 (카메라만, headless): 구역 정지 위치 × 관측 자세 × 조명 = 288장 + YOLO 정답.

- 장면: world/1m_test_v2_zones.usda (실제 수확 월드 = 1m_test_v2.usd + 베드 +0.3 m + 그리퍼 교체).
  로봇(M0609·NovaCarter)과 OmniGraph(ROS 그래프)는 해상도·장착 변환을 읽은 뒤 끈다.
- 시점: greenhouse_views.build_views() — 운용 코드 zone_config 로 zones_v2.yaml 을 읽은 정지 위치·관측 자세 그대로.
  카메라 = m0609_base(정지 위치, BASE_Z, yaw) · FK(link_6, 관측 자세) · (link_6 → 카메라, 월드 USD 에서 읽음).
- 정답: /World/Farm 의 모든 v2 열매에 berries.json ripe 라벨 → Replicator bounding_box_2d_tight
  (제외 기준은 domain_gap/sim_capture_math.yolo_rows). 원래 모종 열매가 보이면 멈춘다.
- 출력: <out>/images/test/<stem>.png, labels/test/<stem>.txt, sim_greenhouse.yaml, capture_meta.csv,
  vis/<stem>.png (조명 1.0 시점만). stem = sim_<구역>_<방향>_v<n> → 묶음 = 정지 위치·방향 16개.

실행: ./run_capture.sh [--limit K] [--zones aisle0_z1,aisle1_z2] [--out 폴더]
"""

from pathlib import Path
import argparse
import csv
import os
import sys

_parser = argparse.ArgumentParser()
_parser.add_argument("--limit", type=int, default=None, help="시점 수 제한 (점검용)")
_parser.add_argument("--zones", default=None, help="이 구역만 (쉼표로 구분, 예: aisle0_z1,aisle2_z2)")
_parser.add_argument("--out", default=None, help="출력 폴더 (기본 $STRAWBERRY_ML_DATA/datasets/sim_greenhouse)")
_parser.add_argument("--rt-subframes", type=int, default=16, help="시점마다 렌더 부프레임 수 (RTX 수렴)")
ARGS, _ = _parser.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage, open_stage  # noqa: E402
from omni.kit.viewport.utility import get_active_viewport  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "domain_gap"))
import isaac_capture_utils as icu  # noqa: E402
from greenhouse_views import build_views  # noqa: E402
from sim_capture_math import ripe_by_berry_file, yolo_rows  # noqa: E402

WORLD_USD = icu.COBOT3_DIR / "world" / "1m_test_v2_zones.usda"
ROBOT_PRIM_PATH = "/World/M0609"
CARTER_PRIM_PATH = "/World/NovaCarter"
LINK6_PRIM_PATH = f"{ROBOT_PRIM_PATH}/link_6"
CAMERA_PRIM_PATH = f"{ROBOT_PRIM_PATH}/angle_bracket/realsense_d455/RSD455/Camera_OmniVision_OV9782_Color"
FARM_PRIM_PATH = "/World/Farm"
GAP_CAMERA_PATH = "/World/GapCamera"


def main() -> None:
    data_root = Path(os.environ.get("STRAWBERRY_ML_DATA", Path.home() / "strawberry_ml")).expanduser()
    out = Path(ARGS.out).expanduser() if ARGS.out else data_root / "datasets" / "sim_greenhouse"
    img_dir, lab_dir, vis_dir = out / "images" / "test", out / "labels" / "test", out / "vis"
    for d in (img_dir, lab_dir, vis_dir):
        d.mkdir(parents=True, exist_ok=True)

    views = build_views()
    if ARGS.zones:
        keep = set(ARGS.zones.split(","))
        unknown = keep - {v.zone_id for v in views}
        if unknown:
            raise SystemExit(f"없는 구역: {sorted(unknown)}")
        views = [v for v in views if v.zone_id in keep]
    if ARGS.limit is not None:
        views = views[:ARGS.limit]
    ripe_map = ripe_by_berry_file(icu.BERRIES_JSON)

    open_stage(str(WORLD_USD))
    stage = get_current_stage()
    W, H = icu.render_resolution(stage)
    t_link6_cam = icu.link6_to_camera(stage, LINK6_PRIM_PATH, CAMERA_PRIM_PATH)
    fk = icu.make_fk()
    cam = icu.make_camera(stage, CAMERA_PRIM_PATH, GAP_CAMERA_PATH)
    graphs = icu.deactivate_graphs(stage)
    print(f"장면 | 그래프 {len(graphs)}개 끔")
    get_active_viewport().camera_path = GAP_CAMERA_PATH
    for path in (ROBOT_PRIM_PATH, CARTER_PRIM_PATH):
        prim = stage.GetPrimAtPath(path)
        if prim:
            prim.SetActive(False)
    light_attrs = icu.lights(stage)
    print(f"장면 | 조명 {len(light_attrs)}개")

    farm = stage.GetPrimAtPath(FARM_PRIM_PATH)
    shown = icu.visible_original_fruits(farm)
    if shown:
        raise SystemExit(f"원래 모종 열매가 보임 (정답 없는 딸기가 됨) {len(shown)}개: {shown[:5]} …")
    print(f"장면 | 열매 라벨 {icu.label_berries(farm, ripe_map)}개")

    rp = rep.create.render_product(GAP_CAMERA_PATH, (W, H))
    rgb_ann = rep.AnnotatorRegistry.get_annotator("rgb")
    box_ann = rep.AnnotatorRegistry.get_annotator("bounding_box_2d_tight", init_params={"semanticTypes": ["class"]})
    rgb_ann.attach(rp)
    box_ann.attach(rp)

    icu.dataset_yaml(out, "sim_greenhouse")
    with open(out / "capture_meta.csv", "w", newline="") as fm:
        meta = csv.writer(fm)
        meta.writerow(["stem", "zone", "side", "pose", "light", "x", "y", "z", "qw", "qx", "qy", "qz", "n_gt", "n_dropped"])
        for k, v in enumerate(views):
            T = v.t_world_base @ fk(v.joints_rad) @ t_link6_cam
            icu.set_pose(cam, T)
            icu.set_light_scale(light_attrs, v.light)
            rep.orchestrator.step(rt_subframes=ARGS.rt_subframes, delta_time=0.0)
            boxes = icu.bbox_dicts(box_ann.get_data())
            rows = yolo_rows(boxes, W, H)
            bgr = icu.rgba_to_bgr(rgb_ann.get_data())
            icu.write_sample(img_dir, lab_dir, v.stem, bgr, rows)
            if v.light == 1.0:
                icu.cv2.imwrite(str(vis_dir / f"{v.stem}.png"), icu.draw_vis(bgr, rows, W, H))
            meta.writerow([v.stem, v.zone_id, v.side, v.pose_index, v.light, *np.round(T[:3, 3], 5),
                           *[round(x, 6) for x in icu.pose_quat(T)], len(rows), len(boxes) - len(rows)])
            print(f"촬영 | {k + 1}/{len(views)} {v.stem} 카메라 {np.round(T[:3, 3], 3)} 조명 {v.light} "
                  f"정답 {len(rows)} (제외 {len(boxes) - len(rows)})")
    icu.set_light_scale(light_attrs, 1.0)
    rep.orchestrator.wait_until_complete()
    print(f"완료 | {out}")


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
