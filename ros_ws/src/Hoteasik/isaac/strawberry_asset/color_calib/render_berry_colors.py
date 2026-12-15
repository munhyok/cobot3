"""후보 딸기를 운용 고설 베드 월드에 매달아 운용 시점에서 렌더 (Isaac, headless).

- 월드 world/1m_test_v2_zones.usda, 로봇·차량·ROS 그래프 끔, 카메라 = 운용 시점 (sim_adapt/greenhouse_views.build_views,
  정지 위치 16 × 관측 자세 6 × 조명 3단계).
- 라운드 r 마다 변형 딸기 prim(…/Variant/…/Berry)을 끄고 형제 `Berry_r{r}` 를 같은 로컬 변환으로 만든 뒤
  후보 (i + r·step) mod K 를 참조한다. 같은 경로에서 참조만 바꾸면 렌더러가 갱신하지 않는 문제가 있어 라운드마다 새 이름을 쓴다.
- 라벨 class = cand_###. 박스는 Replicator bounding_box_2d_tight (보이는 픽셀, 가림 비율 포함).
- 공식 SDG 예제처럼 시작 전에 몇 번 렌더해 재질을 올리고, rt_subframes 16.

출력 <out>/images/<stem>.png, boxes/<stem>.json {"light", "boxes": [[cand, x1, y1, x2, y2, occ], …]}, meta.json
  meta.candidates[k] = {file, ripeness, ripe, length, albedo_lin (텍스처 linear RGB 중앙값)}
--save-seg (실측 분포 검증, ~/strawberry_ml/berry_real/render_measure.py 가 읽음):
  seg/<stem>.png  uint16, 딸기 n 의 보이는 픽셀 = n (0 = 배경). Replicator instance_id_segmentation 을 딸기 prim 단위로 합침.
  seg/<stem>.json {n: {cand, calyx_uv, tip_uv, occlusion, touches_border}} — 꼭지 = Body 로컬 (0,0,0) (어깨 중심),
  끝점 = (0,0,extent z 최대) 를 sim_adapt/synth_math.project 로 투영 (berry_shape 좌표: +Z = 꼭지→끝).

실행: color_calib/run_render.sh --berries <후보 폴더> --out <출력 폴더> [--rounds 3] [--lights 1.0 0.6 1.4] [--limit N] [--zoom 4.5 --aim 2]
"""
from pathlib import Path
import argparse
import json
import sys

_p = argparse.ArgumentParser()
_p.add_argument("--berries", required=True)
_p.add_argument("--out", required=True)
_p.add_argument("--rounds", type=int, default=3)
_p.add_argument("--lights", type=float, nargs="+", default=[1.0, 0.6, 1.4])
_p.add_argument("--limit", type=int, default=None, help="라운드당 시점 수 제한 (점검용)")
_p.add_argument("--rt-subframes", type=int, default=16)
_p.add_argument("--warmup", type=int, default=3)
_p.add_argument("--zoom", type=float, default=1.0,
                help="초점거리 배율 (시점·조명 그대로). 렌더 딸기 크기를 실사 픽셀 크기에 맞출 때 (calib_math.zoom_for)")
_p.add_argument("--aim", type=int, default=0,
                help="시점마다 줌 전 한 장에서 실제로 보이는 딸기 N 개를 골라, 카메라 위치는 그대로 두고 겨눠 찍는다 (실사 근접 촬영처럼)")
_p.add_argument("--target-px", type=float, default=123.0,
                help="--aim 때 ripe 표준 길이(후보 ripe 길이 중앙값) 딸기의 축 픽셀 — 실사 ripe 축 중앙값 123 px (berry_real 모양 필터 통과)")
_p.add_argument("--seed", type=int, default=0, help="--aim 딸기 고르기 난수")
_p.add_argument("--save-seg", action="store_true", help="딸기별 분할 마스크 + 꼭지·끝점 투영 저장 (모양 검증용)")
ARGS, _ = _p.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from isaacsim.core.utils.semantics import add_labels  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage, open_stage  # noqa: E402
from omni.kit.viewport.utility import get_active_viewport  # noqa: E402
from pxr import Usd, UsdGeom  # noqa: E402

HOTEASIK = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(HOTEASIK / "sim_adapt"), str(HOTEASIK / "domain_gap"), str(Path(__file__).resolve().parent)]
import isaac_capture_utils as icu  # noqa: E402
from calib_math import aim_pose, focal_scale, pick_visible, srgb_to_linear  # noqa: E402
from greenhouse_views import build_views  # noqa: E402
from synth_math import intrinsics, project  # noqa: E402

WORLD_USD = icu.COBOT3_DIR / "world" / "1m_test_v2_zones.usda"
ROBOT, CARTER = "/World/M0609", "/World/NovaCarter"
LINK6 = f"{ROBOT}/link_6"
CAMERA = f"{ROBOT}/angle_bracket/realsense_d455/RSD455/Camera_OmniVision_OV9782_Color"
FARM = "/World/Farm"
GAP_CAMERA = "/World/GapCamera"


def variant_berries(stage) -> list:
    out = []
    it = iter(Usd.PrimRange(stage.GetPrimAtPath(FARM)))
    for prim in it:
        if prim.GetName() == "Berry" and "/Variant/" in str(prim.GetPath()):
            it.PruneChildren()
            out.append(prim)
    return out


def albedo_lin(berries_dir: Path, file: str) -> list:
    tex = berries_dir / "textures" / file.replace(".usd", "_albedo.png")
    rgb = icu.cv2.imread(str(tex))[:, :, ::-1].reshape(-1, 3) / 255.0
    return np.median(srgb_to_linear(rgb), axis=0).round(5).tolist()


def _axis_world(berry: Usd.Prim) -> np.ndarray:
    """딸기 Body 의 꼭지 (0,0,0) 와 끝점 (0,0,z 최대) 월드 좌표 (2,3)."""
    body = berry.GetChild("Body")
    ext = UsdGeom.Mesh(body).GetExtentAttr().Get()
    local = np.array([[0.0, 0.0, 0.0, 1.0], [0.0, 0.0, float(ext[1][2]), 1.0]])
    return (local @ icu.usd_world_matrix(body).T)[:, :3]


def save_seg(seg_dir: Path, stem: str, seg_data: dict, box_data: dict, placed: list, T_cam, K_int) -> None:
    ids = np.asarray(seg_data["data"])
    id2path = {int(k): str(v) for k, v in seg_data["info"]["idToLabels"].items()}
    occ = {str(p): float(b["occlusionRatio"]) for b, p in zip(box_data["data"], box_data["info"].get("primPaths", []))}
    index = np.zeros(ids.shape[:2], np.uint16)
    entries = {}
    n = 0
    for prim, k in placed:
        base = str(prim.GetPath())
        sel = [i for i, pth in id2path.items() if pth == base or pth.startswith(base + "/")]
        m = np.isin(ids, sel) if sel else np.zeros(ids.shape[:2], bool)
        if not m.any():
            continue
        n += 1
        index[m] = n
        uv, _ = project(T_cam, K_int, _axis_world(prim))
        edge = bool(m[0].any() or m[-1].any() or m[:, 0].any() or m[:, -1].any())
        entries[n] = dict(cand=k, calyx_uv=uv[0].round(2).tolist(), tip_uv=uv[1].round(2).tolist(),
                          occlusion=occ.get(base), touches_border=edge)
    icu.cv2.imwrite(str(seg_dir / f"{stem}.png"), index)
    (seg_dir / f"{stem}.json").write_text(json.dumps(entries))


def main() -> None:
    bdir = Path(ARGS.berries).expanduser().resolve()
    out = Path(ARGS.out).expanduser()
    (out / "images").mkdir(parents=True, exist_ok=True)
    (out / "boxes").mkdir(parents=True, exist_ok=True)
    meta = json.loads((bdir / "berries.json").read_text())
    cands = [dict(file=b["file"], ripeness=b["ripeness"], ripe=b["ripe"], length=b.get("length"),
                  albedo_lin=albedo_lin(bdir, b["file"])) for b in meta["berries"]]
    K = len(cands)

    open_stage(str(WORLD_USD))
    stage = get_current_stage()
    W, H = icu.render_resolution(stage)
    t_cam = icu.link6_to_camera(stage, LINK6, CAMERA)
    fk = icu.make_fk()
    cam = icu.make_camera(stage, CAMERA, GAP_CAMERA)
    if ARGS.zoom != 1.0:
        fa = cam.GetFocalLengthAttr()
        fa.Set(float(fa.Get()) * ARGS.zoom)  # 아래 K_int 도 이 값으로 읽으므로 seg 투영과 일치
    icu.deactivate_graphs(stage)
    get_active_viewport().camera_path = GAP_CAMERA
    for p in (ROBOT, CARTER):
        if stage.GetPrimAtPath(p):
            stage.GetPrimAtPath(p).SetActive(False)
    light_attrs = icu.lights(stage)
    slots = variant_berries(stage)
    locals_ = [UsdGeom.Xformable(p).GetLocalTransformation() for p in slots]
    parents = [p.GetParent().GetPath() for p in slots]
    for p in slots:
        p.SetActive(False)
    print(f"장면 | 해상도 {W}x{H} | 딸기 자리 {len(slots)} | 후보 {K} | 줌 {ARGS.zoom} (초점 {cam.GetFocalLengthAttr().Get():.2f})")

    rp = rep.create.render_product(GAP_CAMERA, (W, H))
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    box = rep.AnnotatorRegistry.get_annotator("bounding_box_2d_tight", init_params={"semanticTypes": ["class"]})
    rgb.attach(rp)
    box.attach(rp)
    seg = None
    K_int = None
    if ARGS.save_seg:
        (out / "seg").mkdir(parents=True, exist_ok=True)
        seg = rep.AnnotatorRegistry.get_annotator("instance_id_segmentation", init_params={"colorize": False})
        seg.attach(rp)
        src_cam = UsdGeom.Camera(stage.GetPrimAtPath(GAP_CAMERA))  # 로봇은 꺼져 있어 렌즈를 복사한 카메라에서 읽는다
        K_int = intrinsics(src_cam.GetFocalLengthAttr().Get(), src_cam.GetHorizontalApertureAttr().Get(), W, H)
    cam_attr = cam.GetFocalLengthAttr()
    f0 = float(cam_attr.Get()) / ARGS.zoom  # 줌 전 초점거리
    fx0 = intrinsics(f0, cam.GetHorizontalApertureAttr().Get(), W, H)[0]
    ripe_len = [c["length"] for c in cands if c["ripe"] and c.get("length")]
    L_ref = float(np.median(ripe_len)) if ripe_len else 0.042
    rng = np.random.default_rng(ARGS.seed)

    def set_focal(f: float) -> None:
        nonlocal K_int
        cam_attr.Set(float(f))
        if seg is not None:
            K_int = intrinsics(float(f), cam.GetHorizontalApertureAttr().Get(), W, H)

    def visible_rows(T_cam, placed: list) -> list:
        """줌 전 한 장을 렌더해 박스 [(prim 경로, 가림, x1, y1, x2, y2)] 만 읽는다 (저장 안 함)."""
        icu.set_pose(cam, T_cam)
        rep.orchestrator.step(rt_subframes=ARGS.rt_subframes, delta_time=0.0)
        d = box.get_data()
        paths = d["info"].get("primPaths", [])
        return [(str(p), float(b["occlusionRatio"]), int(b["x_min"]), int(b["y_min"]), int(b["x_max"]) + 1, int(b["y_max"]) + 1)
                for b, p in zip(d["data"], paths)]

    def shoot(T_cam, stem: str, light: float, placed: list) -> int:
        icu.set_pose(cam, T_cam)
        rep.orchestrator.step(rt_subframes=ARGS.rt_subframes, delta_time=0.0)
        data = box.get_data()
        id2 = {int(k): (val.get("class", "") if isinstance(val, dict) else str(val))
               for k, val in data["info"]["idToLabels"].items()}
        rows = []
        for b in data["data"]:
            lab = id2.get(int(b["semanticId"]), "")
            if lab.startswith("cand_"):
                rows.append([int(lab[5:]), int(b["x_min"]), int(b["y_min"]), int(b["x_max"]) + 1, int(b["y_max"]) + 1,
                             round(float(b["occlusionRatio"]), 3)])
        icu.cv2.imwrite(str(out / "images" / f"{stem}.png"), icu.rgba_to_bgr(rgb.get_data()))
        (out / "boxes" / f"{stem}.json").write_text(json.dumps({"light": light, "boxes": rows}))
        if seg is not None:
            save_seg(out / "seg", stem, seg.get_data(), data, placed, T_cam, K_int)
        return 1
    views = [v for v in build_views() if any(abs(v.light - l) < 1e-6 for l in ARGS.lights)]
    if ARGS.limit:
        views = views[:ARGS.limit]
    step = max(1, K // max(ARGS.rounds, 1) + 1)
    n_img = 0
    for r in range(ARGS.rounds):
        for parent in set(parents):
            for child in stage.GetPrimAtPath(parent).GetChildren():
                if child.GetName().startswith("Berry_r"):
                    stage.RemovePrim(child.GetPath())
        placed = []
        for i, (parent, local) in enumerate(zip(parents, locals_)):
            k = (i + r * step) % K
            x = UsdGeom.Xform.Define(stage, parent.AppendChild(f"Berry_r{r}"))
            x.AddTransformOp().Set(local)
            x.GetPrim().GetReferences().AddReference(str(bdir / cands[k]["file"]))
            add_labels(x.GetPrim(), labels=[f"cand_{k:03d}"], instance_name="class")
            placed.append((x.GetPrim(), k))
        for _ in range(ARGS.warmup):
            rep.orchestrator.step(rt_subframes=4, delta_time=0.0)
        centers = np.array([_axis_world(p).mean(axis=0) for p, _ in placed])
        for v in views:
            icu.set_light_scale(light_attrs, v.light)
            T_view = v.t_world_base @ fk(v.joints_rad) @ t_cam
            if ARGS.aim > 0:
                set_focal(f0)
                path_idx = {str(p.GetPath()): j for j, (p, _) in enumerate(placed)}
                for j in pick_visible(visible_rows(T_view, placed), path_idx, W, H, ARGS.aim, rng):
                    T_cam = aim_pose(T_view, centers[j])
                    set_focal(f0 * focal_scale(float(np.linalg.norm(centers[j] - T_view[:3, 3])), fx0, L_ref, ARGS.target_px))
                    n_img += shoot(T_cam, f"r{r}_{v.stem}_a{j}", v.light, placed)
            else:
                n_img += shoot(T_view, f"r{r}_{v.stem}", v.light, placed)
        print(f"라운드 | {r + 1}/{ARGS.rounds} 시점 {len(views)} 누적 {n_img}장")
    rep.orchestrator.wait_until_complete()
    (out / "meta.json").write_text(json.dumps({"berries": str(bdir), "world": str(WORLD_USD), "rounds": ARGS.rounds,
                                               "lights": ARGS.lights, "zoom": ARGS.zoom, "aim": ARGS.aim, "seed": ARGS.seed,
                                               "target_px": ARGS.target_px if ARGS.aim else None,
                                               "candidates": cands}, indent=1))
    print(f"완료 | {out} ({n_img}장)")


if __name__ == "__main__":
    try:
        main()
    except BaseException:
        import traceback
        traceback.print_exc()  # simulation_app.close() 가 프로세스를 끝내 예외가 안 보이는 것을 막는다
        sys.stdout.flush(); sys.stderr.flush()
        raise
    finally:
        simulation_app.close()
