"""Isaac 캡처 공용 함수 (domain_gap/capture_sim_gt.py, sim_adapt/capture_greenhouse.py 가 같이 쓴다).

SimulationApp 을 띄운 **뒤에** import 해야 한다 (pxr·Replicator·Lula 를 쓴다).
"""
from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
from isaacsim.core.utils.semantics import add_labels
from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver
from pxr import Gf, Usd, UsdGeom, UsdLux

COBOT3_DIR = Path(__file__).resolve().parents[4]
M0609_DIR = COBOT3_DIR / "isaac_ws" / "isaacpjt" / "M0609"
URDF_PATH = M0609_DIR / "robot" / "m0609_rg2.urdf"
DESCRIPTION_PATH = M0609_DIR / "descriptor" / "m0609_robot_description.yaml"
BERRIES_JSON = COBOT3_DIR / "world" / "strawberries" / "berries.json"
LINK6_FRAME = "link_6"
LENS_ATTRS = ("focalLength", "horizontalAperture", "verticalAperture", "horizontalApertureOffset",
              "verticalApertureOffset", "clippingRange", "projection")
RENDER_PRODUCT_NODE = "isaacsim.core.nodes.IsaacCreateRenderProduct"
CLASS_ID = {"ripe": 0, "unripe": 1}
NAMES = {0: "ripe", 1: "unripe"}
VIS_COLOR = {0: (0, 0, 255), 1: (0, 200, 0)}  # BGR: ripe 빨강, unripe 초록


def usd_world_matrix(prim: Usd.Prim) -> np.ndarray:
    """prim 의 월드 변환 4x4 (열벡터 규칙). Gf 는 행벡터 규칙이라 전치한다."""
    return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T


def link6_to_camera(stage: Usd.Stage, link6_path: str, camera_path: str) -> np.ndarray:
    """link_6 → 카메라(USD 축) 고정 변환 (같은 강체 사슬이라 관절 상태와 무관)."""
    for p in (link6_path, camera_path):
        if not stage.GetPrimAtPath(p):
            raise SystemExit(f"prim 이 없음: {p}")
    return np.linalg.inv(usd_world_matrix(stage.GetPrimAtPath(link6_path))) @ \
        usd_world_matrix(stage.GetPrimAtPath(camera_path))


def make_fk():
    """관절(rad, 6개) → m0609_base 기준 link_6 자세 4×4 를 돌려주는 함수."""
    solver = LulaKinematicsSolver(robot_description_path=str(DESCRIPTION_PATH), urdf_path=str(URDF_PATH))

    def fk(joints_rad) -> np.ndarray:
        pos, rot = solver.compute_forward_kinematics(LINK6_FRAME, np.asarray(joints_rad, dtype=float))
        T = np.eye(4)
        T[:3, :3] = rot
        T[:3, 3] = pos
        return T
    return fk


def render_resolution(stage: Usd.Stage) -> tuple[int, int]:
    """월드 카메라 그래프의 render product 노드에서 (width, height).
    노드가 여러 개면 모두 같은 크기여야 하고, 다르면 RGB/Color 이름이 든 것을 쓴다. 정할 수 없으면 종료 (추측 금지)."""
    found = []
    for prim in stage.Traverse():
        node_type = prim.GetAttribute("node:type")
        if node_type and node_type.Get() == RENDER_PRODUCT_NODE:
            w, h = prim.GetAttribute("inputs:width").Get(), prim.GetAttribute("inputs:height").Get()
            if w is not None and h is not None:
                found.append((str(prim.GetPath()), int(w), int(h)))
    sizes = {(w, h) for _, w, h in found}
    if len(sizes) > 1:
        found = [f for f in found if any(k in f[0].lower() for k in ("rgb", "color"))]
        sizes = {(w, h) for _, w, h in found}
    if len(sizes) != 1:
        raise SystemExit(f"카메라 해상도를 정할 수 없음 (render product 노드: {found})")
    print(f"카메라 | 해상도 {found[0][1]}x{found[0][2]} ({found[0][0]})")
    return found[0][1], found[0][2]


def deactivate_graphs(stage: Usd.Stage) -> list[str]:
    """OmniGraph(ROS 그래프 등)를 모두 끈다. 로봇을 끈 뒤 그래프가 오류를 내지 않게. 끈 경로 목록."""
    paths = [str(p.GetPath()) for p in stage.Traverse() if p.GetTypeName() == "OmniGraph"]
    for path in paths:
        stage.GetPrimAtPath(path).SetActive(False)
    return paths


def make_camera(stage: Usd.Stage, src_camera_path: str, new_path: str) -> UsdGeom.Camera:
    """원래 카메라의 렌즈 속성을 복사한 새 카메라 (변환은 transform op 하나)."""
    src = stage.GetPrimAtPath(src_camera_path)
    cam = UsdGeom.Camera.Define(stage, new_path)
    for name in LENS_ATTRS:
        attr = src.GetAttribute(name)
        if attr and attr.HasAuthoredValue():
            cam.GetPrim().CreateAttribute(name, attr.GetTypeName()).Set(attr.Get())
    cam.AddTransformOp()
    return cam


def set_pose(cam: UsdGeom.Camera, T: np.ndarray) -> None:
    UsdGeom.Xformable(cam).GetOrderedXformOps()[0].Set(Gf.Matrix4d(np.asarray(T, float).T.tolist()))


def pose_quat(T: np.ndarray) -> tuple[float, float, float, float]:
    """4×4 → (qw, qx, qy, qz)."""
    q = Gf.Matrix3d(np.asarray(T)[:3, :3].T.tolist()).ExtractRotation().GetQuat()
    return (q.GetReal(), *q.GetImaginary())


def lights(stage: Usd.Stage) -> list[tuple[Usd.Attribute, float]]:
    """켜진 UsdLux 조명 세기 속성과 원래 값."""
    out = []
    for prim in stage.Traverse():
        if prim.HasAPI(UsdLux.LightAPI) or prim.IsA(UsdLux.BoundableLightBase) or prim.IsA(UsdLux.NonboundableLightBase):
            attr = UsdLux.LightAPI(prim).GetIntensityAttr()
            if attr and prim.IsActive():
                out.append((attr, float(attr.Get() if attr.Get() is not None else 1.0)))
    if not out:
        raise SystemExit("장면에 조명이 없음")
    return out


def set_light_scale(light_attrs, scale: float) -> None:
    for attr, base in light_attrs:
        attr.Set(base * scale)


def visible_original_fruits(root: Usd.Prim) -> list[str]:
    """root 아래 원래 모종 열매(…/Berries/*/Fruit/Body) 중 보이는 것 (정답 없는 딸기가 됨)."""
    out = []
    for prim in Usd.PrimRange(root):
        if prim.GetName() == "Body" and prim.GetParent().GetName() == "Fruit":
            if UsdGeom.Imageable(prim).ComputeVisibility() != UsdGeom.Tokens.invisible:
                out.append(str(prim.GetPath()))
    return out


def berry_file(prim: Usd.Prim) -> str:
    """열매 prim 이 참조하는 USD 파일 이름 (berry_014.usd)."""
    for spec in prim.GetPrimStack():
        for ref in spec.referenceList.GetAddedOrExplicitItems():
            if ref.assetPath:
                return Path(ref.assetPath).name
    raise SystemExit(f"열매 참조 파일을 못 찾음: {prim.GetPath()}")


def label_berries(root: Usd.Prim, ripe_map: dict[str, bool | str]) -> int:
    """root 아래 변형 열매 prim(…/Variant/…/Berry) 마다 class 라벨. 붙인 수.
    값이 bool 이면 ripe/unripe (학습 v1), 문자열이면 그 이름 그대로 (학습 v2 착색 단계)."""
    n = 0
    it = iter(Usd.PrimRange(root))
    for prim in it:
        if prim.GetName() != "Berry" or "/Variant/" not in str(prim.GetPath()):
            continue
        it.PruneChildren()
        f = berry_file(prim)
        if f not in ripe_map:
            raise SystemExit(f"berries.json 에 없는 열매: {f} ({prim.GetPath()})")
        v = ripe_map[f]
        add_labels(prim, labels=[v if isinstance(v, str) else ("ripe" if v else "unripe")], instance_name="class")
        n += 1
    return n


def bbox_dicts(data: dict) -> list[dict]:
    """bounding_box_2d_tight 출력 → sim_capture_math.yolo_rows 입력."""
    id_to_label = {int(k): v.get("class", "") if isinstance(v, dict) else str(v)
                   for k, v in data["info"]["idToLabels"].items()}
    out = []
    for b in data["data"]:
        label = id_to_label.get(int(b["semanticId"]), "")
        if label not in CLASS_ID:
            continue
        out.append(dict(cls=CLASS_ID[label], x_min=int(b["x_min"]), y_min=int(b["y_min"]),
                        x_max=int(b["x_max"]) + 1, y_max=int(b["y_max"]) + 1,  # 끝 픽셀 포함 → 배타 경계
                        occlusion=float(b["occlusionRatio"])))
    return out


def rgba_to_bgr(rgba) -> np.ndarray:
    return cv2.cvtColor(np.asarray(rgba)[:, :, :3], cv2.COLOR_RGB2BGR)


def draw_vis(bgr: np.ndarray, rows, W: int, H: int) -> np.ndarray:
    """정답 박스를 그린 확인용 이미지."""
    img = bgr.copy()
    for c, x, y, w, h in rows:
        p1 = (int((x - w / 2) * W), int((y - h / 2) * H))
        p2 = (int((x + w / 2) * W), int((y + h / 2) * H))
        cv2.rectangle(img, p1, p2, VIS_COLOR[c], 1)
        cv2.putText(img, NAMES[c], (p1[0], max(p1[1] - 2, 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, VIS_COLOR[c], 1)
    return img


def write_sample(img_dir: Path, lab_dir: Path, stem: str, bgr: np.ndarray, rows) -> None:
    """이미지 PNG + YOLO 라벨 txt."""
    if not cv2.imwrite(str(Path(img_dir) / f"{stem}.png"), bgr):
        raise SystemExit(f"이미지 저장 실패: {stem}")
    (Path(lab_dir) / f"{stem}.txt").write_text(
        "".join(f"{c} {x:.6f} {y:.6f} {w:.6f} {h:.6f}\n" for c, x, y, w, h in rows))


def dataset_yaml(out: Path, name: str) -> Path:
    """Ultralytics 데이터 yaml (train 키는 요구 때문에만 둔다, 학습 안 함)."""
    p = Path(out) / f"{name}.yaml"
    p.write_text(f"path: {out}\ntrain: images/test  # 학습 안 함. Ultralytics 가 train 키를 요구해서만 둔다\n"
                 "test: images/test\nval: images/test\nnames:\n  0: ripe\n  1: unripe\n")
    return p
