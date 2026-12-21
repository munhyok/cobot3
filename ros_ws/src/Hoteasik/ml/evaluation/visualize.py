"""포즈 모델 결과를 이미지에 그린다: 박스, 클래스, 키포인트 3개, 끝점→꼭지 축, 2D 파지점.

키포인트 신뢰도와 상관없이 모두 그린다 (좌표만 쓰는 설계 결정. Ultralytics 기본 그림은 신뢰도 < 0.5인 점을 숨김).
--gt를 주면 정답 키포인트(속 빈 원)와 정답 파지점(속 빈 사각형)을 함께 그린다.

사용:
  python evaluation/visualize.py --weights runs/train/E0_S2_seed0/weights/best.pt --data datasets/s2_kpt.yaml --split val --gt
  python evaluation/visualize.py --weights best.pt --source 사진폴더 --max 30
결과: metrics/vis/<run>/ (이미지별 jpg)
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from inference.grasp import CALYX, STEM, TIP, detections, grasp2d  # noqa: E402
from strawberry_common import METRICS, NKPT, list_images, read_yolo  # noqa: E402

CLS_COLOR = {0: (40, 40, 230), 1: (60, 200, 60)}  # BGR: ripe 빨강, unripe 초록
CLS_NAME = {0: "ripe", 1: "unripe"}
KPT_COLOR = {STEM: (230, 160, 30), CALYX: (0, 220, 255), TIP: (220, 60, 220)}  # 줄기 파랑, 꼭지 노랑, 끝점 보라
GRASP_COLOR = (255, 255, 255)


def draw(img: np.ndarray, dets: list[dict], gt_kpts: list[np.ndarray] | None = None) -> np.ndarray:
    """dets: inference.grasp.detections 형식. gt_kpts: 정답 (3×3, 픽셀, v) 목록."""
    for d in dets:
        x1, y1, x2, y2 = (int(round(v)) for v in d["box"])
        col = CLS_COLOR.get(d["cls"], (200, 200, 200))
        cv2.rectangle(img, (x1, y1), (x2, y2), col, 2)
        cv2.putText(img, f"{CLS_NAME.get(d['cls'], d['cls'])} {d['conf']:.2f}", (x1, max(12, y1 - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
        k = d.get("kpts")
        if k is None:
            continue
        s, c = k[STEM, :2], k[CALYX, :2]
        g = d["grasp_uv"] if d.get("grasp_uv") is not None else grasp2d(s, c)
        p = lambda a: (int(round(a[0])), int(round(a[1])))
        cv2.line(img, p(c), p(s), (200, 200, 200), 1, cv2.LINE_AA)  # 꼭지 → 줄기 점 (파지점은 이 선 위)
        for i in range(NKPT):
            cv2.circle(img, p(k[i]), 4, KPT_COLOR[i], -1, cv2.LINE_AA)
        cv2.drawMarker(img, p(g), GRASP_COLOR, cv2.MARKER_CROSS, 12, 2)
        if d.get("grasp") and d["grasp"]["ok"]:
            x, y, z = d["grasp"]["xyz"]
            cv2.putText(img, f"({x:.3f},{y:.3f},{z:.3f})m", (p(g)[0] + 6, p(g)[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                        GRASP_COLOR, 1, cv2.LINE_AA)
    for k in gt_kpts or []:
        p = lambda a: (int(round(a[0])), int(round(a[1])))
        for i in range(NKPT):
            if k[i, 2] > 0:
                cv2.circle(img, p(k[i]), 7, KPT_COLOR[i], 1, cv2.LINE_AA)
        if k[STEM, 2] > 0 and k[CALYX, 2] > 0:
            gx, gy = p(grasp2d(k[STEM], k[CALYX]))
            cv2.rectangle(img, (gx - 6, gy - 6), (gx + 6, gy + 6), GRASP_COLOR, 1)
    return img


def legend(img: np.ndarray) -> np.ndarray:
    items = [("stem", KPT_COLOR[STEM]), ("calyx", KPT_COLOR[CALYX]), ("tip", KPT_COLOR[TIP]), ("grasp +", GRASP_COLOR)]
    x = 5
    for name, col in items:
        cv2.putText(img, name, (x, img.shape[0] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
        x += 9 * len(name) + 14
    return img


def gt_keypoints(label: Path, W: int, H: int) -> list[np.ndarray]:
    out = []
    for r in read_yolo(label, with_kpt=True):
        k = np.array(r[5:], float).reshape(NKPT, 3) * [W, H, 1]
        out.append(k)
    return out


def main(a):
    from ultralytics import YOLO
    from ultralytics.data.utils import check_det_dataset, img2label_paths

    if a.data:
        d = check_det_dataset(a.data)
        src = Path(d[a.split])
        imgs = [Path(x) for x in src.read_text().split()] if src.suffix == ".txt" else list_images(src)
    else:
        src = Path(a.source)
        imgs = [src] if src.is_file() else list_images(src)
    imgs = imgs[: a.max]
    if not imgs:
        raise SystemExit("이미지 없음: --data/--split 또는 --source 확인")
    weights = Path(a.weights)
    run = weights.parents[1].name if weights.parent.name == "weights" else weights.stem
    out_dir = Path(a.out) if a.out else METRICS / "vis" / f"{run}_{Path(a.data).stem + '_' + a.split if a.data else src.name}"
    out_dir.mkdir(parents=True, exist_ok=True)
    model = YOLO(str(weights))
    if model.task != "pose":
        raise SystemExit(f"포즈 모델이 아님 (task={model.task}). S2 best.pt를 넣을 것")
    labels = img2label_paths([str(p) for p in imgs])
    for img_path, lab, r in zip(imgs, labels, model.predict([str(p) for p in imgs], conf=a.conf, imgsz=a.imgsz,
                                                            device=a.device, stream=True, verbose=False)):
        img = r.orig_img.copy()
        H, W = img.shape[:2]
        gt = gt_keypoints(Path(lab), W, H) if a.gt else None
        draw(img, detections(r), gt)
        cv2.imwrite(str(out_dir / f"{Path(img_path).stem}.jpg"), legend(img))
    print(f"{len(imgs)}장 → {out_dir}")
    print("표시: 박스(빨강 ripe/초록 unripe), 점(파랑 줄기·노랑 꼭지·보라 끝점), 흰 + = 2D 파지점"
          + (", 속 빈 원·사각형 = 정답 키포인트·파지점" if a.gt else ""))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", required=True)
    ap.add_argument("--data", help="데이터 yaml (예: datasets/s2_kpt.yaml)")
    ap.add_argument("--split", default="val")
    ap.add_argument("--source", help="이미지 파일이나 폴더 (--data 대신)")
    ap.add_argument("--gt", action="store_true", help="정답 키포인트·파지점도 그림 (--data일 때)")
    ap.add_argument("--conf", type=float, default=0.5, help="운영 임계값 (흐름도 CP3)")
    ap.add_argument("--max", type=int, default=50)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--device", default="0")
    ap.add_argument("--out", help="결과 폴더 (기본 metrics/vis/<run>_<데이터>)")
    a = ap.parse_args()
    if not (a.data or a.source):
        ap.error("--data 또는 --source 필요")
    main(a)
