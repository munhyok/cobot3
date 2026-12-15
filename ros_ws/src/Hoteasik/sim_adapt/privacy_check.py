"""실사 학습 이미지 개인정보 점검: GPS 메타데이터, 사람(COCO person) 검출 → 제외 목록.

합성 데이터에는 실사 픽셀을 넣지 않으므로(실사에서는 real_stats.py 의 집계 통계만 씀) 합성 쪽에는 식별 정보가 없다.
이 점검은 혼합 학습에 들어가는 **실사** 이미지에서 식별 가능성이 있는 것(위치 정보, 사람이 찍힌 사진)을 빼기 위한 것이다.
  - GPS 가 있으면 제외 (촬영 위치). 카메라 모델 등 일반 EXIF 만 있으면 제외하지 않는다.
  - 사람이 검출되면 (conf ≥ 0.5) 제외. 손·얼굴 일부도 person 으로 잡히는 경우가 많다.
결과: <out>/privacy_exclude.txt (제외할 이미지 경로), privacy_report.csv (이미지별 근거). build_mix.py 가 읽는다.

사용 (ml .venv):
  python privacy_check.py                        # s2 train·val (기본 사람 검출 모델 $D/models/yolov8s.pt)
"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path

GPS_TAG = 0x8825
PERSON_CLASS = 0
PERSON_CONF = 0.5


def exif_flags(path: Path) -> dict:
    """{has_exif, has_gps} (+ error: True 면 파일을 못 읽음). 깨진 파일에도 죽지 않는다."""
    from PIL import Image
    try:
        with Image.open(path) as im:
            exif = im.getexif()
            has_gps = GPS_TAG in exif and bool(exif.get_ifd(GPS_TAG) or exif.get(GPS_TAG))
            return {"has_exif": len(exif) > 0, "has_gps": bool(has_gps)}
    except Exception:  # noqa: BLE001  깨진 파일은 점검 실패로 표시만
        return {"has_exif": False, "has_gps": False, "error": True}


def exclusion_reasons(flags: dict, n_person: int) -> list[str]:
    out = []
    if flags.get("has_gps"):
        out.append("gps")
    if n_person > 0:
        out.append("person")
    return out


def main(a) -> None:
    from strawberry_common import DATA_ROOT, DATASETS, METRICS, list_images
    from ultralytics import YOLO

    out = Path(a.out or METRICS / "sim_adapt")
    out.mkdir(parents=True, exist_ok=True)
    root = Path(a.images_root or DATASETS / "s2" / "images")
    imgs = [p for s in a.splits.split(",") for p in list_images(root / s)]
    model = YOLO(str(a.person_model or DATA_ROOT / "models" / "yolov8s.pt"))
    excluded, rows = [], []
    for i in range(0, len(imgs), a.batch):
        chunk = imgs[i:i + a.batch]
        results = model.predict([str(p) for p in chunk], conf=PERSON_CONF, classes=[PERSON_CLASS],
                                device=a.device, verbose=False)
        for img, r in zip(chunk, results):
            flags = exif_flags(img)
            n_person = int(len(r.boxes))
            reasons = exclusion_reasons(flags, n_person)
            rows.append([str(img), int(flags["has_exif"]), int(flags["has_gps"]), n_person, int(flags.get("error", False)),
                         "|".join(reasons)])
            if reasons:
                excluded.append(str(img))
    (out / "privacy_exclude.txt").write_text("".join(p + "\n" for p in excluded))
    with open(out / "privacy_report.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["image", "has_exif", "has_gps", "n_person", "read_error", "excluded_because"])
        w.writerows(rows)
    n = len(rows)
    print(f"점검 {n}장 | EXIF 있음 {sum(r[1] for r in rows)} | GPS {sum(r[2] for r in rows)} | "
          f"사람 검출 {sum(1 for r in rows if r[3])} | 읽기 실패 {sum(r[4] for r in rows)} | 제외 {len(excluded)}")
    print(f"저장: {out / 'privacy_exclude.txt'}, {out / 'privacy_report.csv'}")


if __name__ == "__main__":
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ml"))
    ap = argparse.ArgumentParser()
    ap.add_argument("--images-root", help="기본 $D/datasets/s2/images")
    ap.add_argument("--splits", default="train,val")
    ap.add_argument("--person-model", help="기본 $D/models/yolov8s.pt (COCO)")
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default="0")
    ap.add_argument("--out", help="기본 $D/metrics/sim_adapt")
    main(ap.parse_args())
