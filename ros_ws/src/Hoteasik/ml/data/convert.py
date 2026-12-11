"""데이터셋별 원본 → YOLO 라벨 변환 (계획 4.2).

결과: datasets/src/<name>/images/<id>.<ext> (원본 심볼릭 링크)
      datasets/src/<name>/labels/<id>.txt   (class cx cy w h, 0~1)
      datasets/src/<name>/meta.csv           (id, orig, group, official_split)

클래스: luke·imanlab·yurdakul은 0=ripe, 1=unripe / strawdi는 0=strawberry (단일 클래스)

사용 (압축은 먼저 raw/<name>/ 안에 풀어 둔다):
  python data/convert.py luke
  python data/convert.py luke --class-map "0:ripe,1:unripe,2:peduncle"   # 이름 파일이 없을 때
  python data/convert.py strawdi
  python data/convert.py imanlab --images raw/imanlab/strawberry_dataset2022 --ann raw/imanlab/repo/annotations/dyson_annotations
  python data/convert.py yurdakul

⚠ luke 외의 원본 구조는 다운로드 전에 추측한 것이다. 맞지 않으면 무엇이 다른지 출력하고 멈춘다.
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from strawberry_common import NKPT, RAW, SRC, image_size, list_images, read_yolo, write_yolo, xyxy_to_yolo

DROP = -1  # 버릴 클래스 (예: peduncle)


# ----------------------------------------------------------------------------- 공통
class Writer:
    def __init__(self, name: str):
        self.out = SRC / name
        if self.out.exists():
            shutil.rmtree(self.out)
        (self.out / "images").mkdir(parents=True)
        (self.out / "labels").mkdir(parents=True)
        self.meta, self.n_box, self.n_img = [], 0, 0
        self.name = name

    def add(self, img: Path, rows, group: str = "", official_split: str = ""):
        iid = f"{self.name}_{self.n_img:05d}"
        (self.out / "images" / f"{iid}{img.suffix.lower()}").symlink_to(img.resolve())
        write_yolo(self.out / "labels" / f"{iid}.txt", rows)
        self.meta.append({"id": iid, "orig": str(img.resolve()), "group": group or iid, "official_split": official_split})
        self.n_img += 1
        self.n_box += len(rows)

    def close(self):
        with open(self.out / "meta.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["id", "orig", "group", "official_split"])
            w.writeheader()
            w.writerows(self.meta)
        print(f"[{self.name}] 이미지 {self.n_img}장, 박스 {self.n_box}개 → {self.out}")


def ripeness_id(name: str) -> int:
    """클래스 이름 → 0(ripe) / 1(unripe·semi-ripe) / DROP(peduncle 등). 모르면 에러."""
    n = re.sub(r"[^a-z]", "", name.lower())
    if "peduncle" in n or "stem" in n:
        return DROP
    if "semi" in n or "unripe" in n or "half" in n or "green" in n or "white" in n or "turning" in n:
        return 1
    if "ripe" in n or "red" in n:
        return 0
    raise ValueError(f"클래스 이름을 ripe/unripe로 정할 수 없음: '{name}' → --class-map으로 지정")


def parse_class_map(s: str) -> dict[int, str]:
    return {int(k): v for k, v in (p.split(":", 1) for p in s.split(","))}


def find_names(root: Path) -> dict[int, str] | None:
    """data.yaml / classes.txt / obj.names / *.names 에서 클래스 이름을 찾는다."""
    for p in sorted(root.rglob("*.yaml")) + sorted(root.rglob("*.yml")):
        import yaml

        d = yaml.safe_load(p.read_text())
        if isinstance(d, dict) and "names" in d:
            names = d["names"]
            return dict(enumerate(names)) if isinstance(names, list) else {int(k): v for k, v in names.items()}
    for pat in ("classes.txt", "obj.names", "*.names"):
        for p in sorted(root.rglob(pat)):
            lines = [x.strip() for x in p.read_text().splitlines() if x.strip()]
            if lines:
                return dict(enumerate(lines))
    return None


def label_for_image(img: Path) -> Path | None:
    cands = [img.with_suffix(".txt")]
    s = str(img)
    for a, b in (("/images/", "/labels/"), ("/JPEGImages/", "/labels/"), ("/imgs/", "/labels/")):
        if a in s:
            cands.append(Path(s.replace(a, b, 1)).with_suffix(".txt"))
    return next((c for c in cands if c.exists()), None)


def convert_yolo_tree(name: str, root: Path, class_map: dict[int, str] | None):
    names = class_map or find_names(root)
    if names is None:
        sys.exit(f"[{name}] 클래스 이름 파일을 못 찾음. --class-map \"0:ripe,1:unripe,2:peduncle\" 처럼 지정")
    id_map = {k: ripeness_id(v) for k, v in names.items()}
    print(f"[{name}] 클래스 대응: " + ", ".join(f"{k}:{names[k]}→{id_map[k]}" for k in sorted(names)))
    imgs = list_images(root)
    w, no_label = Writer(name), 0
    for img in imgs:
        lab = label_for_image(img)
        if lab is None:
            no_label += 1
            continue
        rows = []
        for c, cx, cy, bw, bh in read_yolo(lab):
            if c not in id_map:
                sys.exit(f"[{name}] {lab}: 이름 목록에 없는 클래스 {c}")
            if id_map[c] != DROP:
                rows.append((id_map[c], cx, cy, bw, bh))
        w.add(img, rows)  # 원본 분할은 쓰지 않는다 (4.3 그룹 분할)
    w.close()
    if no_label:
        print(f"[{name}] 라벨 없는 이미지 {no_label}장은 건너뜀")
    return w


# ----------------------------------------------------------------------------- D1 Luke
def convert_luke(args):
    convert_yolo_tree("luke", Path(args.src or RAW / "luke"), parse_class_map(args.class_map) if args.class_map else None)


# ----------------------------------------------------------------------------- D2 StrawDI_Db1
def convert_strawdi(args):
    """가정: <split>/img/*.png 와 <split>/label/*.png (같은 이름), 마스크 0=배경, 1~N=딸기 번호."""
    root = Path(args.src or RAW / "strawdi")
    label_dirs = [d for d in root.rglob("label") if d.is_dir() and (d.parent / "img").is_dir()]
    if not label_dirs:
        sys.exit(f"[strawdi] <split>/img, <split>/label 구조를 못 찾음: {root}\n  실제 구조: "
                 + ", ".join(sorted({str(p.relative_to(root).parent) for p in list_images(root)[:2000]}))[:800])
    import cv2

    w = Writer("strawdi")
    for ld in sorted(label_dirs):
        split = {"train": "train", "val": "val", "validation": "val", "test": "test"}.get(ld.parent.name.lower(), "")
        for img in list_images(ld.parent / "img"):
            mp = next((ld / f"{img.stem}{e}" for e in (".png", ".PNG", img.suffix) if (ld / f"{img.stem}{e}").exists()), None)
            if mp is None:
                sys.exit(f"[strawdi] 마스크 없음: {img}")
            mask = cv2.imread(str(mp), cv2.IMREAD_UNCHANGED)
            if mask.ndim == 3:
                sys.exit(f"[strawdi] 마스크가 단일 채널이 아님 {mask.shape}: {mp}")
            W, H = image_size(img)
            sx, sy = W / mask.shape[1], H / mask.shape[0]
            rows = []
            for inst in np.unique(mask):
                if inst == 0:
                    continue
                ys, xs = np.nonzero(mask == inst)
                x1, y1, x2, y2 = xs.min() * sx, ys.min() * sy, (xs.max() + 1) * sx, (ys.max() + 1) * sy
                if x2 - x1 < 2 or y2 - y1 < 2:
                    continue
                rows.append((0, *xyxy_to_yolo(x1, y1, x2, y2, W, H)))
            w.add(img, rows, official_split=split)
    w.close()


# ----------------------------------------------------------------------------- D4 imanlab
def _imanlab_key(stem: str) -> str:
    return re.sub(r"_(rgb|bgremoved|odepth|pdepth|rdepth|label|pc|keypoint)$", "", stem)


# imanlab dyson_annotations의 category_id. 박스를 그려 확인함: 0=빨간 딸기, 1=흰·연두 딸기
IMANLAB_CATEGORY_IDS = {0: "ripe", 1: "unripe"}


def _boxes_from_json(d) -> list[tuple[str, float, float, float, float]]:
    """labelme 형식(shapes) 또는 객체 목록 형식에서 (이름, x1, y1, x2, y2)를 뽑는다."""
    out = []
    if isinstance(d, dict) and "shapes" in d:  # labelme
        for s in d["shapes"]:
            pts = np.asarray(s.get("points", []), dtype=float)
            if s.get("shape_type") in ("rectangle", "polygon") and len(pts) >= 2:
                out.append((s["label"], pts[:, 0].min(), pts[:, 1].min(), pts[:, 0].max(), pts[:, 1].max()))
        return out
    objs = d if isinstance(d, list) else next((d[k] for k in ("objects", "annotations", "berries", "strawberries") if isinstance(d, dict) and k in d), None)
    if objs is None:
        raise ValueError(f"알 수 없는 JSON 구조, 최상위 키: {list(d)[:10] if isinstance(d, dict) else type(d)}")
    for o in objs:
        cat = o.get("category") or o.get("label") or o.get("class")
        if cat is None and "category_id" in o:
            if o["category_id"] not in IMANLAB_CATEGORY_IDS:
                raise ValueError(f"모르는 category_id: {o['category_id']}")
            cat = IMANLAB_CATEGORY_IDS[o["category_id"]]
        b = o.get("bbox") or o.get("box") or o.get("bounding_box")
        if cat is None or b is None:
            raise ValueError(f"객체에 category/bbox가 없음, 키: {list(o)}")
        if isinstance(b, dict):
            b = [b.get("x1", b.get("xmin")), b.get("y1", b.get("ymin")), b.get("x2", b.get("xmax")), b.get("y2", b.get("ymax"))]
        x1, y1, a, c = map(float, b)
        out.append((str(cat), x1, y1, a, c))  # ⚠ [x1,y1,x2,y2]로 가정. [x,y,w,h]이면 수정 필요
    return out


def _imanlab_kpts(obj: dict, W: int, H: int) -> list[float]:
    """imanlab 딸기 하나의 keypoints 0·1·2(줄기 점, 꼭지, 끝점) → [x, y, v] × 3 (0~1 정규화).
    보임 1·2만 유지하고, 그 밖(-1 등)·이미지 밖·키포인트 없음은 0, 0, 0."""
    out = [0.0] * (3 * NKPT)
    kps = obj.get("keypoints") or []
    if len(kps) < NKPT:
        return out
    for i in range(NKPT):
        x, y, v = (float(t) for t in kps[i][:3])
        if int(v) in (1, 2) and 0 <= x < W and 0 <= y < H:
            out[3 * i : 3 * i + 3] = [x / W, y / H, float(int(v))]
    return out


def convert_one_imanlab(jp: Path, img: Path) -> list[tuple]:
    """imanlab JSON 하나 → 행 목록 (c, cx, cy, w, h, 키포인트 9칸). 박스와 키포인트는 같은 annotations 원소에서 읽는다."""
    W, H = image_size(img)
    d = json.loads(Path(jp).read_text())
    rows = []
    for o in d["annotations"]:
        if "category_id" not in o or "bbox" not in o:
            raise ValueError(f"[imanlab] category_id/bbox 없음: {jp}, 키 {list(o)}")
        if o["category_id"] not in IMANLAB_CATEGORY_IDS:
            raise ValueError(f"모르는 category_id: {o['category_id']} ({jp})")
        cid = ripeness_id(IMANLAB_CATEGORY_IDS[o["category_id"]])
        x1, y1, x2, y2 = map(float, o["bbox"])
        rows.append((cid, *xyxy_to_yolo(x1, y1, x2, y2, W, H), *_imanlab_kpts(o, W, H)))
    return rows


def convert_imanlab(args):
    """가정: 이미지 *_rgb.png, 라벨 이미지마다 JSON 1개 (README). 그룹 = 이름 끝 '_<번호>'를 뗀 것(같은 샘플의 여러 장)."""
    def _junk(p: Path) -> bool:  # macOS가 zip에 넣은 __MACOSX/, ._* 파일
        return "__MACOSX" in p.parts or p.name.startswith("._")

    imgs = [p for p in list_images(Path(args.images or RAW / "imanlab")) if p.stem.endswith("_rgb") and not _junk(p)]
    jsons = sorted(p for p in Path(args.ann or RAW / "imanlab").rglob("*.json") if not _junk(p))
    if not imgs or not jsons:
        sys.exit(f"[imanlab] *_rgb 이미지 {len(imgs)}장, JSON {len(jsons)}개. --images, --ann 경로 확인")
    # 폴더 1~4에 서로 다른 샘플이 같은 파일 이름으로 들어 있다 (예: 1/018/..._018_1_rgb.png와 2/018/..._018_1_rgb.png).
    # 그래서 이름만이 아니라 루트 아래 상대 폴더(예: "1/018")까지 같은 것끼리 짝짓는다.
    img_root, ann_root = Path(args.images or RAW / "imanlab"), Path(args.ann or RAW / "imanlab")
    key_of = lambda p, root: (p.parent.relative_to(root).as_posix(), _imanlab_key(p.stem))
    by_key = {}
    for p in imgs:
        k = key_of(p, img_root)
        if k in by_key:
            sys.exit(f"[imanlab] 같은 폴더·이름의 이미지가 둘: {by_key[k]}, {p}")
        by_key[k] = p
    w, unmatched = Writer("imanlab"), []
    for jp in jsons:
        img = by_key.pop(key_of(jp, ann_root), None)  # pop: 이미지 하나에 라벨 하나만
        if img is None:
            unmatched.append(jp)
            continue
        rows = convert_one_imanlab(jp, img)  # 키포인트 포함 14칸 (설계 5.2)
        # 그룹 = 폴더 + 샘플 번호 (같은 샘플을 여러 각도로 찍은 _1/_2/_3을 묶음, 다른 폴더의 같은 번호는 다른 그룹)
        folder = img.parent.relative_to(img_root).as_posix().replace("/", "_")
        w.add(img, rows, group=f"imanlab_{folder}_" + re.sub(r"_\d+$", "", _imanlab_key(img.stem)))
    w.close()
    print(f"[imanlab] 라벨 없는 이미지 {len(by_key)}장 (사용 안 함)")
    if unmatched:
        print(f"[imanlab] 이미지를 못 찾은 JSON {len(unmatched)}개 (예: {unmatched[0]}) — 폴더·이름 규칙 확인")


# ----------------------------------------------------------------------------- D3 Yurdakul
def convert_yurdakul(args):
    """가정: YOLO txt(+ data.yaml) 또는 Pascal VOC xml. full ripe→0, semi-ripe·unripe→1."""
    root = Path(args.src or RAW / "yurdakul")
    xmls = sorted(root.rglob("*.xml"))
    if not xmls:
        convert_yolo_tree("yurdakul", root, parse_class_map(args.class_map) if args.class_map else None)
        return
    imgs = {p.stem: p for p in list_images(root)}
    w = Writer("yurdakul")
    for xp in xmls:
        t = ET.parse(xp).getroot()
        img = imgs.get(Path(t.findtext("filename", xp.stem)).stem) or imgs.get(xp.stem)
        if img is None:
            continue
        W, H = image_size(img)
        rows = []
        for o in t.iter("object"):
            cid = ripeness_id(o.findtext("name"))
            b = o.find("bndbox")
            if cid != DROP:
                rows.append((cid, *xyxy_to_yolo(*(float(b.findtext(k)) for k in ("xmin", "ymin", "xmax", "ymax")), W, H)))
        w.add(img, rows)
    w.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset", choices=["luke", "strawdi", "imanlab", "yurdakul"])
    ap.add_argument("--src", help="원본 폴더 (기본 raw/<dataset>)")
    ap.add_argument("--class-map", help='YOLO 클래스 번호→이름, 예 "0:ripe,1:unripe,2:peduncle"')
    ap.add_argument("--images", help="[imanlab] 이미지 폴더")
    ap.add_argument("--ann", help="[imanlab] JSON 폴더")
    a = ap.parse_args()
    {"luke": convert_luke, "strawdi": convert_strawdi, "imanlab": convert_imanlab, "yurdakul": convert_yurdakul}[a.dataset](a)
