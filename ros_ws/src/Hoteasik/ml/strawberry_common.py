"""strawberry_ml 공통: 경로, 클래스, YOLO 라벨 입출력.

cobot3 판 (ros_ws/src/Hoteasik/ml): 코드는 이 폴더, 데이터·결과는 STRAWBERRY_ML_DATA (기본 ~/strawberry_ml).
.venv의 strawberry_ml.pth가 ~/strawberry_ml을 sys.path에 넣으므로, 이 폴더를 먼저 쓰려면 env.sh로 PYTHONPATH를 잡는다.
"""
from __future__ import annotations

import csv
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parent                     # 코드 (cobot3 안)
DATA_ROOT = Path(os.environ.get("STRAWBERRY_ML_DATA", Path.home() / "strawberry_ml")).expanduser()  # 데이터·결과 (저장소 밖)
RAW = DATA_ROOT / "raw"
DATASETS = DATA_ROOT / "datasets"
SRC = DATASETS / "src"            # 데이터셋별 변환 결과 (data/convert.py)
MODELS = ROOT / "models"          # 모델 yaml·모듈 (코드)
WEIGHTS = DATA_ROOT / "models"    # 사전학습 가중치 .pt (yolov8s.pt)
RUNS = DATA_ROOT / "runs"
METRICS = DATA_ROOT / "metrics"
THIRD_PARTY = ROOT / "third_party"

# 계획 4.1: 0=ripe(수확), 1=unripe(미숙·반숙)
NAMES_2CLS = {0: "ripe", 1: "unripe"}
NAMES_1CLS = {0: "strawberry"}

# 포즈 모델 키포인트 (설계 docs/superpowers/specs/2026-12-11-strawberry-pose-keypoint-design.md 5.1)
# imanlab keypoints 인덱스 0, 1, 2 = 꼭지 위 줄기 점, 꼭지, 끝점. 라벨 한 점 = x y v (v: 0 없음, 1 가려짐, 2 보임)
NKPT = 3
KPT_NAMES = ("stem", "calyx", "tip")
KPT_SHAPE = [NKPT, 3]
FLIP_IDX = [0, 1, 2]  # 좌우 대칭 쌍 없음. 없으면 Ultralytics가 fliplr을 끈다

IMG_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}


def list_images(root: Path) -> list[Path]:
    return sorted(p for p in Path(root).rglob("*") if p.suffix.lower() in IMG_EXTS and p.is_file())


def read_yolo(path: Path, with_kpt: bool = False) -> list[tuple]:
    """YOLO 라벨 읽기. with_kpt=False → (c, cx, cy, w, h) (뒤 칸은 버림).
    with_kpt=True → 길이 5 + 3·NKPT 튜플, 키포인트 칸이 없는 행은 0으로 채운다."""
    rows = []
    if not Path(path).exists():
        return rows
    n = 5 + 3 * NKPT
    for line in Path(path).read_text().splitlines():
        parts = line.split()
        if len(parts) < 5:
            continue
        c, *vals = parts
        vals = [float(v) for v in vals]
        if with_kpt:
            vals = (vals + [0.0] * n)[: n - 1]
        else:
            vals = vals[:4]
        rows.append((int(float(c)), *vals))
    return rows


def write_yolo(path: Path, rows) -> None:
    """행 길이와 상관없이 쓴다. 클래스와 키포인트 보임 칸(5번째 이후 3개마다 마지막)은 정수."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = []
    for r in rows:
        out = [str(int(r[0]))]
        for i, v in enumerate(r[1:], start=1):
            out.append(str(int(round(v))) if i >= 5 and (i - 5) % 3 == 2 else f"{v:.6f}")
        lines.append(" ".join(out) + "\n")
    path.write_text("".join(lines))


def xyxy_to_yolo(x1, y1, x2, y2, W, H):
    x1, x2 = max(0.0, min(x1, x2)), min(float(W), max(x1, x2))
    y1, y2 = max(0.0, min(y1, y2)), min(float(H), max(y1, y2))
    return ((x1 + x2) / 2 / W, (y1 + y2) / 2 / H, (x2 - x1) / W, (y2 - y1) / H)


def image_size(path: Path) -> tuple[int, int]:
    from PIL import Image

    with Image.open(path) as im:
        return im.size  # (W, H)


def read_meta(name: str) -> list[dict]:
    with open(SRC / name / "meta.csv", newline="") as f:
        return list(csv.DictReader(f))
