"""Isaac 캡처용 순수 함수 (numpy 만). Isaac Python 3.11 과 ml .venv 3.12 양쪽에서 import 한다.

- shard: --shard i/N 으로 모종 변형 나누기
- view_poses: 스캔 자세 주변 시점 8개 (0번 = 원래 자세)
- ripe_by_berry_file: world/strawberries/berries.json 에서 열매 파일 → ripe
- yolo_rows: Replicator bbox → YOLO 행 (많이 가려진·너무 작은 열매 제외)
- image_stem: 이미지 이름 sim_<변형>_v<k> (gap_stats.cluster_of 와 짝)
"""
from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np

N_VIEWS = 8
POS_JITTER_M = 0.05          # 각 축 ±5 cm
ANG_JITTER_DEG = 10.0        # 임의 축으로 0~10°
LIGHT_SCALES = (0.6, 1.0, 1.4)
MAX_OCCLUSION = 0.7          # 70 % 넘게 가려진 열매는 정답에서 뺀다 (구현 결정, README 기록)
MIN_BOX_PX = 4               # 짧은 변이 4 px 미만이면 뺀다 (구현 결정, README 기록)
_SHARD = re.compile(r"^(\d+)/(\d+)$")


def shard(items: list, spec: str | None) -> list:
    """spec "i/N"(0 기반) → items[i::N]. None 이면 전체."""
    if spec is None:
        return list(items)
    m = _SHARD.match(spec)
    if not m or not (0 <= int(m.group(1)) < int(m.group(2))):
        raise ValueError(f"--shard 는 i/N (0 ≤ i < N) 형식: {spec!r}")
    i, n = int(m.group(1)), int(m.group(2))
    return list(items)[i::n]


def _axis_angle(axis: np.ndarray, ang_rad: float) -> np.ndarray:
    """Rodrigues: 단위축 + 각도 → 3×3 회전."""
    k = axis / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(ang_rad) * K + (1 - np.cos(ang_rad)) * K @ K


def view_poses(t_world_cam: np.ndarray, seed: int) -> list[tuple[np.ndarray, float]]:
    """(4×4 카메라 자세, 조명 배율) N_VIEWS 개. 0번은 입력 그대로·1.0, 나머지는 위치·각도·조명을 흔든다.
    회전은 카메라 자기 좌표계에서 (카메라 위치를 중심으로) 준다."""
    rng = np.random.default_rng(seed)
    T = np.asarray(t_world_cam, dtype=float)
    out = [(T.copy(), 1.0)]
    for _ in range(N_VIEWS - 1):
        P = T.copy()
        P[:3, 3] = T[:3, 3] + rng.uniform(-POS_JITTER_M, POS_JITTER_M, 3)
        axis = rng.normal(size=3)
        P[:3, :3] = T[:3, :3] @ _axis_angle(axis, np.radians(rng.uniform(0, ANG_JITTER_DEG)))
        out.append((P, float(rng.choice(LIGHT_SCALES))))
    return out


def ripe_by_berry_file(berries_json: Path) -> dict[str, bool]:
    """berries.json 의 berries[*].file → ripe."""
    data = json.loads(Path(berries_json).read_text())
    return {b["file"]: bool(b["ripe"]) for b in data["berries"]}


def yolo_rows(boxes: list[dict], W: int, H: int) -> list[tuple[int, float, float, float, float]]:
    """bbox dict(cls, x_min, y_min, x_max, y_max, occlusion) → (cls, x, y, w, h) 정규화.
    화면 경계로 자른 뒤, 가려짐 > MAX_OCCLUSION 이거나 짧은 변 < MIN_BOX_PX 이면 뺀다."""
    rows = []
    for b in boxes:
        if b["occlusion"] > MAX_OCCLUSION:
            continue
        x1, x2 = np.clip([b["x_min"], b["x_max"]], 0, W)
        y1, y2 = np.clip([b["y_min"], b["y_max"]], 0, H)
        w, h = x2 - x1, y2 - y1
        if min(w, h) < MIN_BOX_PX:
            continue
        rows.append((int(b["cls"]), float((x1 + x2) / 2 / W), float((y1 + y2) / 2 / H), float(w / W), float(h / H)))
    return rows


def image_stem(variant_file: str, view: int) -> str:
    """strawberry_plant_s10_t3_00.usd, 3 → sim_s10_t3_00_v3."""
    name = Path(variant_file).stem
    prefix = "strawberry_plant_"
    if not name.startswith(prefix):
        raise ValueError(f"모종 변형 파일 이름이 아님: {variant_file}")
    return f"sim_{name[len(prefix):]}_v{view}"
