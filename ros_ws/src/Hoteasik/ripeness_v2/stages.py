"""착색 단계 정의 (학습 v2) — 실사 · 합성 · 평가가 모두 이 파일 하나를 쓴다 (numpy 만).

착색 % = 사진 기준 (끝에서 꼭지 쪽으로 붉어진 길이 비율; 40 · 50 · … · 100 % 대표 딸기 그림).

클래스 (10 % 구간, 아래로): 0 c90 (≥ 90 %) · 1 c80 [80, 90) · 2 c70 · 3 c60 · 4 c50 · 5 c40 [40, 50) · 6 u40 (< 40 %)
수확 모드 (기준 이상 전부): 내수 domestic = 80 % 이상 {c90, c80}, 수출 export = 70 % 이상 {c90, c80, c70}.

합성: 생성기(isaac/strawberry_asset/berry_shape.ripeness_colors)는 숙도 0.45 → 0.90 에서 끝부터 꼭지까지 붉어진다
      (coverage = (숙도 − 0.45) / 0.45). 착색 = coverage → 경계 숙도 r40 … r90 = 0.45 + 0.45 × 경계.
실사: 윤곽 안 픽셀을 착색 / 안 붉음 / 뺌 으로 나누고 (colored_pixels), 꼭지→끝 10칸 칸별 착색 비율의 평균 (키포인트가
      없으면 윤곽 전체 비율). 실사는 80 % 와 90 % 를 못 가른다 (흐림 · 어둠 · 반사광) → c80 을 c90 으로 합친다 (real_stage_of).

CLI: python stages.py --out ~/strawberry_ml/metrics/train_v2/stages_v2.json
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

BOUNDS = (0.40, 0.50, 0.60, 0.70, 0.80, 0.90)
BOUND_KEYS = tuple(f"r{int(round(b * 100))}" for b in BOUNDS)  # r40 … r90
CLASS_NAMES = ("c90", "c80", "c70", "c60", "c50", "c40", "u40")
MODES = {"domestic": (0, 1), "export": (0, 1, 2)}
REAL_MERGE = {1: 0}  # 실사: c80 → c90

# 생성기 착색 범위 (berry_shape.ripeness_colors: coverage = clip((ripeness − 0.45) / 0.45, 0, 1))
COVER_START = 0.45
COVER_SPAN = 0.45

# 실사 픽셀 규칙 (OpenCV HSV: 색상 0~179 → ×2 = 도, 채도 · 명도 0~255)
DARK_V = 30            # 명도 < 30: 너무 어두움 → 뺌
GLARE_V, GLARE_S = 235, 40  # 명도 > 235 · 채도 < 40: 반사광 → 뺌
PALE_S = 50            # 채도 < 50: 흰색 → 안 붉음
PEACH_H = (8, 35)      # 색상 8~35° · 채도 < 110 · 명도 > 140: 복숭아빛(덜 익은 흰 딸기) → 안 붉음
PEACH_S, PEACH_V = 110, 140
YG_H = (35, 110)       # 색상 35~110° · 채도 ≥ 50: 노랑 · 연두 · 초록 → 안 붉음
N_AXIS_BINS = 10
MIN_BIN_PX = 10


def stage_of(col) -> np.ndarray:
    """착색 (0~1) → 클래스 id. 0.9 이상 0, … , 0.4 미만 6."""
    c = np.asarray(col, float)
    n = sum((c >= b).astype(int) for b in BOUNDS)
    return (len(BOUNDS) - n).astype(int)


def real_stage_of(col) -> np.ndarray:
    s = stage_of(col)
    for a, b in REAL_MERGE.items():
        s = np.where(s == a, b, s)
    return s.astype(int)


def coverage_of_ripeness(r) -> np.ndarray:
    return np.clip((np.asarray(r, float) - COVER_START) / COVER_SPAN, 0.0, 1.0)


def ripeness_bounds() -> dict:
    """착색 경계 → 생성기 숙도 {r40 … r90}."""
    return {k: round(COVER_START + COVER_SPAN * b, 6) for k, b in zip(BOUND_KEYS, BOUNDS)}


def stage_of_ripeness(r: float, bounds: dict) -> int:
    n = sum(float(r) >= bounds[k] for k in BOUND_KEYS)
    return len(BOUNDS) - n


def colored_pixels(hsv) -> tuple[np.ndarray, np.ndarray]:
    """(N, 3) OpenCV HSV → (착색 bool, 뺌 bool). 안 붉음 = 흰색 · 복숭아빛 · 노랑 · 연두 · 초록, 나머지(빨강 · 주황빛 빨강 ·
    어두운 빨강 · 분홍) = 착색."""
    px = np.asarray(hsv).reshape(-1, 3).astype(float)
    h, s, v = px[:, 0] * 2.0, px[:, 1], px[:, 2]
    ignore = (v < DARK_V) | ((v > GLARE_V) & (s < GLARE_S))
    pale = (s < PALE_S) | ((h >= PEACH_H[0]) & (h < PEACH_H[1]) & (s < PEACH_S) & (v > PEACH_V))
    yg = (h >= YG_H[0]) & (h <= YG_H[1]) & (s >= PALE_S)
    return ~(pale | yg), ignore


def coloring_from_pixels(hsv, t=None) -> tuple[float | None, str]:
    """윤곽 안 픽셀 HSV (N, 3) 와 축 위치 t (N,, 꼭지 0 → 끝 1, 없으면 None) → (착색, "axis" | "area").
    축: 칸별 착색 비율 평균 (빈 칸이 3개 넘으면 면적으로). 남은 픽셀이 없으면 None."""
    red, ign = colored_pixels(hsv)
    keep = ~ign
    if not keep.any():
        return None, "area"
    if t is not None:
        b = np.clip((np.asarray(t, float) * N_AXIS_BINS).astype(int), 0, N_AXIS_BINS - 1)
        f = np.array([red[(b == i) & keep].mean() if ((b == i) & keep).sum() >= MIN_BIN_PX else np.nan
                      for i in range(N_AXIS_BINS)])
        if np.isnan(f).sum() <= 3:
            return float(np.nanmean(f)), "axis"
    return float(red[keep].mean()), "area"


def to_mode(cls, mode: str) -> np.ndarray:
    """클래스 → 수확 대상 0 / 비대상 1."""
    return np.where(np.isin(np.asarray(cls, int), MODES[mode]), 0, 1).astype(int)


V1_NAMES = ("ripe", "unripe")


def model_kind(names) -> str:
    """가중치 클래스 이름 → "v2" (7단계) | "v1" (ripe/unripe). dict(번호→이름) 또는 목록."""
    seq = [names[k] for k in sorted(names)] if isinstance(names, dict) else list(names)
    if tuple(seq) == CLASS_NAMES:
        return "v2"
    if tuple(seq) == V1_NAMES:
        return "v1"
    raise ValueError(f"알 수 없는 클래스 이름: {seq}")


def target_map(kind: str, mode: str) -> dict[int, int]:
    """클래스 → 0 대상 / 1 비대상. v1 은 ripe 만 대상 (두 모드 같음)."""
    if kind == "v1":
        return {0: 0, 1: 1}
    return {i: 0 if i in MODES[mode] else 1 for i in range(len(CLASS_NAMES))}


def names_yaml() -> str:
    return "names:\n" + "".join(f"  {i}: {n}\n" for i, n in enumerate(CLASS_NAMES))


def load_bounds(path) -> dict:
    d = json.loads(Path(path).expanduser().read_text())
    missing = [k for k in BOUND_KEYS if k not in d]
    if missing:
        raise ValueError(f"{path}: {missing} 없음 — 7단계 stages_v2.json 이 아니다 (python stages.py --out … 로 다시 만든다)")
    return {k: float(d[k]) for k in BOUND_KEYS}


def main(a) -> None:
    b = ripeness_bounds()
    out = {**b, "classes": list(CLASS_NAMES), "bounds": list(BOUNDS), "modes": {k: list(v) for k, v in MODES.items()},
           "_definition": f"착색 = 생성기 coverage = (숙도 − {COVER_START}) / {COVER_SPAN} (끝 → 꼭지 길이 비율)"}
    p = Path(a.out).expanduser()
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print("경계 숙도: " + " · ".join(f"{k} {v:.3f}" for k, v in b.items()))
    print(f"저장: {p}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    main(ap.parse_args())
