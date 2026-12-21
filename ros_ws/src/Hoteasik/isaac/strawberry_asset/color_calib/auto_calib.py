"""D→E→F 자동 실행(run_calib_auto.sh)의 판단 규칙 (numpy 만, Isaac 없음).

- 점수 = 렌더 보고서 첫 표(ripe·unripe × red·hue·sat·val)의 W/IQR 합 + 위치별 색 표 값 합. nan 은 NAN_PENALTY.
- 계속/멈춤: 점수가 직전 회차보다 줄지 않으면, 8개가 모두 '가깝다'면, 팔레트 회차가 max_rounds 면 멈춘다.
  회차 0 = 기준 렌더(반사 고르기에서 고른 sp 렌더, 기존 팔레트). 멈추면 점수가 가장 작은 회차의 팔레트를 쓴다.
- 이상 징후: 측정 0개 후보, 팔레트 값 잘림, 파이썬 Traceback → 스크립트가 다음 단계로 넘어가지 않는다.

CLI (run_calib_auto.sh 가 부른다):
  auto_calib.py next --reports R0 R1 … --labels L0 L1 … --max-rounds 4 --summary auto_summary.md  → "continue" | "stop <최선 회차>"
  auto_calib.py check LOG …           → 이상 징후가 있으면 출력하고 종료 코드 1
  auto_calib.py samples --render D --out DIR [--n 6]   → 렌더 사진 n 장을 고르게 골라 복사
"""
from __future__ import annotations

import argparse
import math
import re
import shutil
import sys
from pathlib import Path

NAN_PENALTY = 10.0
FEATS = [(c, f) for c in ("ripe", "unripe") for f in ("red", "hue", "sat", "val")]
_ANOMALY = [re.compile(p) for p in (r"경고: 측정 0개", r"잘렸다", r"^Traceback \(most recent call last\)")]


def report_rows(path) -> list[tuple[str, str, float, bool]]:
    """report.md 의 첫 표 → [(클래스, 특징, W/IQR, 가깝다?)] (FEATS 에 있는 줄만, 첫 표가 끝나면 멈춤)."""
    rows, in_table = [], False
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if not line.startswith("|"):
            if in_table:
                break
            continue
        in_table = True
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) < 5 or (cells[0], cells[1]) not in FEATS:
            continue
        try:
            w = float(cells[3])
        except ValueError:
            w = float("nan")
        rows.append((cells[0], cells[1], w, cells[4] == "가깝다"))
    return rows


def position_rows(path) -> list[tuple[str, str, float, bool]]:
    """report.md 의 '위치별 색' 표 → [(클래스, 특징, 값, 가깝다?)]. 표가 없으면 []."""
    rows, seen = [], False
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if line.startswith("위치별 색"):
            seen = True
            continue
        if not seen or not line.startswith("|"):
            continue
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) < 5 or (cells[0], cells[1]) not in FEATS:
            continue
        try:
            w = float(cells[3])
        except ValueError:
            w = float("nan")
        rows.append((cells[0], cells[1], w, cells[4] == "가깝다"))
    return rows


def total_score(path) -> float:
    """멈춤 점수 = 전체 색 W/IQR 합 + 위치별 색 값 합 (2026-12-14 위치별 색 보정부터)."""
    return score(report_rows(path)) + score(position_rows(path))


def score(rows) -> float:
    return float(sum(NAN_PENALTY if math.isnan(w) else w for _, _, w, _ in rows))


def all_close(rows) -> bool:
    return len(rows) == len(FEATS) and all(ok for *_, ok in rows)


def decide(scores: list[float], all_close: bool, max_rounds: int) -> str:
    """scores[0] = 회차 0 (기준), scores[k] = 팔레트 k 회차."""
    if all_close or len(scores) - 1 >= max_rounds:
        return "stop"
    if len(scores) >= 2 and scores[-1] >= scores[-2]:
        return "stop"
    return "continue"


def best_round(scores: list[float]) -> int:
    return int(min(range(len(scores)), key=lambda i: scores[i]))


def anomalies(text: str) -> list[str]:
    return [ln for ln in text.splitlines() if any(p.search(ln) for p in _ANOMALY)]


def pick_samples(render: Path, n: int = 6) -> list[Path]:
    imgs = sorted((Path(render) / "images").glob("*.png"))
    if len(imgs) <= n:
        return imgs
    step = len(imgs) / n
    return [imgs[int(i * step)] for i in range(n)]


def _fmt(w: float) -> str:
    return "nan" if math.isnan(w) else f"{w:.2f}"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    n = sub.add_parser("next")
    n.add_argument("--reports", nargs="+", required=True)
    n.add_argument("--labels", nargs="+", required=True)
    n.add_argument("--max-rounds", type=int, default=4)
    n.add_argument("--summary", type=Path, required=True)
    c = sub.add_parser("check")
    c.add_argument("logs", nargs="+")
    s = sub.add_parser("samples")
    s.add_argument("--render", type=Path, required=True)
    s.add_argument("--out", type=Path, required=True)
    s.add_argument("--n", type=int, default=6)
    a = ap.parse_args(argv)

    if a.cmd == "check":
        bad = []
        for lg in a.logs:
            p = Path(lg)
            if p.exists():
                bad += [f"{p.name}: {ln}" for ln in anomalies(p.read_text(encoding="utf-8", errors="replace"))]
        for b in bad:
            print(b)
        return 1 if bad else 0

    if a.cmd == "samples":
        a.out.mkdir(parents=True, exist_ok=True)
        for p in pick_samples(a.render, a.n):
            shutil.copy2(p, a.out / p.name)
        return 0

    rows_all = [report_rows(r) for r in a.reports]
    pos_all = [position_rows(r) for r in a.reports]
    scores = [total_score(r) for r in a.reports]
    close = all_close(rows_all[-1]) and all(ok for *_, ok in pos_all[-1])
    verdict = decide(scores, close, a.max_rounds)
    best = best_round(scores)
    head = "| 회차 | " + " | ".join(f"{c} {f}" for c, f in FEATS) + " | 위치별 합 | 합 |"
    lines = ["# 색 보정 자동 실행 요약", "",
             "W/IQR (< 0.25 가깝다). 합 = 전체 색 8개 + 위치별 색(구간 최댓값) 합. 합이 직전보다 줄지 않거나 모두 가깝거나 최대 회차면 멈춘다.", "",
             head, "|" + "---|" * (len(FEATS) + 3)]
    for lab, rows, pos, sc in zip(a.labels, rows_all, pos_all, scores):
        d = {(c, f): (w, ok) for c, f, w, ok in rows}
        cells = [(_fmt(d[k][0]) + (" ✓" if d[k][1] else "")) if k in d else "—" for k in FEATS]
        lines.append(f"| {lab} | " + " | ".join(cells) + f" | {score(pos):.2f} ({len(pos)}) | {sc:.2f} |")
    lines += ["", f"판단: **{verdict}** · 최선 회차: {a.labels[best]} (합 {scores[best]:.2f})", ""]
    a.summary.parent.mkdir(parents=True, exist_ok=True)
    a.summary.write_text("\n".join(lines), encoding="utf-8")
    print(verdict if verdict == "continue" else f"stop {best}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
