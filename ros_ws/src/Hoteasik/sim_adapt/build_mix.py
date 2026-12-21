"""후보 학습 데이터 yaml 만들기: B (합성만), C1 (실사 + 합성 1:1), C2 (실사 + 합성 1:2).

- 실사 = s2 train (privacy_exclude.txt 에 있는 이미지는 뺀다), 합성 = sim_synth train.
- val = 실사 s2 val + 합성 val (모든 후보 같은 val → 조기 종료·best.pt 고르는 기준이 같다).
- 운용 시험셋(sim_aisle…, 288장)이나 실사 test 가 학습·val 목록에 들어가면 ValueError.
- 출력: <out>/<후보>.yaml, <후보>_train.txt, val.txt. 학습은 기존 ml/train/train.py 에 --data 로 넘긴다.

사용 (ml .venv):
  python build_mix.py            # 기본 경로 ($D/datasets/s2, $D/datasets/sim_synth, $D/metrics/sim_adapt/privacy_exclude.txt)
"""
from __future__ import annotations

import argparse
import re
from pathlib import Path

import numpy as np

CANDIDATES = {"B": (0, 1), "C1": (1, 1), "C2": (1, 2)}  # 이름: (실사 포함 여부, 실사 1장당 합성 장수; B 는 합성 전부)
FORBIDDEN = re.compile(r"(^sim_)|(/images/test/)")


def _check(paths) -> None:
    bad = [p for p in paths if FORBIDDEN.search(Path(p).name) or FORBIDDEN.search(p)]
    if bad:
        raise ValueError(f"시험 이미지가 학습·val 목록에 들어감 ({len(bad)}장): {bad[:3]}")


def mix_lists(real: list[str], synth: list[str], real_weight: int, synth_per_real: int, seed: int,
              exclude: set[str] | None = None) -> list[str]:
    """real_weight 0 이면 합성 전부. 아니면 실사 전부 + 합성 min(실사×비율, 합성 수) 장 (seed 로 고정 추출)."""
    _check(real)
    _check(synth)
    exclude = exclude or set()
    real = [p for p in real if p not in exclude]
    if real_weight == 0:
        return sorted(synth)
    n = min(len(real) * synth_per_real, len(synth))
    rng = np.random.default_rng(seed)
    pick = sorted(rng.choice(len(synth), n, replace=False)) if n else []
    return sorted(real) + [synth[i] for i in pick]


def write_candidate(out: Path, name: str, train: list[str], val: list[str]) -> Path:
    out.mkdir(parents=True, exist_ok=True)
    (out / f"{name}_train.txt").write_text("".join(p + "\n" for p in train))
    (out / "val.txt").write_text("".join(p + "\n" for p in val))
    y = out / f"{name}.yaml"
    y.write_text(f"# build_mix.py 후보 {name}: 학습 {len(train)}장, val {len(val)}장\n"
                 f"path: {out}\ntrain: {name}_train.txt\nval: val.txt\ntest: val.txt\n"
                 "kpt_shape: [3, 3]\nflip_idx: [0, 1, 2]\nnames:\n  0: ripe\n  1: unripe\n")
    return y


def main(a) -> None:
    from strawberry_common import DATASETS, METRICS, list_images
    real_root = Path(a.real_root or DATASETS / "s2" / "images")
    syn_root = Path(a.synth_root or DATASETS / "sim_synth" / "images")
    excl_path = Path(a.exclude or METRICS / "sim_adapt" / "privacy_exclude.txt")
    if not excl_path.exists():
        raise SystemExit(f"개인정보 점검 결과가 없다: {excl_path} — privacy_check.py 를 먼저 실행")
    exclude = {p.strip() for p in excl_path.read_text().splitlines() if p.strip()}
    real_tr = [str(p) for p in list_images(real_root / "train")]
    syn_tr = [str(p) for p in list_images(syn_root / "train")]
    val = [str(p) for p in list_images(real_root / "val") if str(p) not in exclude] + \
          [str(p) for p in list_images(syn_root / "val")]
    _check(val)
    if not syn_tr:
        raise SystemExit(f"합성 train 이미지가 없다: {syn_root / 'train'}")
    out = Path(a.out or DATASETS / "sim_mix")
    for name, (rw, spr) in CANDIDATES.items():
        train = mix_lists(real_tr, syn_tr, rw, spr, a.seed, exclude)
        y = write_candidate(out, name, train, val)
        syn_set = set(syn_tr)
        n_syn = sum(p in syn_set for p in train)
        print(f"{name}: 학습 {len(train)}장 (실사 {len(train) - n_syn}, 합성 {n_syn}) → {y}")
    print(f"val {len(val)}장 | 개인정보 제외 {len(exclude)}장")


if __name__ == "__main__":
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ml"))
    ap = argparse.ArgumentParser()
    ap.add_argument("--real-root", help="기본 $D/datasets/s2/images")
    ap.add_argument("--synth-root", help="기본 $D/datasets/sim_synth/images")
    ap.add_argument("--exclude", help="기본 $D/metrics/sim_adapt/privacy_exclude.txt")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", help="기본 $D/datasets/sim_mix")
    main(ap.parse_args())
