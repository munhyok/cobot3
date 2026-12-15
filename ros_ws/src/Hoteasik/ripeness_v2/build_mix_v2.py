"""학습 v2 후보 데이터 yaml: R (실사 v2 만) · B (합성 v2 만) · C1 (1:1) · C2 (1:2) — sim_adapt/build_mix 함수 재사용.

- 실사 = s2_v2 train (privacy_exclude.txt 이미지 제외), 합성 = sim_synth_v2 train.
- val = 실사 s2_v2 val + 합성 v2 val (모든 후보 같음). 시험 이미지(test, sim_…)가 들어가면 ValueError.
- 출력: ~/strawberry_ml/datasets/sim_mix_v2/<후보>.yaml (names 7개: stages.py).

사용 (ml .venv): python build_mix_v2.py
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
for p in (HERE, HERE.parent / "sim_adapt", HERE.parent / "ml"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from build_mix import _check, mix_lists  # noqa: E402
from stages import names_yaml  # noqa: E402

CANDIDATES_V2 = {"R": (1, 0), "B": (0, 1), "C1": (1, 1), "C2": (1, 2)}  # (실사 포함, 실사 1장당 합성 장수)


def write_candidate_v2(out: Path, name: str, train: list[str], val: list[str]) -> Path:
    _check(val)
    out.mkdir(parents=True, exist_ok=True)
    (out / f"{name}_train.txt").write_text("".join(p + "\n" for p in train))
    (out / "val.txt").write_text("".join(p + "\n" for p in val))
    y = out / f"{name}.yaml"
    y.write_text(f"# build_mix_v2.py 후보 {name}: 학습 {len(train)}장, val {len(val)}장 (착색 7단계)\n"
                 f"path: {out}\ntrain: {name}_train.txt\nval: val.txt\ntest: val.txt\n"
                 "kpt_shape: [3, 3]\nflip_idx: [0, 1, 2]\n" + names_yaml())
    return y


def main(a) -> None:
    from strawberry_common import DATASETS, METRICS, list_images
    real_root = Path(a.real_root or DATASETS / "s2_v2" / "images")
    syn_root = Path(a.synth_root or DATASETS / "sim_synth_v2" / "images")
    excl = Path(a.exclude or METRICS / "sim_adapt" / "privacy_exclude.txt")
    exclude = set(excl.read_text().split()) if excl.exists() else set()
    if not excl.exists():
        print(f"경고: 개인정보 제외 목록이 없다 ({excl}) — 실사 전부 사용")
    # 실사는 심볼릭 링크 경로 그대로 쓴다 (Ultralytics 가 경로 문자열로 labels 를 찾음). 제외 목록은 s2 원본 경로 기준이라 이름으로 비교.
    ex_names = {Path(p).name for p in exclude}
    real_tr = [str(p) for p in list_images(real_root / "train") if p.name not in ex_names]
    real_va = [str(p) for p in list_images(real_root / "val") if p.name not in ex_names]
    syn_tr = [str(p) for p in list_images(syn_root / "train")]
    syn_va = [str(p) for p in list_images(syn_root / "val")]
    out = Path(a.out or DATASETS / "sim_mix_v2")
    val = sorted(real_va) + sorted(syn_va)
    for name, (rw, spr) in CANDIDATES_V2.items():
        tr = mix_lists(real_tr, syn_tr, rw, spr, seed=a.seed)
        y = write_candidate_v2(out, name, tr, val)
        print(f"{name}: 학습 {len(tr)}장 (실사 {sum('/s2_v2/' in p for p in tr)}) · val {len(val)} → {y}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--real-root")
    ap.add_argument("--synth-root")
    ap.add_argument("--exclude")
    ap.add_argument("--out")
    ap.add_argument("--seed", type=int, default=0)
    main(ap.parse_args())
