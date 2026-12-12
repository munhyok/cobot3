"""모종 배치 변형 USD 생성 CLI.

    cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/isaac
    strawberry_asset/isaac_py.sh strawberry_asset/place_berries.py      # → cobot3/world/variants (12개)

자리 수 (9, 10, 11) × 배치 (spread 흩어짐, cluster 뭉침) × per-combo 개.
파일명 strawberry_plant_s{n}_{layout}_{k:02d}.usd, 변형 seed = placement_math.variant_seed(seed, 조합번호, k, 재시도).
자리를 못 찾으면(PlacementError) 재시도 번호를 올려 최대 5번 다시 시도한다 (다른 변형 seed 와 겹치지 않음).
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

from pxr import Usd

from placement_math import RETRIES, BerryMeta, PlacementError, plan_variant, variant_seed
from plant_slots import PLANT_DEFAULT, measure_calyx_to_top, read_slots
from usd_variant import write_variant_usd

COBOT3 = Path(__file__).resolve().parents[5]
BERRIES_DEFAULT = COBOT3 / "world" / "strawberries"
OUT_DEFAULT = COBOT3 / "world" / "variants"


def _rel(target: Path, start: Path) -> str:
    r = os.path.relpath(Path(target).resolve(), Path(start).resolve())
    return r if r.startswith("..") else "./" + r


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--plant", type=Path, default=PLANT_DEFAULT)
    ap.add_argument("--berries", type=Path, default=BERRIES_DEFAULT)
    ap.add_argument("--out", type=Path, default=OUT_DEFAULT)
    ap.add_argument("--slots", type=int, nargs="+", default=[9, 10, 11])
    ap.add_argument("--layouts", nargs="+", default=["spread", "cluster"])
    ap.add_argument("--per-combo", type=int, default=2)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args(argv)

    meta = json.loads((args.berries / "berries.json").read_text(encoding="utf-8"))
    berries = [BerryMeta(name=b["name"], file=b["file"], length=b["length"], max_radius=b["max_radius"], ripe=b["ripe"])
               for b in meta["berries"]]
    plant_stage = Usd.Stage.Open(str(args.plant))
    slots = read_slots(plant_stage)
    by_name = {s.name: s for s in slots}
    c2t = measure_calyx_to_top(slots)
    args.out.mkdir(parents=True, exist_ok=True)
    plant_rel, berries_rel = _rel(args.plant, args.out), _rel(args.berries, args.out)

    variants = []
    combos = [(n, lay) for n in args.slots for lay in args.layouts]
    for ci, (n, layout) in enumerate(combos):
        for k in range(args.per_combo):
            for attempt in range(RETRIES):
                vs = variant_seed(args.seed, ci, k, attempt)
                try:
                    plan = plan_variant(slots, berries, n, layout, vs, c2t)
                    break
                except PlacementError as e:
                    print(f"s{n}_{layout}_{k:02d}: seed {vs} 실패 ({e}) → 다시 시도")
            else:
                sys.exit(f"s{n}_{layout}_{k:02d}: {RETRIES}번 모두 자리를 못 찾음")
            fname = f"strawberry_plant_s{n}_{layout}_{k:02d}.usd"
            write_variant_usd(plan, plant_stage, by_name, plant_rel, berries_rel, args.out / fname)
            variants.append(dict(
                file=fname, n_slots=n, layout=layout, seed=plan.seed, hidden_slots=plan.hidden_slots,
                placed=[dict(slot=p.slot_name, berry=p.berry, new_slot=p.new_slot, source=p.source_slot,
                             scale=round(float(p.scale), 5)) for p in plan.placed],
            ))
            n_new = sum(p.new_slot for p in plan.placed)
            print(f"{fname}: 과육 {len(plan.placed)}개 (새 자리 {n_new}), 숨긴 자리 {plan.hidden_slots}, seed {plan.seed}")

    (args.out / "variants.json").write_text(json.dumps(
        dict(plant=plant_rel, berries_dir=berries_rel, calyx_to_top=round(c2t, 6), variants=variants),
        indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"{len(variants)}개 생성: {args.out}")


if __name__ == "__main__":
    main()
