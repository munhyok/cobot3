"""모종 변형 USD 생성 CLI — 딸기 수에 맞는 화방 줄기를 변형마다 새로 만든다.

    cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/isaac
    strawberry_asset/isaac_py.sh strawberry_asset/place_berries.py               # v1 → cobot3/world/variants/v1 (32개)
    strawberry_asset/isaac_py.sh strawberry_asset/place_berries.py --style v2    # v2 → cobot3/world/variants/v2

--style v1 = 기존 thyrse 화방, v2 = 이진 화방 (마디마다 두 갈래, 딸기는 가지 끝, 분지 1.5배 길이, 화방당 최대 4개).
--out 을 안 주면 world/variants/{style} 에 쓴다.

딸기 수 (기본 1 2 3 4 5 9 10 11) × per-count 개. 원본 줄기·딸기 자리는 숨기고 잎만 남긴다.
파일명 strawberry_plant_s{n}_t{k}_{i:02d}.usd (k = 화방 수), 변형 seed = placement_math.variant_seed(seed, n, i, 재시도).
화방을 못 만들면(PlacementError) 재시도 번호를 올려 최대 5번 다시 시도한다.
--merge 면 기존 variants.json 에 합친다 (같은 파일명은 새 것으로 교체).
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

from pxr import Usd

from placement_math import RETRIES, BerryMeta, PlacementError, variant_seed
from plant_slots import PLANT_DEFAULT, measure_calyx_to_top, read_slots
from truss_math import STYLES, plan_trusses
from usd_truss import stub_offsets, write_truss_usd

COBOT3 = Path(__file__).resolve().parents[5]
BERRIES_DEFAULT = COBOT3 / "world" / "strawberries"
VARIANTS_ROOT = COBOT3 / "world" / "variants"


def _rel(target: Path, start: Path) -> str:
    r = os.path.relpath(Path(target).resolve(), Path(start).resolve())
    return r if r.startswith("..") else "./" + r


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--plant", type=Path, default=PLANT_DEFAULT)
    ap.add_argument("--berries", type=Path, default=BERRIES_DEFAULT)
    ap.add_argument("--style", choices=sorted(STYLES), default="v1",
                    help="v1 = 기존 thyrse 화방, v2 = 이진 화방 (마디마다 두 갈래, 긴 분지)")
    ap.add_argument("--out", type=Path, default=None, help="기본 world/variants/{style}")
    ap.add_argument("--counts", type=int, nargs="+", default=[1, 2, 3, 4, 5, 9, 10, 11])
    ap.add_argument("--per-count", type=int, default=4)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--merge", action="store_true",
                    help="기존 variants.json 의 항목을 남기고 새 변형을 합친다 (같은 파일명은 새 것으로 교체)")
    args = ap.parse_args(argv)
    if args.out is None:
        args.out = VARIANTS_ROOT / args.style

    meta = json.loads((args.berries / "berries.json").read_text(encoding="utf-8"))
    berries = [BerryMeta(name=b["name"], file=b["file"], length=b["length"], max_radius=b["max_radius"], ripe=b["ripe"])
               for b in meta["berries"]]
    plant_stage = Usd.Stage.Open(str(args.plant))
    slots = read_slots(plant_stage)
    by_name = {s.name: s for s in slots}
    offsets = stub_offsets(plant_stage, slots)
    args.out.mkdir(parents=True, exist_ok=True)
    plant_rel, berries_rel = _rel(args.plant, args.out), _rel(args.berries, args.out)

    variants = []
    for n in args.counts:
        for i in range(args.per_count):
            for attempt in range(RETRIES):
                vs = variant_seed(args.seed, n, i, attempt)
                try:
                    plan = plan_trusses(berries, n, vs, slots, offsets, style=args.style)
                    break
                except PlacementError as e:
                    print(f"s{n}_{i:02d}: seed {vs} 실패 ({e}) → 다시 시도")
            else:
                sys.exit(f"s{n}_{i:02d}: {RETRIES}번 모두 화방을 못 만듦")
            fname = f"strawberry_plant_s{n}_t{plan.k}_{i:02d}.usd"
            write_truss_usd(plan, plant_stage, by_name, plant_rel, berries_rel, args.out / fname)
            variants.append(dict(
                file=fname, n=n, k=plan.k, seed=plan.seed,
                trusses=[dict(index=t.index, fruits=[dict(berry=f.berry, order=f.order, ripe=f.ripe, source=f.source_slot)
                                                     for f in t.fruits]) for t in plan.trusses],
            ))
            sizes = [len(t.fruits) for t in plan.trusses]
            print(f"{fname}: 딸기 {n}개, 화방 {plan.k}개 {sizes}, seed {plan.seed}")

    json_path = args.out / "variants.json"
    if args.merge and json_path.exists():
        old = json.loads(json_path.read_text(encoding="utf-8"))
        if (old["plant"], old["berries_dir"]) != (plant_rel, berries_rel):
            sys.exit(f"--merge: 기존 variants.json 의 plant/berries_dir 가 다름 ({old['plant']}, {old['berries_dir']})")
        if old.get("style", "v1") != args.style:
            sys.exit(f"--merge: 기존 variants.json 의 style 이 다름 ({old.get('style', 'v1')})")
        new_files = {v["file"] for v in variants}
        variants = [v for v in old["variants"] if v["file"] not in new_files] + variants
    json_path.write_text(json.dumps(
        dict(style=args.style, plant=plant_rel, berries_dir=berries_rel, calyx_to_top=round(measure_calyx_to_top(slots), 6),
             variants=variants), indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"variants.json 에 {len(variants)}개 기록: {args.out}")


if __name__ == "__main__":
    main()
