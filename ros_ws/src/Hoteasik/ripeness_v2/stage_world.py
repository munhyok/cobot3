"""숙도별 월드 만들기: final_test.usd 의 딸기를 착색 단계 하나 위주로 바꾼 사본을 단계마다 만든다 (원본 불변).

단계마다
  - final_test.usd 가 쓰는 모종 변형(variants/v2/X.usd)을 world/variants/final_<단계>/X.usd 로 복사하면서
    딸기 참조를 새 딸기 세트(--berries)의 파일로 바꾼다.
  - 비율: 주 단계 --main-frac (기본 0.7), 나머지는 위아래 이웃 단계에 똑같이 나눈다 (c90 은 c80 만, c40 은 c50 · u40).
    비율은 실제 열매 수(변형 안 열매 수 × 그 변형을 쓰는 모종 자리 수)로 맞춘다. 어느 딸기가 어디에 가는지는 --seed 로 무작위.
  - world/integration/final_test_<단계>.usd 는 원본과 같고, 변형 참조만 새 폴더로 바꾼다.
출력 파일 · 폴더가 하나라도 이미 있으면 아무것도 쓰지 않고 멈춘다.

사용 (Isaac python, SimulationApp 불필요):
  isaac/strawberry_asset/isaac_py.sh ripeness_v2/stage_world.py --berries ~/Desktop/cobot3/world/strawberries_final_c \
     --stages-json ~/strawberry_ml/metrics/train_v2/stages_v2.json
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
from pathlib import Path

import numpy as np

from retarget_variants import BERRY_REF, new_ref, rebase_ref
from stages import CLASS_NAMES, load_bounds, stage_of_ripeness

WORLD = Path.home() / "Desktop" / "cobot3" / "world"
DEFAULT_TARGETS = ("c90", "c80", "c70", "c60", "c50", "c40")


# ============================================================
# 순수 함수 (numpy)
# ============================================================
def stage_probs(main: int, main_frac: float, n: int = len(CLASS_NAMES)) -> list[float]:
    """주 단계 main_frac, 나머지는 위아래 이웃 단계(있는 것만)에 똑같이."""
    nb = [k for k in (main - 1, main + 1) if 0 <= k < n]
    p = [0.0] * n
    p[main] = float(main_frac)
    for k in nb:
        p[k] = (1.0 - main_frac) / len(nb)
    return p


def assign_stages(units: list, weights: dict, probs: list[float], seed: int) -> dict:
    """열매 참조 단위(변형, 참조)마다 단계. 가중치(실제 열매 수) 합의 단계별 비율이 probs 에 가깝게.
    무작위 순서로 섞은 뒤 무거운 단위부터, 목표보다 가장 모자란 단계에 넣는다."""
    rng = np.random.default_rng(seed)
    order = [units[i] for i in rng.permutation(len(units))]
    order.sort(key=lambda u: -weights.get(u, 0))  # 안정 정렬: 같은 무게끼리는 섞인 순서
    ks = [k for k, p in enumerate(probs) if p > 0]
    got = {k: 0.0 for k in ks}
    total = 0.0
    out = {}
    for u in order:
        w = float(weights.get(u, 0))
        total += w
        k = max(ks, key=lambda k: (probs[k] * total - got[k], probs[k]))
        got[k] += w
        out[u] = k
    return out


def pick_files(stage_of_unit: dict, files_by_stage: dict, seed: int) -> dict:
    """단위마다 그 단계의 딸기 파일. 단계 안에서는 섞은 목록을 돌아가며 써서 최대한 겹치지 않게."""
    rng = np.random.default_rng(seed)
    pools, pos, out = {}, {}, {}
    for u in sorted(stage_of_unit):
        k = stage_of_unit[u]
        if not files_by_stage.get(k):
            raise ValueError(f"딸기 세트에 {CLASS_NAMES[k]} 딸기가 없다")
        if k not in pools:
            pools[k] = [files_by_stage[k][i] for i in rng.permutation(len(files_by_stage[k]))]
            pos[k] = 0
        out[u] = pools[k][pos[k] % len(pools[k])]
        pos[k] += 1
    return out


# ============================================================
# USD (pxr)
# ============================================================
def _sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def berry_units(world: Path):
    """월드를 열어 (변형 파일 경로, 딸기 참조 문자열) → 열매 수, 그리고 월드 레이어의 변형 참조 → 변형 파일 경로."""
    from pxr import Sdf, Usd
    stage = Usd.Stage.Open(str(world))
    counts = {}
    it = iter(Usd.PrimRange(stage.GetPseudoRoot()))
    for prim in it:
        if prim.GetName() != "Berry" or "/Variant/" not in str(prim.GetPath()):
            continue
        it.PruneChildren()
        for spec in prim.GetPrimStack():
            hit = [r.assetPath for r in spec.referenceList.GetAddedOrExplicitItems() if r.assetPath and BERRY_REF.search(r.assetPath)]
            if hit:
                key = (str(Path(spec.layer.realPath).resolve()), hit[0])
                counts[key] = counts.get(key, 0) + 1
                break
        else:
            raise SystemExit(f"딸기 참조를 못 찾음: {prim.GetPath()}")
    root = Sdf.Layer.FindOrOpen(str(world))
    var_refs = {}
    for ref in root.GetExternalReferences():
        if Path(ref).name.startswith("strawberry_plant_"):
            var_refs[ref] = (world.parent / ref).resolve() if not os.path.isabs(ref) else Path(ref)
    return counts, var_refs


def make_one(a, target: str, world: Path, berries: Path, files_by_stage: dict, counts: dict, var_refs: dict,
             out_world: Path, out_vars: Path, seed: int) -> dict:
    from pxr import Sdf
    main = CLASS_NAMES.index(target)
    var_files = sorted(set(var_refs.values()))
    units = []
    for vf in var_files:  # 변형 안 모든 딸기 참조 (열매 수 0 인 것도 단계를 준다)
        lay = Sdf.Layer.OpenAsAnonymous(str(vf))
        units += [(str(vf), r) for r in sorted(set(lay.GetExternalReferences())) if BERRY_REF.search(r)]
    stage_of_unit = assign_stages(units, counts, stage_probs(main, a.main_frac), seed)
    file_of_unit = pick_files(stage_of_unit, files_by_stage, seed)

    out_vars.mkdir(parents=True)
    for vf in var_files:
        src = Path(vf)
        lay = Sdf.Layer.OpenAsAnonymous(str(src))
        for ref in list(lay.GetExternalReferences()):
            if BERRY_REF.search(ref):
                lay.UpdateExternalReference(ref, new_ref(file_of_unit[(str(src), ref)], berries, out_vars))
            else:
                nr = rebase_ref(ref, src.parent, out_vars.resolve())
                if nr != ref:
                    lay.UpdateExternalReference(ref, nr)
        lay.Export(str(out_vars / src.name))
    var_json = Path(var_files[0]).parent / "variants.json"
    if var_json.exists():
        shutil.copy2(var_json, out_vars / "variants.json")

    wl = Sdf.Layer.OpenAsAnonymous(str(world))
    for ref, vf in var_refs.items():
        wl.UpdateExternalReference(ref, os.path.relpath(out_vars / vf.name, out_world.parent).replace(os.sep, "/"))
    if out_world.parent.resolve() != world.parent.resolve():
        raise SystemExit("월드 사본은 원본과 같은 폴더에 둔다 (다른 상대 참조를 다시 계산하지 않음)")
    wl.Export(str(out_world))

    (out_vars / "mapping.json").write_text(json.dumps({
        "world": str(world), "out_world": str(out_world), "berries": str(berries), "target": target,
        "main_frac": a.main_frac, "seed": seed,
        "units": [{"variant": Path(v).name, "ref": r, "count": counts.get((v, r), 0), "stage": CLASS_NAMES[stage_of_unit[(v, r)]],
                   "file": file_of_unit[(v, r)]} for v, r in sorted(stage_of_unit)]}, indent=1, ensure_ascii=False))
    return verify(out_world, berries)


def verify(out_world: Path, berries: Path) -> dict:
    """새 월드를 열어 열매마다 실제 참조 딸기 파일 → 단계 수. 원래 딸기 · 다른 세트 참조가 남으면 멈춘다."""
    from pxr import Usd
    rp = {b["file"]: b["ripeness"] for b in json.loads((berries / "berries.json").read_text())["berries"]}
    stage = Usd.Stage.Open(str(out_world))
    n = {}
    it = iter(Usd.PrimRange(stage.GetPseudoRoot()))
    for prim in it:
        if prim.GetName() != "Berry" or "/Variant/" not in str(prim.GetPath()):
            continue
        it.PruneChildren()
        refs = [r.assetPath for s in prim.GetPrimStack() for r in s.referenceList.GetAddedOrExplicitItems()
                if r.assetPath and BERRY_REF.search(r.assetPath)]
        if not refs or Path(refs[0]).parent.name != berries.name:
            raise SystemExit(f"{out_world.name}: 새 세트가 아닌 딸기 참조 {prim.GetPath()} {refs[:1]}")
        n[Path(refs[0]).name] = n.get(Path(refs[0]).name, 0) + 1
    return n, rp


def main(a) -> None:
    world = Path(a.world).expanduser().resolve()
    berries = Path(a.berries).expanduser().resolve()
    bounds = load_bounds(a.stages_json)
    recs = json.loads((berries / "berries.json").read_text())["berries"]
    files_by_stage = {}
    for b in recs:
        files_by_stage.setdefault(stage_of_ripeness(b["ripeness"], bounds), []).append(b["file"])
    print("딸기 세트 | " + " · ".join(f"{CLASS_NAMES[k]} {len(files_by_stage.get(k, []))}" for k in range(len(CLASS_NAMES))))

    plan = []
    for t in a.targets:
        if t not in CLASS_NAMES:
            raise SystemExit(f"단계 이름이 아니다: {t}")
        plan.append((t, world.parent / f"{world.stem}_{t}{world.suffix}", Path(a.variants_root).expanduser() / f"final_{t}"))
    exist = [str(p) for _, w, v in plan for p in (w, v) if p.exists()]
    if exist:
        raise SystemExit(f"이미 있다 (덮어쓰지 않는다): {exist}")

    counts, var_refs = berry_units(world)
    print(f"원본 | {world.name} 열매 {sum(counts.values())} | 변형 {len(set(var_refs.values()))}종 | 참조 단위 {len(counts)}")
    before = {p: _sha(p) for p in [world, *sorted(set(var_refs.values()))]}
    for i, (t, out_world, out_vars) in enumerate(plan):
        n, rp = make_one(a, t, world, berries, files_by_stage, counts, var_refs, out_world, out_vars, a.seed + i)
        per = {}
        for f, c in n.items():
            k = CLASS_NAMES[stage_of_ripeness(rp[f], bounds)]
            per[k] = per.get(k, 0) + c
        tot = sum(per.values())
        print(f"완료 | {out_world.name} 열매 {tot} | " +
              " · ".join(f"{k} {per[k]} ({per[k] / tot:.0%})" for k in CLASS_NAMES if k in per) +
              f" | 딸기 파일 {len(n)}종 | 변형 → {out_vars}")
    changed = [p.name for p, h in before.items() if _sha(p) != h]
    if changed:
        raise SystemExit(f"원본이 바뀌었다: {changed}")
    print("원본 불변")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default=str(WORLD / "integration" / "final_test.usd"))
    ap.add_argument("--berries", required=True, help="딸기 세트 폴더 (berries.json)")
    ap.add_argument("--stages-json", required=True, help="stages_v2.json (r40 … r90)")
    ap.add_argument("--targets", nargs="+", default=list(DEFAULT_TARGETS))
    ap.add_argument("--main-frac", type=float, default=0.7)
    ap.add_argument("--variants-root", default=str(WORLD / "variants"))
    ap.add_argument("--seed", type=int, default=0)
    main(ap.parse_args())
