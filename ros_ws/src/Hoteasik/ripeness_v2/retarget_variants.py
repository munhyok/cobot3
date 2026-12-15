"""모종 변형 사본 만들기: variants/v2 의 딸기 참조를 다른 딸기 세트로 바꾼다 (원본은 건드리지 않음).

변형 .usd 는 딸기를 `../../strawberries/berry_XXX.usd` 상대 경로로 참조한다.
사본에서는 딸기 참조를 새 세트로, 나머지 상대 참조(strawberry_plant.usd 등)는 사본 위치 기준으로 다시 계산한다.
사본은 서로 다른 참조마다 새 세트의 딸기 하나를 무작위로 골라(seed 고정, 충분하면 중복 없이) 바꿔 Export 한다.
새 세트가 world 밖이면 world/strawberries_<이름>/ 으로 복사한 뒤 참조한다.

사용 (Isaac python):
  isaac/strawberry_asset/isaac_py.sh ripeness_v2/retarget_variants.py \
     --berries ~/Desktop/cobot3/world/strawberries_v2train --out ~/Desktop/cobot3/world/variants/v2_ripe4 --seed 0
  … --berries ~/strawberry_ml/berry_color/v2_final --name realdist --out ~/Desktop/cobot3/world/variants/v2_realdist
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
from pathlib import Path

import numpy as np

WORLD = Path.home() / "Desktop" / "cobot3" / "world"
BERRY_REF = re.compile(r"(^|/)strawberries[^/]*/berry_\d+\.usd$")


def assign_berries(refs: list[str], files: list[str], seed: int) -> dict[str, str]:
    """서로 다른 딸기 참조 → 새 세트 파일 이름. 파일이 참조 수 이상이면 중복 없이."""
    uniq = sorted(set(refs))
    rng = np.random.default_rng(seed)
    files = sorted(files)
    idx = rng.choice(len(files), len(uniq), replace=len(files) < len(uniq))
    return {r: files[int(i)] for r, i in zip(uniq, idx)}


def new_ref(new_file: str, berries_dir: Path, out_dir: Path) -> str:
    """사본 폴더(out_dir)에서 새 딸기 파일로 가는 상대 경로."""
    return os.path.relpath(Path(berries_dir) / new_file, Path(out_dir)).replace(os.sep, "/")


def rebase_ref(ref: str, src_dir: Path, out_dir: Path) -> str:
    """원본 폴더 기준 상대 참조를 사본 폴더 기준으로 다시 계산 (같은 파일을 가리키게). 절대 경로는 그대로."""
    if os.path.isabs(ref):
        return ref
    target = os.path.normpath(os.path.join(str(src_dir), ref))
    return os.path.relpath(target, str(out_dir)).replace(os.sep, "/")


def _sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main(a) -> None:
    from pxr import Sdf
    src, out = Path(a.src).expanduser(), Path(a.out).expanduser()
    world = Path(a.world).expanduser().resolve()
    berries = Path(a.berries).expanduser().resolve()
    if berries.parent != world:  # world 밖 → world/strawberries_<이름> 으로 복사
        dest = world / f"strawberries_{a.name or out.name}"
        if dest.exists():
            raise SystemExit(f"이미 있다: {dest} (지우지 않는다 — 다른 --name 을 주거나 직접 확인)")
        shutil.copytree(berries, dest)
        print(f"딸기 세트 복사: {berries} → {dest}")
        berries = dest
    files = sorted(p.name for p in berries.glob("berry_*.usd"))
    if not files:
        raise SystemExit(f"딸기 USD 가 없다: {berries}")
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f"출력 폴더가 비어 있지 않다: {out}")
    out.mkdir(parents=True, exist_ok=True)

    variants = sorted(src.glob("strawberry_plant_*.usd"))
    before = {p: _sha(p) for p in variants}
    mapping = {}
    for i, v in enumerate(variants):
        lay = Sdf.Layer.OpenAsAnonymous(str(v))
        refs = [r for r in lay.GetExternalReferences() if BERRY_REF.search(r)]
        m = assign_berries(refs, files, a.seed + i)
        for old, f in m.items():
            lay.UpdateExternalReference(old, new_ref(f, berries, out))
        for ref in lay.GetExternalReferences():  # 딸기 말고 나머지 상대 참조 (strawberry_plant.usd 등)
            if ref not in m and not BERRY_REF.search(ref):
                nr = rebase_ref(ref, src.resolve(), out.resolve())
                if nr != ref:
                    lay.UpdateExternalReference(ref, nr)
        lay.Export(str(out / v.name))
        left = [r for r in Sdf.Layer.FindOrOpen(str(out / v.name)).GetExternalReferences()
                if "/strawberries/" in r]
        if left:
            raise SystemExit(f"{v.name}: 원래 딸기 참조가 남았다 {left[:2]}")
        mapping[v.name] = m
    if (src / "variants.json").exists():
        shutil.copy2(src / "variants.json", out / "variants.json")
    (out / "mapping.json").write_text(json.dumps({"berries": str(berries), "seed": a.seed, "variants": mapping},
                                                 indent=1, ensure_ascii=False))
    changed = [p.name for p in variants if _sha(p) != before[p]]
    if changed:
        raise SystemExit(f"원본 변형이 바뀌었다: {changed}")
    print(f"완료 | 변형 {len(variants)}개 → {out} | 딸기 {berries.name} ({len(files)}개) | 원본 불변")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default=str(WORLD / "variants" / "v2"))
    ap.add_argument("--berries", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--name", help="world 밖 세트를 복사할 때 이름 (world/strawberries_<name>), 기본 = out 폴더 이름")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--world", default=str(WORLD), help="딸기 세트를 둘 world 폴더 (점검 때만 바꾼다)")
    main(ap.parse_args())
