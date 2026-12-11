"""딸기 과육 USD 를 여러 개 만든다.

실행 (ros_ws/src/Hoteasik/isaac 에서):
    strawberry_asset/isaac_py.sh strawberry_asset/make_berries.py   # → cobot3/world/strawberries

출력: <out>/berry_000.usd …, <out>/textures/berry_000_{albedo,normal,rough}.png, <out>/berries.json
같은 --seed 는 항상 같은 결과.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from berry_shape import SHAPE_CLASS_NAMES, make_body_mesh, sample_shape
from berry_texture import achene_count, make_textures, save_textures
from usd_berry import write_berry_usd

RIPE_RANGE = (0.85, 1.0)
UNRIPE_RANGE = (0.1, 0.6)


DEFAULT_OUT = Path(__file__).resolve().parents[5] / "world" / "strawberries"  # cobot3/world/strawberries


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--count", type=int, default=20)
    ap.add_argument("--ripe-fraction", type=float, default=0.7)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--tex-size", type=int, default=1024)
    args = ap.parse_args(argv)

    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    n_ripe = int(round(args.count * args.ripe_fraction))
    ripe_flags = np.array([True] * n_ripe + [False] * (args.count - n_ripe))
    np.random.default_rng([args.seed, 999_999]).shuffle(ripe_flags)
    # 모양 분류는 8종을 돌아가며 배정하고 순서를 섞는다 (개수가 8 이상이면 모든 분류가 나온다)
    class_order = [SHAPE_CLASS_NAMES[k % len(SHAPE_CLASS_NAMES)] for k in range(args.count)]
    np.random.default_rng([args.seed, 999_998]).shuffle(class_order)

    berries = []
    for i in range(args.count):
        name = f"berry_{i:03d}"
        rng = np.random.default_rng([args.seed, i])
        shape = sample_shape(rng, classes=[class_order[i]])
        ripe = bool(ripe_flags[i])
        ripeness = float(rng.uniform(*(RIPE_RANGE if ripe else UNRIPE_RANGE)))
        mesh = make_body_mesh(shape)
        tex = save_textures(make_textures(shape, ripeness, rng, size=args.tex_size), out / "textures", name)
        write_berry_usd(out / f"{name}.usd", mesh, tex)
        berries.append(dict(
            name=name, file=f"{name}.usd", seed=[args.seed, i], ripe=ripe, ripeness=round(ripeness, 4),
            shape_class=shape.class_name, length=round(shape.length, 5), mean_radius=round(shape.radius, 5),
            max_radius=round(float(np.linalg.norm(mesh.points[:, :2], axis=1).max()), 5),
            n_achenes=achene_count(shape),
        ))
        print(f"{name}: {'ripe' if ripe else 'unripe'} {ripeness:.2f}, 길이 {shape.length * 1000:.1f} mm, "
              f"지름 {2 * shape.radius * 1000:.1f} mm, "
              f"모양 {shape.class_name}")

    meta = dict(seed=args.seed, count=args.count, ripe_fraction=args.ripe_fraction, tex_size=args.tex_size,
                berries=berries)
    (out / "berries.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"{args.count}개 생성: {out}")


if __name__ == "__main__":
    main()
