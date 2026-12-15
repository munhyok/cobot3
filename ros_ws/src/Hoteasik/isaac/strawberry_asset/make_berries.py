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

from berry_shape import SHAPE_CLASS_NAMES, BerryShape, load_palette, make_body_mesh, sample_shape
from berry_texture import achene_count, make_textures, save_textures

RIPE_RANGE = (0.85, 1.0)
UNRIPE_RANGE = (0.1, 0.6)
# 숙도 분포 기본값 = 예전 동작 (착색 단계 없음). color_calib/fit_ripeness.py 가 ripeness.json 으로 보정값을 만든다.
#   ripe_min        : 후보 모드(--ripeness-list)에서 이 숙도 이상이면 ripe (imanlab 기준: 거의 다 빨개야 ripe)
#   unripe_pale     : 덜 익은 딸기 중 노랑·백색 단계 구간
#   unripe_turning  : 끝부터 물드는 착색 단계 구간 (imanlab 은 이것도 unripe), turning_fraction 비율로 뽑음
DEFAULT_RIPENESS = {"ripe_min": 0.9, "ripe": list(RIPE_RANGE), "unripe_pale": list(UNRIPE_RANGE),
                    "unripe_turning": [0.45, 0.89], "turning_fraction": 0.0}


def load_ripeness_cfg(path=None) -> dict:
    cfg = dict(DEFAULT_RIPENESS)
    if path is not None and Path(path).exists():
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        cfg.update({k: data[k] for k in DEFAULT_RIPENESS if k in data})
    return cfg


def sample_ripeness(rng: np.random.Generator, ripe: bool, cfg: dict) -> float:
    """ripe 면 ripe 구간 균등. 아니면 turning_fraction 확률로 착색 구간, 아니면 노랑·백색 구간.
    turning_fraction 0 이면 난수를 한 번만 써서 예전 make_berries 와 같은 값이 나온다."""
    if ripe:
        return float(rng.uniform(*cfg["ripe"]))
    if cfg["turning_fraction"] > 0 and rng.uniform() < cfg["turning_fraction"]:
        return float(rng.uniform(*cfg["unripe_turning"]))
    return float(rng.uniform(*cfg["unripe_pale"]))


def material_overrides(base: dict, clearcoat: float | None, clearcoat_roughness: float | None,
                       specular: float | None = None) -> dict:
    """딸기 재질 (usd_berry.MATERIAL_DEFAULTS) 에 광택 값을 덮어쓴 새 dict. clearcoat 0 이면 클리어코트를 끈다.
    specular: OmniPBR 기본 반사 세기 specular_level (MDL 기본 0.5). 색 없는 반사광이 ripe 채도를 낮추는지 보정에서 정한다."""
    m = dict(base)
    if specular is not None:
        m["specular_level"] = float(specular)
    if clearcoat is not None:
        m["clearcoat_weight"] = float(clearcoat)
        m["enable_clearcoat"] = clearcoat > 0
    if clearcoat_roughness is not None:
        m["clearcoat_reflection_roughness"] = float(clearcoat_roughness)
    return m


def ripe_flags_from_list(ripeness_list, cfg: dict) -> list[bool]:
    return [bool(r >= cfg["ripe_min"]) for r in ripeness_list]


def real_ripe_fraction(dist: dict) -> float:
    """실측 클래스 비율 (imanlab ripe : unripe)."""
    c = dist["class_counts"]
    return float(c["ripe"]) / float(c["ripe"] + c["unripe"])


def size_scale_at(ripeness: float, curve) -> float:
    """--size-curve (r0, f0, r1, f1): 숙도 r0 이하 f0, r1 이상 f1, 사이는 선형."""
    r0, f0, r1, f1 = map(float, curve)
    return float(np.interp(float(ripeness), [r0, r1], [f0, f1]))


def berry_record(name: str, seed: list, ripe: bool, ripeness: float, shape: BerryShape, mesh, extra: dict | None) -> dict:
    """berries.json 한 줄. 기존 10개 필드는 그대로, 실측 분포로 만들면 pc_scores·d_mm 를 더한다."""
    rec = dict(
        name=name, file=f"{name}.usd", seed=seed, ripe=ripe, ripeness=round(ripeness, 4),
        shape_class=shape.class_name, length=round(shape.length, 5), mean_radius=round(shape.radius, 5),
        max_radius=round(float(np.linalg.norm(mesh.points[:, :2], axis=1).max()), 5),
        n_achenes=achene_count(shape),
    )
    if extra is not None:
        rec.update(pc_scores=extra["pc_scores"], d_mm=extra["d_mm"])
        if "size_scale" in extra:
            rec["size_scale"] = extra["size_scale"]
    return rec


DEFAULT_OUT = Path(__file__).resolve().parents[5] / "world" / "strawberries"  # cobot3/world/strawberries


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--count", type=int, default=20)
    ap.add_argument("--ripe-fraction", type=float, default=None, help="기본 0.7, --real-dist 면 실측 클래스 비율")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--tex-size", type=int, default=1024)
    ap.add_argument("--palette", type=Path, default=None, help="palette.json (없으면 기본 팔레트)")
    ap.add_argument("--ripeness", type=Path, default=None, help="ripeness.json (없으면 예전 분포)")
    ap.add_argument("--ripeness-list", type=float, nargs="+", default=None,
                    help="후보 모드: 이 숙도들로 하나씩 만든다 (--count·--ripe-fraction 무시, ripe = 숙도 ≥ ripe_min)")
    ap.add_argument("--clearcoat", type=float, default=None,
                    help="클리어코트(광택) 세기, 기본 usd_berry.MATERIAL_DEFAULTS 0.5. 0 이면 끔 (색 보정에서 정함)")
    ap.add_argument("--clearcoat-roughness", type=float, default=None, help="클리어코트 반사 거칠기, 기본 0.08")
    ap.add_argument("--specular", type=float, default=None,
                    help="OmniPBR specular_level (기본 MDL 0.5, 지정 안 함). 반사광이 채도를 낮추면 낮춘다 (색 보정에서 정함)")
    ap.add_argument("--real-dist", type=Path, default=None,
                    help="imanlab 실측 분포 real_dist.json (~/strawberry_ml/berry_real) — 모양·크기를 여기서 뽑는다")
    ap.add_argument("--size-curve", type=float, nargs=4, default=None, metavar=("R0", "F0", "R1", "F1"),
                    help="학습 v2: 모양은 모두 ripe 주성분, 길이 · 폭은 숙도로 배율 (R0 이하 F0 → R1 이상 F1 선형). "
                         "--real-dist · --ripeness-list 와 함께. 예: 0.45 0.70 0.90 1.0")
    args = ap.parse_args(argv)
    if args.size_curve is not None and not (args.real_dist and args.ripeness_list):
        ap.error("--size-curve 는 --real-dist 와 --ripeness-list 가 필요하다")
    from usd_berry import MATERIAL_DEFAULTS, write_berry_usd  # pxr 필요 — 숙도·팔레트 함수는 pxr 없이도 쓰게 여기서 읽는다

    palette = load_palette(args.palette)
    rcfg = load_ripeness_cfg(args.ripeness)
    material = material_overrides(MATERIAL_DEFAULTS, args.clearcoat, args.clearcoat_roughness, args.specular)
    real = None
    if args.real_dist:
        from real_dist import load_real_dist, sample_real_shape
        real = load_real_dist(args.real_dist)
    if args.ripe_fraction is None:
        args.ripe_fraction = real_ripe_fraction(real) if real else 0.7
    if args.ripeness_list:
        args.count = len(args.ripeness_list)

    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if args.ripeness_list:
        ripe_flags = np.array(ripe_flags_from_list(args.ripeness_list, rcfg))
    else:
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
        ripe = bool(ripe_flags[i])
        extra = None
        if real and args.size_curve is not None:
            ripeness = float(args.ripeness_list[i])
            scale = size_scale_at(ripeness, args.size_curve)
            shape, extra = sample_real_shape(rng, real, True, size_scale=scale)
            extra["size_scale"] = round(scale, 4)
        elif real:
            shape, extra = sample_real_shape(rng, real, ripe)
        else:
            shape = sample_shape(rng, classes=[class_order[i]])
        if not (real and args.size_curve is not None):
            ripeness = float(args.ripeness_list[i]) if args.ripeness_list else sample_ripeness(rng, ripe, rcfg)
        mesh = make_body_mesh(shape)
        tex = save_textures(make_textures(shape, ripeness, rng, size=args.tex_size, palette=palette),
                            out / "textures", name)
        write_berry_usd(out / f"{name}.usd", mesh, tex, material)
        berries.append(berry_record(name, [args.seed, i], ripe, ripeness, shape, mesh, extra))
        print(f"{name}: {'ripe' if ripe else 'unripe'} {ripeness:.2f}, 길이 {shape.length * 1000:.1f} mm, "
              f"지름 {2 * shape.radius * 1000:.1f} mm, "
              f"모양 {shape.class_name}" + (f" (ripe 주성분, 크기 ×{extra['size_scale']:.3f})" if extra and "size_scale" in extra else ""))

    meta = dict(seed=args.seed, count=args.count, ripe_fraction=args.ripe_fraction, tex_size=args.tex_size,
                berries=berries)
    if args.palette or args.ripeness or args.ripeness_list or args.clearcoat is not None \
            or args.clearcoat_roughness is not None or args.specular is not None or args.real_dist:  # 기본 실행이면 berries.json 모양이 예전과 같게
        meta.update(palette=str(args.palette) if args.palette else None,
                    ripeness_cfg=rcfg, ripeness_list=args.ripeness_list,
                    clearcoat=args.clearcoat, clearcoat_roughness=args.clearcoat_roughness, specular=args.specular)
    if real:
        meta.update(real_dist=str(args.real_dist), jitter=real["jitter"])
    if args.size_curve is not None:
        meta.update(size_curve=list(args.size_curve))
    (out / "berries.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"{args.count}개 생성: {out}")


if __name__ == "__main__":
    main()
