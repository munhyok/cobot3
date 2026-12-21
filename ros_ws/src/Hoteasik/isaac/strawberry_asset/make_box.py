"""딸기 수확상자 USD: 빈 상자 1 + 채운 정도(상자 높이 80 mm 대비 평균 높이 25·50·75·100 %)별 n 개.

실행 (ros_ws/src/Hoteasik/isaac 에서):
    strawberry_asset/isaac_py.sh strawberry_asset/make_box.py   # → cobot3/world/box

출력 (<out>):
    harvest_box_empty.usd
    harvest_box_025_00.usd … harvest_box_100_02.usd   (숫자 = 평균 높이 %, 딸기 없는 바닥 포함;
                                                      100 = 림까지 꽉 찬 상자: 림 위 딸기를 빈 곳으로 옮기고 남는 건 뺌)
    clumps/clump_00.usd …            딸기 뭉치 (채운 상자들이 instanceable 로 참조)
    clumps/clump_00_025.usd …        딸기를 25·50·75 % 만 남긴 듬성한 변형
    clumps/lowpoly/berry_XXX_lp.usd  완숙 딸기 저해상도판 (QEM 삼각형 400, 텍스처 = 아틀라스)
    textures/berry_atlas_{albedo,normal}.png  완숙 딸기 색·노멀 256² × 14종 아틀라스 (거칠기는 상수)
    box.json
딸기는 <berries>/berries.json 의 ripe=true 만 쓴다 (원본 딸기 파일은 읽기만). 같은 --seed 는 항상 같은 결과.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image
from pxr import Usd, UsdGeom

from box_math import BoxDims
from berry_atlas import build_atlas, remap_st
from fill_math import (BerrySpec, collision_heightmap, fill_box, heightmap_mesh, make_clump, make_clump_set,
                       settle_over_rim)
from qem import qem_simplify
from usd_box import write_clump, write_empty_box, write_filled_box
from usd_berry import MATERIAL_DEFAULTS, write_berry_usd

WORLD = Path(__file__).resolve().parents[5] / "world"  # cobot3/world


def _read_body(path: Path):
    st = Usd.Stage.Open(str(path))
    body = UsdGeom.Mesh(st.GetPrimAtPath("/Berry/Body"))
    pts = np.array(body.GetPointsAttr().Get(), np.float32)
    nrm = np.array(body.GetNormalsAttr().Get(), np.float32)
    uv = np.array(UsdGeom.PrimvarsAPI(body).GetPrimvar("st").Get(), np.float32)
    counts = np.array(body.GetFaceVertexCountsAttr().Get(), np.int32)
    idx = np.array(body.GetFaceVertexIndicesAttr().Get(), np.int32)
    return pts, nrm, uv, counts, idx


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=WORLD / "box")
    ap.add_argument("--berries", type=Path, default=WORLD / "strawberries")
    ap.add_argument("--levels", type=int, nargs="+", default=[25, 50, 75, 100], help="상자 높이 대비 평균 높이 %%")
    ap.add_argument("--per-level", type=int, default=3)
    ap.add_argument("--rim-full-levels", type=int, nargs="*", default=[50, 75, 100],
                    help="이 단계는 림(80 mm) 위 딸기를 빈 곳으로 옮기고, 안 들어가면 뺀다 (= 림까지 꽉 찬 상자)")
    ap.add_argument("--clumps", type=int, default=6)
    ap.add_argument("--berry-faces", type=int, default=400, help="저해상도 딸기 삼각형 수 (QEM)")
    ap.add_argument("--atlas-tile", type=int, default=256, help="아틀라스 칸 크기 px (딸기 1종)")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args(argv)

    out, bdir = args.out.resolve(), args.berries.resolve()
    d = BoxDims()
    meta_b = json.loads((bdir / "berries.json").read_text())
    ripe = [b for b in meta_b["berries"] if b["ripe"]]
    if not ripe:
        raise SystemExit(f"완숙 딸기가 없음: {bdir / 'berries.json'}")

    # 1) 텍스처 아틀라스 (색·노멀) + 거칠기 상수
    tdir = bdir / "textures"
    load = lambda n, k: np.asarray(Image.open(tdir / f"{n}_{k}.png").convert("RGB"))  # noqa: E731
    cols = int(np.ceil(np.sqrt(len(ripe))))
    atlas = {"albedo": build_atlas([load(b["name"], "albedo") for b in ripe], tile=args.atlas_tile, cols=cols),
             "normal": build_atlas([load(b["name"], "normal") for b in ripe], tile=args.atlas_tile, cols=cols,
                                   normal=True)}
    tex = {}
    for k, img in atlas.items():
        tex[k] = out / "textures" / f"berry_atlas_{k}.png"
        tex[k].parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(img, "RGB").save(tex[k])
    rough = float(np.mean([np.asarray(Image.open(tdir / f"{b['name']}_rough.png").convert("L")) for b in ripe]) / 255)
    mat = dict(MATERIAL_DEFAULTS, reflection_roughness_texture_influence=0.0, reflection_roughness_constant=rough)

    # 2) 저해상도 딸기 (QEM)
    lp_files, specs, lp_stats = [], [], []
    for i, b in enumerate(ripe):
        pts, nrm, uv, counts, idx = _read_body(bdir / b["file"])
        lp = qem_simplify(pts, counts, idx, uv, nrm, target_faces=args.berry_faces)
        lp.st = remap_st(lp.st, i, tile=args.atlas_tile, cols=cols, size=atlas["albedo"].shape[0])
        f = out / "clumps" / "lowpoly" / f"{b['name']}_lp.usd"
        write_berry_usd(f, lp, tex, material=mat)
        lp_files.append(f)
        lp_stats.append(dict(faces=int(len(lp.face_vertex_counts)), verts=int(len(lp.points))))
        specs.append(BerrySpec(idx=i, length=float(b["length"]), radius=float(b["max_radius"])))

    # 3) 뭉치
    base = [make_clump(specs, np.random.default_rng([args.seed, 1000 + k])) for k in range(args.clumps)]
    cset = make_clump_set(base, np.random.default_rng([args.seed, 2000]))
    clump_files = []
    for c, b, fr in zip(cset.clumps, cset.base, cset.frac):
        f = out / "clumps" / (f"clump_{b:02d}.usd" if fr == 1.0 else f"clump_{b:02d}_{round(fr * 100):03d}.usd")
        write_clump(f, c, lp_files)
        clump_files.append(f)

    # 4) 빈 상자 + 채운 상자
    empty = out / "harvest_box_empty.usd"
    write_empty_box(empty, d)
    boxes = []
    for lv in args.levels:
        target = d.height * lv / 100
        for s in range(args.per_level):
            fill = fill_box(cset, d, target, np.random.default_rng([args.seed, lv, s]), specs=specs)
            settle = None
            if lv in args.rim_full_levels:
                fill, settle = settle_over_rim(fill, cset, specs, d, np.random.default_rng([args.seed, lv, s, 1]))
            xs, ys, Z = collision_heightmap(fill, d)
            f = out / f"harvest_box_{lv:03d}_{s:02d}.usd"
            write_filled_box(f, empty, clump_files, fill, heightmap_mesh(xs, ys, Z), lp_files)
            top = fill.top_map[np.isfinite(fill.top_map)]
            boxes.append(dict(file=f.name, level_pct=lv, target_mean=round(target, 4),
                              mean=round(float(fill.height.mean()), 4), seed=[args.seed, lv, s],
                              rim_full=settle is not None, settle=settle,
                              n_berries=len(fill.all_berries(cset.clumps)),
                              top_max=round(float(top.max()), 4),
                              bare_floor=round(float((~np.isfinite(fill.top_map)).mean()), 3),
                              items=[dict(clump=str(clump_files[it[0]].relative_to(out)), x=it[1], y=it[2], z=it[3],
                                          yaw=it[4]) for it in fill.items],
                              berries=[dict(berry=ripe[p.spec_i]["name"], origin=np.round(p.origin, 6).tolist(),
                                            rot=np.round(p.rot, 6).tolist()) for p in fill.berries]))
            print(f"{f.name}: 딸기 {boxes[-1]['n_berries']}개, 평균 높이 {boxes[-1]['mean'] * 1000:.0f} mm, "
                  f"최고 {boxes[-1]['top_max'] * 1000:.0f} mm" + (f", 림 위 {settle['over_rim']}개 중 "
                  f"{settle['moved']}개 옮김·{settle['discarded']}개 뺌" if settle else ""))

    meta = dict(
        seed=args.seed, units="m", up="Z", origin="바닥 중심",
        dims_mm=dict(length=525, width=330, height=80, floor=[455, 280], wall_top=[492, 302], wall_t=2.5,
                     floor_t=3.0, rim=[11, 8]),
        empty=empty.name,
        berries=[dict(name=b["name"], lowpoly=str(lp_files[i].relative_to(out)), **lp_stats[i]) for i, b in enumerate(ripe)],
        berry_material=dict(atlas={k: str(v.relative_to(out)) for k, v in tex.items()}, atlas_tile=args.atlas_tile,
                            reflection_roughness_constant=round(rough, 4)),
        clumps=[dict(file=str(f.relative_to(out)), n_berries=len(c.placed), tile=list(c.tile), base=b, frac=fr)
                for f, c, b, fr in zip(clump_files, cset.clumps, cset.base, cset.frac)],
        level_definition="평균 높이 = 안쪽 바닥 전체(2 mm 격자)에서 표면 높이의 평균, 딸기 없는 곳은 바닥 윗면 3 mm",
        boxes=boxes,
    )
    (out / "box.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False))
    print(f"→ {out}")


if __name__ == "__main__":
    main()
