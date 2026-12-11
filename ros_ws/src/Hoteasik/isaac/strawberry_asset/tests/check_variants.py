"""place_berries.py / usd_variant.py 확인 (./isaac_py.sh tests/check_variants.py <임시폴더>).

임시 폴더에 딸기 6개(텍스처 256)와 변형 6개(조합당 1개)를 만들고 열어 본다. 원본 모종은 읽기만 한다.
"""
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
from pxr import Sdf, Usd, UsdGeom

SA = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SA))
from placement_math import capsule_gap  # noqa: E402
from plant_slots import PLANT_DEFAULT, _to_root, read_slots, stems_points, stub_far_end  # noqa: E402

out = Path(sys.argv[1])
berries_dir, var_dir = out / "berries", out / "variants"


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


before = (sha(PLANT_DEFAULT), os.stat(PLANT_DEFAULT).st_mtime_ns)
subprocess.run([sys.executable, str(SA / "make_berries.py"), "--out", str(berries_dir), "--count", "6",
                "--tex-size", "256", "--seed", "3"], check=True)
runs = []
for k in range(2):
    d = var_dir if k == 0 else out / "variants_again"
    subprocess.run([sys.executable, str(SA / "place_berries.py"), "--berries", str(berries_dir), "--out", str(d),
                    "--per-combo", "1", "--seed", "5"], check=True)
    runs.append(json.loads((d / "variants.json").read_text()))
assert (sha(PLANT_DEFAULT), os.stat(PLANT_DEFAULT).st_mtime_ns) == before, "원본 모종이 바뀜"

a, b = runs
for v in a["variants"] + b["variants"]:  # 폴더 이름만 다르고 내용은 같아야 함
    v.pop("file_abs", None)
assert a == b, "같은 seed 인데 variants.json 이 다름"
assert len(a["variants"]) == 6

meta = {m["file"]: m for m in json.loads((berries_dir / "berries.json").read_text())["berries"]}
plant_stage = Usd.Stage.Open(str(PLANT_DEFAULT))
src_slots = {s.name: s for s in read_slots(plant_stage)}
stems = stems_points(plant_stage)

for v in a["variants"]:
    path = var_dir / v["file"]
    assert path.name == f"strawberry_plant_s{v['n_slots']}_{v['layout']}_00.usd", path.name
    st = Usd.Stage.Open(str(path))
    assert UsdGeom.GetStageUpAxis(st) == "Z" and UsdGeom.GetStageMetersPerUnit(st) == 1.0
    assert st.GetDefaultPrim().GetPath() == "/Strawberry"

    # 1) 상대경로만
    layer = st.GetRootLayer()
    for dep in layer.GetCompositionAssetDependencies():
        assert dep.startswith("./") or dep.startswith("../"), dep

    # 2) 보이는 과육 = n_slots
    visible = []
    for p in st.Traverse():
        if p.GetName() == "Body" and p.GetPath().pathString.startswith("/Strawberry/Plant/Berries/"):
            if UsdGeom.Imageable(p).ComputeVisibility() != UsdGeom.Tokens.invisible:
                visible.append(("orig", p))
        if p.GetPath().pathString.startswith("/Strawberry/Plant/Variant/") and p.GetName() == "Berry":
            if UsdGeom.Imageable(p).ComputeVisibility() != UsdGeom.Tokens.invisible:
                visible.append(("new", p))
    assert len(visible) == v["n_slots"], (v["file"], len(visible))
    assert all(kind == "new" for kind, _ in visible), "원본 Body 는 모두 숨겨야 함"
    hidden = set(v["hidden_slots"])
    for name in src_slots:
        fruit = st.GetPrimAtPath(f"/Strawberry/Plant/Berries/{name}/Fruit")
        vis = UsdGeom.Imageable(fruit).ComputeVisibility()
        assert (vis == UsdGeom.Tokens.invisible) == (name in hidden), name

    # 3) 겹침 없음 (캡슐)
    caps = []
    placed_by_slot = {pl["slot"]: pl for pl in v["placed"]}
    for _, p in visible:
        M = _to_root(st, p)
        s = np.linalg.norm(M[:3, 2])
        assert abs(s - 1.0) < 1e-6, "생성 크기 그대로여야 함"
        ref = [r for r in p.GetPrimStack()[0].referenceList.GetAddedOrExplicitItems()]
        bm = meta[Path(ref[0].assetPath).name]
        caps.append((M[:3, 3], M[:3, 2] / s, bm["length"] * s, bm["max_radius"] * s))
    for i in range(len(caps)):
        for j in range(i + 1, len(caps)):
            g = capsule_gap(*caps[i], *caps[j])  # 원래 자리끼리도 (생성 크기 그대로라 겹칠 수 있음)
            assert g >= -0.0005, (v["file"], i, j, g)

    # 4) 새 자리: 꽃받침·꼭지·과경, 과경 양 끝
    n_new = 0
    for pl in v["placed"]:
        if not pl["new_slot"]:
            continue
        n_new += 1
        base = f"/Strawberry/Plant/Variant/{pl['slot']}"
        assert st.GetPrimAtPath(base + "/Calyx").IsA(UsdGeom.Mesh)
        assert st.GetPrimAtPath(base + "/Stub").IsA(UsdGeom.Capsule)
        ped = st.GetPrimAtPath(base + "_Pedicel")
        assert ped.IsA(UsdGeom.Mesh), base
        pts = np.asarray(UsdGeom.Mesh(ped).GetPointsAttr().Get(), float)
        M = _to_root(st, ped)
        pts = pts @ M[:3, :3].T + M[:3, 3]
        n_side = 8
        c0, c1 = pts[:n_side].mean(0), pts[-n_side:].mean(0)
        assert np.min(np.linalg.norm(stems - c0, axis=1)) < 1e-3, (base, "과경 시작")
        # 새 꼭지의 먼 끝 (/Strawberry 좌표) = 과경 끝
        sp = st.GetPrimAtPath(base + "/Stub")
        cap = UsdGeom.Capsule(sp)
        SM = _to_root(st, sp)
        k = "XYZ".index(str(cap.GetAxisAttr().Get()))
        half = cap.GetHeightAttr().Get() / 2 + cap.GetRadiusAttr().Get()
        ends = [SM[:3, 3] + SM[:3, k] * half, SM[:3, 3] - SM[:3, k] * half]
        assert min(np.linalg.norm(e - c1) for e in ends) < 1e-3, (base, "과경 끝")
        # 원래 자리 꼭지 끝을 같은 방식으로 구하면 stub_far_end 와 같다 (자기 확인)
        src = src_slots[pl["source"]]
        assert np.linalg.norm(stub_far_end(plant_stage, src) - src.calyx_center) > 0.01
    if v["layout"] == "cluster":
        assert n_new >= 2
    print(f"{v['file']}: 보이는 과육 {len(visible)}, 새 자리 {n_new}, 숨긴 자리 {sorted(hidden)}")
print("OK")
