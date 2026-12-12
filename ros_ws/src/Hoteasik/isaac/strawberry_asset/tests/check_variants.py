"""place_berries.py / usd_truss.py 확인 (./isaac_py.sh tests/check_variants.py <임시폴더> [변형폴더]).

변형폴더를 주면 그 폴더의 variants.json 에 적힌 변형을 모두 검사만 한다 (생성 안 함).
안 주면 임시 폴더에 딸기 6개(텍스처 256)와 변형(딸기 1·5·11개, 각 1개)을 두 번 만들어 같은지 보고 검사한다.
원본 모종은 읽기만 한다.
"""
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom

SA = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SA))
from placement_math import capsule_gap  # noqa: E402
from truss_math import CROWN  # noqa: E402
from plant_slots import BERRIES, PLANT_DEFAULT, _to_root, read_slots  # noqa: E402

out = Path(sys.argv[1])


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def world_pts(st, prim, pts):
    M = _to_root(st, prim)
    return np.asarray(pts, float) @ M[:3, :3].T + M[:3, 3]


if len(sys.argv) > 2:
    var_dir = Path(sys.argv[2])
    berries_dir = (var_dir / json.loads((var_dir / "variants.json").read_text())["berries_dir"]).resolve()
    a = json.loads((var_dir / "variants.json").read_text())
else:
    berries_dir, var_dir = out / "berries", out / "variants"
    before = (sha(PLANT_DEFAULT), os.stat(PLANT_DEFAULT).st_mtime_ns)
    subprocess.run([sys.executable, str(SA / "make_berries.py"), "--out", str(berries_dir), "--count", "6",
                    "--tex-size", "256", "--seed", "3"], check=True)
    runs = []
    for k in range(2):
        d = var_dir if k == 0 else out / "variants_again"
        subprocess.run([sys.executable, str(SA / "place_berries.py"), "--berries", str(berries_dir), "--out", str(d),
                        "--counts", "1", "5", "11", "--per-count", "1", "--seed", "5"], check=True)
        runs.append(json.loads((d / "variants.json").read_text()))
    assert (sha(PLANT_DEFAULT), os.stat(PLANT_DEFAULT).st_mtime_ns) == before, "원본 모종이 바뀜"
    a, b = runs
    assert a == b, "같은 seed 인데 variants.json 이 다름"
    assert [v["n"] for v in a["variants"]] == [1, 5, 11]

meta = {m["file"]: m for m in json.loads((berries_dir / "berries.json").read_text())["berries"]}
plant_stage = Usd.Stage.Open(str(PLANT_DEFAULT))
slot_names = [s.name for s in read_slots(plant_stage)]

for v in a["variants"]:
    path = var_dir / v["file"]
    assert path.name == f"strawberry_plant_s{v['n']}_t{v['k']}_{path.stem[-2:]}.usd", path.name
    st = Usd.Stage.Open(str(path))
    assert UsdGeom.GetStageUpAxis(st) == "Z" and UsdGeom.GetStageMetersPerUnit(st) == 1.0
    assert st.GetDefaultPrim().GetPath() == "/Strawberry"

    # 1) 상대경로만
    for dep in st.GetRootLayer().GetCompositionAssetDependencies():
        assert dep.startswith("./") or dep.startswith("../"), dep

    # 2) 원본 줄기·과육 모두 숨김, 잎은 보임
    inv = UsdGeom.Tokens.invisible
    assert UsdGeom.Imageable(st.GetPrimAtPath("/Strawberry/Plant/Stems")).ComputeVisibility() == inv
    assert UsdGeom.Imageable(st.GetPrimAtPath("/Strawberry/Plant/Foliage")).ComputeVisibility() != inv
    for name in slot_names:
        assert UsdGeom.Imageable(st.GetPrimAtPath(f"{BERRIES}/{name}/Fruit")).ComputeVisibility() == inv, name

    # 3) 보이는 딸기 = n, 화방 = k
    trusses = [p for p in st.GetPrimAtPath("/Strawberry/Plant/Variant").GetChildren() if p.GetName().startswith("Truss_")]
    assert len(trusses) == v["k"], (v["file"], len(trusses))
    caps, n_vis = [], 0
    for tp in trusses:
        stalk = st.GetPrimAtPath(tp.GetPath().AppendChild("Stalk"))
        assert stalk.IsA(UsdGeom.Mesh)
        pts = world_pts(st, stalk, UsdGeom.Mesh(stalk).GetPointsAttr().Get())
        centers = pts.reshape(-1, 8, 3).mean(1)  # 관 단면 중심 (단면 8각)
        assert centers[:, 2].max() <= CROWN[2] + 0.003, (v["file"], "줄기가 크라운 위로 솟음")
        for fp in tp.GetChildren():
            if not fp.GetName().startswith("Fruit_"):
                continue
            berry = st.GetPrimAtPath(fp.GetPath().AppendChild("Berry"))
            assert UsdGeom.Imageable(berry).ComputeVisibility() != inv
            n_vis += 1
            # 4) 꼭지 먼 끝이 줄기(과경 끝)에 닿음
            sp = st.GetPrimAtPath(fp.GetPath().AppendChild("Stub"))
            cap = UsdGeom.Capsule(sp)
            SM = _to_root(st, sp)
            k = "XYZ".index(str(cap.GetAxisAttr().Get()))
            half = cap.GetHeightAttr().Get() / 2 + cap.GetRadiusAttr().Get()
            ends = [SM[:3, 3] + SM[:3, k] * half, SM[:3, 3] - SM[:3, k] * half]
            BM = _to_root(st, berry)
            far = max(ends, key=lambda e: np.linalg.norm(e - BM[:3, 3]))
            assert np.min(np.linalg.norm(centers - far, axis=1)) < 1e-3, (v["file"], str(fp.GetPath()), "꼭지-과경")
            s = np.linalg.norm(BM[:3, 2])
            assert abs(s - 1.0) < 1e-6, "생성 크기 그대로여야 함"
            ref = berry.GetPrimStack()[0].referenceList.GetAddedOrExplicitItems()[0]
            bm = meta[Path(ref.assetPath).name]
            caps.append((BM[:3, 3], BM[:3, 2], bm["length"], bm["max_radius"]))
    assert n_vis == v["n"], (v["file"], n_vis)

    # 5) 딸기끼리 겹침 없음
    for i in range(len(caps)):
        for j in range(i + 1, len(caps)):
            assert capsule_gap(*caps[i], *caps[j]) >= -0.0005, (v["file"], i, j)
    print(f"{v['file']}: 딸기 {n_vis}, 화방 {len(trusses)}")
print("OK")
