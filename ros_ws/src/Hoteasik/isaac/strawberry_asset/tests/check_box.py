"""make_box.py 결과 검사 (./isaac_py.sh tests/check_box.py <상자폴더>).

모든 .usd 가 열리고, defaultPrim·Z 위·미터, 참조·텍스처 상대경로가 존재하고, 빈 상자 크기가
525×330×80 mm, 채운 상자의 뭉치 인스턴스 수·충돌 설정이 맞는지 본다.
"""
import json
import sys
from pathlib import Path

from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

out = Path(sys.argv[1])
meta = json.loads((out / "box.json").read_text())


def assets_exist(layer_path: Path):
    layer = Sdf.Layer.FindOrOpen(str(layer_path))
    for dep in layer.GetCompositionAssetDependencies():
        assert (layer_path.parent / dep).exists(), (layer_path, dep)
    st = Usd.Stage.Open(str(layer_path))
    for prim in st.Traverse():
        for attr in prim.GetAttributes():
            v = attr.Get()
            if isinstance(v, Sdf.AssetPath) and v.path and not v.path.endswith(".mdl"):
                assert (layer_path.parent / v.path).exists() or Path(v.resolvedPath or "/nonexist").exists(), (
                    layer_path, attr.GetPath(), v.path)


usds = sorted(out.rglob("*.usd"))
for p in usds:
    st = Usd.Stage.Open(str(p))
    assert st.GetDefaultPrim(), p
    assert UsdGeom.GetStageUpAxis(st) == UsdGeom.Tokens.z, p
    assert UsdGeom.GetStageMetersPerUnit(st) == 1.0, p
    assets_exist(p)

# 빈 상자
empty = out / meta["empty"]
st = Usd.Stage.Open(str(empty))
bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]).ComputeWorldBound(st.GetDefaultPrim())
size = bb.ComputeAlignedRange().GetSize()
assert all(abs(a - b) < 0.0015 for a, b in zip(size, (0.525, 0.330, 0.080))), size
root = st.GetDefaultPrim().GetPath()
for name in ("Body", "FloorHoles", "Handle_Left", "Handle_Right"):
    prim = st.GetPrimAtPath(root.AppendChild(name))
    assert prim.IsA(UsdGeom.Mesh), name
    mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
    assert mat, name
body = UsdGeom.Mesh(st.GetPrimAtPath(root.AppendChild("Body")))
assert UsdGeom.PrimvarsAPI(body).GetPrimvar("st"), "Body st 없음"
assert len(body.GetFaceVertexCountsAttr().Get()) < 1500  # 통기구멍은 텍스처
mat, _ = UsdShade.MaterialBindingAPI(body.GetPrim()).ComputeBoundMaterial()
tex = UsdShade.Shader(st.GetPrimAtPath(mat.GetPath().AppendChild("Shader"))).GetInput("diffuse_texture").Get()
assert tex and (empty.parent / tex.path).exists(), tex
coll = [p for p in st.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]
assert len(coll) == 5, len(coll)
assert all(UsdGeom.Imageable(p).ComputeVisibility() == UsdGeom.Tokens.invisible for p in coll)

# 저해상도 딸기: 면 수 상한, 아틀라스 텍스처 공유 (box.json 에 berry_material 이 있을 때)
if "berry_material" in meta:
    atl = {k: (out / v).resolve() for k, v in meta["berry_material"]["atlas"].items()}
    for bm in meta["berries"]:
        p = out / bm["lowpoly"]
        st = Usd.Stage.Open(str(p))
        body = UsdGeom.Mesh(st.GetPrimAtPath("/Berry/Body"))
        assert len(body.GetFaceVertexCountsAttr().Get()) <= 400, p
        sh = UsdShade.Shader(st.GetPrimAtPath("/Berry/Looks/BerryMat/Shader"))
        assert (p.parent / sh.GetInput("diffuse_texture").Get().path).resolve() == atl["albedo"], p
        assert (p.parent / sh.GetInput("normalmap_texture").Get().path).resolve() == atl["normal"], p
        assert not sh.GetInput("reflectionroughness_texture"), p

# 뭉치
clumps = sorted((out / "clumps").glob("clump_*.usd"))
assert len(clumps) == len(meta["clumps"]), (len(clumps), len(meta["clumps"]))
for c in clumps:
    st = Usd.Stage.Open(str(c))
    berries = [p for p in st.GetDefaultPrim().GetChildren()]
    assert berries and all(p.IsInstanceable() for p in berries), c

# 채운 상자
assert len(meta["boxes"]) == 12, len(meta["boxes"])
for b in meta["boxes"]:
    p = out / b["file"]
    st = Usd.Stage.Open(str(p))
    root = st.GetDefaultPrim().GetPath()
    fill = st.GetPrimAtPath(root.AppendChild("Fill")).GetChildren()
    assert len(fill) == len(b["items"]) + len(b["berries"]), (p, len(fill))
    assert all(f.IsInstanceable() for f in fill), p
    fc = st.GetPrimAtPath(root.AppendChild("FillCollision"))
    assert fc.HasAPI(UsdPhysics.CollisionAPI) and fc.HasAPI(UsdPhysics.MeshCollisionAPI), p
    assert UsdPhysics.MeshCollisionAPI(fc).GetApproximationAttr().Get() == UsdPhysics.Tokens.none
    assert UsdGeom.Imageable(fc).ComputeVisibility() == UsdGeom.Tokens.invisible
    pts = UsdGeom.Mesh(fc).GetPointsAttr().Get()
    zmax = max(q[2] for q in pts)
    assert zmax <= 0.15, (p, zmax)
    if b["rim_full"]:
        assert zmax <= 0.080 + 1e-6 and b["top_max"] <= 0.080 + 1e-6, b["file"]
    else:
        assert abs(b["mean"] - b["target_mean"]) <= 0.003, b["file"]
    boxc = [q for q in st.Traverse() if q.HasAPI(UsdPhysics.CollisionAPI)]
    assert len(boxc) == 6, (p, len(boxc))  # 상자 5 + 윗면 1

print("OK", len(usds), "usd")
