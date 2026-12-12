"""일회성: Hoteasik/isaac/world 에 cobot3 만으로 열리는 월드 USD 를 만든다."""
import os
import shutil
from pathlib import Path
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

COBOT3 = Path(__file__).resolve().parents[3]                       # cobot3 저장소 (docs/report/<자료>/ 기준)
# 원본 큐브 씬·D455 는 저장소 밖 작업공간에 있다. 위치가 다르면 COBOT3_WS 로 지정
COBOT3_WS = Path(os.environ.get("COBOT3_WS", Path.home() / "cobot3_ws")).expanduser()
SRC_SCENE = str(COBOT3_WS / "isaacpjt/M0609/scenes/pick_place_cube_ros.usd")
SRC_WRAP = str(COBOT3_WS / "isaacpjt/M0609/robot/m0609_rg2_d455.usd")
SRC_D455 = str(COBOT3_WS / "isaacpjt/M0609/robot/rsd455.usd")
SRC_FARM = str(COBOT3 / "ws/src/djshs2017/strawberry_sim/out/house_dev_1m_02.usd")
OUT = COBOT3 / "ros_ws/src/Hoteasik/isaac/world"
ROBOT_REL = "../../../../../isaac_ws/isaacpjt/M0609/robot/m0609_rg2/m0609_rg2.usd"
assert (OUT / ROBOT_REL).resolve().exists(), (OUT / ROBOT_REL).resolve()

# 1) D455
if not (OUT / 'rsd455.usd').exists(): shutil.copy(SRC_D455, OUT / "rsd455.usd")

# 2) 로봇 + D455 래퍼 (payload 경로만 cobot3 안으로)
wrap = Sdf.Layer.FindOrOpen(SRC_WRAP)
w = Sdf.Layer.FindOrOpen(str(OUT / "m0609_rg2_d455.usd")) or Sdf.Layer.CreateNew(str(OUT / "m0609_rg2_d455.usd"))
w.TransferContent(wrap)
w.GetPrimAtPath("/m0609_rg2").payloadList.prependedItems = [Sdf.Payload(ROBOT_REL)]
w.GetPrimAtPath("/m0609_rg2/angle_bracket/realsence_d455").payloadList.prependedItems = [Sdf.Payload("./rsd455.usd")]
w.Save()

# 3) 딸기 모종 1 개 + 달린 열매 (시각용: 물리 제거)
row = "/World/Farm/Row_00"
fst = Usd.Stage.Open(SRC_FARM)
mask = Usd.StagePopulationMask([f"{row}/Looks", f"{row}/Plants/Plant_00000", f"{row}/Berries"])
farm = Usd.Stage.OpenMasked(SRC_FARM, mask).Flatten()
stems = UsdGeom.Mesh(fst.GetPrimAtPath(f"{row}/Plants/Plant_00000/Stems")).GetExtentAttr().Get()
lo, hi = stems[0] - Gf.Vec3f(0.01), stems[1] + Gf.Vec3f(0.01)
berries = []
for b in fst.GetPrimAtPath(f"{row}/Berries").GetChildren():
    t = b.GetChild("Fruit").GetAttribute("xformOp:translate").Get()
    if lo[0] <= t[0] <= hi[0] and lo[1] <= t[1] <= hi[1]:
        berries.append((b.GetName(), t))
anchor = sum((Gf.Vec3d(t) for _, t in berries), Gf.Vec3d(0)) / len(berries)
print("berries", [n for n, _ in berries], "anchor", anchor)

s = Sdf.Layer.CreateNew(str(OUT / "strawberry_plant.usd"))
s.defaultPrim = "Strawberry"
root = Sdf.CreatePrimInLayer(s, "/Strawberry"); root.specifier = Sdf.SpecifierDef; root.typeName = "Xform"
Sdf.CreatePrimInLayer(s, "/Strawberry/Looks").specifier = Sdf.SpecifierDef
for m in ("Strawberry", "Stem", "Plant"):
    Sdf.CopySpec(farm, f"{row}/Looks/{m}", s, f"/Strawberry/Looks/{m}")
# 모종 원점을 열매 평균 위치로: 자식 Xform 하나에 -anchor 이동
body = Sdf.CreatePrimInLayer(s, "/Strawberry/Plant"); body.specifier = Sdf.SpecifierDef; body.typeName = "Xform"
Sdf.CopySpec(farm, f"{row}/Plants/Plant_00000/Foliage", s, "/Strawberry/Plant/Foliage")
Sdf.CopySpec(farm, f"{row}/Plants/Plant_00000/Stems", s, "/Strawberry/Plant/Stems")
Sdf.CreatePrimInLayer(s, "/Strawberry/Plant/Berries").specifier = Sdf.SpecifierDef
for n, _ in berries:
    Sdf.CreatePrimInLayer(s, f"/Strawberry/Plant/Berries/{n}").specifier = Sdf.SpecifierDef
    Sdf.CopySpec(farm, f"{row}/Berries/{n}/Fruit", s, f"/Strawberry/Plant/Berries/{n}/Fruit")
s.Save()
st = Usd.Stage.Open(s)
UsdGeom.Xform(st.GetPrimAtPath("/Strawberry")).AddTranslateOp()  # 월드에서 위치를 덮어쓴다
UsdGeom.Xformable(st.GetPrimAtPath("/Strawberry/Plant")).AddTranslateOp().Set(-anchor)
for p in st.Traverse():
    for api in list(p.GetAppliedSchemas()):
        if api.startswith("Physics") or api.startswith("Physx"):
            p.RemoveAppliedSchema(api)
    for a in p.GetAuthoredAttributes():
        if a.GetName().startswith(("physics:", "physxRigidBody:")):
            p.RemoveProperty(a.GetName())
    rel = p.GetRelationship("material:binding")
    if rel and rel.GetTargets():
        rel.SetTargets([Sdf.Path("/Strawberry/Looks/" + rel.GetTargets()[0].name)])
st.GetRootLayer().Save()

# 4) 월드: 큐브 씬 복사 → 로봇 경로 교체, red_block 제거, 딸기 추가
scene = Sdf.Layer.FindOrOpen(SRC_SCENE)
wl = Sdf.Layer.CreateNew(str(OUT / "strawberry_view_world.usd"))
wl.TransferContent(scene)
wl.GetPrimAtPath("/World/m0609_rg2_d455").referenceList.prependedItems = [Sdf.Reference("./m0609_rg2_d455.usd")]
del wl.GetPrimAtPath("/World").nameChildren["red_block"]
wl.Save()
ws = Usd.Stage.Open(wl)
sp = ws.DefinePrim("/World/Strawberry", "Xform")
sp.GetReferences().AddReference("./strawberry_plant.usd")
sp.GetAttribute("xformOp:translate").Set(Gf.Vec3d(0.85, 0.0, 0.55)) if sp.GetAttribute("xformOp:translate") else UsdGeom.Xformable(sp).AddTranslateOp().Set(Gf.Vec3d(0.85, 0.0, 0.55))
wl.Save()
