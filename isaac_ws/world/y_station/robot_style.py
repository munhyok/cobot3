"""로봇 겉모습 테마 (실행할 때만 덮어쓴다. 모델 파일은 그대로, 물리·동작과 무관).

    matte-black : 팔·차체는 무광 블랙, 덱 컨베이어 틀은 알루미늄 은색, 벨트는 검은 고무, 칼날은 금색, 포인트 색은 팔 어깨·손목 끝과 덱 입구 가이드 (A = 주황, B = 청록)

재질은 UsdPreviewSurface 로 만들고, 링크 프림에 '자식보다 우선' 으로 묶는다 → 참조·인스턴스로 들어온 메시에도 먹는다.
손목 카메라, 니퍼 팁, 스펀지 패드, 스토퍼, 상자, 딸기는 건드리지 않는다 (움직임을 눈으로 따라가는 색).
물리를 시작하기 전에 부른다 (시작한 뒤에 프림을 고치면 물리 뷰가 깨질 수 있다).
"""

from __future__ import annotations

from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

LOOKS_ROOT = "/World/StyleLooks"
# 이름: (색, 거칠기, 금속성)
MATTE_BLACK = {
    "body": ((0.016, 0.017, 0.020), 0.70, 0.0),  # 무광 블랙 (차체·팔 몸통)
    "graphite": ((0.075, 0.08, 0.09), 0.50, 0.30),  # 짙은 회색 금속 (틀, 관절 사이)
    "silver": ((0.78, 0.79, 0.81), 0.34, 1.0),  # 알루미늄 (컨베이어 틀·가이드·레일·드럼)
    "gold": ((0.86, 0.58, 0.16), 0.30, 1.0),  # 칼날
    "belt": ((0.020, 0.020, 0.022), 0.72, 0.0),  # 벨트: 검은 고무·PVC (살짝 윤이 난다)
    "seam": ((0.085, 0.085, 0.09), 0.60, 0.0),  # 벨트 가로줄: 얕은 돌기 (벨트가 도는 것이 보이게 남겨 둔다)
    "orange": ((0.95, 0.33, 0.04), 0.42, 0.0),
    "teal": ((0.02, 0.62, 0.60), 0.42, 0.0),
}
STYLES = {"matte-black": MATTE_BLACK}
ARM_SKIP = ("realsense", "angle_bracket", "nipper", "grip_pad", "Looks", "joints", "root_joint")  # 팔에서 그대로 두는 것


def _material(stage, name: str, color, roughness: float, metallic: float) -> UsdShade.Material:
    path = f"{LOOKS_ROOT}/{name}"
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, f"{path}/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def paint(stage, path: str, mat: UsdShade.Material) -> bool:
    """path 아래 전부를 이 재질로 (자식의 재질·표시색보다 우선). 프림이 없으면 False."""
    prim = stage.GetPrimAtPath(path)
    if not prim.IsValid():
        return False
    # 인스턴스로 들어온 메시는 고칠 수 없으므로 먼저 인스턴스를 푼다 (이 실행에서만)
    for q in list(Usd.PrimRange(prim)):
        if q.IsInstance():
            q.SetInstanceable(False)
    strong = UsdShade.Tokens.strongerThanDescendants
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, bindingStrength=strong)
    color = mat.GetPrim().GetChild("Shader").GetAttribute("inputs:diffuseColor").Get()
    for q in Usd.PrimRange(prim):
        if q.IsA(UsdGeom.Subset):  # 면 묶음마다 재질이 따로 묶인 메시: 화면은 부모의 '우선' 묶음을 따르지 않으므로 직접 묶는다
            UsdShade.MaterialBindingAPI.Apply(q).Bind(mat, bindingStrength=strong)
        elif q.IsA(UsdGeom.Gprim) and UsdGeom.Imageable(q).ComputePurpose() != UsdGeom.Tokens.guide:
            UsdShade.MaterialBindingAPI.Apply(q).Bind(mat, bindingStrength=strong)
            UsdGeom.Gprim(q).CreateDisplayColorAttr().Set([color])  # 표시색만 쓰는 화면에서도 같은 색으로
    return True


def apply(stage, style: str, arm: str | None = None, carter: str | None = None, loaders=(), conveyors=()) -> dict:
    """style 테마를 입힌다. loaders = [(로봇 루트 prim, 포인트 색 이름)], conveyors = 벨트가 있는 루트 prim 들. 칠한 프림 수를 돌려준다."""
    spec = STYLES[style]
    UsdGeom.Scope.Define(stage, LOOKS_ROOT)
    mats = {k: _material(stage, k, *v) for k, v in spec.items()}
    done = {"arm": 0, "carter": 0, "loader": 0, "belt": 0}
    if arm:
        # 팔: 링크마다 묶는다. 몸통은 무광 블랙, 어깨(link_1)·손목 끝(link_6)은 포인트 색, 그 사이 관절부(link_3, link_5)는 짙은 회색
        accent, mid = ("link_1", "link_6"), ("link_3", "link_5")
        for child in stage.GetPrimAtPath(arm).GetChildren():
            n = child.GetName()
            if any(s in n for s in ARM_SKIP) or not child.IsA(UsdGeom.Xformable):
                continue
            look = "gold" if "blade" in n else "orange" if n in accent else "graphite" if n in mid else "body"
            done["arm"] += paint(stage, str(child.GetPath()), mats[look])
    if carter:
        for child in stage.GetPrimAtPath(carter).GetChildren():
            if child.IsA(UsdGeom.Xformable):
                look = "graphite" if "wheel" in child.GetName() or "caster" in child.GetName() else "body"
                done["carter"] += paint(stage, str(child.GetPath()), mats[look])
    for root, accent in loaders:
        done["loader"] += paint(stage, f"{root}/MiR250", mats["body"])
        # 덱 컨베이어: 틀·가이드·레일·드럼은 알루미늄 은색 (실제 컨베이어처럼). 벨트와 스토퍼(빨강)는 그대로.
        for part in ("MountPlate", "BeltBed", "Post_0", "Post_1", "Post_2", "Post_3", "Walls/deck_guide_A", "Walls/deck_guide_B"):
            done["loader"] += paint(stage, f"{root}/Module/{part}", mats["silver"])
        for part in ("RailL", "RailR", "DrumHead", "DrumTail"):
            done["loader"] += paint(stage, f"{root}/Belts/deck/Visual/{part}", mats["silver"])
        for part in ("deck_flare_A", "deck_flare_B"):  # 덱 입구의 벌어진 가이드만 포인트 색 = 로봇을 구분하는 표시
            done["loader"] += paint(stage, f"{root}/Module/Walls/{part}", mats[accent])
    for root in conveyors:  # 벨트 면과 가로줄 (교환대 + 로봇 덱). 드럼·레일·다리·판은 원래 금속 재질 그대로
        prim = stage.GetPrimAtPath(root)
        for q in (Usd.PrimRange(prim) if prim.IsValid() else ()):
            name = q.GetName()
            if name == "Surface" or name.startswith("Slat_"):
                done["belt"] += paint(stage, str(q.GetPath()), mats["belt" if name == "Surface" else "seam"])
    return done
