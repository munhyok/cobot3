"""차동구동 로봇 USD 에서 articulation 루트·바퀴 관절·바퀴 치수를 찾는다 (pxr 만 필요, Isaac 없이 테스트 가능).

nova_carter_drive.py (Nova Carter) 와 formation_drive.py (Nova Carter + MiR250) 가 같이 쓴다.
"""

from __future__ import annotations

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics


def find_articulation_root(stage, base: str) -> str:
    for prim in Usd.PrimRange(stage.GetPrimAtPath(base)):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return str(prim.GetPath())
    return base


def find_wheels(stage, base: str):
    """(left_joint_name, right_joint_name, wheel_radius, wheel_base). 못 찾은 값은 None.

    바퀴 관절 : 이름에 'wheel' 이 있고 'caster' 가 없는 RevoluteJoint 중 left/right
    반지름    : 바퀴 링크의 충돌 원통 중 가장 큰 반지름 (없으면 바퀴 축 높이)
    간격      : 두 바퀴 링크 원점(관절 위치) 사이 거리
    """
    joints = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath(base)):
        name = prim.GetName().lower()
        if prim.IsA(UsdPhysics.RevoluteJoint) and "wheel" in name and "caster" not in name:
            joints.append(prim)
    left = next((j for j in joints if "left" in j.GetName().lower()), None)
    right = next((j for j in joints if "right" in j.GetName().lower()), None)
    if left is None or right is None:
        return None, None, None, None

    # 바퀴 링크의 bounding box 는 시각 메시 때문에 실제 바퀴보다 크게 잡힌다 (Nova Carter: 0.19 m / 0.65 m 로 계산됨).
    # 그래서 간격은 두 바퀴 관절(링크 원점) 사이 거리, 반지름은 바퀴 충돌 원통 중 가장 큰 반지름으로 구한다.
    xf = UsdGeom.XformCache()

    def wheel_link(joint):
        targets = UsdPhysics.Joint(joint).GetBody1Rel().GetTargets()
        return stage.GetPrimAtPath(targets[0]) if targets else None

    def link_origin(link):
        return np.array(xf.GetLocalToWorldTransform(link).ExtractTranslation())

    def collider_radius(link):
        radii = [
            UsdGeom.Cylinder(p).GetRadiusAttr().Get()
            for p in Usd.PrimRange(link, Usd.TraverseInstanceProxies())
            if p.IsA(UsdGeom.Cylinder) and p.HasAPI(UsdPhysics.CollisionAPI)
        ]
        return max(radii) if radii else None

    ll, lr = wheel_link(left), wheel_link(right)
    radius = base_w = None
    if ll and lr and ll.IsValid() and lr.IsValid():
        ol, orr = link_origin(ll), link_origin(lr)
        base_w = float(np.linalg.norm(ol - orr))
        rl, rr = collider_radius(ll), collider_radius(lr)
        if rl and rr:
            radius = 0.5 * (rl + rr)
        else:  # 충돌 원통이 없으면 바퀴 축 높이 (로봇 원점이 바닥이라고 가정)
            root_z = xf.GetLocalToWorldTransform(stage.GetPrimAtPath(base)).ExtractTranslation()[2]
            radius = float(0.5 * (ol[2] + orr[2]) - root_z)
    return left.GetName(), right.GetName(), radius, base_w


# Isaac Sim 버전마다 Nova Carter 에셋 위치가 달라서 차례로 찾아본다
NOVA_CARTER_CANDIDATES = [
    "/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd",
    "/Isaac/Robots/Carter/nova_carter.usd",
    "/Isaac/Robots/NVIDIA/Carter/nova_carter/nova_carter.usd",
    "/Isaac/Robots/Carter/nova_carter_sensors.usd",
]


def find_isaac_asset(candidates: list[str], override: str | None = None) -> str:
    """Isaac 에셋 루트에서 candidates 를 차례로 찾는다 (Isaac Sim 안에서만 동작). override 가 있으면 그대로."""
    if override:
        return override
    import omni.client

    try:
        from isaacsim.storage.native import get_assets_root_path
    except ImportError:  # 4.x
        from omni.isaac.nucleus import get_assets_root_path
    root = get_assets_root_path()
    if root is None:
        raise RuntimeError("Isaac 에셋 경로를 찾지 못함. --asset 으로 USD 경로를 직접 지정하세요.")
    for rel in candidates:
        url = root + rel
        result, _ = omni.client.stat(url)
        if result == omni.client.Result.OK:
            return url
    raise RuntimeError(f"에셋을 찾지 못함 (찾아본 곳: {candidates}). --asset 으로 지정하세요.")
