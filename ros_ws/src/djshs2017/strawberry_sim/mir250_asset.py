"""MiR250 URDF(DFKI mir_description) → Isaac Sim 용 USD 차동구동 articulation.

실행:
    # 1) URDF 다시 만들기 (현재 Python의 xacro/PyYAML 필요. 동봉 URDF 사용 시 생략)
    python3 mir250_asset.py urdf
    # 2) USD 만들기 (usd-core 또는 ~/isaacsim/python.sh 로 실행. Isaac Sim 없어도 됨)
    python3 mir250_asset.py usd --out out/mir250.usd

왜 Isaac URDF Importer 대신 직접 변환하나
    Importer 는 Isaac Sim 버전마다 API 가 바뀌고(5.x 명령 → 6.x 파이프라인) Isaac 없이는 돌릴 수 없다.
    MiR250 URDF 는 링크 13개·관절 12개로 작아서, pxr 만으로 바꾸면 테스트 가능하고 버전에 안 묶인다.
    Isaac Importer 로 만든 USD 를 쓰고 싶으면 mir250_isaac_import.py 를 쓴다 (같은 바퀴 관절 이름).

변환 규칙
    - URDF link → 형제 Xform 강체 (중첩 강체 금지), 루트 Xform 에 ArticulationRootAPI (바닥 고정 안 함)
    - fixed 관절로 붙은 링크(레이저·IMU·초음파·surface)는 부모 링크로 합친다 (질량·관성 합성)
    - continuous 관절 → RevoluteJoint (제한 없음). 구동 바퀴만 속도 드라이브 (stiffness 0, damping)
    - 메시 충돌체 → convexHull. 링크끼리 자기 충돌은 끈다 (차체 볼록 껍질이 캐스터를 감싸기 때문)
"""

from __future__ import annotations

import argparse
import math
import shutil
import struct
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scene_paths import project_path

# ============================================================
# 1. 상수
# ============================================================
HERE = Path(__file__).resolve().parent
MIR_DIR = HERE / "third_party" / "mir_description"
URDF_PATH = MIR_DIR / "urdf" / "mir_250.urdf"  # mir250_asset.py urdf 로 생성, 저장소에 포함
DEFAULT_USD = HERE / "out" / "mir250.usd"

LEFT_WHEEL_JOINT = "left_wheel_joint"
RIGHT_WHEEL_JOINT = "right_wheel_joint"
BASE_LINK = "base_link"


@dataclass(frozen=True)
class MiR250Spec:
    """URDF·메시에서 읽은 MiR250 치수. robot_a_conveyor.RobotAConfig 와 맞는지 test_mir250.py 가 확인한다."""

    wheel_radius: float = 0.100  # m, 구동 바퀴
    wheel_base: float = 0.403  # m, 두 구동 바퀴 사이 (2 × 0.2015)
    body_len: float = 0.800  # m, 차체 메시 X
    body_wid: float = 0.580  # m, 차체 메시 Y
    top_z: float = 0.300  # m, 차체 윗면 (모듈 장착면)
    body_center_x: float = -0.004485  # m, base_link 원점(구동 바퀴 축) → 차체 메시 중심


MIR250 = MiR250Spec()


@dataclass
class DriveConfig:
    """바퀴 드라이브·마찰. USD 각속도 드라이브의 damping 단위는 N·m·s/deg."""

    wheel_damping: float = 1.0e4  # 속도 추종 강도 (Isaac 차동구동 예제와 같은 크기)
    wheel_max_force: float = 400.0  # N·m, 바퀴 하나 (97 kg + 하중 250 kg 를 가속할 만큼)
    caster_damping: float = 0.0
    wheel_friction: float = 1.0  # 구동 바퀴 고무
    caster_friction: float = 0.3
    caster_sphere: bool = True  # 캐스터 바퀴 충돌체를 구로 (collision_geom 참고). False = URDF 그대로 원통
    drive_sphere: bool = True  # 구동 바퀴 충돌체도 구로 (collision_geom 참고). False = URDF 그대로 원통


# ============================================================
# 2. URDF 생성 (xacro, ROS 필요)
# ============================================================
def generate_urdf(out: Path = URDF_PATH, mir_type: str = "mir_250") -> Path:
    """mir.urdf.xacro → 정리된 URDF. Gazebo·transmission 제거, base_footprint 제거, 메시 경로를 상대 경로로."""
    out = project_path(out)
    try:
        import xacro
        import yaml  # noqa: F401  xacro 가 안에서 쓴다 (venv 에는 없을 수 있음)
    except ImportError as e:
        raise RuntimeError("현재 Python 환경에서 xacro/PyYAML을 찾을 수 없습니다. ROS 환경을 활성화하거나 해당 환경에 설치하세요. 기본 USD 생성은 동봉 URDF를 사용하므로 xacro가 필요하지 않습니다.") from e

    # $(find mir_description) 은 ament 인덱스를 찾는데, 이 패키지는 설치하지 않았으므로 경로로 바꿔 임시 폴더에서 처리
    with tempfile.TemporaryDirectory() as tmp:
        tmp_urdf = Path(tmp) / "urdf"
        shutil.copytree(MIR_DIR / "urdf", tmp_urdf)
        for f in tmp_urdf.rglob("*.xacro"):
            f.write_text(f.read_text(encoding="utf-8").replace("$(find mir_description)", str(Path(tmp))), encoding="utf-8")
        doc = xacro.process_file(str(tmp_urdf / "mir.urdf.xacro"), mappings={"mir_type": mir_type})
        xml = doc.toxml()

    root = ET.fromstring(xml)
    for tag in ("gazebo", "transmission"):
        for el in root.findall(tag):
            root.remove(el)
    # base_footprint(빈 링크) 와 base_joint 제거 → base_link 가 루트. base_link 원점도 바닥이라 위치는 같다
    for el in list(root):
        if (el.tag == "link" and el.get("name") == "base_footprint") or (
            el.tag == "joint" and el.get("name") == "base_joint"
        ):
            root.remove(el)
    rel = Path("..") / "meshes"
    for mesh in root.iter("mesh"):
        fn = mesh.get("filename")
        if fn.startswith("package://mir_description/meshes/"):
            mesh.set("filename", str(rel / fn.split("/meshes/", 1)[1]))
    ET.indent(root)
    out.parent.mkdir(parents=True, exist_ok=True)
    header = (
        "<?xml version=\"1.0\"?>\n"
        f"<!-- 자동 생성: mir250_asset.py urdf (mir_type={mir_type}). 원본: third_party/mir_description (BSD-3) -->\n"
    )
    out.write_text(header + ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8")
    return out


# ============================================================
# 3. URDF 파싱 (순수 파이썬)
# ============================================================
def rpy_to_matrix(rpy) -> np.ndarray:
    """URDF rpy (고정축 X→Y→Z) → 회전 행렬."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def make_tf(xyz=(0, 0, 0), rpy=(0, 0, 0)) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rpy_to_matrix(rpy)
    t[:3, 3] = xyz
    return t


def matrix_to_quat_wxyz(m: np.ndarray) -> np.ndarray:
    """회전 행렬 → 단위 쿼터니언 (w, x, y, z)."""
    m = np.asarray(m, float)
    tr = np.trace(m)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


@dataclass
class Geom:
    kind: str  # "box" | "cylinder" | "sphere" | "mesh"
    tf: np.ndarray  # 링크 좌표계 기준 4×4
    size: tuple = ()  # box (x,y,z) / cylinder (radius, length) / sphere (radius,)
    mesh: Path | None = None
    color: tuple | None = None


@dataclass
class Inertial:
    mass: float = 0.0
    com: np.ndarray = field(default_factory=lambda: np.zeros(3))  # 링크 좌표계
    inertia: np.ndarray = field(default_factory=lambda: np.zeros((3, 3)))  # 링크 좌표계 축, COM 기준


@dataclass
class Link:
    name: str
    inertial: Inertial = field(default_factory=Inertial)
    visuals: list = field(default_factory=list)
    collisions: list = field(default_factory=list)


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    tf: np.ndarray  # 부모 링크 → 관절(= 자식 링크) 좌표계
    axis: np.ndarray


@dataclass
class UrdfRobot:
    name: str
    links: dict
    joints: list

    @property
    def root(self) -> str:
        children = {j.child for j in self.joints}
        roots = [n for n in self.links if n not in children]
        if len(roots) != 1:
            raise ValueError(f"루트 링크가 하나가 아님: {roots}")
        return roots[0]

    def link_tf(self, name: str) -> np.ndarray:
        """루트 링크 기준 링크 좌표계 (모든 관절 0 위치)."""
        by_child = {j.child: j for j in self.joints}
        tf = np.eye(4)
        while name in by_child:
            j = by_child[name]
            tf = j.tf @ tf
            name = j.parent
        return tf


def _floats(s: str | None, n: int, default=0.0) -> tuple:
    return tuple(float(v) for v in s.split()) if s else (default,) * n


def _origin(el) -> np.ndarray:
    o = el.find("origin") if el is not None else None
    if o is None:
        return np.eye(4)
    return make_tf(_floats(o.get("xyz"), 3), _floats(o.get("rpy"), 3))


def _geom(el, base_dir: Path, colors: dict) -> Geom | None:
    g = el.find("geometry")
    tf = _origin(el)
    mat = el.find("material")
    color = None
    if mat is not None:
        c = mat.find("color")
        color = _floats(c.get("rgba"), 4)[:3] if c is not None else colors.get(mat.get("name"))
    if g.find("box") is not None:
        return Geom("box", tf, _floats(g.find("box").get("size"), 3), color=color)
    if g.find("cylinder") is not None:
        c = g.find("cylinder")
        return Geom("cylinder", tf, (float(c.get("radius")), float(c.get("length"))), color=color)
    if g.find("sphere") is not None:
        return Geom("sphere", tf, (float(g.find("sphere").get("radius")),), color=color)
    if g.find("mesh") is not None:
        m = g.find("mesh")
        scale = _floats(m.get("scale"), 3, 1.0)
        if any(abs(s - 1.0) > 1e-9 for s in scale):
            raise ValueError("메시 scale 은 지원하지 않음")
        return Geom("mesh", tf, mesh=(base_dir / m.get("filename")).resolve(), color=color)
    return None


def parse_urdf(path: Path = URDF_PATH) -> UrdfRobot:
    path = project_path(path)
    root = ET.parse(path).getroot()
    colors = {}
    for m in root.iter("material"):
        c = m.find("color")
        if m.get("name") and c is not None:
            colors[m.get("name")] = _floats(c.get("rgba"), 4)[:3]
    links = {}
    for el in root.findall("link"):
        link = Link(el.get("name"))
        ine = el.find("inertial")
        if ine is not None:
            tf = _origin(ine)
            i = ine.find("inertia")
            ixx, ixy, ixz, iyy, iyz, izz = (float(i.get(k, 0.0)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"))
            tensor = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
            r = tf[:3, :3]
            link.inertial = Inertial(float(ine.find("mass").get("value")), tf[:3, 3].copy(), r @ tensor @ r.T)
        link.visuals = [g for g in (_geom(v, path.parent, colors) for v in el.findall("visual")) if g]
        link.collisions = [g for g in (_geom(c, path.parent, colors) for c in el.findall("collision")) if g]
        links[link.name] = link
    joints = []
    for el in root.findall("joint"):
        ax = el.find("axis")
        joints.append(
            Joint(
                el.get("name"),
                el.get("type"),
                el.find("parent").get("link"),
                el.find("child").get("link"),
                _origin(el),
                np.array(_floats(ax.get("xyz"), 3) if ax is not None else (1.0, 0.0, 0.0)),
            )
        )
    return UrdfRobot(root.get("name"), links, joints)


def _combine_inertial(parts: list[tuple[Inertial, np.ndarray]]) -> Inertial:
    """[(inertial, tf_to_target)] → target 좌표계 기준 합친 질량·COM·관성."""
    mass = sum(i.mass for i, _ in parts)
    if mass <= 0:
        return Inertial()
    coms = [tf[:3, :3] @ i.com + tf[:3, 3] for i, tf in parts]
    com = sum(i.mass * c for (i, _), c in zip(parts, coms)) / mass
    tensor = np.zeros((3, 3))
    for (i, tf), c in zip(parts, coms):
        r = tf[:3, :3]
        d = c - com
        tensor += r @ i.inertia @ r.T + i.mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))  # 평행축 정리
    return Inertial(mass, com, tensor)


def merge_fixed_joints(robot: UrdfRobot) -> UrdfRobot:
    """fixed 관절로 붙은 자식 링크를 부모 링크에 합친다 (형상·질량). 이동 관절만 남는다."""
    links = {n: Link(l.name, l.inertial, list(l.visuals), list(l.collisions)) for n, l in robot.links.items()}
    joints = list(robot.joints)
    while True:
        fixed = next((j for j in joints if j.type == "fixed"), None)
        if fixed is None:
            break
        p, c = links[fixed.parent], links.pop(fixed.child)
        p.inertial = _combine_inertial([(p.inertial, np.eye(4)), (c.inertial, fixed.tf)])
        p.visuals += [Geom(g.kind, fixed.tf @ g.tf, g.size, g.mesh, g.color) for g in c.visuals]
        p.collisions += [Geom(g.kind, fixed.tf @ g.tf, g.size, g.mesh, g.color) for g in c.collisions]
        joints.remove(fixed)
        # 합친 링크의 자식 관절은 부모 링크 기준으로 다시 건다
        joints = [
            Joint(j.name, j.type, fixed.parent, j.child, fixed.tf @ j.tf, j.axis) if j.parent == fixed.child else j
            for j in joints
        ]
    return UrdfRobot(robot.name, links, joints)


def load_stl(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """STL(binary/ascii) → (정점 N×3, 삼각형 인덱스 M×3). 같은 정점은 합친다."""
    data = Path(path).read_bytes()
    n = struct.unpack("<I", data[80:84])[0] if len(data) >= 84 else 0
    if len(data) == 84 + 50 * n:
        rec = np.frombuffer(data[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
        tri = rec["v"].astype(np.float64)
    else:
        pts = [l.split()[1:4] for l in data.decode("ascii", "ignore").splitlines() if l.strip().startswith("vertex")]
        tri = np.array(pts, float).reshape(-1, 3, 3)
    verts, idx = np.unique(np.round(tri.reshape(-1, 3), 6), axis=0, return_inverse=True)
    return verts, idx.reshape(-1, 3)


# ============================================================
# 4. USD 생성 (pxr)
# ============================================================
def _set_xform(prim_xf, tf: np.ndarray):
    from pxr import Gf

    q = matrix_to_quat_wxyz(tf[:3, :3])
    prim_xf.ClearXformOpOrder()
    prim_xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, tf[:3, 3])))
    prim_xf.AddOrientOp().Set(Gf.Quatf(float(q[0]), Gf.Vec3f(*map(float, q[1:]))))


def _define_geom(stage, path: str, g: Geom, collider: bool, mesh_cache: dict):
    from pxr import Gf, UsdGeom, UsdPhysics, Vt

    if g.kind == "box":
        prim = UsdGeom.Cube.Define(stage, path)
        prim.CreateSizeAttr(1.0)
        _set_xform(prim, g.tf)
        prim.AddScaleOp().Set(Gf.Vec3f(*map(float, g.size)))
    elif g.kind == "cylinder":
        prim = UsdGeom.Cylinder.Define(stage, path)  # URDF 원통 축 = Z, USD 기본 축도 Z
        prim.CreateRadiusAttr(float(g.size[0]))
        prim.CreateHeightAttr(float(g.size[1]))
        prim.CreateAxisAttr("Z")
        _set_xform(prim, g.tf)
    elif g.kind == "sphere":
        prim = UsdGeom.Sphere.Define(stage, path)
        prim.CreateRadiusAttr(float(g.size[0]))
        _set_xform(prim, g.tf)
    else:
        if g.mesh not in mesh_cache:
            mesh_cache[g.mesh] = load_stl(g.mesh)
        v, f = mesh_cache[g.mesh]
        prim = UsdGeom.Mesh.Define(stage, path)
        prim.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v.astype(np.float32)))
        prim.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(f)))
        prim.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(f.reshape(-1).astype(np.int32)))
        prim.CreateSubdivisionSchemeAttr("none")
        lo, hi = v.min(0), v.max(0)
        prim.CreateExtentAttr([Gf.Vec3f(*map(float, lo)), Gf.Vec3f(*map(float, hi))])
        _set_xform(prim, g.tf)
    if collider:
        UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
        if g.kind == "mesh":
            UsdPhysics.MeshCollisionAPI.Apply(prim.GetPrim()).CreateApproximationAttr("convexHull")
        UsdGeom.Imageable(prim).CreatePurposeAttr(UsdGeom.Tokens.guide)  # 충돌체는 화면에 안 보이게
    elif g.color is not None:
        prim.CreateDisplayColorAttr([Gf.Vec3f(*map(float, g.color))])
    return prim


def collision_geom(link_name: str, g: Geom, caster_sphere: bool = True, drive_sphere: bool = True) -> Geom:
    """충돌체로 쓸 형상. 바퀴 6개의 원통은 같은 반지름의 구로 바꾼다 (보이는 모양은 원통 그대로).

    Isaac Sim 5.1 은 USD Cylinder 충돌체를 "정확한 원통"으로 푼다 (/physics/collisionApproximateCylinders = False).
    캐스터 (caster_sphere): 바퀴 6개가 모두 원통이면 가만히 세워 둔 차체가 시작 0.7 s 사이에 옆으로 약 53 mm,
        2.6° 밀린다 (2026-12-13 실측). 캐스터 4개만 구로 바꿔도 서 있는 차체는 멈춘다.
    구동 바퀴 (drive_sphere): 구동 바퀴가 원통이면 주행이 되지 않는다 (2026-12-14 실측, 차체만 둔 장면).
        두 바퀴에 같은 속도(±2 rad/s)를 줘도 1 s 에 12° 돌고, 바퀴를 세운 뒤에도 0.14 m/s 로 계속 흘러간다.
        구로 바꾸면 2 s 후진 + 정지 뒤 옆 이탈 2 mm · 0.5° 이고, 바퀴를 세우면 0.1 s 안에 멈춘다.
        바닥 접점 높이는 같다 (중심·반지름 그대로). 바퀴 폭(38 mm)은 충돌에서 사라진다.
    """
    if g.kind != "cylinder":
        return g
    is_caster = "caster_wheel" in link_name
    is_drive = link_name in ("left_wheel_link", "right_wheel_link")
    if (caster_sphere and is_caster) or (drive_sphere and is_drive):
        return Geom("sphere", g.tf, (g.size[0],), color=g.color)
    return g


def _physics_material(stage, path: str, friction: float):
    from pxr import UsdPhysics, UsdShade

    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(friction)
    api.CreateDynamicFrictionAttr(friction)
    api.CreateRestitutionAttr(0.0)
    return mat


def _bind_physics_material(prim, mat):
    from pxr import UsdShade

    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        mat, bindingStrength=UsdShade.Tokens.weakerThanDescendants, materialPurpose="physics"
    )


def write_robot_usd(stage, root_path: str, robot: UrdfRobot, drive: DriveConfig | None = None) -> dict:
    """stage 의 root_path 아래에 articulation 을 만든다. 반환: 경로 정보."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics

    drive = drive or DriveConfig()
    robot = merge_fixed_joints(robot)
    root = UsdGeom.Xform.Define(stage, root_path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    root.GetPrim().AddAppliedSchema("PhysxArticulationAPI")
    root.GetPrim().CreateAttribute("physxArticulation:enabledSelfCollisions", Sdf.ValueTypeNames.Bool).Set(False)
    root.GetPrim().CreateAttribute("physxArticulation:solverPositionIterationCount", Sdf.ValueTypeNames.Int).Set(16)
    root.GetPrim().CreateAttribute("physxArticulation:solverVelocityIterationCount", Sdf.ValueTypeNames.Int).Set(4)

    UsdGeom.Scope.Define(stage, f"{root_path}/PhysicsMaterials")
    wheel_mat = _physics_material(stage, f"{root_path}/PhysicsMaterials/Wheel", drive.wheel_friction)
    caster_mat = _physics_material(stage, f"{root_path}/PhysicsMaterials/Caster", drive.caster_friction)

    mesh_cache: dict = {}
    for name, link in robot.links.items():
        lp = f"{root_path}/{name}"
        xf = UsdGeom.Xform.Define(stage, lp)
        _set_xform(xf, robot.link_tf(name))
        prim = xf.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        mass_api = UsdPhysics.MassAPI.Apply(prim)
        ine = link.inertial
        if ine.mass > 0:
            evals, evecs = np.linalg.eigh(ine.inertia)
            if np.linalg.det(evecs) < 0:
                evecs[:, 2] *= -1
            q = matrix_to_quat_wxyz(evecs)
            mass_api.CreateMassAttr(float(ine.mass))
            mass_api.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, ine.com)))
            mass_api.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float, np.maximum(evals, 1e-6))))
            mass_api.CreatePrincipalAxesAttr(Gf.Quatf(float(q[0]), Gf.Vec3f(*map(float, q[1:]))))
        for k, g in enumerate(link.visuals):
            _define_geom(stage, f"{lp}/visual_{k}", g, False, mesh_cache)
        for k, g in enumerate(link.collisions):
            c = _define_geom(stage, f"{lp}/collision_{k}", collision_geom(name, g, drive.caster_sphere, drive.drive_sphere), True, mesh_cache)
            if "wheel" in name and "caster" not in name:
                _bind_physics_material(c.GetPrim(), wheel_mat)
            elif "caster_wheel" in name:
                _bind_physics_material(c.GetPrim(), caster_mat)

    UsdGeom.Scope.Define(stage, f"{root_path}/joints")
    axis_names = {(1, 0, 0): "X", (0, 1, 0): "Y", (0, 0, 1): "Z"}
    wheel_joints = []
    for j in robot.joints:
        if j.type not in ("continuous", "revolute"):
            raise ValueError(f"지원하지 않는 관절 형식 {j.type} ({j.name})")
        key = tuple(int(round(v)) for v in j.axis)
        if key not in axis_names:
            raise ValueError(f"관절 축은 X/Y/Z 중 하나여야 함: {j.name} {j.axis}")
        jp = f"{root_path}/joints/{j.name}"
        rj = UsdPhysics.RevoluteJoint.Define(stage, jp)
        rj.CreateAxisAttr(axis_names[key])
        rj.CreateBody0Rel().SetTargets([Sdf.Path(f"{root_path}/{j.parent}")])
        rj.CreateBody1Rel().SetTargets([Sdf.Path(f"{root_path}/{j.child}")])
        q = matrix_to_quat_wxyz(j.tf[:3, :3])
        rj.CreateLocalPos0Attr(Gf.Vec3f(*map(float, j.tf[:3, 3])))
        rj.CreateLocalRot0Attr(Gf.Quatf(float(q[0]), Gf.Vec3f(*map(float, q[1:]))))
        rj.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        rj.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        if "wheel" in j.name and "caster" not in j.name:
            d = UsdPhysics.DriveAPI.Apply(rj.GetPrim(), "angular")
            d.CreateTypeAttr("force")
            d.CreateStiffnessAttr(0.0)
            d.CreateDampingAttr(drive.wheel_damping)
            d.CreateMaxForceAttr(drive.wheel_max_force)
            d.CreateTargetVelocityAttr(0.0)
            wheel_joints.append(j.name)
        elif drive.caster_damping > 0:
            d = UsdPhysics.DriveAPI.Apply(rj.GetPrim(), "angular")
            d.CreateStiffnessAttr(0.0)
            d.CreateDampingAttr(drive.caster_damping)
    return {
        "root": root_path,
        "base_link": f"{root_path}/{robot.root}",
        "wheel_joints": wheel_joints,
        "links": list(robot.links),
    }


def build_usd(out: Path = DEFAULT_USD, urdf: Path = URDF_PATH, drive: DriveConfig | None = None) -> dict:
    """MiR250 USD 파일 생성. defaultPrim = /MiR250 (reference 로 불러 쓰기 좋게)."""
    from pxr import Usd, UsdGeom, UsdPhysics

    out = project_path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(out))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    info = write_robot_usd(stage, "/MiR250", parse_urdf(urdf), drive)
    stage.SetDefaultPrim(stage.GetPrimAtPath("/MiR250"))
    stage.GetRootLayer().Save()
    return info


def ensure_usd(path: Path = DEFAULT_USD) -> Path:
    """USD 가 없거나 URDF·이 코드보다 오래됐으면 새로 만든다 (코드가 바뀌면 만드는 내용도 바뀐다)."""
    path = project_path(path)
    newest = max(URDF_PATH.stat().st_mtime, Path(__file__).stat().st_mtime)
    if not path.exists() or path.stat().st_mtime < newest:
        build_usd(path)
    return path


# ============================================================
# 5. main
# ============================================================
def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    u = sub.add_parser("urdf", help="현재 Python의 xacro/PyYAML로 mir_250.urdf 다시 생성")
    u.add_argument("--out", default=str(URDF_PATH))
    s = sub.add_parser("usd", help="URDF → USD (pxr 필요)")
    s.add_argument("--out", default=str(DEFAULT_USD))
    s.add_argument("--urdf", default=str(URDF_PATH))
    a = ap.parse_args(argv)
    if a.cmd == "urdf":
        print(f"[mir250_asset] URDF 생성: {generate_urdf(Path(a.out))}")
    else:
        info = build_usd(Path(a.out), Path(a.urdf))
        print(f"[mir250_asset] USD 생성: {a.out} (링크 {len(info['links'])}개, 구동 바퀴 {info['wheel_joints']})")


if __name__ == "__main__":
    main()
