"""v3 월드 USD 에서 3D 맵에 쓸 모양을 뽑아 assets/farm_shapes.bin 으로 저장한다. 월드는 읽기만 한다.

월드가 바뀌었을 때만 다시 실행한다 (Isaac Sim 을 켤 필요 없이 그 안의 pxr 만 쓴다):
  ISAAC=<isaac-sim 폴더>
  USD=$(ls -d $ISAAC/extscache/omni.usd.libs-* | head -1)
  PIL=$(ls -d $ISAAC/extscache/omni.kit.pip_archive-*/pip_prebundle | head -1)
  LD_LIBRARY_PATH=$USD/bin:$ISAAC/kit/python/lib PYTHONPATH=$USD:$PIL \
    $ISAAC/kit/python/bin/python3 -s frontend/tools/export_farm_shapes.py

파일 형식(리틀 엔디언): uint32 헤더 길이, JSON 헤더, 4바이트 정렬, 이어서 모양마다 float32 위치 / uint8 색 / uint32 인덱스.
"""

from collections import defaultdict
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

ROOT = Path(__file__).resolve().parents[2]
WORLD = ROOT / 'world' / 'integration' / 'final_test_v3.usd'
OUT = ROOT / 'frontend' / 'assets' / 'farm_shapes.bin'

# 맵에서 팔은 움직이지 않으므로 v3 의 안전 수납 자세(exchange_park_pose_deg)로 굳힌다
ARM_POSE_DEG = [0.0, -45.0, 115.0, 0.0, 20.0, 90.0]
DEFAULT_COLOR = (0.75, 0.76, 0.78)
LEAF_COLOR = (0.24, 0.46, 0.17)

stage = Usd.Stage.Open(str(WORLD))
textures = {}


def texture_color(asset):
    """텍스처의 평균색 (투명한 부분 제외, 선형 RGB)."""
    path = asset.resolvedPath
    if path not in textures:
        px = np.asarray(Image.open(path).convert('RGBA').resize((64, 64)), dtype=float) / 255.0
        px = px.reshape(-1, 4)
        textures[path] = tuple(np.average(px[:, :3] ** 2.2, axis=0, weights=px[:, 3] + 1e-6))
    return textures[path]


def color_of(prim):
    material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
    if material:
        constant = None
        for p in Usd.PrimRange(material.GetPrim(), Usd.TraverseInstanceProxies()):
            shader = UsdShade.Shader(p)
            if not shader:
                continue
            for name in ('diffuse_texture', 'file'):
                value = shader.GetInput(name).Get() if shader.GetInput(name) else None
                if value and value.resolvedPath and 'normal' not in value.path and 'rough' not in value.path:
                    return texture_color(value)
            for name in ('diffuseColor', 'diffuse_color_constant'):
                value = shader.GetInput(name).Get() if shader.GetInput(name) else None
                if value is not None and constant is None:
                    constant = tuple(value)
        if constant is not None:
            return constant
        if material.GetPrim().GetName() == 'Plant':
            return LEAF_COLOR
    display = UsdGeom.Gprim(prim).GetDisplayColorAttr().Get()
    return tuple(display[0]) if display else DEFAULT_COLOR


def revolve(radius, height, n=14):
    """z 축 원기둥."""
    a = np.arange(n) * 2 * math.pi / n
    ring = np.stack([radius * np.cos(a), radius * np.sin(a)], 1)
    pts = np.concatenate([np.c_[ring, np.full(n, -height / 2)], np.c_[ring, np.full(n, height / 2)],
                          [[0, 0, -height / 2], [0, 0, height / 2]]])
    tri = []
    for i in range(n):
        j = (i + 1) % n
        tri += [(i, j, n + j), (i, n + j, n + i), (2 * n, j, i), (2 * n + 1, n + i, n + j)]
    return pts, np.array(tri)


def local_mesh(prim):
    if prim.IsA(UsdGeom.Mesh):
        mesh = UsdGeom.Mesh(prim)
        pts = np.array(mesh.GetPointsAttr().Get(), dtype=float)
        counts, idx = mesh.GetFaceVertexCountsAttr().Get(), np.array(mesh.GetFaceVertexIndicesAttr().Get())
        tri, at = [], 0
        for c in counts:
            tri += [(idx[at], idx[at + k], idx[at + k + 1]) for k in range(1, c - 1)]
            at += c
        tri = np.array(tri)
        if mesh.GetOrientationAttr().Get() == 'leftHanded':
            tri = tri[:, ::-1]
        return pts, tri
    if prim.IsA(UsdGeom.Cube):
        h = UsdGeom.Cube(prim).GetSizeAttr().Get() / 2
        pts = np.array([[x, y, z] for x in (-h, h) for y in (-h, h) for z in (-h, h)])
        quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        return pts, np.array([t for a, b, c, d in quads for t in ((a, b, c), (a, c, d))])
    if prim.IsA(UsdGeom.Cylinder):
        shape = UsdGeom.Cylinder(prim)
        pts, tri = revolve(shape.GetRadiusAttr().Get(), shape.GetHeightAttr().Get())
        shift = {'X': 1, 'Y': 2, 'Z': 0}[shape.GetAxisAttr().Get()]
        return np.roll(pts, shift, axis=1), tri
    return None  # 캡슐(열매 꼭지)처럼 맵에서 보이지 않는 크기


def cluster(pts, tri, cell):
    """cell [m] 격자 안의 점을 하나로 합쳐 삼각형 수를 줄인다."""
    if cell:
        key = np.floor(pts / cell + 0.5).astype(np.int64)
        _, inverse, count = np.unique(key, axis=0, return_inverse=True, return_counts=True)
        inverse = inverse.reshape(-1)
        pts = np.stack([np.bincount(inverse, pts[:, k]) / count for k in range(3)], 1)
        tri = inverse[tri]
    a, b, c = tri.T
    tri = tri[(a != b) & (b != c) & (a != c)]
    if len(tri) == 0:
        return pts[:0], tri
    _, first = np.unique(np.sort(tri, 1), axis=0, return_index=True)
    tri = tri[np.sort(first)]
    used, tri = np.unique(tri, return_inverse=True)
    return pts[used], tri.reshape(-1, 3)


def matrix(m):
    return np.array(m)  # USD 는 행 벡터 규칙: p' = p @ M


class Shape:
    def __init__(self, origin=None):
        self.inv = np.linalg.inv(origin) if origin is not None else np.eye(4)
        self.parts = []

    def add(self, root, cell, skip=(), moved=None):
        """root 아래의 보이는 모양을 모두 넣는다. moved: {링크 경로: 새 월드 행렬}"""
        for prim in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies()):
            path = str(prim.GetPath())
            if not prim.IsA(UsdGeom.Gprim) or 'collision' in path or any(s in path for s in skip):
                continue
            img = UsdGeom.Imageable(prim)
            if img.ComputeVisibility() == 'invisible' or img.ComputePurpose() in ('guide', 'proxy'):
                continue
            mesh = local_mesh(prim)
            if mesh is None:
                continue
            world = matrix(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0))
            if moved:
                link = '/'.join(path.split('/')[:4])
                if link in moved:
                    old = matrix(UsdGeom.Xformable(stage.GetPrimAtPath(link)).ComputeLocalToWorldTransform(0))
                    world = world @ np.linalg.inv(old) @ moved[link]
            m = world @ self.inv
            pts = np.c_[mesh[0], np.ones(len(mesh[0]))] @ m
            c = cell(path) if callable(cell) else cell
            tri = mesh[1] if np.linalg.det(m[:3, :3]) > 0 else mesh[1][:, ::-1]
            pts, tri = cluster(pts[:, :3], tri, 0 if len(mesh[1]) < 60 else c)
            if len(tri):
                self.parts.append((pts, tri, color_of(prim)))
        return self

    def arrays(self):
        pos, col, idx, at = [], [], [], 0
        for pts, tri, color in self.parts:
            srgb = np.clip(np.array(color, dtype=float), 0, 1) ** (1 / 2.2)
            pos.append(pts)
            col.append(np.tile(np.round(srgb * 255), (len(pts), 1)))
            idx.append(tri + at)
            at += len(pts)
        return (np.concatenate(pos).astype('<f4'), np.concatenate(col).astype('u1'), np.concatenate(idx).astype('<u4'))


def arm_links():
    """ARM_POSE_DEG 에서 각 링크의 월드 행렬 (관절을 따라 계산)."""
    base = '/World/M0609'
    world = {f'{base}/base_link': matrix(
        UsdGeom.Xformable(stage.GetPrimAtPath(f'{base}/base_link')).ComputeLocalToWorldTransform(0))}
    joints = [UsdPhysics.Joint(p) for p in stage.GetPrimAtPath(f'{base}/joints').GetChildren()]

    def frame(pos, rot, angle=0.0, axis='Z'):
        q = Gf.Quatd(rot.GetReal(), Gf.Vec3d(*rot.GetImaginary()))
        vec = Gf.Vec3d(*[float(axis == a) for a in 'XYZ'])
        turn = Gf.Matrix4d().SetRotate(Gf.Rotation(vec, angle))
        return matrix(turn * Gf.Matrix4d().SetRotate(q) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*pos)))

    for _ in joints:
        for j in joints:
            b0, b1 = (str(r.GetTargets()[0]) for r in (j.GetBody0Rel(), j.GetBody1Rel()))
            if b0 not in world or b1 in world:
                continue
            name, angle, axis = j.GetPrim().GetName(), 0.0, 'Z'
            if name.startswith('joint_'):
                angle = ARM_POSE_DEG[int(name[-1]) - 1]
                axis = UsdPhysics.RevoluteJoint(j.GetPrim()).GetAxisAttr().Get()
            parent = frame(j.GetLocalPos0Attr().Get(), j.GetLocalRot0Attr().Get(), angle, axis)
            child = frame(j.GetLocalPos1Attr().Get(), j.GetLocalRot1Attr().Get())
            world[b1] = np.linalg.inv(child) @ parent @ world[b0]
    return world


def xform(path):
    return matrix(UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(0))


def plant_cell(path):
    if 'Foliage' in path:
        return 0.022
    return 0.007 if 'Stalk' in path else 0.012


ROBOT_SKIP = ('Bolt',)
LOADER = xform('/World/Robot/MiR250/base_link')
row_origin = np.eye(4)
row_origin[3, :3] = [0.0, -2.88, 0.0]

SHAPES = {
    'house': Shape().add('/World/House/Frame', 0),
    'station': Shape().add('/World/YStation', 0)
    .add('/World/Crates/empty_0', 0.006).add('/World/Crates/empty_1', 0.006).add('/World/Crates/empty_2', 0.006),
    'row': Shape(row_origin).add('/World/Farm/Row_00', plant_cell),
    'harvester': Shape(xform('/World/MiR250')).add('/World/MiR250', 0.014, ROBOT_SKIP)
    .add('/World/M0609', 0.009, ('realsense',), arm_links()),
    'loader': Shape(LOADER).add('/World/Robot', 0.014),
    'crate': Shape(LOADER).add('/World/Crates/full_0', 0.006, ('/Fill/',)),
    'crate_berries': Shape(LOADER).add('/World/Crates/full_0/Model/Fill', 0.012),
}


def add_articulated_m0609(shapes_dict):
    """M0609 각 링크(base_link, link_1~link_6+그리퍼)를 개별 파트로 분리해 3D 관절 구동을 가능하게 한다."""
    base = '/World/M0609'
    joints = [UsdPhysics.Joint(p) for p in stage.GetPrimAtPath(f'{base}/joints').GetChildren()]
    owner = {f'{base}/base_link': 'base_link'}
    for _ in joints:
        for j in joints:
            b0, b1 = (str(r.GetTargets()[0]) for r in (j.GetBody0Rel(), j.GetBody1Rel()))
            if b0 not in owner or b1 in owner:
                continue
            jname = j.GetPrim().GetName()
            if jname.startswith('joint_') and jname[-1].isdigit():
                owner[b1] = f'link_{jname[-1]}'
            else:
                owner[b1] = owner[b0]

    # MiR250 + M0609 base_link -> harvester_base (MiR250 원점 기준)
    mir_xform = xform('/World/MiR250')
    base_shape = Shape(mir_xform).add('/World/MiR250', 0.014, ROBOT_SKIP)
    link_shapes = {f'link_{k}': Shape(xform(f'{base}/link_{k}')) for k in range(1, 7)}

    for prim in Usd.PrimRange(stage.GetPrimAtPath(base), Usd.TraverseInstanceProxies()):
        path = str(prim.GetPath())
        if not prim.IsA(UsdGeom.Gprim) or 'collision' in path or 'realsense' in path:
            continue
        img = UsdGeom.Imageable(prim)
        if img.ComputeVisibility() == 'invisible' or img.ComputePurpose() in ('guide', 'proxy'):
            continue
        mesh = local_mesh(prim)
        if mesh is None:
            continue
        body_path = '/'.join(path.split('/')[:4])
        grp = owner.get(body_path, 'base_link')
        target_shape = base_shape if grp == 'base_link' else link_shapes.get(grp)
        if target_shape is None:
            continue
        m = matrix(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)) @ target_shape.inv
        pts = np.c_[mesh[0], np.ones(len(mesh[0]))] @ m
        tri = mesh[1] if np.linalg.det(m[:3, :3]) > 0 else mesh[1][:, ::-1]
        pts, tri = cluster(pts[:, :3], tri, 0 if len(mesh[1]) < 60 else 0.009)
        if len(tri):
            target_shape.parts.append((pts, tri, color_of(prim)))

    shapes_dict['harvester_base'] = base_shape
    for k in range(1, 7):
        if link_shapes[f'link_{k}'].parts:
            shapes_dict[f'arm_link_{k}'] = link_shapes[f'link_{k}']


add_articulated_m0609(SHAPES)

header, blobs, offset = {}, [], 0
for name, shape in SHAPES.items():
    pos, col, idx = shape.arrays()
    header[name] = {'vertices': len(pos), 'indices': idx.size, 'offset': offset}
    for data in (pos.tobytes(), col.tobytes(), idx.tobytes()):
        data += b'\0' * (-len(data) % 4)
        blobs.append(data)
        offset += len(data)
    lo, hi = pos.min(0).round(2).tolist(), pos.max(0).round(2).tolist()
    print(f'{name:14s} 점 {len(pos):6d}  삼각형 {idx.size // 3:6d}  {lo} ~ {hi}')
text = json.dumps(header).encode()
text += b' ' * (-len(text) % 4)
OUT.parent.mkdir(exist_ok=True)
OUT.write_bytes(len(text).to_bytes(4, 'little') + text + b''.join(blobs))
print(f'{OUT}  {OUT.stat().st_size / 1e6:.2f} MB')
