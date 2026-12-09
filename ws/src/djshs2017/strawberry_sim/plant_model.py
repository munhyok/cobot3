"""딸기 포기 1개를 '키운다': 크라운 → 잎(잎자루 + 3출엽) → 화방(거터 가장자리를 넘어 늘어짐 → 분기 → 과경 → 과실).

고설 재배 구조 (구성도 기준)
                잎 (위로 퍼짐, 바깥 잎은 거터 밖으로 처짐)
                  \\ | /
   ───────────── 크라운 ─────────────   ← 거터 윗면(배지)
   │   거터        ╲___  화방 줄기가 가장자리를 넘어감
   │               │    ╲
   └───────────────┘     ● 분기점 ── 과경 ── 꽃받침 ── 딸기 (아래로 매달림)

규칙
    - 잎: 개수 10~16, 잎자루 10~22 cm, 가운데 소엽 6~9 cm, 개도(開度) 137.5°(황금각)로 돌아가며 나옴.
          안쪽(새) 잎일수록 곧추서고 작고 연두색, 바깥(오래된) 잎일수록 눕고 처짐.
          거터 밖으로 나간 잎은 가장자리 밖 거리만큼 아래로 처진다.
    - 화방: 포기당 1~3개, 좌/우(±Y) 가장자리 중 하나로 넘어감, ±25° 방향 지터.
          줄기는 거터 윗면을 뚫지 않도록 검사·보정(들어 올림)한다.
    - 분기: 끝 마디에서 1번과 과경 + 2차 분지 최대 2개 → 각 분지 끝에서 나머지 과경.
          1번과가 가장 크고 가장 많이 익음 (실제 딸기 화방의 개화 순서).
    - 과경 끝은 과실 무게로 거의 수직으로 늘어진다. 절단점 = 꽃받침에서 과경을 따라 cut_offset 위.
    - 과실끼리, 과실-거터가 겹치면 과경을 다시 뽑는다(최대 8회) → 실패 시 그 과실은 생략.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np

from plant_mesh import (
    LEAF_DARK,
    LEAF_YOUNG,
    STEM_GREEN,
    STEM_RED,
    UP,
    bezier,
    crown_mesh,
    merge_meshes,
    polyline_length,
    trifoliate_leaf,
    truncate_from_end,
    tube_mesh,
)
from strawberry_mesh import FruitShape, MeshData, random_shape

GOLDEN = np.deg2rad(137.5)
DOWN = -UP


@dataclass
class BerrySpec:
    id: int
    row: int
    plant: int
    side: int  # +1: 거터 +Y 쪽으로 늘어짐, -1: -Y 쪽
    truss: int
    order: int  # 화방 내 순서 (0 = 1번과)
    cut_point: list  # 절단점 (world) = Fruit 강체 원점
    calyx_point: list  # 꽃받침 위치 (world)
    direction: list  # 과실 축 단위벡터 (절단점 → 과실 끝, 대략 -Z)
    stem_len: float  # 과경 길이 (분기점 → 꽃받침)
    cut_offset: float
    ripeness: float
    shape: FruitShape = field(repr=False)

    @property
    def fruit_center(self) -> np.ndarray:
        return np.asarray(self.calyx_point) + np.asarray(self.direction) * (0.45 * self.shape.length)

    @property
    def bound_radius(self) -> float:
        return max(self.shape.radius, 0.5 * self.shape.length) * 1.1

    def to_dict(self) -> dict:
        d = asdict(self)
        d["shape"] = asdict(self.shape)
        d["fruit_center"] = self.fruit_center.tolist()
        return d


@dataclass
class Plant:
    id: int
    row: int
    crown: np.ndarray
    foliage: MeshData  # 잎 + 잎자루 (합친 mesh 1개)
    stems: MeshData  # 크라운 + 화방 줄기 + 과경(절단점 위까지)
    berries: list = field(default_factory=list)
    n_leaves: int = 0
    n_trusses: int = 0


def _rot_z(v, ang):
    c, s = np.cos(ang), np.sin(ang)
    return np.array([v[0] * c - v[1] * s, v[0] * s + v[1] * c, v[2]])


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


class _Occupancy:
    """과실 겹침 + 거터 박스 겹침 검사."""

    def __init__(self, gutter_boxes):
        self.spheres: list[tuple[np.ndarray, float]] = []
        self.gutters = gutter_boxes  # [(y_center, half_width, z_top, depth)]

    def free(self, c, r) -> bool:
        for yc, hw, zt, dep in self.gutters:
            if zt - dep - r < c[2] < zt + r and abs(c[1] - yc) < hw + r:
                return False
        for c2, r2 in self.spheres:
            if np.linalg.norm(c - c2) < r + r2:
                return False
        return True

    def add(self, c, r):
        self.spheres.append((np.asarray(c, float), r))


# ---------------------------------------------------------------------------
# 잎
# ---------------------------------------------------------------------------
def _grow_leaves(rng, cfg, crown, y_row, n_leaf) -> list[MeshData]:
    parts = []
    az0 = rng.uniform(0, 2 * np.pi)
    half_w = cfg.gutter_width / 2
    for k in range(n_leaf):
        age = 1.0 - k / max(n_leaf - 1, 1)  # 1 = 가장 오래된(바깥) 잎, 0 = 새 잎
        az = az0 + k * GOLDEN + rng.normal(0, 0.15)
        h = np.array([np.cos(az), np.sin(az), 0.0])
        L = rng.uniform(*cfg.petiole_len) * (0.65 + 0.35 * age)
        elev = np.deg2rad(rng.uniform(55, 80) - 45 * age)  # 오래된 잎일수록 눕는다 (10~35°)
        base = crown + UP * 0.02
        end = base + h * L * np.cos(elev) + UP * L * np.sin(elev)
        out = abs(end[1] - y_row) - half_w  # 거터 밖으로 나간 거리
        if out > 0:
            end[2] -= out * rng.uniform(0.6, 1.3)  # 가장자리 밖은 처짐
        end[2] = max(end[2], cfg.gutter_height + 0.02) if out <= 0 else end[2]
        p1 = base + UP * L * 0.45 + h * L * 0.05
        p2 = base + h * L * np.cos(elev) * 0.65 + UP * (end[2] - base[2] + L * 0.12)
        curve = bezier(base, p1, p2, end, 12)
        tint = rng.uniform(0.0, 0.4)  # 잎자루 밑동의 붉은 기
        stem_col = STEM_GREEN * (1 - tint) + STEM_RED * tint
        parts.append(tube_mesh(curve, 0.0016, 0.0012, n_side=5, color0=np.clip(stem_col, 0, 1), color1=STEM_GREEN))

        tangent = _unit(curve[-1] - curve[-3])
        pitch = np.arcsin(np.clip(tangent[2], -1, 1)) * 0.4 + rng.uniform(-0.25, 0.1) - 0.25 * age
        size = rng.uniform(*cfg.leaflet_len) * (0.7 + 0.3 * age)
        color = LEAF_YOUNG * (1 - age) + LEAF_DARK * age
        parts.append(trifoliate_leaf(rng, curve[-1], h, pitch, size, color))
    for m in parts:
        _rest_on_substrate(m, y_row, half_w, cfg.gutter_height)
    return parts


def _rest_on_substrate(m: MeshData, y_row: float, half_w: float, gutter_top: float, gap: float = 0.004):
    """거터 위에서 배지 아래로 파고든 정점은 배지 표면에 얹힌다 (처진 잎이 배지에 닿아 눕는 모습)."""
    P = m.points
    inside = np.abs(P[:, 1] - y_row) < half_w + 0.003
    low = inside & (P[:, 2] < gutter_top + gap)
    P[low, 2] = gutter_top + gap


# ---------------------------------------------------------------------------
# 화방
# ---------------------------------------------------------------------------
def _truss_main_curve(rng, cfg, crown, y_row, side, heading):
    """크라운 → 거터 가장자리 위 → 바깥으로 늘어짐. 거터 윗면을 뚫으면 들어 올려 다시 계산."""
    half_w = cfg.gutter_width / 2
    dy = max(1e-3, abs(heading[1]))
    edge_dist = (half_w - side * (crown[1] - y_row)) / dy  # 가장자리까지 수평거리
    over = rng.uniform(0.02, 0.06)
    drop = rng.uniform(*cfg.truss_drop)
    p0 = crown + UP * 0.015
    lift = rng.uniform(0.05, 0.09)
    for _ in range(6):
        p1 = p0 + heading * edge_dist * 0.35 + UP * lift
        p2 = p0 + heading * (edge_dist + over * 0.5)
        p2[2] = cfg.gutter_height + 0.02 + lift * 0.3
        p3 = p0 + heading * (edge_dist + over)
        p3[2] = cfg.gutter_height - drop
        pts = bezier(p0, p1, p2, p3, 20)
        inside = np.abs(pts[:, 1] - y_row) < half_w + 0.004
        if np.all(pts[inside, 2] >= cfg.gutter_height + 0.006):
            return pts
        lift += 0.02
    return pts


def _pedicel(rng, start, out_dir, length, cut_offset):
    """분기점 → 꽃받침. 처음엔 바깥/아래로 뻗다가 끝은 과실 무게로 거의 수직."""
    oh = out_dir - UP * (out_dir @ UP)
    oh = oh / (np.linalg.norm(oh) + 1e-9)
    tilt = rng.normal(0, 0.18, 2)
    end_dir = _unit(DOWN + np.array([tilt[0], tilt[1], 0.0]) + oh * 0.12)
    end = start + oh * length * rng.uniform(0.3, 0.55) + DOWN * length * rng.uniform(0.7, 0.9)
    c1 = start + _unit(out_dir) * length * 0.4
    c2 = end - end_dir * length * 0.35
    curve = bezier(start, c1, c2, end, 12)
    upper, cut = truncate_from_end(curve, cut_offset)
    return curve, upper, cut, _unit(end - cut)


def _grow_truss(rng, cfg, crown, y_row, side, truss_id, plant_id, row, occ, next_id, stem_parts):
    ang = rng.uniform(-0.45, 0.45)
    heading = np.array([np.sin(ang), side * np.cos(ang), 0.0])
    main = _truss_main_curve(rng, cfg, crown, y_row, side, heading)
    tint = rng.uniform(0.0, 0.6)
    col0 = np.clip(STEM_GREEN * (1 - tint) + STEM_RED * tint, 0, 1)
    stem_parts.append(tube_mesh(main, 0.0024, 0.0019, n_side=6, color0=col0, color1=STEM_GREEN))

    node = main[-1]
    node_dir = _unit(main[-1] - main[-3])
    along = np.array([heading[1], -heading[0], 0.0]) * side  # 거터 길이 방향(X 축 근처)
    n_fruit = int(rng.integers(cfg.fruits_per_truss[0], cfg.fruits_per_truss[1] + 1))
    primary = float(rng.beta(*cfg.ripeness_beta))

    # 분기점 목록: [(시작점, 바깥 방향)] — 0번 = 끝 마디(1번과), 1~2번 = 2차 분지 끝
    branch_nodes = [(node, node_dir)]
    for b in range(min(2, n_fruit - 1)):
        sgn = 1 if b == 0 else -1
        bdir = _unit(along * sgn * rng.uniform(0.6, 1.0) + heading * 0.4 + DOWN * rng.uniform(0.2, 0.6))
        blen = rng.uniform(0.03, 0.06)
        bend = node + bdir * blen + DOWN * blen * 0.3
        bc = bezier(node, node + bdir * blen * 0.5, bend - DOWN * blen * 0.1, bend, 8)
        stem_parts.append(tube_mesh(bc, 0.0018, 0.0016, n_side=5, color0=STEM_GREEN))
        branch_nodes.append((bend, _unit(bend - node)))

    berries = []
    for k in range(n_fruit):
        start, bdir = branch_nodes[0] if k == 0 else branch_nodes[1 + (k - 1) % (len(branch_nodes) - 1)]
        ripeness = float(np.clip(primary - k * rng.uniform(0.06, 0.18), 0.0, 1.0))
        shape = random_shape(rng, size_scale=1.0 - 0.06 * min(k, 5))
        r = max(shape.radius, 0.5 * shape.length) * 1.1
        for _try in range(8):
            spread = _rot_z(bdir, rng.uniform(-0.9, 0.9))
            length = rng.uniform(*cfg.pedicel_len) * (1.0 if k == 0 else rng.uniform(0.7, 1.1))
            full, upper, cut, fdir = _pedicel(rng, start, spread, length, cfg.cut_offset)
            calyx = full[-1]
            center = calyx + fdir * 0.45 * shape.length
            if occ.free(center, r):
                occ.add(center, r)
                stem_parts.append(tube_mesh(upper, 0.0014, 0.0013, n_side=5, color0=STEM_GREEN))
                berries.append(
                    BerrySpec(
                        id=next_id + len(berries), row=row, plant=plant_id, side=side, truss=truss_id, order=k,
                        cut_point=cut.tolist(), calyx_point=calyx.tolist(), direction=fdir.tolist(),
                        stem_len=polyline_length(full), cut_offset=cfg.cut_offset, ripeness=ripeness, shape=shape,
                    )
                )
                break
    return berries


def grow_plant(rng, cfg, plant_id: int, row: int, crown, y_row: float, occ: _Occupancy, next_berry_id: int, next_truss_id: int) -> Plant:
    crown = np.asarray(crown, float)
    n_leaf = int(rng.integers(cfg.leaves_per_plant[0], cfg.leaves_per_plant[1] + 1))
    leaf_parts = _grow_leaves(rng, cfg, crown, y_row, n_leaf)

    stem_parts = [crown_mesh(crown)]
    berries = []
    n_truss = int(rng.integers(cfg.trusses_per_plant[0], cfg.trusses_per_plant[1] + 1))
    for t in range(n_truss):
        side = int(rng.choice([-1, 1]))
        berries += _grow_truss(rng, cfg, crown, y_row, side, next_truss_id + t, plant_id, row, occ,
                               next_berry_id + len(berries), stem_parts)
    return Plant(
        id=plant_id, row=row, crown=crown,
        foliage=merge_meshes(leaf_parts), stems=merge_meshes(stem_parts),
        berries=berries, n_leaves=n_leaf, n_trusses=n_truss,
    )
