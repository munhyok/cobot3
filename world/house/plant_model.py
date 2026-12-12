"""딸기 포기 1개의 형상을 만든다: growth_model 이 계산한 '정식 후 N일째 상태'를 3D 로 옮긴다.

고설 재배 구조 (구성도 기준)
                잎 (위로 퍼짐, 오래된 잎은 거터 밖으로 처짐)
                  \\ | /
   ───────────── 크라운 ─────────────   ← 거터 윗면(배지)
   │   거터        ╲___  화방대: 자라면서 길어져 가장자리를 넘어감
   │               │    ╲
   └───────────────┘     ● 1차 꽃/과실 (분기점)
                        ╱ ╲
                 2차 분지   2차 분지 → 각 끝에 2차 꽃 + 3차 분지 …   (thyrse, growth_model [E])

생육 → 형상 대응
    잎      : 출현 순번 × 144°(2/5 엽서) 방향.  나이(phyllochron 단위)에 따라
              펼쳐지는 중(작고 곧추섬, 연두) → 성엽 → 오래된 잎(눕고 처짐, 진녹색)
    화방대  : 첫 봉오리 후 경과 GDD 에 따라 길이·늘어짐이 커짐(신장). 어린 화방은 잎 사이에 있음
    꽃      : 봉오리(커지며 끝이 하얘짐) → 핀 꽃(흰 꽃잎 5장) → 과실
    과실    : 크기 = 최종 무게(수과 수 × 수정률, [A]) × S자 비대 곡선,  색 = 진행도 p
    수확됨  : 과실 없이 절단된 과경만 남음.  다 딴 화방은 제거
    겹침    : 과실끼리, 과실-거터가 겹치면 과경 방향·길이를 다시 뽑음(최대 8회) → 실패 시 낙과로 처리

난수 흐름: 포기 키 [seed,row,line,i] 에 부위별 번호를 붙여 독립 난수열을 만든다
           → 날짜(--day)를 바꿔도 같은 잎·같은 화방·같은 꽃은 같은 모양으로 자란다(타임랩스 가능).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np

from growth_model import FlowerState, GrowthConfig, PlantState, TrussState, progress_from_ripeness, simulate_plant
from plant_mesh import (
    LEAF_DARK,
    LEAF_YOUNG,
    STEM_GREEN,
    STEM_RED,
    UP,
    bezier,
    bud_mesh,
    crown_mesh,
    flower_mesh,
    merge_meshes,
    polyline_length,
    trifoliate_leaf,
    truncate_from_end,
    tube_mesh,
)
from strawberry_mesh import FRUIT_DENSITY, FruitShape, MeshData, fruit_bound_radius, fruit_mass
from shape_library import sample_shape

DOWN = -UP
LEAF_RES = {"high": (12, 7), "low": (7, 4)}  # 소엽 격자 해상도 (cfg.detail)


@dataclass
class BerrySpec:
    id: int
    row: int
    plant: int
    side: int  # +1: 거터 +Y 쪽으로 늘어짐, -1: -Y 쪽
    truss: int  # 농장 전체에서 유일한 화방 번호
    order: int  # 꽃 차수: 1 = 1차(가장 먼저 피고 가장 큼), 2 = 2차, 3 = 3차
    cut_point: list  # 절단점 (world) = Fruit 강체 원점
    calyx_point: list  # 꽃받침 위치 (world)
    direction: list  # 과실 축 단위벡터 (절단점 → 과실 끝, 대략 -Z)
    stem_len: float  # 과경 길이 (분기점 → 꽃받침)
    cut_offset: float
    ripeness: float  # 색 척도
    shape: FruitShape = field(repr=False)
    # --- 생육 정보 (growth_model) ---
    truss_index: int = 0  # 포기 안 화방 번호 (0 = 1화방)
    progress: float = 0.0  # 개화 후 진행도 (1 = 적숙)
    gdd_since_anthesis: float = 0.0
    days_to_ripe: float = 0.0
    final_mass_g: float = 0.0
    fert: float = 0.9
    size_frac: float = 1.0
    density: float = FRUIT_DENSITY
    flower_path: tuple = ()  # 같은 꽃의 날짜별 형상 추적용 (화방 안 분기 경로)

    @property
    def fruit_center(self) -> np.ndarray:
        return np.asarray(self.calyx_point) + np.asarray(self.direction) * (0.001 + 0.5 * self.shape.length)

    @property
    def bound_radius(self) -> float:
        return fruit_bound_radius(self.shape)

    def to_dict(self) -> dict:
        d = asdict(self)
        d["shape"] = asdict(self.shape)
        d["fruit_center"] = self.fruit_center.tolist()
        return d


@dataclass
class Plant:
    id: int
    row: int
    line: int  # 베드 안 식재 줄: -1 = -Y 쪽 줄, +1 = +Y 쪽 줄 (2줄 재식)
    crown: np.ndarray
    foliage: MeshData  # 잎 + 잎자루
    stems: MeshData  # 크라운 + 화방대 + 분지 + 과경(절단점 위까지)
    flowers: MeshData | None  # 봉오리 + 핀 꽃
    berries: list = field(default_factory=list)
    state: PlantState | None = None
    n_leaves: int = 0
    n_trusses: int = 0
    counts: dict = field(default_factory=dict)  # 단계별 개수 (bud/flower/fruit/harvested/aborted)


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _rot_z(v, ang):
    c, s = np.cos(ang), np.sin(ang)
    return np.array([v[0] * c - v[1] * s, v[0] * s + v[1] * c, v[2]])


def _sub_rng(key, *parts):
    return np.random.default_rng(list(key) + [int(p) for p in parts])


def _path_code(path: tuple) -> int:
    return sum((s + 1) * 3**i for i, s in enumerate(path))


class _Occupancy:
    """과실 겹침 + 거터 박스 겹침 검사.

    과실 구는 CELL 크기 격자(공간 해시)에 넣어 주변 칸만 검사한다
    → 하우스 한 동(과실 2만 개 이상)에서도 검사 비용이 과실 수에 비례하지 않는다.
    """

    CELL = 0.1  # [m] 과실 반지름(최대 약 3.5 cm) × 2 보다 커야 이웃 칸만 보면 된다

    def __init__(self, gutter_boxes):
        self.grid: dict[tuple, list] = {}
        self.n = 0
        self.gutters = gutter_boxes  # [(y_center, half_width, z_top, depth)]

    def _key(self, c):
        return (int(np.floor(c[0] / self.CELL)), int(np.floor(c[1] / self.CELL)), int(np.floor(c[2] / self.CELL)))

    def free(self, c, r) -> bool:
        for yc, hw, zt, dep in self.gutters:
            if zt - dep - r < c[2] < zt + r and abs(c[1] - yc) < hw + r:
                return False
        kx, ky, kz = self._key(c)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    for c2, r2 in self.grid.get((kx + dx, ky + dy, kz + dz), ()):
                        d = c - c2
                        if d @ d < (r + r2) ** 2:
                            return False
        return True

    def add(self, c, r):
        c = np.asarray(c, float)
        self.grid.setdefault(self._key(c), []).append((c, r))
        self.n += 1


def _rest_on_substrate(m: MeshData, y_row: float, half_w: float, gutter_top: float, gap: float = 0.004):
    """거터 위에서 배지 아래로 파고든 정점은 배지 표면에 얹힌다 (처진 잎이 배지에 닿아 눕는 모습)."""
    P = m.points
    inside = np.abs(P[:, 1] - y_row) < half_w + 0.003
    low = inside & (P[:, 2] < gutter_top + gap)
    P[low, 2] = gutter_top + gap


# ---------------------------------------------------------------------------
# 잎 [C][D]
# ---------------------------------------------------------------------------
def _grow_leaves(key, cfg, g: GrowthConfig, crown, y_row, state: PlantState) -> list[MeshData]:
    parts = []
    az0 = _sub_rng(key, 1).uniform(0, 2 * np.pi)
    div = np.deg2rad(g.divergence_deg)
    half_w = cfg.gutter_width / 2
    for leaf in state.leaves:
        rng = _sub_rng(key, 2, leaf.index)
        unfold = float(np.clip(leaf.age / 2.0, 0.25, 1.0))  # 출현 후 약 2 엽간격 동안 펼쳐짐
        old = float(np.clip((leaf.age - 2.0) / 10.0, 0.0, 1.0))  # 0 = 성엽 직후, 1 = 오래된 잎
        az = az0 + leaf.index * div + rng.normal(0, 0.1)
        h = np.array([np.cos(az), np.sin(az), 0.0])
        L = rng.uniform(*cfg.petiole_len) * (0.45 + 0.55 * unfold)
        elev = np.deg2rad(rng.uniform(72, 85) - 55 * old)  # 새 잎은 곧추, 오래된 잎은 눕는다
        base = crown + UP * 0.02
        end = base + h * L * np.cos(elev) + UP * L * np.sin(elev)
        out = abs(end[1] - y_row) - half_w
        if out > 0:
            end[2] -= out * rng.uniform(0.6, 1.3) * (0.4 + 0.6 * old)  # 가장자리 밖은 처짐
        else:
            end[2] = max(end[2], cfg.gutter_height + 0.02)
        p1 = base + UP * L * 0.45 + h * L * 0.05
        p2 = base + h * L * np.cos(elev) * 0.65 + UP * (end[2] - base[2] + L * 0.12)
        curve = bezier(base, p1, p2, end, 12)
        tint = rng.uniform(0.0, 0.4)  # 잎자루 밑동의 붉은 기
        parts.append(tube_mesh(curve, 0.0016, 0.0012, n_side=5,
                               color0=np.clip(STEM_GREEN * (1 - tint) + STEM_RED * tint, 0, 1), color1=STEM_GREEN))

        tangent = _unit(curve[-1] - curve[-3])
        pitch = np.arcsin(np.clip(tangent[2], -1, 1)) * 0.4 + rng.uniform(-0.25, 0.1) - 0.3 * old + 0.5 * (1 - unfold)
        size = rng.uniform(*cfg.leaflet_len) * (0.35 + 0.65 * unfold)
        young = 1.0 - unfold
        color = LEAF_YOUNG * max(young, 0.25 * (1 - old)) + LEAF_DARK * (1 - max(young, 0.25 * (1 - old)))
        parts.append(trifoliate_leaf(rng, curve[-1], h, pitch, size, color, res=LEAF_RES[cfg.detail]))
    for m in parts:
        _rest_on_substrate(m, y_row, half_w, cfg.gutter_height)
    return parts


# ---------------------------------------------------------------------------
# 화방 [A][E]
# ---------------------------------------------------------------------------
def _truss_main_curve(rng, cfg, crown, y_row, side, heading, elong: float):
    """크라운 → 가장자리 위 → 바깥 아래. elong(0~1) 이 작으면 짧고 잎 사이에 머문다."""
    half_w = cfg.gutter_width / 2
    dy = max(1e-3, abs(heading[1]))
    edge_dist = (half_w - side * (crown[1] - y_row)) / dy
    # 어린 화방(elong 작음)은 가장자리 안쪽에서 잎 사이에 서 있고, 자라면서 가장자리를 넘어 늘어진다
    over = (-0.04 + 0.10 * elong) * rng.uniform(0.8, 1.2)  # 가장자리 밖 거리 (음수 = 아직 안쪽)
    drop = rng.uniform(*cfg.truss_drop) * elong
    reach = edge_dist + over
    p0 = crown + UP * 0.015
    lift = rng.uniform(0.05, 0.09)
    z_end = cfg.gutter_height + 0.03 + 0.04 * (1 - elong) if over < 0.005 else cfg.gutter_height - drop
    for _ in range(6):
        p1 = p0 + heading * reach * 0.35 + UP * lift
        p2 = p0 + heading * (reach - max(over, 0.0) * 0.5 - 0.01)
        p2[2] = cfg.gutter_height + 0.02 + lift * 0.3
        p3 = p0 + heading * reach
        p3[2] = z_end
        pts = bezier(p0, p1, p2, p3, 20)
        inside = np.abs(pts[:, 1] - y_row) < half_w + 0.004
        if np.all(pts[inside, 2] >= cfg.gutter_height + 0.006):
            return pts
        lift += 0.02
    return pts


def _pedicel(rng, start, out_dir, length, cut_offset, hang: float):
    """분기점 → 꽃받침. hang(0~1): 끝이 얼마나 수직으로 늘어지는지 (과실이 무거울수록 1)."""
    oh = out_dir - UP * (out_dir @ UP)
    oh = oh / (np.linalg.norm(oh) + 1e-9)
    tilt = rng.normal(0, 0.18, 2)
    end_dir = _unit(DOWN * hang + oh * (1.1 - hang) + np.array([tilt[0], tilt[1], 0.0]))
    end = start + oh * length * rng.uniform(0.3, 0.55) + _unit(DOWN * hang + oh * (1 - hang) * 0.6) * length * rng.uniform(0.7, 0.9)
    c1 = start + _unit(out_dir) * length * 0.4
    c2 = end - end_dir * length * 0.35
    curve = bezier(start, c1, c2, end, 12)
    upper, cut = truncate_from_end(curve, cut_offset)
    return curve, upper, cut, end_dir


def _fruit_shape(rng, fl: FlowerState, g: GrowthConfig, source="d4", density=FRUIT_DENSITY) -> FruitShape:
    """형상 선택 → 수정 부족 변형 → 최종 중량 정규화 → 생육 선형 크기 적용."""
    if not np.isfinite(fl.final_mass_g) or fl.final_mass_g <= 0:
        raise ValueError("final_mass_g must be finite and positive")
    if not np.isfinite(fl.size_frac) or not 0 < fl.size_frac <= 1:
        raise ValueError("size_frac must be in (0, 1]")
    shape = sample_shape(rng, source)
    if fl.fert < g.normal_fert:  # 수정 부족 → 기형 경향 [A]
        k = (g.normal_fert - fl.fert) / g.normal_fert
        shape.lobe_amp += 1.5 * k
        shape.noise = [(a + 0.6 * k, kk, ph, c) for a, kk, ph, c in shape.noise]
    # p/q・굴곡까지 포함한 부피를 사용한다. 같은 중량이라도 형상에 따라 폭/길이가 달라진다.
    scale = (fl.final_mass_g / 1000.0 / fruit_mass(shape, density)) ** (1 / 3)
    shape.radius *= scale * fl.size_frac
    shape.length *= scale * fl.size_frac
    shape.growth_scale = fl.size_frac
    # 성장 중 씨 개수가 늘지 않도록 밀도는 면적 축소의 역수로 보정한다.
    shape.achene_density /= fl.size_frac**2
    return shape


def _grow_truss(key, cfg, g: GrowthConfig, crown, y_row, truss: TrussState, plant_id, row, occ,
                next_id, stem_parts, flower_parts, counts):
    rng = _sub_rng(key, 3, truss.index)
    side = truss.side
    ang = rng.uniform(-0.45, 0.45)
    heading = np.array([np.sin(ang), side * np.cos(ang), 0.0])
    elong = float(np.clip(truss.age_gdd / (g.bud_gdd + g.open_gdd + 150.0), 0.15, 1.0))
    main = _truss_main_curve(rng, cfg, crown, y_row, side, heading, elong)
    tint = rng.uniform(0.0, 0.6)
    stem_parts.append(tube_mesh(main, 0.0024, 0.0019, n_side=6,
                                color0=np.clip(STEM_GREEN * (1 - tint) + STEM_RED * tint, 0, 1), color1=STEM_GREEN))
    along = np.array([heading[1], -heading[0], 0.0]) * side  # 거터 길이 방향 (X 축 근처)

    # --- thyrse 분기점 위치: path → (위치, 바깥 방향) ---
    visible = {f.path for f in truss.flowers}
    needed = {p[:k] for p in visible for k in range(len(p) + 1)}
    nodes = {(): (main[-1], _unit(main[-1] - main[-3]))}
    for path in sorted(needed, key=len):
        if path == ():
            continue
        parent_pos, _ = nodes[path[:-1]]
        brng = _sub_rng(key, 4, truss.index, _path_code(path))
        sgn = 1 if path[-1] == 0 else -1
        bdir = _unit(along * sgn * brng.uniform(0.6, 1.0) + heading * 0.4 + DOWN * brng.uniform(0.2, 0.6))
        blen = brng.uniform(0.03, 0.055) * 0.7 ** (len(path) - 1) * (0.4 + 0.6 * elong)
        bend = parent_pos + bdir * blen + DOWN * blen * 0.3
        bc = bezier(parent_pos, parent_pos + bdir * blen * 0.5, bend - DOWN * blen * 0.1, bend, 8)
        stem_parts.append(tube_mesh(bc, 0.0018 * 0.9 ** len(path), 0.0016 * 0.9 ** len(path), n_side=5, color0=STEM_GREEN))
        nodes[path] = (bend, _unit(bend - parent_pos))

    berries = []
    for fl in sorted(truss.flowers, key=lambda f: (f.order, f.path)):
        frng = _sub_rng(key, 5, truss.index, _path_code(fl.path))
        start, bdir = nodes[fl.path]
        base_len = frng.uniform(*cfg.pedicel_len) * (1.0 if fl.order == 1 else frng.uniform(0.7, 1.0))
        if fl.stage in ("bud", "flower"):
            grow = 0.35 + 0.4 * fl.bud_frac if fl.stage == "bud" else 0.8
            spread = _rot_z(bdir, frng.uniform(-0.9, 0.9))
            full, _, _, fdir = _pedicel(frng, start, spread, base_len * grow, cfg.cut_offset, hang=0.35)
            stem_parts.append(tube_mesh(full, 0.0012, 0.0011, n_side=5, color0=STEM_GREEN))
            if fl.stage == "bud":
                flower_parts.append(bud_mesh(full[-1], fdir, fl.bud_frac))
            else:
                flower_parts.append(flower_mesh(frng, full[-1], fdir, size=1.0 if fl.order == 1 else 0.9))
            counts[fl.stage] += 1
            continue

        hang = 0.5 + 0.45 * fl.size_frac  # 과실이 클수록 과경 끝이 수직
        if fl.stage == "harvested":
            spread = _rot_z(bdir, frng.uniform(-0.9, 0.9))
            full, upper, _, _ = _pedicel(frng, start, spread, base_len, cfg.cut_offset, hang)
            stem_parts.append(tube_mesh(upper, 0.0013, 0.0012, n_side=5, color0=STEM_GREEN * 0.85))  # 딴 자리
            counts["harvested"] += 1
            continue

        shape = _fruit_shape(_sub_rng(key, 7, truss.index, _path_code(fl.path)), fl, g,
                             cfg.shape_source, cfg.fruit_density)
        r = fruit_bound_radius(shape)
        placed = False
        for _try in range(16 if fl.size_frac > 0.8 else 8):  # 다 큰 과실은 자리를 더 찾아봄
            # 실패할수록 과경을 조금씩 길게·넓게 → 한 화방 과실들이 높이를 달리해 층층이 매달림
            grow = 1.0 + 0.05 * _try
            spread = _rot_z(bdir, frng.uniform(-0.9, 0.9) * min(grow, 1.5))
            length = base_len * frng.uniform(0.9, 1.1) * grow
            full, upper, cut, fdir = _pedicel(frng, start, spread, length, cfg.cut_offset, hang)
            calyx = full[-1]
            fdir = _unit(calyx - cut)
            center = calyx + fdir * (0.001 + 0.5 * shape.length)
            if fdir[2] > -(0.5 + 0.35 * fl.size_frac):  # 다 큰 과실은 무게로 거의 수직 → 너무 기운 후보는 다시 뽑음
                continue
            if occ.free(center, r):
                occ.add(center, r)
                stem_parts.append(tube_mesh(upper, 0.0014, 0.0013, n_side=5, color0=STEM_GREEN))
                berries.append(BerrySpec(
                    id=next_id + len(berries), row=row, plant=plant_id, side=side,
                    truss=plant_id * 100 + truss.index, order=fl.order,
                    cut_point=cut.tolist(), calyx_point=calyx.tolist(), direction=fdir.tolist(),
                    stem_len=polyline_length(full), cut_offset=cfg.cut_offset, ripeness=fl.ripeness, shape=shape,
                    truss_index=truss.index, progress=fl.progress, gdd_since_anthesis=fl.gdd_since_anthesis,
                    days_to_ripe=fl.days_to_ripe, final_mass_g=fl.final_mass_g, fert=fl.fert,
                    size_frac=fl.size_frac, density=cfg.fruit_density, flower_path=fl.path,
                ))
                counts["fruit"] += 1
                placed = True
                break
        if not placed:
            counts["aborted"] += 1  # 자리가 없어 생략 (낙과로 간주)
    return berries


def _mature_state(key, cfg, g: GrowthConfig, state: PlantState) -> PlantState:
    """fruit_mode='mature': 열매가 맺힌 화방만 남기고 그 화방의 꽃 자리를 전부 다 자란 과실로 바꾼다.

    - 열매(과실·수확된 자리)가 하나도 없는 화방(봉오리·꽃뿐)은 뺀다 → 빈 꽃대가 남지 않음
    - 과실마다 독립 난수열 (key, 6, 화방, 꽃 경로) 로 '다 익음' / '살짝 덜 자람' 을 정한다
      → 날짜·구간을 바꿔도 같은 과실은 같은 상태
    - 화방대는 다 자란 길이로 (과실 무게로 가장자리 밖에 늘어진 모습)
    """
    full_age = g.bud_gdd + g.open_gdd + 150.0
    rate = g.gdd_per_day(g.tbase_fruit)
    kept = []
    for t in state.trusses:
        if not any(f.stage in ("fruit", "harvested") for f in t.flowers):
            continue
        t.age_gdd = max(t.age_gdd, full_age)
        for f in t.flowers:
            r = _sub_rng(key, 6, t.index, _path_code(f.path))
            unripe = r.random() < cfg.unripe_fraction
            if unripe:
                f.ripeness = float(r.uniform(*cfg.unripe_ripeness))
                f.size_frac = float(r.uniform(*cfg.unripe_size))
            else:
                f.ripeness = float(r.uniform(*cfg.ripe_ripeness))
                f.size_frac = 1.0
            f.stage = "fruit"
            f.progress = progress_from_ripeness(f.ripeness)
            f.gdd_since_anthesis = f.progress * g.ripen_gdd
            f.days_to_ripe = max(0.0, (1.0 - f.progress) * g.ripen_gdd / max(rate, 1e-9))
        kept.append(t)
    state.trusses = kept
    return state


def grow_plant(key, cfg, plant_id: int, row: int, line: int, crown_xy, y_row: float, occ: _Occupancy,
               next_berry_id: int) -> Plant:
    """key = [seed, row, line, i]. crown_xy = 정식 위치(지터 전). cfg = FarmConfig (cfg.growth, cfg.day 사용).

    화방은 주로 자기 줄 쪽 가장자리(통로 쪽)로 나온다: 정식할 때 화방 방향을 통로 쪽으로 맞추는 관행.
    """
    g: GrowthConfig = cfg.growth
    crng = _sub_rng(key, 0)
    crown = np.array([
        crown_xy[0] + crng.uniform(-0.02, 0.02),
        crown_xy[1] + crng.uniform(-0.01, 0.01),
        cfg.gutter_height + 0.008,
    ])
    state = simulate_plant(_sub_rng(key, 9), g, cfg.day, orientation=line)
    if getattr(cfg, "fruit_mode", "growth") == "mature":
        state = _mature_state(key, cfg, g, state)
    leaf_parts = _grow_leaves(key, cfg, g, crown, y_row, state)

    stem_parts, flower_parts, berries = [crown_mesh(crown)], [], []
    counts = {"bud": 0, "flower": 0, "fruit": 0, "harvested": 0, "aborted": 0}
    for truss in state.trusses:
        berries += _grow_truss(key, cfg, g, crown, y_row, truss, plant_id, row, occ,
                               next_berry_id + len(berries), stem_parts, flower_parts, counts)
    for m in stem_parts[1:] + flower_parts:  # 어린 화방의 꽃대·봉오리가 배지에 닿으면 배지 위에 얹힘
        _rest_on_substrate(m, y_row, cfg.gutter_width / 2, cfg.gutter_height)
    return Plant(
        id=plant_id, row=row, line=line, crown=crown,
        foliage=merge_meshes(leaf_parts), stems=merge_meshes(stem_parts),
        flowers=merge_meshes(flower_parts) if flower_parts else None,
        berries=berries, state=state, n_leaves=len(state.leaves), n_trusses=len(state.trusses), counts=counts,
    )
