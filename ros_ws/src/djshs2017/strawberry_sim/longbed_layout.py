"""4베드 5 m 하우스 배치: 베드·모종 자리, 수확 로봇 길, 적재 로봇 도로 격자, 바닥 표시 (pxr 없이 동작).

기준은 문혁님 통합 코드의 월드 베이스다:
    world/longbed_mir250_integration.usda (+ _base.usda)       ← integration_v2/tools/build_mir250_world.py 가 만든다
    ros_ws/src/integration/integration_v2/config/zones_mir250_4bed.yaml   수확 통로·구역, 모종 간격, 교환대 도킹 자리
그 월드는 태원님 장면(world/taewon_part_test/longbed_mir250_test.usd)을 바탕으로 하고, 태원님 장면은 우리 build_scene.py 가
만든 1 m 하우스(world/greenhouse/house_dev_1m_02.usd)를 Isaac 화면에서 고친 것이다. 그 고친 값(베드 y, 1 m 베드 5개 이음,
하우스 길이)은 파일에만 있어서 아래 상수로 옮겨 적었다 (2026-12-15 pxr 로 잰 값. test_longbed_layout.py 가 원본과 비교한다).

좌표: map = Isaac world. X = 베드 길이 방향 (베드 시작 x = 0), Y = 하우스 폭 방향, 단위 m.

길 만들기
    수확 로봇 길 = 통합 설정의 수확 통로(aisles)를 진행 방향대로 잇는다. 통로 사이는 동쪽 끝 도로로 건넌다.
    적재 로봇 도로 = 수확 로봇 길을 그대로 쓰고, 빠진 것만 더한다:
        - 베드 사이의 나머지 통로 (수확하지 않는 가운데 통로)
        - 서쪽 끝 도로 (통로 끝끼리 잇기) 와 그 바깥 교환대 쪽 도로 (두 대가 비켜 갈 수 있는 둘째 줄)
        - 교환대까지: 바깥 도로 북쪽 끝 → 도킹 접근점 S → 도킹 자리 D
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from pathlib import Path

REPO = next(p for p in Path(__file__).resolve().parents if (p / "world").is_dir() and (p / "ros_ws").is_dir())
INTEGRATION_ZONES = REPO / "ros_ws" / "src" / "integration" / "integration_v2" / "config" / "zones_mir250_4bed.yaml"
VARIANTS_DIR = REPO / "world" / "variants" / "v2"

# 적재 로봇 (MiR250 + 덱 모듈): strawberry_transport/config/roads_*.yaml 의 footprint 와 같다
LOADER_LENGTH, LOADER_WIDTH = 0.84, 0.58
LOADER_TURN_RADIUS = math.hypot(LOADER_LENGTH, LOADER_WIDTH) / 2  # 0.51
DOCK_BASE_OFFSET = 0.395515  # 도킹 자리: 교환대 도킹점에서 base_link 까지 (world/y_station 의 base_docked)


@dataclass(frozen=True)
class LongbedConfig:
    # --- 베드 (태원님 장면에서 잰 값) ---
    row_ys: tuple = (-2.8765, -0.9575, 0.969, 2.8765)  # 베드(거터) 가운데 y. 손으로 놓아서 간격이 조금씩 다르다 (1.919 / 1.927 / 1.908)
    n_segments: int = 5  # 1 m 베드를 x 방향으로 이은 수 → 베드 길이 5 m (x 0 ~ 5)
    segment_len: float = 1.0
    gutter_width: float = 0.30
    gutter_height: float = 1.0  # 베드 윗면
    gutter_depth: float = 0.20
    # --- 하우스 (build_scene.FarmConfig 와 같은 단동 하우스, 길이만 늘림) ---
    front_margin: float = 3.0  # x -3.0 부터
    back_margin: float = 2.5  # x 7.5 까지 (태원님 장면의 하우스 끝)
    house_width: float = 7.6
    # --- 모종 (통합 build_mir250_world.py 의 규칙) ---
    plant_spacing: float = 0.45  # zones yaml usd.plant_spacing_m
    plant_start: float = 0.25  # 1 m 베드마다 앞 끝에서 이만큼 들어가 시작, plant_spacing 간격, 끝에서 0.25 전까지
    plant_rim: float = 0.015  # 베드 가장자리에서 안쪽으로
    plant_z: float = 1.02  # 배지 윗면 1.010 + 0.01
    plant_seed: int = 42
    trusses: int = 2  # 화방 2개짜리 변형만 (strawberry_plant_s*_t2_*.usd)
    plant_skip: tuple = ()  # 모종을 심지 않을 베드 면 (베드 번호, −1 = 남쪽 / +1 = 북쪽). house_generator --skip-unharvested
    plant_reach_y: float = 0.31  # 모종이 베드 가장자리 밖(통로 쪽)으로 늘어지는 폭 (통합 월드 실측 0.30)
    plant_reach_x: float = 0.12  # 베드 앞·뒤 끝 밖으로 (실측 0.111, 0.104)
    # --- 수확 로봇 (통합 zones yaml + 태원님 웨이포인트) ---
    harvest_aisles: tuple = ((1.92, 0.0), (-1.92, 180.0))  # (y, 진행 방향 deg). zones yaml aisles
    berry_x: tuple = (0.20, 4.80)  # zones yaml segments.berry_x_min_m / max
    zones_per_aisle: int = 6
    zone_half_width: float = 0.65
    harvest_start: tuple = (-1.5, 1.92)  # 수확 로봇 출발점 (태원님 장면 MiR250 자리, PublishMapTF)
    east_x: float = 5.85  # 동쪽 끝 도로 (태원님 웨이포인트의 동쪽 회전 자리)
    west_x: float = -0.90  # 서쪽 끝 도로 (태원님 웨이포인트의 서쪽 회전 자리)
    # --- 적재 로봇 도로 ---
    outer_x: float = -2.20  # 교환대 쪽 둘째 세로 도로. 서쪽 끝 도로와 1.30 m 떨어져 두 대가 동시에 제자리 회전해도 닿지 않는다 (2 × 0.51)
    link_y: float = 3.00  # 하우스에서 교환대로 나가는 가로 도로 (측벽 y 3.8 에서 회전 반경 + 0.29)
    dock_xy: tuple = (-4.8, 1.92)  # 교환대 도킹점 (zones yaml usd.y_station_dock_xyz)
    dock_yaw_deg: float = -90.0  # (usd.y_station_dock_yaw_deg) → 적재 로봇은 남쪽을 보고 도킹, 북쪽에서 들어온다
    speed: dict = field(default_factory=lambda: {"aisle": 0.30, "road": 0.50, "dock": 0.25})
    loader_aisles: tuple | None = None  # 적재 로봇 통로 y 를 직접 (house_generator 가 너비를 보고 고른다). None = 베드 사이 전부

    @property
    def bed_x(self) -> tuple:
        return 0.0, self.n_segments * self.segment_len

    @property
    def house_x(self) -> tuple:
        return -self.front_margin, self.bed_x[1] + self.back_margin

    def bed_edges(self, row: int) -> tuple:
        y = self.row_ys[row]
        return y - self.gutter_width / 2, y + self.gutter_width / 2

    @property
    def dock_base(self) -> tuple:
        """도킹했을 때 적재 로봇 base_link 자리 (교환대 도킹점에서 접근 반대쪽으로 DOCK_BASE_OFFSET)."""
        yaw = math.radians(self.dock_yaw_deg)
        return self.dock_xy[0] - DOCK_BASE_OFFSET * math.cos(yaw), self.dock_xy[1] - DOCK_BASE_OFFSET * math.sin(yaw)


def load_config(zones_yaml: str | Path | None = INTEGRATION_ZONES, **override) -> LongbedConfig:
    """통합 zones yaml 에서 수확 통로·구역·모종 간격·도킹 자리를 읽어 설정을 만든다 (파일이 없으면 위 기본값 = 같은 값)."""
    kw = {}
    if zones_yaml is not None and Path(zones_yaml).is_file():
        import yaml

        z = yaml.safe_load(Path(zones_yaml).read_text(encoding="utf-8"))["zone_harvest"]
        kw["harvest_aisles"] = tuple((float(a["y_m"]), float(a["heading_deg"])) for a in z["aisles"])
        kw["berry_x"] = (float(z["segments"]["berry_x_min_m"]), float(z["segments"]["berry_x_max_m"]))
        kw["zones_per_aisle"] = int(z["segments"]["zones_per_aisle"])
        kw["zone_half_width"] = float(z["zone_half_width_m"])
        u = z.get("usd", {})
        if "plant_spacing_m" in u:
            kw["plant_spacing"] = float(u["plant_spacing_m"])
        if "y_station_dock_xyz" in u:
            kw["dock_xy"] = tuple(float(v) for v in u["y_station_dock_xyz"][:2])
        if "y_station_dock_yaw_deg" in u:
            kw["dock_yaw_deg"] = float(u["y_station_dock_yaw_deg"])
    kw.update(override)
    return LongbedConfig(**kw)


# ---------------------------------------------------------------------------
# 베드·모종
# ---------------------------------------------------------------------------
def bed_segments(cfg: LongbedConfig) -> list:
    """1 m 베드 조각: (prim 이름, 베드 번호, 조각 x 시작). 이름은 태원님 장면과 같다 (Row_00, Row_00_seg1, ...)."""
    out = []
    for r in range(len(cfg.row_ys)):
        for k in range(cfg.n_segments):
            out.append((f"Row_{r:02d}" + (f"_seg{k}" if k else ""), r, k * cfg.segment_len))
    return sorted(out)  # 통합 코드가 베드를 이름 순으로 돈다 → 모종 번호(Row_XX_V2)도 이 순서


def variant_files(cfg: LongbedConfig, variants_dir: Path = VARIANTS_DIR) -> list:
    pattern = f"strawberry_plant_s*_t{cfg.trusses}_*.usd" if cfg.trusses > 0 else "strawberry_plant_s*_t*.usd"
    return sorted(p for p in Path(variants_dir).glob(pattern) if p.is_file())


@dataclass(frozen=True)
class PlantSpot:
    group: int  # Row_{group:02d}_V2 (베드 조각 순서)
    index: int  # Plant_{index:04d}
    xyz: tuple
    hang_deg: float  # 화방이 늘어질 방향 (−90 = −Y 쪽 통로, +90 = +Y 쪽 통로)
    variant: str  # 파일 이름


def plant_spots(cfg: LongbedConfig, variants_dir: Path = VARIANTS_DIR) -> list:
    """통합 build_mir250_world.py 와 같은 규칙·같은 난수로 모종 자리와 변형을 정한다.

    베드 조각마다 x = 시작 + plant_start 부터 plant_spacing 간격, 양쪽 가장자리에 하나씩 (−Y 먼저).
    """
    files = variant_files(cfg, variants_dir)
    if not files:
        raise FileNotFoundError(f"모종 변형이 없다: {variants_dir}")
    rng = random.Random(cfg.plant_seed)
    out = []
    for g, (_name, row, x0) in enumerate(bed_segments(cfg)):
        lo, hi = cfg.bed_edges(row)
        x, x_end, i = x0 + cfg.plant_start, x0 + cfg.segment_len - cfg.plant_start, 0
        while x <= x_end + 1e-6:
            for side, edge_y, hang in ((-1, lo + cfg.plant_rim, -90.0), (1, hi - cfg.plant_rim, 90.0)):
                if (row, side) in cfg.plant_skip:
                    continue
                out.append(PlantSpot(g, i, (x, edge_y, cfg.plant_z), hang, rng.choice(files).name))
                i += 1
            x += cfg.plant_spacing
    return out


def bed_keepouts(cfg: LongbedConfig) -> list:
    """베드 + 늘어진 모종이 차지하는 바닥 범위 (적재 로봇 차체가 닿으면 안 되는 곳)."""
    x0, x1 = cfg.bed_x
    out = []
    for r in range(len(cfg.row_ys)):
        lo, hi = cfg.bed_edges(r)
        out.append({"id": f"Row_{r:02d}", "x": [round(x0 - cfg.plant_reach_x, 3), round(x1 + cfg.plant_reach_x, 3)],
                    "y": [round(lo - cfg.plant_reach_y, 3), round(hi + cfg.plant_reach_y, 3)]})
    return out


# ---------------------------------------------------------------------------
# 길
# ---------------------------------------------------------------------------
def aisle_ys(cfg: LongbedConfig) -> list:
    """적재 로봇이 다닐 통로 y (남 → 북). 수확 통로는 통합 설정의 y, 나머지 베드 사이 통로는 틈의 가운데 (cm 단위)."""
    if cfg.loader_aisles is not None:
        return list(cfg.loader_aisles)
    harvest = [y for y, _ in cfg.harvest_aisles]
    out = []
    for r in range(len(cfg.row_ys) - 1):
        gap = (cfg.bed_edges(r)[1] + cfg.bed_edges(r + 1)[0]) / 2
        near = [y for y in harvest if abs(y - gap) < 0.10]
        out.append(near[0] if near else round(gap, 2))
    return out


def harvest_zones(cfg: LongbedConfig) -> list:
    """통합 zone_config.build_zone_plan 과 같은 구역 (진행 방향 순서): dict(id, aisle, x, y, yaw_deg, rect)."""
    x0, x1 = cfg.berry_x
    n = cfg.zones_per_aisle
    length = (x1 - x0) / n
    out = []
    for a, (y, heading) in enumerate(cfg.harvest_aisles):
        zs = []
        for i in range(n):
            zx0 = x0 + i * length
            zs.append({"id": f"aisle{a + 1}_z{i + 1}", "aisle": a, "x": zx0 + length / 2, "y": y, "yaw_deg": heading,
                       "rect": (zx0, y - cfg.zone_half_width, zx0 + length, y + cfg.zone_half_width)})
        if math.cos(math.radians(heading)) < 0:
            zs.reverse()
        out += zs
    return out


def harvest_route(cfg: LongbedConfig) -> list:
    """수확 로봇 길 (꺾이는 점들). 출발점 → 통로1 끝 → (끝 도로로 건너) → 통로2 끝 → ...

    통로가 동쪽으로 가면 끝은 east_x, 서쪽으로 가면 west_x. 첫 통로는 harvest_start 에서 시작한다.
    """
    pts = [tuple(cfg.harvest_start)]
    for y, heading in cfg.harvest_aisles:
        east = math.cos(math.radians(heading)) > 0
        if abs(pts[-1][1] - y) > 1e-9:  # 앞 통로의 끝에서 이 통로로 건넌다
            pts.append((pts[-1][0], y))
        pts.append((cfg.east_x if east else cfg.west_x, y))
    return pts


def road_graph_config(cfg: LongbedConfig, station_keepout=None) -> dict:
    """strawberry_transport RoadGraph.from_config 형식의 도로 지도.

    통로 격자 (aisles: W<i>, E<i>, aisle<i>, west/east 세로 도로) + 바깥 세로 도로 C<i> + 교환대 연결 N → S → D.
    station_keepout: 교환대 범위 {x: [..], y: [..]} (생성기가 USD 에서 재서 넣는다).
    """
    ys = aisle_ys(cfg)
    dx, dy = cfg.dock_base
    nodes = [{"id": f"C{i}", "x": cfg.outer_x, "y": y} for i, y in enumerate(ys)]
    nodes += [{"id": "N", "x": cfg.outer_x, "y": cfg.link_y},
              {"id": "S", "x": dx, "y": cfg.link_y},  # 도킹 접근점: 여기서 남쪽을 보고 도킹 제어기에 넘긴다
              {"id": "D", "x": round(dx, 6), "y": round(dy, 6), "can_turn": False}]
    edges = [{"id": f"spur{i}", "a": f"W{i}", "b": f"C{i}", "kind": "road"} for i in range(len(ys))]
    edges += [{"id": f"outer{i}{i + 1}", "a": f"C{i}", "b": f"C{i + 1}", "kind": "road"} for i in range(len(ys) - 1)]
    edges += [{"id": "outerN", "a": f"C{len(ys) - 1}", "b": "N", "kind": "road"},
              {"id": "link", "a": "N", "b": "S", "kind": "road"},
              {"id": "dock", "a": "S", "b": "D", "kind": "dock"}]
    hx = cfg.house_x[0]
    hw = cfg.house_width / 2
    keep = bed_keepouts(cfg)
    if station_keepout:
        keep.append({"id": "YStation", **station_keepout, "allow_kinds": ["dock"]})
    keep += [{"id": "House_W_corner_N", "x": [hx - 0.02, hx + 0.10], "y": [hw - 0.01, hw + 0.02]},
             {"id": "House_W_corner_S", "x": [hx - 0.02, hx + 0.10], "y": [-hw - 0.02, -hw + 0.01]}]
    return {"road_graph": {
        "frame_id": "map",
        "footprint": {"length_m": LOADER_LENGTH, "width_m": LOADER_WIDTH},
        "speed_m_s": dict(cfg.speed),
        "aisles": {"y_m": ys, "west_x_m": cfg.west_x, "east_x_m": cfg.east_x},
        "nodes": nodes, "edges": edges, "keepouts": keep}}


def road_lines(cfg: LongbedConfig) -> dict:
    """바닥에 그릴 선: harvest = 수확 로봇 길 (적재 로봇도 같이 쓴다), loader = 적재 로봇만 쓰는 길. 각 선은 (점, 점)."""
    route = harvest_route(cfg)
    harvest = list(zip(route[:-1], route[1:]))
    g = road_graph_config(cfg)["road_graph"]
    ys = g["aisles"]["y_m"]
    pos = {f"W{i}": (cfg.west_x, y) for i, y in enumerate(ys)}
    pos.update({f"E{i}": (cfg.east_x, y) for i, y in enumerate(ys)})
    pos.update({n["id"]: (n["x"], n["y"]) for n in g["nodes"]})
    segs = [(pos[f"W{i}"], pos[f"E{i}"]) for i in range(len(ys))]
    segs += [(pos[f"W{i}"], pos[f"W{i + 1}"]) for i in range(len(ys) - 1)]
    segs += [(pos[f"E{i}"], pos[f"E{i + 1}"]) for i in range(len(ys) - 1)]
    segs += [(pos[e["a"]], pos[e["b"]]) for e in g["edges"]]
    loader = []
    for a, b in segs:  # 수확 로봇 길에 겹치는 부분은 빼고 남는 조각만
        loader += _minus(a, b, harvest)
    return {"harvest": harvest, "loader": loader, "nodes": pos}


def _minus(a, b, covered) -> list:
    """선분 ab 에서 covered 선분들과 겹치는 부분을 뺀 조각들 (축에 나란한 선만 다룬다)."""
    horiz = abs(a[1] - b[1]) < 1e-9
    k, c = (0, a[1]) if horiz else (1, a[0])
    lo, hi = sorted((a[k], b[k]))
    cuts = []
    for p, q in covered:
        if (abs(p[1] - q[1]) < 1e-9) == horiz and abs((p[1] if horiz else p[0]) - c) < 1e-9:
            cuts.append(tuple(sorted((p[k], q[k]))))
    pieces = [(lo, hi)]
    for u, v in cuts:
        nxt = []
        for s, e in pieces:
            if v <= s or u >= e:
                nxt.append((s, e))
                continue
            if u > s:
                nxt.append((s, u))
            if v < e:
                nxt.append((v, e))
        pieces = nxt
    out = []
    for s, e in pieces:
        if e - s > 1e-6:
            out.append(((s, c), (e, c)) if horiz else ((c, s), (c, e)))
    return out
