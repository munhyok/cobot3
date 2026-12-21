"""치수만 넣으면 태원님 4베드 장면 같은 하우스 월드와 두 로봇의 길을 만든다.

    # 계산과 검사만 (pxr 없이). 결과는 화면에 찍는다
    python3 house_generator.py --check
    # 6줄 × 8 m 하우스를 만들어 world/ 에 쓴다 (pxr 필요: Isaac Sim python 또는 usd-core)
    python house_generator.py --name gen_6bed_8m --beds 6 --segments 8
    # 문혁님 통합 설정처럼 수확 통로를 직접 고른다
    python house_generator.py --name gen_4bed --harvest-aisles 1.92 -1.92

입력 (HouseParams, 기본값 = 태원님 장면 world/taewon_part_test/longbed_mir250_test.usd)
    베드 줄 수 · 1 m 조각 수 · 베드 간격, 하우스 앞·뒤·옆 여유, 모종 간격, 로봇 치수, (선택) 수확 통로 · 교환대 도킹점

계산 (derive)
    베드 y          하우스 가운데(y 0)를 기준으로 같은 간격. --row-ys 로 직접 줄 수도 있다
    통로            베드 사이 빈 곳의 가운데. 늘어진 모종 폭을 뺀 빈 폭으로 적재 로봇 · 수확 로봇이 들어가는지 정한다
    수확 로봇 길    수확 로봇이 들어가는 통로를 교환대 쪽(북쪽)부터 지그재그로 엮는다 (진행 방향 0° / 180° 번갈아).
                    구역 수 = 모종 범위 길이 ÷ 팔 작업 폭(0.77 m) 올림. 구역 정지점 = 구역 가운데
    적재 로봇 도로  통로 격자 + 동·서 끝 도로 + 교환대 쪽 바깥 도로 + 북쪽 가로 도로 → 접근점 S → 도킹 자리 D
    교환대          도킹점을 안 주면 하우스 앞(서쪽) 밖, 북쪽 가로 도로에서 dock_approach 만큼 남쪽

출력 (build, 이름 <name>)
    world/greenhouse/<name>.usd (+ _gt.json)       하우스 · 베드 · 모종 · 바닥 길 표시 (build_longbed.build_house_scene)
    world/<name>_ystation.usd (+ _info.json)        위 하우스 + Y자 교환대 + 적재 로봇 + 상자
    world/greenhouse/<name>_zones.yaml              문혁님 integration_v2 형식의 수확 구역 설정 (팔 설정은 zones_mir250_4bed.yaml 에서 복사)
    strawberry_transport/config/roads_<name>.yaml   적재 로봇 도로 지도
    world/greenhouse/<name>_report.json             검사 결과 (아래)

검사 (report)
    통로별 빈 폭, 수확 못 하는 베드 면, 적재 로봇 도로의 틈 (strawberry_transport RoadGraph.clearance_report),
    교환대에서 모든 통로까지 갈 수 있는지, 수확 로봇이 끝 도로에서 돌 자리가 있는지, 교환대가 바닥판 안에 들어가는지.
    문제가 있으면 build 는 멈춘다 (--force 로 무시).
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "strawberry_transport"))

import longbed_layout as LL  # noqa: E402

REPO = LL.REPO
WORLD = REPO / "world"
ROADS_DIR = HERE.parent / "strawberry_transport" / "config"
PROTECTED = {"longbed_4bed"}  # build_longbed.py 의 기본 출력 이름. 생성기는 덮어쓰지 않는다

# 교환대 구조물의 바닥 범위를 도킹점 좌표계로 (f = 접근 방향 앞, l = 왼쪽) [m].
# world/longbed_4bed_ystation.usd 에서 잰 값 (도킹 (−4.8, 1.92), yaw −90°: x [−5.805, −3.458], y [−1.193, 1.939]).
# build 는 USD 에서 다시 재서 도로 지도에 넣는다. 이 값은 USD 없이 검사할 때만 쓴다
STATION_BOX_DOCK = (-0.019, 3.113, -1.005, 1.342)  # f0, f1, l0, l1


@dataclass(frozen=True)
class HouseParams:
    # --- 베드 ---
    n_beds: int = 4
    n_segments: int = 5  # 1 m 베드 조각 수 (베드 길이 = n_segments × segment_len)
    segment_len: float = 1.0
    bed_pitch: float = 1.9177  # 베드 가운데 사이 간격. 태원님 장면은 손으로 놓아 1.919 / 1.927 / 1.908 (바깥 두 베드 ±2.8765)
    row_ys: tuple | None = None  # 베드 가운데 y 를 직접 (주면 n_beds · bed_pitch 는 안 쓴다)
    gutter_width: float = 0.30
    gutter_height: float = 1.0
    gutter_depth: float = 0.20
    # --- 하우스 ---
    side_margin: float = 0.7735  # 바깥 베드 가장자리 ~ 측벽 (태원님 장면: 폭 7.6 m)
    front_margin: float = 3.0  # 베드 앞(서쪽) ~ 하우스 끝. 교환대는 그 밖에 놓는다
    back_margin: float = 2.5
    # --- 모종 ---
    plant_spacing: float = 0.45
    plant_start: float = 0.25
    plant_reach_y: float = 0.31  # 모종이 베드 가장자리 밖(통로 쪽)으로 늘어지는 폭
    plant_reach_x: float = 0.12
    plant_seed: int = 42
    trusses: int = 2
    plant_unharvested: bool = True  # False 면 수확 로봇이 못 가는 베드 면에는 모종을 심지 않는다
    berry_margin: float = 0.05  # 구역 범위 = 베드 끝에서 plant_start − 이만큼 안쪽 (잎 · 화방이 모종 자리보다 넓게 퍼진다)
    # --- 수확 로봇 (Nova Carter + M0609: world/robot/novacarter_m0609_mounted.usd 실측) ---
    harvester_width: float = 0.476  # 차체 폭 (±0.238)
    harvester_turn_radius: float = 0.634  # chassis_link 둘레 제자리 회전 반경 (뒤 0.587, 옆 0.238)
    harvest_aisles: tuple | None = None  # 수확할 통로 y (교환대 쪽부터 순서대로). None = 들어갈 수 있는 통로 전부
    zone_len_max: float = 0.77  # 구역 하나의 최대 길이 (팔 작업 폭)
    zone_half_width: float = 0.65  # 구역 표시 반폭 (통로 빈 폭의 절반을 넘지 않게 자른다)
    harvest_start_x: float = -1.5  # 수확 로봇 출발 x (첫 수확 통로의 서쪽)
    # --- 적재 로봇 도로 ---
    margin: float = 0.05  # 차체 ~ 베드 · 모종 · 벽 최소 틈 (도로 지도 검사와 같은 값)
    east_road_gap: float = 0.85  # 베드 동쪽 끝 ~ 동쪽 끝 도로
    west_road_gap: float = 0.90  # 베드 서쪽 끝 ~ 서쪽 끝 도로
    outer_road_gap: float = 1.30  # 서쪽 끝 도로 ~ 교환대 쪽 바깥 도로 (두 대가 동시에 제자리 회전: 2 × 0.51 + 여유)
    link_wall_gap: float = 0.80  # 북쪽 측벽 ~ 교환대로 나가는 가로 도로
    # --- 교환대 ---
    dock_xy: tuple | None = None  # 도킹점. None = (하우스 앞 끝 − dock_out, 가로 도로 − D 오프셋 − dock_approach)
    dock_out: float = 1.8  # 하우스 앞 끝 ~ 도킹점 x
    dock_approach: float = 0.6845  # 접근점 S ~ 도킹 자리 D 직선 거리 (태원님·통합 월드: 3.0 − 2.3155)
    dock_yaw_deg: float = -90.0  # 적재 로봇이 남쪽을 보고 도킹한다 (북쪽 가로 도로에서 들어온다)
    pad_out: float = 1.7  # 교환대 바닥판 서쪽 끝 = 도킹점 x − 이만큼 (태원님·통합 월드: −6.5)


@dataclass
class Layout:
    params: HouseParams
    cfg: LL.LongbedConfig
    aisles: list  # dict(y, free, loader, harvester, beds=(아래 베드, 위 베드) 번호 또는 None)
    harvest_aisles: list  # (y, heading_deg)
    unharvested: list  # (베드 번호, 면 −1 / +1)
    pad: tuple  # 교환대 바닥판 (x0, y0, x1, y1)


# ---------------------------------------------------------------------------
# 계산
# ---------------------------------------------------------------------------
def bed_ys(p: HouseParams) -> tuple:
    if p.row_ys is not None:
        ys = tuple(float(y) for y in p.row_ys)
        if list(ys) != sorted(ys) or len(ys) < 1:
            raise ValueError("row_ys 는 남 → 북 오름차순이어야 한다")
        return ys
    if p.n_beds < 1:
        raise ValueError("베드는 1줄 이상")
    return tuple(round((i - (p.n_beds - 1) / 2) * p.bed_pitch, 4) for i in range(p.n_beds))


def _gaps(p: HouseParams, ys: tuple, half_w: float) -> list:
    """빈 곳: 벽 ~ 베드, 베드 ~ 베드, 베드 ~ 벽. (y 가운데, 빈 폭 (모종 뺀 것), 아래 베드, 위 베드)."""
    g = p.gutter_width / 2
    edges = [(-half_w, None)] + [(y, i) for i, y in enumerate(ys)] + [(half_w, None)]
    out = []
    for (y0, b0), (y1, b1) in zip(edges[:-1], edges[1:]):
        lo = y0 + (g + p.plant_reach_y if b0 is not None else 0.0)
        hi = y1 - (g + p.plant_reach_y if b1 is not None else 0.0)
        mid_lo = y0 + (g if b0 is not None else 0.0)
        mid_hi = y1 - (g if b1 is not None else 0.0)
        out.append({"y": round((mid_lo + mid_hi) / 2, 2), "free": round(hi - lo, 4), "beds": (b0, b1),
                    "wall": b0 is None or b1 is None})
    return out


def derive(p: HouseParams = HouseParams()) -> Layout:
    """치수 → longbed_layout.LongbedConfig (+ 통로 판정). 길이 안 되면 ValueError."""
    ys = bed_ys(p)
    g = p.gutter_width / 2
    house_w = round((ys[-1] - ys[0]) + p.gutter_width + 2 * p.side_margin, 4)
    half_w = house_w / 2
    if abs(ys[0] + ys[-1]) > 1e-6:  # 하우스는 y 0 가운데. 베드를 직접 줬으면 옆 여유는 넓은 쪽으로
        half_w = max(-ys[0], ys[-1]) + g + p.side_margin
        house_w = round(2 * half_w, 4)
    need_loader = LL.LOADER_WIDTH + 2 * p.margin
    need_harv = p.harvester_width + 2 * p.margin
    aisles = []
    for gp in _gaps(p, ys, half_w):
        gp["loader"] = not gp["wall"] and gp["free"] >= need_loader  # 적재 로봇 통로는 베드 사이만 (서·동 끝 도로로 잇는다)
        gp["harvester"] = gp["free"] >= need_harv and not all(b is None for b in gp["beds"])
        aisles.append(gp)

    # 수확 통로: 교환대 쪽(북쪽)부터, 진행 방향 0° (동쪽) 부터 번갈아
    if p.harvest_aisles is None:
        pick = [a["y"] for a in sorted(aisles, key=lambda a: -a["y"]) if a["harvester"] and a["loader"]]
    else:
        pick = [float(y) for y in p.harvest_aisles]
        for y in pick:
            a = min(aisles, key=lambda a: abs(a["y"] - y))
            if abs(a["y"] - y) > 0.10:
                raise ValueError(f"수확 통로 y {y} 가까이에 통로가 없다 (통로 y: {[a['y'] for a in aisles]})")
            if not a["harvester"]:
                raise ValueError(f"수확 통로 y {y}: 빈 폭 {a['free']:.3f} m < 수확 로봇 {need_harv:.3f} m")
            if not a["loader"]:
                raise ValueError(f"수확 통로 y {y}: 적재 로봇이 못 들어간다 (빈 폭 {a['free']:.3f} m)")
    if not pick:
        widths = ", ".join(f"y {a['y']:+.2f}: {a['free']:.3f}" for a in aisles)
        raise ValueError(f"수확 로봇과 적재 로봇이 함께 들어갈 통로가 없다 (빈 폭 {widths} m. "
                         f"수확 로봇 {need_harv:.3f} m, 적재 로봇 {need_loader:.3f} m 이상 필요 → 베드 간격(--pitch)을 넓힌다)")
    harvest = [(y, 0.0 if i % 2 == 0 else 180.0) for i, y in enumerate(pick)]

    # 수확 못 하는 베드 면
    covered = set()
    for y, _ in harvest:
        a = min(aisles, key=lambda a: abs(a["y"] - y))
        b0, b1 = a["beds"]
        if b0 is not None:
            covered.add((b0, +1))
        if b1 is not None:
            covered.add((b1, -1))
    unharvested = [(r, s) for r in range(len(ys)) for s in (-1, +1) if (r, s) not in covered]

    bed_len = p.n_segments * p.segment_len
    # 구역 범위: 베드 양 끝에서 plant_start − berry_margin 안쪽 (베드 가운데 대칭. 태원님 · 통합 설정 0.20 ~ 4.80)
    berry = (round(p.plant_start - p.berry_margin, 4), round(bed_len - p.plant_start + p.berry_margin, 4))
    zones = max(1, math.ceil((berry[1] - berry[0]) / p.zone_len_max - 1e-9))
    zone_half = p.zone_half_width
    for y, _ in harvest:
        a = min(aisles, key=lambda a: abs(a["y"] - y))
        b0, b1 = a["beds"]
        lo = ys[b0] + g if b0 is not None else -half_w
        hi = ys[b1] - g if b1 is not None else half_w
        zone_half = min(zone_half, (hi - lo) / 2)

    west_x = round(-p.west_road_gap, 4)
    east_x = round(bed_len + p.east_road_gap, 4)
    outer_x = round(west_x - p.outer_road_gap, 4)
    link_y = round(half_w - p.link_wall_gap, 4)
    house_x0 = -p.front_margin
    if p.dock_xy is not None:
        dock = (float(p.dock_xy[0]), float(p.dock_xy[1]))
    else:
        yaw = math.radians(p.dock_yaw_deg)
        # D = 도킹점 − OFFSET·(cos, sin)yaw, S = D 에서 접근 반대쪽으로 dock_approach. S 가 가로 도로 위에 오게 한다
        back = LL.DOCK_BASE_OFFSET + p.dock_approach
        dock = (round(house_x0 - p.dock_out, 4), round(link_y + back * math.sin(yaw), 4))
    # 교환대 바닥판: 하우스 앞 끝까지, y 는 하우스 폭과 교환대 범위(+0.3 m) 중 넓은 쪽
    sb = station_box(LL.LongbedConfig(dock_xy=dock, dock_yaw_deg=p.dock_yaw_deg))
    pad = (round(min(dock[0] - p.pad_out, sb["x"][0] - 0.3), 4), round(min(-half_w, sb["y"][0] - 0.3), 4),
           round(house_x0, 4), round(max(half_w, sb["y"][1] + 0.3), 4))

    loader_ys = tuple(a["y"] for a in aisles if a["loader"])
    cfg = LL.LongbedConfig(
        row_ys=ys, n_segments=p.n_segments, segment_len=p.segment_len,
        gutter_width=p.gutter_width, gutter_height=p.gutter_height, gutter_depth=p.gutter_depth,
        front_margin=p.front_margin, back_margin=p.back_margin, house_width=house_w,
        plant_spacing=p.plant_spacing, plant_start=p.plant_start, plant_seed=p.plant_seed, trusses=p.trusses,
        plant_reach_y=p.plant_reach_y, plant_reach_x=p.plant_reach_x,
        plant_skip=() if p.plant_unharvested else tuple(unharvested),
        harvest_aisles=tuple(harvest), berry_x=berry, zones_per_aisle=zones, zone_half_width=round(zone_half, 4),
        harvest_start=(p.harvest_start_x, harvest[0][0]), east_x=east_x, west_x=west_x,
        outer_x=outer_x, link_y=link_y, dock_xy=dock, dock_yaw_deg=p.dock_yaw_deg, loader_aisles=loader_ys)
    return Layout(p, cfg, aisles, harvest, unharvested, pad)


def station_box(cfg: LL.LongbedConfig, box=STATION_BOX_DOCK) -> dict:
    """도킹점 · 방향에서 어림한 교환대 바닥 범위 (축 정렬)."""
    f0, f1, l0, l1 = box
    a = math.radians(cfg.dock_yaw_deg)
    fx, fy, lx, ly = math.cos(a), math.sin(a), -math.sin(a), math.cos(a)
    pts = [(cfg.dock_xy[0] + f * fx + l * lx, cfg.dock_xy[1] + f * fy + l * ly) for f in (f0, f1) for l in (l0, l1)]
    xs, ys = [q[0] for q in pts], [q[1] for q in pts]
    return {"x": [round(min(xs), 3), round(max(xs), 3)], "y": [round(min(ys), 3), round(max(ys), 3)]}


# ---------------------------------------------------------------------------
# 검사
# ---------------------------------------------------------------------------
def check(lay: Layout, station: dict | None = None) -> dict:
    """검사 결과: problems (이게 비어야 build 한다), warnings, 그 밖의 숫자."""
    from strawberry_transport.core.road_graph import RoadGraph

    p, cfg = lay.params, lay.cfg
    station = station or station_box(cfg)
    problems, warnings = [], []
    g = RoadGraph.from_config(LL.road_graph_config(cfg, station))
    problems += g.clearance_report(margin=p.margin)

    # 교환대 → 모든 통로 (구간 방향은 따지지 않는다: reverse_ok 기본값)
    seen, todo = {"D"}, ["D"]
    while todo:
        n = todo.pop()
        for e in g.incident(n):
            m = g.edges[e].other(n)
            if m not in seen:
                seen.add(m)
                todo.append(m)
    lost = sorted(n for n in g.nodes if n not in seen)
    if lost:
        problems.append(f"교환대에서 못 가는 교차점: {lost}")

    # 벽 · 바닥판
    hw = cfg.house_width / 2
    tr = LL.LOADER_TURN_RADIUS
    if cfg.link_y + tr + p.margin > hw + 1e-9:
        problems.append(f"가로 도로 y {cfg.link_y} 에서 돌면 측벽(y {hw})에 닿는다")
    if cfg.east_x + tr + p.margin > cfg.house_x[1] + 1e-9:
        problems.append(f"동쪽 끝 도로 x {cfg.east_x} 에서 돌면 하우스 뒤 끝(x {cfg.house_x[1]})에 닿는다")
    if cfg.outer_x - tr - p.margin < cfg.house_x[0] - 1e-9:
        problems.append(f"바깥 도로 x {cfg.outer_x} 에서 돌면 하우스 앞 끝(x {cfg.house_x[0]}) 밖으로 나간다")
    x0, y0, x1, y1 = lay.pad
    if not (x0 <= station["x"][0] and station["x"][1] <= x1 and y0 <= station["y"][0] and station["y"][1] <= y1):
        problems.append(f"교환대 {station} 가 바닥판 {lay.pad} 밖으로 나간다")
    s_xy, d_xy = (cfg.dock_base[0], cfg.link_y), cfg.dock_base
    if math.dist(s_xy, d_xy) < 0.3 or abs(s_xy[0] - d_xy[0]) > 1e-6:
        problems.append(f"접근점 S {s_xy} → 도킹 자리 D {tuple(round(v, 4) for v in d_xy)}: 북쪽에서 곧게 0.3 m 이상 들어와야 한다")

    # 수확 로봇
    reach_x = cfg.plant_reach_x
    for name, gap in (("동쪽", cfg.east_x - (cfg.bed_x[1] + reach_x)), ("서쪽", -reach_x - cfg.west_x)):
        if gap < p.harvester_turn_radius + p.margin:
            problems.append(f"{name} 끝 도로: 베드 끝까지 {gap:.3f} m < 수확 로봇 회전 반경 {p.harvester_turn_radius} + {p.margin}")
    for (r, s) in lay.unharvested:
        a = next(a for a in lay.aisles if a["beds"][0 if s > 0 else 1] == r)  # 그 면이 마주 보는 빈 곳
        why = (f"빈 폭 {a['free']:.3f} m 가 수확 로봇에 좁다" if not a["harvester"]
               else "벽 쪽 통로라 적재 로봇이 따라 들어가지 않는다" if a["wall"]
               else f"적재 로봇에 좁다 ({a['free']:.3f} m)" if not a["loader"] else "수확 통로로 고르지 않음")
        warnings.append(f"베드 {r} {'북' if s > 0 else '남'}쪽 면 수확 안 함 ({why})"
                        + ("" if cfg.plant_skip else ", 모종은 심는다"))
    zl = (cfg.berry_x[1] - cfg.berry_x[0]) / cfg.zones_per_aisle
    return {
        "ok": not problems, "problems": problems, "warnings": warnings,
        "house": {"x": list(cfg.house_x), "width": cfg.house_width, "beds_y": list(cfg.row_ys), "bed_length": cfg.bed_x[1]},
        "aisles": [{k: (list(v) if isinstance(v, tuple) else v) for k, v in a.items()} for a in lay.aisles],
        "harvest_aisles": [list(a) for a in lay.harvest_aisles],
        "zones": {"per_aisle": cfg.zones_per_aisle, "length": round(zl, 4), "total": cfg.zones_per_aisle * len(lay.harvest_aisles)},
        "roads": {"west_x": cfg.west_x, "east_x": cfg.east_x, "outer_x": cfg.outer_x, "link_y": cfg.link_y,
                  "aisles_y": list(LL.aisle_ys(cfg)),
                  "min_clearance": round(min(g.min_clearance(e) for e in g.edges), 4)},
        "dock": {"xy": list(cfg.dock_xy), "yaw_deg": cfg.dock_yaw_deg, "D": [round(v, 6) for v in cfg.dock_base],
                 "S": [round(s_xy[0], 6), cfg.link_y]},
        "station": station, "pad": list(lay.pad),
    }


# ---------------------------------------------------------------------------
# 문혁님 integration_v2 구역 설정
# ---------------------------------------------------------------------------
def zones_config(lay: Layout, template: dict, base_usd: str = "") -> dict:
    """integration_v2 zone_config.load_zone_plan 이 읽는 형식. 팔 · 적재 설정은 template 그대로."""
    cfg = lay.cfg
    out = copy.deepcopy(template)
    z = out["zone_harvest"]
    z["segments"] = {"berry_x_min_m": cfg.berry_x[0], "berry_x_max_m": cfg.berry_x[1], "zones_per_aisle": cfg.zones_per_aisle}
    z["zone_half_width_m"] = cfg.zone_half_width
    aisles = []
    for i, (y, heading) in enumerate(lay.harvest_aisles):
        a = min(lay.aisles, key=lambda a: abs(a["y"] - y))
        lo, hi = a["beds"]  # 진행 방향 0° 면 왼쪽 = +y (위 베드), 180° 면 왼쪽 = −y
        left, right = (hi, lo) if math.cos(math.radians(heading)) > 0 else (lo, hi)
        sides = [s for s, b in (("left", left), ("right", right)) if b is not None]
        aisles.append({"id": f"aisle{i + 1}", "y_m": y, "heading_deg": heading, "sides": sides})
    z["aisles"] = aisles
    u = z.setdefault("usd", {})
    if base_usd:
        u["base_usd"] = base_usd
    u["plant_spacing_m"] = cfg.plant_spacing
    u["y_station_dock_xyz"] = [cfg.dock_xy[0], cfg.dock_xy[1], 0.0]
    u["y_station_dock_yaw_deg"] = cfg.dock_yaw_deg
    m = z.setdefault("map", {})
    m.update({"x_min_m": cfg.house_x[0], "x_max_m": cfg.house_x[1],
              "y_min_m": round(-cfg.house_width / 2 - 0.05, 4), "y_max_m": round(cfg.house_width / 2 + 0.05, 4)})
    return out


def load_template(path=LL.INTEGRATION_ZONES) -> dict:
    import yaml

    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


# ---------------------------------------------------------------------------
# 만들기
# ---------------------------------------------------------------------------
def output_paths(name: str) -> dict:
    return {"house": WORLD / "greenhouse" / f"{name}.usd", "station": WORLD / f"{name}_ystation.usd",
            "zones": WORLD / "greenhouse" / f"{name}_zones.yaml", "roads": ROADS_DIR / f"roads_{name}.yaml",
            "report": WORLD / "greenhouse" / f"{name}_report.json"}


def build(lay: Layout, name: str, template_path=LL.INTEGRATION_ZONES, no_station: bool = False, force: bool = False) -> dict:
    """USD · 도로 지도 · 구역 설정 · 검사 결과를 쓴다 (pxr 필요)."""
    import yaml

    if name in PROTECTED:
        raise ValueError(f"이름 {name} 은 build_longbed.py 기본 출력이라 쓰지 않는다")
    rep = check(lay)
    if not rep["ok"] and not force:
        raise RuntimeError("검사 실패 (--force 로 무시):\n  " + "\n  ".join(rep["problems"]))
    import build_longbed as BL  # pxr

    paths = output_paths(name)
    res = BL.build_world(lay.cfg, paths["house"], None if no_station else paths["station"],
                         None if no_station else paths["roads"], pad=lay.pad)
    if not no_station:
        rep = check(lay, res["station"])  # USD 에서 잰 교환대 범위로 다시
    head = (f"# 자동 생성: ws/src/djshs2017/strawberry_sim/house_generator.py --name {name} (손으로 고치지 말고 다시 만든다)\n"
            f"# 월드: world/{paths['station'].name} (하우스 world/greenhouse/{paths['house'].name})\n"
            "# integration_v2 zones 형식. 팔 · 적재 설정은 zones_mir250_4bed.yaml 에서 복사했다\n")
    zc = zones_config(lay, load_template(template_path), base_usd=f"./greenhouse/{paths['house'].name}")
    paths["zones"].write_text(head + yaml.safe_dump(zc, sort_keys=False, allow_unicode=True, default_flow_style=None),
                              encoding="utf-8")
    rep["params"] = asdict(lay.params)
    rep["outputs"] = {k: str(v.relative_to(REPO)) for k, v in paths.items()
                      if not (no_station and k in ("station", "roads"))}
    paths["report"].write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
    return rep


def print_report(rep: dict) -> None:
    h = rep["house"]
    print(f"하우스 x {h['x'][0]:g} ~ {h['x'][1]:g}, 폭 {h['width']:g} m, 베드 {len(h['beds_y'])}줄 × {h['bed_length']:g} m, "
          f"베드 y {h['beds_y']}")
    for a in rep["aisles"]:
        kind = "수확+적재" if a["harvester"] and a["loader"] else "적재" if a["loader"] else "수확만" if a["harvester"] else "못 다님"
        mark = " ◀ 수확" if any(abs(a["y"] - y) < 1e-6 for y, _ in rep["harvest_aisles"]) else ""
        print(f"  통로 y {a['y']:+.2f}  빈 폭 {a['free']:.3f} m  {kind}{' (벽 쪽)' if a['wall'] else ''}{mark}")
    print(f"수확 순서 {[(y, int(hd)) for y, hd in rep['harvest_aisles']]}, 구역 {rep['zones']['per_aisle']}개/통로 "
          f"× {rep['zones']['length']:.3f} m, 모두 {rep['zones']['total']}개")
    r = rep["roads"]
    print(f"적재 로봇 도로: 통로 y {r['aisles_y']}, 서 x {r['west_x']}, 동 x {r['east_x']}, 바깥 x {r['outer_x']}, "
          f"가로 y {r['link_y']}, 가장 좁은 틈 {r['min_clearance']:.3f} m")
    d = rep["dock"]
    print(f"교환대 도킹점 {d['xy']} yaw {d['yaw_deg']:g}°, D {d['D']}, S {d['S']}, 교환대 범위 {rep['station']}")
    for w in rep["warnings"]:
        print("  ⚠", w)
    for q in rep["problems"]:
        print("  ✗", q)
    print("검사 통과" if rep["ok"] else f"검사 실패 {len(rep['problems'])}건")


def params_from_args(a) -> HouseParams:
    kw = {}
    for k in ("n_beds", "n_segments", "bed_pitch", "side_margin", "front_margin", "back_margin", "plant_spacing",
              "east_road_gap", "west_road_gap", "outer_road_gap", "link_wall_gap"):
        v = getattr(a, k)
        if v is not None:
            kw[k] = v
    if a.row_ys:
        kw["row_ys"] = tuple(a.row_ys)
    if a.harvest_aisles:
        kw["harvest_aisles"] = tuple(a.harvest_aisles)
    if a.dock:
        kw["dock_xy"] = tuple(a.dock)
    if a.skip_unharvested:
        kw["plant_unharvested"] = False
    return HouseParams(**kw)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", help="출력 이름 (world/greenhouse/<name>.usd ...). --check 가 아니면 필요")
    ap.add_argument("--check", action="store_true", help="계산 · 검사만 하고 파일은 쓰지 않는다 (pxr 필요 없음)")
    ap.add_argument("--beds", dest="n_beds", type=int)
    ap.add_argument("--segments", dest="n_segments", type=int, help="1 m 베드 조각 수 = 베드 길이 [m]")
    ap.add_argument("--pitch", dest="bed_pitch", type=float, help="베드 가운데 사이 간격 [m]")
    ap.add_argument("--row-ys", type=float, nargs="+", help="베드 가운데 y 를 직접 (남 → 북)")
    ap.add_argument("--side-margin", type=float)
    ap.add_argument("--front-margin", type=float)
    ap.add_argument("--back-margin", type=float)
    ap.add_argument("--plant-spacing", type=float)
    ap.add_argument("--east-road-gap", type=float)
    ap.add_argument("--west-road-gap", type=float)
    ap.add_argument("--outer-road-gap", type=float)
    ap.add_argument("--link-wall-gap", type=float)
    ap.add_argument("--harvest-aisles", type=float, nargs="+", help="수확할 통로 y (교환대 쪽부터 순서대로)")
    ap.add_argument("--dock", type=float, nargs=2, metavar=("X", "Y"), help="교환대 도킹점")
    ap.add_argument("--skip-unharvested", action="store_true", help="수확 못 하는 베드 면에는 모종을 심지 않는다")
    ap.add_argument("--no-station", action="store_true", help="하우스만 (교환대 · 도로 지도 없이)")
    ap.add_argument("--zones-template", default=str(LL.INTEGRATION_ZONES))
    ap.add_argument("--force", action="store_true", help="검사에 걸려도 만든다")
    a = ap.parse_args(argv)
    try:
        lay = derive(params_from_args(a))
    except ValueError as e:
        print(f"배치를 못 만든다: {e}")
        return 2
    if a.check or not a.name:
        if not a.check:
            ap.error("--name 을 주거나 --check 로 검사만 한다")
        rep = check(lay)
        print_report(rep)
        return 0 if rep["ok"] else 1
    rep = build(lay, a.name, a.zones_template, a.no_station, a.force)
    print_report(rep)
    for k, v in rep["outputs"].items():
        print(f"  {k}: {v}")
    return 0 if rep["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
