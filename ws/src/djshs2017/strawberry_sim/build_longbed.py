"""4베드 5 m 하우스 + Y자 교환대 장면과 적재 로봇 도로 지도를 한 번에 만든다 (pxr 만 필요).

    # Isaac Sim python (pxr). usd-core 가 깔린 python3 로도 된다
    python build_longbed.py
    python build_longbed.py --no-station          # 하우스만

기준은 문혁님 통합 코드의 월드 베이스다 (longbed_layout.py 설명 참고). 설정값은 통합 zones yaml 에서 읽는다.

출력 (기본 경로)
    world/greenhouse/longbed_4bed.usd          하우스·베드(1 m × 5 이음)·모종·바닥 표시·길 표시점. 로봇·ROS 그래프는 넣지 않는다
    world/greenhouse/longbed_4bed_gt.json      설정, 모종 자리, 수확 구역·길, 적재 로봇 도로
    world/longbed_4bed_ystation.usd (+ _info.json)   위 하우스를 하위 레이어로 부르고 교환대 + 적재 로봇 + 상자를 얹은 것
    ws/src/djshs2017/strawberry_transport/config/roads_longbed_4bed.yaml   적재 로봇 도로 지도 (교환대 범위는 USD 에서 잰다)

바닥 표시 (/World/FloorOverlays, 충돌체 없음, 바닥 위 1 ~ 5 mm)
    노랑  = 수확 구역 (통합 zones yaml 의 구역 12개)
    검정  = 수확 로봇 길. 적재 로봇도 같은 길을 쓴다. 흰 점 = 수확 구역 정지점
    파랑  = 적재 로봇만 쓰는 길 (가운데 통로, 서쪽 끝·바깥 도로, 교환대로 가는 길). 파란 점 = 도로 교차점
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from dataclasses import asdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from pxr import Gf, Sdf, Usd, UsdGeom  # noqa: E402

import longbed_layout as LL  # noqa: E402
from build_scene import _box, _material, _materials, _xform, build_bed_structure, build_house  # noqa: E402
from farm_layout import FarmConfig  # noqa: E402

REPO = LL.REPO
OUT = REPO / "world" / "greenhouse" / "longbed_4bed.usd"
STATION_OUT = REPO / "world" / "longbed_4bed_ystation.usd"
ROADS_OUT = REPO / "ws" / "src" / "djshs2017" / "strawberry_transport" / "config" / "roads_longbed_4bed.yaml"
PAD = (-6.5, -3.8, -3.0, 3.8)  # 교환대 밑 바닥판 (하우스 밖 땅이 하우스 바닥보다 20 mm 낮아서 도킹 높이를 맞춘다)

LINE_W, LINE_Z = 0.06, 0.004  # 길 선 폭, 윗면 높이
COLORS = {"zone": (0.98, 0.85, 0.20), "harvest": (0.03, 0.03, 0.03), "loader": (0.10, 0.35, 0.90), "white": (0.97, 0.97, 0.97)}


def hang_angle_deg(usd_path: Path) -> float:
    """변형 USD 안에서 딸기(Fruit_*)가 늘어진 방향 (로컬 XY, deg). 통합 build_mir250_world.py 와 같은 계산."""
    st = Usd.Stage.Open(str(usd_path))
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    xs, ys = [], []
    for prim in st.Traverse():
        if prim.GetName().startswith("Fruit_"):
            c = bbox.ComputeWorldBound(prim).ComputeCentroid()
            xs.append(float(c[0]))
            ys.append(float(c[1]))
    if not xs:
        return 0.0
    mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
    return 0.0 if math.hypot(mx, my) < 1e-4 else math.degrees(math.atan2(my, mx))


def _flat(stage, path, x0, y0, x1, y1, z_top, thick, mat):
    """바닥에 붙인 얇은 판 (충돌체 없음)."""
    return _box(stage, path, ((x0 + x1) / 2, (y0 + y1) / 2, z_top - thick / 2), (abs(x1 - x0), abs(y1 - y0), thick), mat, collider=False)


def _line(stage, path, a, b, mat, w=LINE_W):
    """축에 나란한 길 선. 양 끝을 선 폭의 절반만큼 늘려 모퉁이가 비지 않게 한다."""
    (ax, ay), (bx, by) = a, b
    h = w / 2
    if abs(ay - by) < 1e-9:
        _flat(stage, path, min(ax, bx) - h, ay - h, max(ax, bx) + h, ay + h, LINE_Z, 0.002, mat)
    else:
        _flat(stage, path, ax - h, min(ay, by) - h, ax + h, max(ay, by) + h, LINE_Z, 0.002, mat)


def _disc(stage, path, xy, r, z_top, mat):
    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateRadiusAttr(r)
    c.CreateHeightAttr(0.002)
    c.CreateAxisAttr(UsdGeom.Tokens.z)
    c.AddTranslateOp().Set(Gf.Vec3d(xy[0], xy[1], z_top - 0.001))
    from pxr import UsdShade

    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(mat)


def build_house_scene(cfg: LL.LongbedConfig, out: Path) -> dict:
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        out.unlink()
    stage = Usd.Stage.CreateNew(str(out))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    from pxr import UsdPhysics

    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    mats = _materials(stage, "/World")
    mats["frame"] = _material(stage, "/World/Looks/Frame", (0.70, 0.71, 0.72), roughness=0.35, use_display_color=True)
    mats["cover"] = _material(stage, "/World/Looks/Cover", (0.92, 0.95, 0.97), roughness=0.1)
    # 하우스: build_scene 의 단동 하우스 (기본 폭 7.6 m = 6벤치형) 를 베드 5 m + 앞 3 m + 뒤 2.5 m 길이로.
    # build_house 는 폭(house_width)만 쓰므로 베드 1줄 + 옆 여유로 폭을 맞춘다 (house_generator 가 폭을 바꾼다)
    hx0, hx1 = cfg.house_x
    house = FarmConfig(n_rows=1, gutter_width=cfg.gutter_width, side_margin=(cfg.house_width - cfg.gutter_width) / 2,
                       row_length=cfg.bed_x[1], front_margin=-hx0, back_margin=hx1 - cfg.bed_x[1])
    assert abs(house.house_width - cfg.house_width) < 1e-9, (house.house_width, cfg.house_width)
    build_house(stage, house, mats)

    # 베드: 1 m 베드 조각을 이름·자리 그대로 (Row_XX, Row_XX_segK). 조각 구조는 build_scene 의 1 m 베드와 같다
    _xform(stage, "/World/Farm")
    seg = FarmConfig(n_rows=1, row_length=cfg.segment_len, gutter_width=cfg.gutter_width, gutter_height=cfg.gutter_height,
                     gutter_depth=cfg.gutter_depth)
    for name, row, x0 in LL.bed_segments(cfg):
        _xform(stage, f"/World/Farm/{name}", (x0, cfg.row_ys[row], 0.0))
        build_bed_structure(stage, seg, mats, f"/World/Farm/{name}", 0)

    # 모종: 통합 월드와 같은 자리·변형·방향 (화방이 통로 쪽으로 늘어진다)
    spots = LL.plant_spots(cfg)
    hang = {f: hang_angle_deg(LL.VARIANTS_DIR / f) for f in {s.variant for s in spots}}
    plants = []
    for s in spots:
        root = f"/World/Farm/Row_{s.group:02d}_V2"
        UsdGeom.Scope.Define(stage, root)
        UsdGeom.Scope.Define(stage, f"{root}/PlantsV2")
        p = f"{root}/PlantsV2/Plant_{s.index:04d}"
        UsdGeom.Xform.Define(stage, p)
        sb = UsdGeom.Xform.Define(stage, f"{p}/Strawberry").GetPrim()
        rel = os.path.relpath(LL.VARIANTS_DIR / s.variant, out.parent).replace(os.sep, "/")
        sb.GetReferences().AddReference(rel if rel.startswith(".") else "./" + rel)
        yaw = s.hang_deg - hang[s.variant]
        sb.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3, custom=False).Set(Gf.Vec3d(*s.xyz))
        sb.CreateAttribute("xformOp:rotateZ", Sdf.ValueTypeNames.Float, custom=False).Set(float(yaw))
        sb.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray, custom=False).Set(["xformOp:translate", "xformOp:rotateZ"])
        plants.append({"prim": p, "xyz": list(s.xyz), "yaw_deg": yaw, "variant": s.variant})

    # 바닥 표시와 길 표시점
    lm = {k: _material(stage, f"/World/FloorOverlays/Looks/{k.capitalize()}", c, roughness=0.8) for k, c in COLORS.items()}
    zones = LL.harvest_zones(cfg)
    for z in zones:
        x0, y0, x1, y1 = z["rect"]
        _flat(stage, f"/World/FloorOverlays/Zones/{z['id']}", x0 + 0.02, y0, x1 - 0.02, y1, 0.002, 0.002, lm["zone"])
    lines = LL.road_lines(cfg)
    for i, (a, b) in enumerate(lines["harvest"]):
        _line(stage, f"/World/FloorOverlays/HarvestPath/Seg_{i:02d}", a, b, lm["harvest"])
    for i, (a, b) in enumerate(lines["loader"]):
        _line(stage, f"/World/FloorOverlays/LoaderPath/Seg_{i:02d}", a, b, lm["loader"])
    for z in zones:
        _disc(stage, f"/World/FloorOverlays/HarvestStops/{z['id']}", (z["x"], z["y"]), 0.10, LINE_Z + 0.001, lm["harvest"])
        _disc(stage, f"/World/FloorOverlays/HarvestStops/{z['id']}_Dot", (z["x"], z["y"]), 0.045, LINE_Z + 0.002, lm["white"])
        _xform(stage, f"/World/Paths/Harvest/{z['id']}", (z["x"], z["y"], 0.0))
    for nid, xy in lines["nodes"].items():
        _disc(stage, f"/World/FloorOverlays/LoaderNodes/{nid.replace('.', '_')}", xy, 0.07, LINE_Z + 0.001, lm["loader"])
        _xform(stage, f"/World/Paths/Loader/{nid}", (xy[0], xy[1], 0.0))
    stage.GetRootLayer().Save()
    return {"usd": out.name, "config": asdict(cfg), "plants": plants, "harvest_zones": zones,
            "harvest_route": LL.harvest_route(cfg), "loader_only_lines": lines["loader"]}


def station_bounds(usd: Path) -> dict:
    """교환대 + 바닥판을 뺀 교환대 구조물의 바닥 범위 (도로 지도의 금지 구역)."""
    st = Usd.Stage.Open(str(usd))
    r = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]).ComputeWorldBound(st.GetPrimAtPath("/World/YStation")).ComputeAlignedRange()
    a, b = r.GetMin(), r.GetMax()
    return {"x": [round(a[0] - 0.005, 3), round(b[0] + 0.005, 3)], "y": [round(a[1] - 0.005, 3), round(b[1] + 0.005, 3)]}


def write_roads(cfg: LL.LongbedConfig, path: Path, station: dict | None, scene: Path | None = None) -> dict:
    import yaml

    data = LL.road_graph_config(cfg, station)
    if scene is None or Path(scene).resolve() == STATION_OUT.resolve():
        made = ("# 자동 생성: ws/src/djshs2017/strawberry_sim/build_longbed.py (손으로 고치지 말고 다시 만든다)\n"
                "# 장면: world/longbed_4bed_ystation.usd (기준 = 통합 월드 베이스 longbed_mir250_integration, zones_mir250_4bed.yaml)\n")
    else:
        made = ("# 자동 생성: ws/src/djshs2017/strawberry_sim/house_generator.py (손으로 고치지 말고 다시 만든다)\n"
                f"# 장면: world/{Path(scene).name}\n")
    head = (made +
            "# frame: map = Isaac world, SI 단위 (m). 좌표는 적재 로봇 base_link 가 지나는 자리다.\n"
            "# 수확 로봇 길(통로 y " + ", ".join(f"{y:+.2f}" for y, _ in cfg.harvest_aisles) + ")에 가운데 통로, 서쪽 끝·바깥 도로,\n"
            "# 교환대로 가는 길(C → N → S → D)을 더한 격자. 모퉁이는 직선 + 제자리 회전.\n")
    path.write_text(head + yaml.safe_dump(data, sort_keys=False, allow_unicode=True, default_flow_style=None), encoding="utf-8")
    return data


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--zones", default=str(LL.INTEGRATION_ZONES), help="통합 zones yaml (수확 통로·구역·모종 간격·도킹 자리)")
    ap.add_argument("--out", default=str(OUT))
    ap.add_argument("--station-out", default=str(STATION_OUT))
    ap.add_argument("--roads", default=str(ROADS_OUT))
    ap.add_argument("--no-station", action="store_true", help="교환대 장면과 도로 지도는 만들지 않는다")
    a = ap.parse_args(argv)
    cfg = LL.load_config(a.zones)
    build_world(cfg, Path(a.out), None if a.no_station else Path(a.station_out), None if a.no_station else Path(a.roads))


def build_world(cfg: LL.LongbedConfig, out: Path, station_out: Path | None, roads: Path | None, pad=PAD) -> dict:
    """하우스 USD (+ _gt.json) 와, station_out 을 주면 교환대 장면 (+ _info.json) · 도로 지도를 만든다.

    돌려주는 것: {"gt": 정답 dict, "station": USD 에서 잰 교환대 범위 또는 None}. house_generator.py 도 이걸 부른다.
    """
    out = Path(out).resolve()
    gt = build_house_scene(cfg, out)
    st = None
    print(f"[build_longbed] {out}: 베드 {len(cfg.row_ys)}줄 × {cfg.bed_x[1]:g} m, 모종 {len(gt['plants'])}포기, 수확 구역 {len(gt['harvest_zones'])}개")
    if station_out is not None:
        sys.path.insert(0, str(REPO / "world" / "y_station"))
        import mir_deck_conveyor  # noqa: PLC0415
        from y_station_usd import build_into_world  # noqa: PLC0415

        prebuilt = REPO / "world" / "y_station" / "assets" / "mir250.usd"
        if prebuilt.is_file():  # 통합 코드와 같이 미리 만든 MiR250 차체를 쓴다
            mir_deck_conveyor.ensure_mir_usd = lambda _d: prebuilt
        sout = Path(station_out).resolve()
        info = build_into_world(str(sout), str(out), None, (cfg.dock_xy[0], cfg.dock_xy[1], 0.0), cfg.dock_yaw_deg,
                                mir="urdf" if prebuilt.is_file() else "auto", pad=pad)
        sout.with_name(sout.stem + "_info.json").write_text(json.dumps(info, ensure_ascii=False, indent=2), encoding="utf-8")
        bd = info["robot"]["base_docked"]
        assert math.hypot(bd[0] - cfg.dock_base[0], bd[1] - cfg.dock_base[1]) < 1e-3, f"도킹 자리가 다르다: {bd} != {cfg.dock_base}"
        st = station_bounds(sout)
        if roads is not None:
            data = write_roads(cfg, Path(roads).resolve(), st, sout)
            gt["roads"] = data
            print(f"[build_longbed] {roads}: 통로 y {data['road_graph']['aisles']['y_m']}")
        print(f"[build_longbed] {sout}: 교환대 도킹 {cfg.dock_xy} yaw {cfg.dock_yaw_deg:g}°, 교환대 범위 {st}")
    gt_path = out.with_name(out.stem + "_gt.json")
    gt_path.write_text(json.dumps(gt, ensure_ascii=False, indent=1), encoding="utf-8")
    return {"gt": gt, "station": st}


if __name__ == "__main__":
    main()
