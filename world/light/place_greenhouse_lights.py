"""온실 조명 레이아웃 USD(greenhouse_lights_layout.usd) 자동 생성/배치 스크립트.

사용법:
1) 기본 파라미터로 생성 (GPU/Isaac Sim 없는 환경에서도 python3로 바로 실행 가능):
   python3 place_greenhouse_lights.py

2) 치수 직접 지정 생성:
   python3 place_greenhouse_lights.py --x-range 0.0 6.0 --y-positions -1.2 1.2 --z-height 2.5 --spacing 2.0

3) 최종 하우스 USD 크기에 맞춰 자동 측정 후 배치 (GPU PC에서 Isaac Sim python.sh로 실행):
   ~/isaacsim/python.sh place_greenhouse_lights.py --house-usd /path/to/house.usd
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Iterable, List, Tuple


DEFAULT_OUT = Path(__file__).resolve().parent / "greenhouse_lights_layout.usd"
DEFAULT_FIXTURE_REL = "./greenhouse_led_light.usd"


def _compute_positions(
    x_min: float,
    x_max: float,
    y_positions: Iterable[float],
    z_height: float,
    spacing: float,
) -> List[Tuple[float, float, float]]:
    """지정된 X 구간과 Y 열, Z 높이에 맞춰 등기구 배치 좌표 목록을 계산한다."""
    if spacing <= 0.0:
        raise ValueError("spacing must be > 0")
    xs: List[float] = []
    cur = x_min + spacing * 0.5
    while cur <= x_max - spacing * 0.25:
        xs.append(round(cur, 3))
        cur += spacing
    if not xs:
        xs.append(round((x_min + x_max) * 0.5, 3))

    coords: List[Tuple[float, float, float]] = []
    for y in y_positions:
        for x in xs:
            coords.append((x, round(float(y), 3), round(float(z_height), 3)))
    return coords


def _measure_house_bounds(house_usd: str) -> Tuple[float, float, List[float], float]:
    """Isaac Sim headless로 하우스 USD의 X 범위, 베드/통로 Y 좌표, 천장 높이를 추정한다."""
    from isaacsim import SimulationApp  # type: ignore

    app = SimulationApp({"headless": True})
    try:
        from pxr import Usd, UsdGeom  # type: ignore

        stage = Usd.Stage.Open(house_usd)
        if stage is None:
            raise RuntimeError(f"Failed to open house USD: {house_usd}")

        bbox_cache = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(),
            includedPurposes=[UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        )
        world_prim = stage.GetPrimAtPath("/World") or stage.GetDefaultPrim()
        if not world_prim:
            raise RuntimeError("No /World or defaultPrim found in house USD")

        bound = bbox_cache.ComputeWorldBound(world_prim)
        rng = bound.ComputeAlignedRange()
        lo, hi = rng.GetMin(), rng.GetMax()

        x_min, x_max = float(lo[0]), float(hi[0])
        y_span = float(hi[1] - lo[1])
        # 천장 아치 상단보다 약간 아래(약 82% 높이)에 매달도록 설정
        z_height = max(2.2, float(hi[2]) * 0.82)

        # Row_XX prim이 있으면 실제 베드 Y 중심을 사용, 없으면 좌우 2열 기본값
        row_ys: List[float] = []
        farm_prim = stage.GetPrimAtPath("/World/Farm")
        if farm_prim:
            for child in farm_prim.GetChildren():
                c_rng = bbox_cache.ComputeWorldBound(child).ComputeAlignedRange()
                if not c_rng.IsEmpty():
                    mid_y = float((c_rng.GetMin()[1] + c_rng.GetMax()[1]) * 0.5)
                    row_ys.append(round(mid_y, 3))
        if not row_ys:
            offset = min(1.2, max(0.6, y_span * 0.25))
            row_ys = [-offset, offset]

        return x_min, x_max, row_ys, round(z_height, 3)
    finally:
        app.close()


def build_layout_usda(
    coords: List[Tuple[float, float, float]],
    fixture_rel: str = DEFAULT_FIXTURE_REL,
    dome_intensity: float = 250.0,
    sun_intensity: float = 900.0,
    fixture_intensity: float = 120.0,
    include_env_lights: bool = True,
) -> str:
    """통합 씬에서 바로 불러올 수 있는 #usda 1.0 레이아웃 문자열을 생성한다."""
    lines = [
        "#usda 1.0",
        "(",
        '    defaultPrim = "Lights"',
        "    metersPerUnit = 1",
        '    upAxis = "Z"',
        ")",
        "",
        'def Xform "Lights"',
        "{",
    ]

    if include_env_lights:
        lines.extend(
            [
                '    def DomeLight "Dome"',
                "    {",
                f"        float inputs:intensity = {dome_intensity}",
                "    }",
                "",
                '    def DistantLight "Sun"',
                "    {",
                "        float inputs:angle = 1",
                f"        float inputs:intensity = {sun_intensity}",
                "        float3 xformOp:rotateXYZ = (35, 15, 0)",
                '        uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]',
                "    }",
                "",
            ]
        )

    lines.append('    def Xform "Fixtures"')
    lines.append("    {")
    for idx, (x, y, z) in enumerate(coords):
        name = f"LED_{idx:02d}"
        lines.extend(
            [
                f'        def Xform "{name}" (',
                f"            prepend references = @{fixture_rel}@",
                "        )",
                "        {",
                f"            double3 xformOp:translate = ({x}, {y}, {z})",
                '            uniform token[] xformOpOrder = ["xformOp:translate"]',
                "",
                '            over "Emitter"',
                "            {",
                f"                float inputs:intensity = {fixture_intensity}",
                "            }",
                "        }",
                "",
            ]
        )
    lines.append("    }")
    lines.append("}")
    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="온실 조명 레이아웃 USD 생성기")
    parser.add_argument("--house-usd", type=str, default=None, help="자동 측정할 하우스 USD 경로")
    parser.add_argument("--x-range", type=float, nargs=2, default=[0.0, 5.0], help="X 배치 구간 (m)")
    parser.add_argument("--y-positions", type=float, nargs="+", default=[-0.9, 0.9], help="Y 열 좌표 목록 (m)")
    parser.add_argument("--z-height", type=float, default=2.4, help="등기구 설치 높이 Z (m)")
    parser.add_argument("--spacing", type=float, default=2.0, help="X축 등기구 간격 (m)")
    parser.add_argument("--dome-intensity", type=float, default=250.0, help="DomeLight 밝기")
    parser.add_argument("--sun-intensity", type=float, default=900.0, help="Sun DistantLight 밝기")
    parser.add_argument("--fixture-intensity", type=float, default=120.0, help="개별 LED 등기구 밝기")
    parser.add_argument("--no-env-lights", action="store_true", help="Dome/Sun 제외하고 LED 등기구만 배치")
    parser.add_argument("--out", type=str, default=str(DEFAULT_OUT), help="출력 USD 경로")
    args = parser.parse_args()

    if args.house_usd:
        x_min, x_max, y_positions, z_height = _measure_house_bounds(args.house_usd)
        print(f"[Auto] x=({x_min:.2f}, {x_max:.2f}), y={y_positions}, z={z_height:.2f}")
    else:
        x_min, x_max = args.x_range
        y_positions = args.y_positions
        z_height = args.z_height

    coords = _compute_positions(x_min, x_max, y_positions, z_height, args.spacing)
    usda_text = build_layout_usda(
        coords=coords,
        dome_intensity=args.dome_intensity,
        sun_intensity=args.sun_intensity,
        fixture_intensity=args.fixture_intensity,
        include_env_lights=not args.no_env_lights,
    )

    out_path = Path(args.out).resolve()
    out_path.write_text(usda_text, encoding="utf-8")
    print(f"Generated {out_path} with {len(coords)} LED fixtures.")


if __name__ == "__main__":
    main()
