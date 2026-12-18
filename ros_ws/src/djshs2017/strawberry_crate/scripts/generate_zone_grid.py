#!/usr/bin/env python3
"""상자 실측 치수 → 구역 YAML (+ 확인용 그림) 생성 (설계 9.2, 9.3).

예:
    python3 scripts/generate_zone_grid.py                       # config/ 기본값으로 config/zones_<crate_type>.yaml
    python3 scripts/generate_zone_grid.py --png zones.png --camera-side 1 --arm-side -1
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from strawberry_crate.core.zone_grid import (  # noqa: E402
    ZoneGridError,
    fill_order,
    generate_zone_grid,
    inputs_from_config,
    save_zone_grid,
)


def _read_yaml(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


def _draw(grid, order: list[int] | None, path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    lx, ly = grid.crate.inner_x, grid.crate.inner_y
    mx, my = grid.margin
    fig, ax = plt.subplots(figsize=(8, 8 * ly / lx + 0.8))
    ax.add_patch(Rectangle((-lx / 2, -ly / 2), lx, ly, fill=True, fc="#F0997B", alpha=0.3, ec="k", lw=2))
    ax.add_patch(Rectangle((-lx / 2 + mx, -ly / 2 + my), lx - 2 * mx, ly - 2 * my, fc="white", ec="#D85A30", ls="--"))
    rank = {zid: i + 1 for i, zid in enumerate(order)} if order else {}
    for z in grid.zones:
        c = z.cell
        ax.add_patch(Rectangle((c.xmin, c.ymin), c.width, c.height, fc="#9FE1CB", alpha=0.5, ec="#0F6E56"))
        label = f"id {z.id}" + (f"\n#{rank[z.id]}" if rank else "")
        ax.text(*z.center, label, ha="center", va="center", fontsize=8)
    first = grid.zones[order[0]] if order else grid.zones[0]
    k = first.collision
    ax.add_patch(Rectangle((k.xmin, k.ymin), k.width, k.height, fill=False, ec="#7F77DD", ls="--", lw=1.5))
    ax.set_xlim(-lx / 2 - 0.02, lx / 2 + 0.02)
    ax.set_ylim(-ly / 2 - 0.02, ly / 2 + 0.02)
    ax.set_aspect("equal")
    ax.set_xlabel("crate_seat X (m)")
    ax.set_ylabel("crate_seat Y (m)")
    ax.set_title(
        f"{len(grid.zones)} zones, pitch {grid.params.pitch * 100:.0f} cm, open axis {grid.open_axis}, "
        f"slack x {grid.slack[0] * 1000:.1f} / y {grid.slack[1] * 1000:.1f} mm"
    )
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    cfg = PKG_ROOT / "config"
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--crate", type=Path, default=cfg / "crate_type.yaml")
    ap.add_argument("--gripper", type=Path, default=cfg / "gripper_rg2.yaml")
    ap.add_argument("--params", type=Path, default=cfg / "zone_grid.yaml")
    ap.add_argument("--out", type=Path, help="기본: config/zones_<crate_type>.yaml")
    ap.add_argument("--png", type=Path, help="확인용 그림 경로 (선택)")
    ap.add_argument("--camera-side", type=int, choices=(1, -1), help="그림에 채우는 순서 표시: 카메라 Y 방향")
    ap.add_argument("--arm-side", type=int, choices=(1, -1), help="그림에 채우는 순서 표시: 팔 X 방향 (A=-1, B=+1)")
    args = ap.parse_args(argv)

    crate_cfg = _read_yaml(args.crate)
    try:
        grid = generate_zone_grid(*inputs_from_config(crate_cfg, _read_yaml(args.gripper), _read_yaml(args.params)))
    except ZoneGridError as e:
        print(f"[실패] {e}", file=sys.stderr)
        return 1

    crate_type = str(crate_cfg.get("crate_type", "crate"))
    out = args.out or cfg / f"zones_{crate_type}.yaml"
    save_zone_grid(grid, out, crate_type)

    print(f"상자 안쪽 {grid.crate.inner_x * 1000:.1f} × {grid.crate.inner_y * 1000:.1f} mm, 격자 {grid.params.pitch * 100:.0f} cm")
    print(f"구역 {len(grid.zones)}개 ({grid.n_cols} 열 × {grid.n_rows} 행), 개방 방향 {grid.open_axis}, 배치 {grid.layout}")
    print(f"벽에서 중심까지 최소 {grid.margin[0] * 1000:.1f} / {grid.margin[1] * 1000:.1f} mm, "
          f"남는 여유 X {grid.slack[0] * 1000:.1f} mm, Y {grid.slack[1] * 1000:.1f} mm")
    print(f"grid_hash {grid.grid_hash} → {out}")

    if args.png:
        order = None
        if args.camera_side is not None and args.arm_side is not None:
            order = fill_order(grid, args.camera_side, args.arm_side)
        _draw(grid, order, args.png)
        print(f"그림 → {args.png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
