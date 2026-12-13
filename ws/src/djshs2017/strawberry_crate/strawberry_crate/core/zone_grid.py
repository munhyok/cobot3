"""상자 종류별 고정 구역 격자 (설계 문서 9.2, 9.3).

    generate_zone_grid : 상자 치수·그리퍼 크기·파라미터 → ZoneGrid (상자 종류별 1회)
    fill_order         : 동률일 때 채우는 순서 (카메라에서 먼 줄 → 팔에서 먼 칸, 로봇별)
    save_zone_grid / load_zone_grid : YAML 저장·불러오기 (불러올 때 다시 계산해 해시·구역 대조)

규칙
    - 격자는 상자 중심 기준, 간격 pitch (확정 0.09 m).
    - 구역은 '중심점'이 충돌 띠 밖일 때만 만든다.
      충돌 띠 폭 = 놓을 때 벌린 그리퍼 반폭 + 안전 여유 + 위치 오차 (455 × 280 상자에서 40 / 45 mm).
    - 그리퍼 개방 방향(X/Y) 2가지 × 중심 배치(홀수형/짝수형) 2가지 중 구역 수가 가장 많은 조합을 쓴다.
      동률이면 바깥 여유가 큰 쪽, 그래도 같으면 홀수형, 개방 방향 X.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import yaml

from .error_codes import CRATE_TOO_SMALL
from .types import CrateGeometry, GripperFootprint, Rect, Zone, ZoneGrid, ZoneGridParams

ALGORITHM_VERSION = 1
SCHEMA_VERSION = 1
FRAME_ID = "crate_seat"

ZONE_GRID_MISMATCH = "ZONE_GRID_MISMATCH"  # 저장된 YAML이 입력값으로 다시 계산한 결과와 다름 (내부 코드)

_EPS = 1e-9
_ROUND = 9  # 좌표 반올림 자릿수 (0.18000000000000002 → 0.18)


class ZoneGridError(ValueError):
    def __init__(self, code: str, message: str) -> None:
        super().__init__(f"{code}: {message}")
        self.code = code


@dataclass(frozen=True)
class _Candidate:
    open_axis: str
    layout: str
    xs: tuple[float, ...]
    ys: tuple[float, ...]
    margin: tuple[float, float]
    slack: tuple[float, float]

    @property
    def n_zones(self) -> int:
        return len(self.xs) * len(self.ys)

    def rank(self) -> tuple:
        return (self.n_zones, round(min(self.slack), _ROUND), self.layout == "odd", self.open_axis == "x")


def _axis_centers(half_len: float, margin: float, pitch: float, layout: str) -> tuple[float, ...]:
    """한 축의 구역 중심 후보 중 조건을 만족하는 것.

    조건: |c| ≤ half_len − margin (중심점이 충돌 띠 밖), |c| + pitch/2 ≤ half_len (칸이 상자 안쪽에 들어감)
    """
    limit = half_len - margin
    if limit < -_EPS:
        return ()
    offset = 0.0 if layout == "odd" else 0.5
    k_max = int(math.floor(half_len / pitch)) + 1
    centers = set()
    for k in range(-k_max, k_max + 1):
        c = round((k + offset) * pitch, _ROUND)
        if abs(c) <= limit + _EPS and abs(c) + pitch / 2 <= half_len + _EPS:
            centers.add(c + 0.0)  # -0.0 → 0.0
    return tuple(sorted(centers))


def _candidate(crate: CrateGeometry, gripper: GripperFootprint, params: ZoneGridParams,
               open_axis: str, layout: str) -> _Candidate | None:
    hx, hy = gripper.half_extents(open_axis)
    extra = params.safety_margin + params.positioning_error
    mx, my = hx + extra, hy + extra
    xs = _axis_centers(crate.inner_x / 2, mx, params.pitch, layout)
    ys = _axis_centers(crate.inner_y / 2, my, params.pitch, layout)
    if not xs or not ys:
        return None
    sx = crate.inner_x / 2 - mx - max(abs(x) for x in xs)
    sy = crate.inner_y / 2 - my - max(abs(y) for y in ys)
    return _Candidate(open_axis, layout, xs, ys, (mx, my), (sx, sy))


def compute_grid_hash(crate: CrateGeometry, gripper: GripperFootprint, params: ZoneGridParams) -> str:
    """입력값 해시. 카메라 노드와 선택 노드가 같은 격자를 쓰는지 T0 때 대조한다 (설계 9.3)."""
    def rounded(d: dict) -> dict:
        return {k: round(float(v), 6) for k, v in d.items()}

    payload = {
        "algorithm_version": ALGORITHM_VERSION,
        "crate": rounded(asdict(crate)),
        "gripper": rounded(asdict(gripper)),
        "params": rounded(asdict(params)),
    }
    text = json.dumps(payload, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(text.encode("utf-8")).hexdigest()[:16]


def generate_zone_grid(crate: CrateGeometry, gripper: GripperFootprint,
                       params: ZoneGridParams | None = None) -> ZoneGrid:
    """고정 격자 생성. 구역이 하나도 없으면 ZoneGridError(CRATE_TOO_SMALL)."""
    params = params or ZoneGridParams()
    candidates = [
        c for c in (
            _candidate(crate, gripper, params, axis, layout)
            for axis in ("x", "y") for layout in ("odd", "even")
        ) if c is not None
    ]
    if not candidates:
        raise ZoneGridError(
            CRATE_TOO_SMALL,
            f"안쪽 {crate.inner_x:.3f} × {crate.inner_y:.3f} m에 구역 중심을 놓을 자리가 없음",
        )
    best = max(candidates, key=_Candidate.rank)

    hx, hy = gripper.half_extents(best.open_axis)
    cx_half, cy_half = hx + params.safety_margin, hy + params.safety_margin
    half_p = params.pitch / 2
    wall_x = crate.inner_x / 2 - params.wall_exclusion
    wall_y = crate.inner_y / 2 - params.wall_exclusion

    zones = []
    for row, y in enumerate(best.ys):
        for col, x in enumerate(best.xs):
            cell = Rect(
                round(max(x - half_p, -wall_x), _ROUND), round(min(x + half_p, wall_x), _ROUND),
                round(max(y - half_p, -wall_y), _ROUND), round(min(y + half_p, wall_y), _ROUND),
            )
            collision = Rect(
                round(x - cx_half, _ROUND), round(x + cx_half, _ROUND),
                round(y - cy_half, _ROUND), round(y + cy_half, _ROUND),
            )
            zones.append(Zone(len(zones), row, col, (x, y), cell, collision))

    return ZoneGrid(
        crate=crate,
        gripper=gripper,
        params=params,
        open_axis=best.open_axis,
        layout=best.layout,
        margin=best.margin,
        slack=best.slack,
        zones=tuple(zones),
        grid_hash=compute_grid_hash(crate, gripper, params),
    )


def fill_order(grid: ZoneGrid, camera_side: int, arm_side: int, far_column_first: bool = False) -> list[int]:
    """동률일 때 채우는 구역 id 순서 (설계 9.3).

    camera_side: 촬영할 때 카메라가 있는 Y 방향 (+1 = +Y, −1 = −Y)
    arm_side: 팔이 들어오는 X 방향 (로봇 A = −1, 로봇 B = +1)
    순서 (기본): ① 카메라에서 먼 줄부터 ② 같은 줄에서는 팔에서 먼 칸부터
    far_column_first = True (상자를 세로로 실어 팔이 X 끝에 있을 때): ① 팔에서 먼 열부터 ② 같은 열에서는 카메라에서 먼 칸부터
        → 크게 기울여야 하는 먼 열을 먼저 놓는다.
    """
    for name, side in (("camera_side", camera_side), ("arm_side", arm_side)):
        if side not in (1, -1):
            raise ValueError(f"{name}는 +1 또는 -1: {side}")
    if far_column_first:
        key = lambda z: (arm_side * z.center[0], camera_side * z.center[1])  # noqa: E731
    else:
        key = lambda z: (camera_side * z.center[1], arm_side * z.center[0])  # noqa: E731
    ordered = sorted(grid.zones, key=key)
    return [z.id for z in ordered]


# ---------------------------------------------------------------------------
# 설정 읽기 / YAML 저장·불러오기
# ---------------------------------------------------------------------------
def inputs_from_config(crate_cfg: dict[str, Any], gripper_cfg: dict[str, Any],
                       params_cfg: dict[str, Any] | None = None
                       ) -> tuple[CrateGeometry, GripperFootprint, ZoneGridParams]:
    """config/crate_type.yaml, gripper_rg2.yaml, zone_grid.yaml 내용 → 입력 객체."""
    crate = CrateGeometry(float(crate_cfg["inner_x_m"]), float(crate_cfg["inner_y_m"]), float(crate_cfg["depth_m"]))
    gripper = GripperFootprint(float(gripper_cfg["half_open_m"]), float(gripper_cfg["half_across_m"]))
    params_cfg = params_cfg or {}
    defaults = ZoneGridParams()
    params = ZoneGridParams(
        pitch=float(params_cfg.get("pitch_m", defaults.pitch)),
        safety_margin=float(params_cfg.get("safety_margin_m", defaults.safety_margin)),
        positioning_error=float(params_cfg.get("positioning_error_m", defaults.positioning_error)),
        wall_exclusion=float(params_cfg.get("wall_exclusion_m", defaults.wall_exclusion)),
    )
    return crate, gripper, params


def zone_grid_to_dict(grid: ZoneGrid, crate_type: str = "") -> dict[str, Any]:
    return {
        "schema_version": SCHEMA_VERSION,
        "algorithm_version": ALGORITHM_VERSION,
        "crate_type": crate_type,
        "frame_id": FRAME_ID,
        "grid_hash": grid.grid_hash,
        "inputs": {
            "crate": {"inner_x_m": grid.crate.inner_x, "inner_y_m": grid.crate.inner_y, "depth_m": grid.crate.depth},
            "gripper": {"half_open_m": grid.gripper.half_open, "half_across_m": grid.gripper.half_across},
            "params": {
                "pitch_m": grid.params.pitch,
                "safety_margin_m": grid.params.safety_margin,
                "positioning_error_m": grid.params.positioning_error,
                "wall_exclusion_m": grid.params.wall_exclusion,
            },
        },
        "result": {
            "open_axis": grid.open_axis,
            "layout": grid.layout,
            "n_rows": grid.n_rows,
            "n_cols": grid.n_cols,
            "margin_m": {"x": round(grid.margin[0], 6), "y": round(grid.margin[1], 6)},
            "slack_m": {"x": round(grid.slack[0], 6), "y": round(grid.slack[1], 6)},
            "zones": [
                {
                    "id": z.id,
                    "row": z.row,
                    "col": z.col,
                    "center": [z.center[0], z.center[1]],
                    "cell": z.cell.as_list(),
                    "collision": z.collision.as_list(),
                }
                for z in grid.zones
            ],
        },
    }


def save_zone_grid(grid: ZoneGrid, path: str | Path, crate_type: str = "") -> None:
    header = (
        "# 자동 생성 파일 — 직접 고치지 말고 scripts/generate_zone_grid.py로 다시 만든다.\n"
        "# 좌표: crate_seat (m). 구역 id는 행(-Y→+Y), 열(-X→+X) 순서.\n"
    )
    text = yaml.safe_dump(zone_grid_to_dict(grid, crate_type), sort_keys=False, allow_unicode=True)
    Path(path).write_text(header + text, encoding="utf-8")


def load_zone_grid(path: str | Path) -> ZoneGrid:
    """YAML을 읽고, 입력값으로 격자를 다시 계산해 저장된 해시·구역과 같은지 확인한다."""
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if data.get("schema_version") != SCHEMA_VERSION:
        raise ZoneGridError(ZONE_GRID_MISMATCH, f"schema_version {data.get('schema_version')} ≠ {SCHEMA_VERSION}")
    inputs = data["inputs"]
    grid = generate_zone_grid(*inputs_from_config(inputs["crate"], inputs["gripper"], inputs["params"]))

    if data.get("grid_hash") != grid.grid_hash:
        raise ZoneGridError(ZONE_GRID_MISMATCH, f"grid_hash {data.get('grid_hash')} ≠ {grid.grid_hash}")
    stored = data["result"]["zones"]
    if len(stored) != len(grid.zones):
        raise ZoneGridError(ZONE_GRID_MISMATCH, f"구역 수 {len(stored)} ≠ {len(grid.zones)}")
    for s, z in zip(stored, grid.zones):
        same = (
            s["id"] == z.id
            and all(abs(a - b) <= 1e-6 for a, b in zip(s["center"], z.center))
            and all(abs(a - b) <= 1e-6 for a, b in zip(s["cell"], z.cell.as_list()))
            and all(abs(a - b) <= 1e-6 for a, b in zip(s["collision"], z.collision.as_list()))
        )
        if not same:
            raise ZoneGridError(ZONE_GRID_MISMATCH, f"구역 {s['id']} 값이 다시 계산한 값과 다름")
    return grid
