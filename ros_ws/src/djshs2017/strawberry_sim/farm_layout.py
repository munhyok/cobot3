"""한국형 딸기 고설재배 단동 비닐하우스 1동의 포기·딸기 배치.

기본값 = 농촌진흥청 딸기 고설재배용 단동 비닐하우스 (6벤치형)
    하우스      : 폭 7.6 m, 측고 1.7 m, 동고 3.7 m, 길이 70 m (약 530 m², 160평)
    고설 베드   : 6줄, 이랑 폭 1.3 m (베드 폭 30 cm + 통로 100 cm), 높이 1.0 m, 길이 65 m
    정식        : 베드마다 2줄, 주간 20 cm, 두 줄은 반 칸씩 엇갈림 → 1동 약 3,900포기 (10a 당 약 7,300포기)
    좌표        : X = 하우스 길이 방향 (베드 시작 x=0, 출입구 쪽 작업 공간은 x<0),
                  Y = 폭 방향 (하우스 중심 y=0), Z = 위

    포기 하나 : growth_model 이 '정식 후 day 일째' 생육 상태를 계산하고
                plant_model 이 그 상태대로 잎·화방·꽃·과실 형상을 만든다

재현성: 포기마다 독립 난수열 키 [seed, row, line, i] 를 쓴다.
         → 같은 seed 는 항상 같은 하우스. day 만 바꾸면 같은 포기가 자라는 모습(타임랩스)이 된다.
         → populate_x 로 일부 구간만 만들어도 그 구간의 포기 모양은 전체를 만들 때와 같다
           (과실끼리 겹쳐서 하나를 빼는 경우만 이웃에 따라 달라질 수 있음).
pxr 없이 동작한다.

포기 에셋: build_scene.py 는 태호님이 만든 모종 변형 USD (world/variants/v2) 를 자리마다 참조로 심는다.
    plant_slots() 가 자리(위치·방향)와 그 자리에 심을 변형 파일을 정한다.
    generate_bed() / generate_farm() (growth_model·plant_model 로 포기를 직접 만드는 방식) 은
    모종 에셋이 나오기 전의 임시 구현으로, build_scene.py 는 더 이상 쓰지 않는다.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from math import isfinite
from pathlib import Path

import numpy as np

from growth_model import GrowthConfig
from plant_model import BerrySpec, Plant, _Occupancy, grow_plant  # noqa: F401  (BerrySpec 재노출)


@dataclass
class FarmConfig:
    # --- 하우스 (농촌진흥청 고설재배용 단동 비닐하우스) ---
    n_rows: int = 6  # 고설 베드(벤치) 줄 수
    row_pitch: float = 1.3  # 이랑 폭 = 베드 폭 + 통로 폭 [m]
    row_length: float = 30.0  # 베드 길이 [m]
    front_margin: float = 3.0  # 출입구 쪽 베드 앞 작업 공간 [m] (수거 구역 자리, 아직 비워 둠)
    back_margin: float = 2.0  # 안쪽 끝 공간 [m]
    side_margin: float = 0.4  # 가장자리 베드 바깥면 ~ 측벽 [m]
    sidewall_height: float = 1.7  # 측고 [m]
    ridge_height: float = 3.7  # 동고 [m]
    arch_spacing: float = 0.7  # 서까래(아치 파이프) 간격 [m] [가정]
    cover: bool = False  # 비닐 피복 mesh (반투명, 렌더 비용 때문에 기본 꺼 둠)
    # --- 고설 베드 ---
    gutter_height: float = 1.0  # 베드 윗면 높이 [m]
    gutter_width: float = 0.30  # 베드 폭 [m]
    gutter_depth: float = 0.20
    post_spacing: float = 1.5
    # --- 정식 ---
    plant_spacing: float = 0.20  # 주간 (같은 줄 안 포기 간격) [m]
    line_offset: float = 0.08  # 베드 중심 ~ 식재 줄 [m]
    stagger: bool = True  # 두 줄을 반 칸 엇갈려 심기
    plant_z_offset: float = 0.008  # 베드 윗면 ~ 모종 USD 원점 [m] (world/1m_test_v2.usd 와 같은 값)
    populate_x: tuple | None = None  # 포기를 심을 X 구간 (None = 베드 전체). 개발·디버그용 부분 생성
    detail: str = "low"  # 잎 mesh 해상도: low (하우스 전체용) / high (근접 촬영용)
    # --- 생육 (growth_model) ---
    day: float = 75.0  # 정식 후 일수: 1화방 수확기 + 2화방 개화기
    # 과실 상태
    #   mature : 다 자란 과실로 통일 (기본). 열매가 맺힌 화방만 남기고, 그 화방의 꽃 자리는 전부 과실.
    #            대부분은 다 익은 과실, unripe_fraction 만큼은 비교용으로 살짝 덜 자란(작고 덜 착색된) 과실
    #   growth : 생육 모델 그대로 (봉오리·꽃·녹색과·수확된 자리가 섞임)
    fruit_mode: str = "mature"
    unripe_fraction: float = 0.3  # 살짝 덜 자란 과실 비율
    ripe_ripeness: tuple = (0.88, 0.94)  # 다 자란 과실: 착색 거의 100 % (0.95 넘으면 과숙)
    unripe_ripeness: tuple = (0.45, 0.78)  # 덜 자란 과실: 착색 시작 ~ 약 75 %
    unripe_size: tuple = (0.85, 0.95)  # 덜 자란 과실의 크기 (다 자란 과실 대비 선형 크기)
    shape_source: str = "d4"  # D4 윤곽 형상 / procedural: 기존 무작위 형상
    fruit_density: float = 950.0  # kg/m³, 최종 중량과 실제 형상 부피로 크기를 맞춤
    growth: GrowthConfig = field(default_factory=GrowthConfig)  # 기온, 적산온도, 화방·꽃 규칙
    # --- 잎 형상 (잎 수·나이는 growth 가 정함) ---
    petiole_len: tuple = (0.10, 0.22)  # 잎자루 [m]
    leaflet_len: tuple = (0.060, 0.090)  # 가운데 소엽 길이 [m]
    # --- 화방 / 과실 형상 (개수·성숙도는 growth 가 정함) ---
    truss_drop: tuple = (0.04, 0.14)  # 가장자리를 넘은 뒤 늘어지는 깊이 [m]
    pedicel_len: tuple = (0.03, 0.08)  # 분기점 → 꽃받침 [m]
    cut_offset: float = 0.015  # 꽃받침 위 절단 위치 [m]
    seed: int = 0

    def __post_init__(self):
        if self.shape_source not in ("d4", "procedural"):
            raise ValueError("shape_source must be d4 or procedural")
        if not isfinite(self.fruit_density) or self.fruit_density <= 0:
            raise ValueError("fruit_density must be finite and positive")

    @property
    def house_width(self) -> float:
        return (self.n_rows - 1) * self.row_pitch + self.gutter_width + 2 * self.side_margin

    @property
    def house_x_range(self) -> tuple[float, float]:
        return (-self.front_margin, self.row_length + self.back_margin)

    @property
    def aisle_width(self) -> float:
        return self.row_pitch - self.gutter_width

    def house_info(self) -> dict:
        x0, x1 = self.house_x_range
        return {
            "width": self.house_width, "length": x1 - x0, "x_range": [x0, x1],
            "area_m2": self.house_width * (x1 - x0), "sidewall_height": self.sidewall_height,
            "ridge_height": self.ridge_height, "n_beds": self.n_rows, "bed_length": self.row_length,
            "aisle_width": self.aisle_width,
        }


def row_center_y(cfg: FarmConfig, row: int) -> float:
    return (row - (cfg.n_rows - 1) / 2.0) * cfg.row_pitch


def aisle_waypoints(cfg: FarmConfig, margin: float = 0.6) -> list[dict]:
    """베드 사이(및 측벽 쪽) 통로 중심선의 시작/끝 웨이포인트. 로봇 주행 경로용.

    측벽 쪽 통로는 폭이 side_margin(40 cm) 뿐이라 robot_ok=False (사람만 지나가는 폭).
    """
    half = cfg.house_width / 2
    edges = [-half] + [row_center_y(cfg, r) + s * cfg.gutter_width / 2 for r in range(cfg.n_rows) for s in (-1, 1)] + [half]
    out = []
    for i in range(cfg.n_rows + 1):
        y_lo, y_hi = edges[2 * i], edges[2 * i + 1]
        y = (y_lo + y_hi) / 2
        width = y_hi - y_lo
        out.append(
            {
                "aisle": i,
                "start": [-margin, float(y), 0.0],
                "end": [cfg.row_length + margin, float(y), 0.0],
                "width": float(width),
                "robot_ok": bool(width >= 0.8),  # 농진청: 작업 통로 최소 80 cm
                # 이 통로에서 수확 가능한 (row, side) 조합
                "serves": [
                    [r, s]
                    for r in range(cfg.n_rows)
                    for s in (-1, 1)
                    if abs(row_center_y(cfg, r) + s * cfg.gutter_width / 2 - y) < width / 2 + 1e-6
                ],
            }
        )
    return out


def bed_plant_slots(cfg: FarmConfig, row: int) -> list[tuple[int, int, float, float]]:
    """베드 한 줄의 정식 위치 [(line, i, x, y)]. populate_x 밖은 뺀다 (i 는 그대로 → 같은 포기 키)."""
    y0 = row_center_y(cfg, row)
    n = int(round(cfg.row_length / cfg.plant_spacing))
    out = []
    for i in range(n):
        for line in (-1, 1):
            x = (i + 0.25) * cfg.plant_spacing + (0.5 * cfg.plant_spacing if (cfg.stagger and line > 0) else 0.0)
            if cfg.populate_x is not None and not (cfg.populate_x[0] <= x < cfg.populate_x[1]):
                continue
            out.append((line, i, x, y0 + line * cfg.line_offset))
    return out


def generate_bed(cfg: FarmConfig, row: int, first_plant_id: int = 0, first_berry_id: int = 0) -> list[Plant]:
    """베드 한 줄의 포기. 과실 겹침 검사는 베드마다 따로 (베드 사이 1 m 통로라 서로 닿지 않음)."""
    y0 = row_center_y(cfg, row)
    occ = _Occupancy([(y0, cfg.gutter_width / 2, cfg.gutter_height, cfg.gutter_depth)])
    plants: list[Plant] = []
    n_berry = first_berry_id
    for line, i, x, y in bed_plant_slots(cfg, row):
        key = [cfg.seed, row, 0 if line < 0 else 1, i]
        plant = grow_plant(key, cfg, first_plant_id + len(plants), row, line, (x, y), y0, occ, n_berry)
        n_berry += len(plant.berries)
        plants.append(plant)
    return plants


def iter_beds(cfg: FarmConfig):
    """베드를 하나씩 만들어 돌려준다 (하우스 전체를 한 번에 메모리에 올리지 않기 위해)."""
    pid = bid = 0
    for row in range(cfg.n_rows):
        plants = generate_bed(cfg, row, pid, bid)
        pid += len(plants)
        bid += sum(len(p.berries) for p in plants)
        yield row, plants


def generate_farm(cfg: FarmConfig) -> list[Plant]:
    return [p for _, plants in iter_beds(cfg) for p in plants]


def generate_berries(cfg: FarmConfig) -> list[BerrySpec]:
    return [b for p in generate_farm(cfg) for b in p.berries]


# ---------------------------------------------------------------------------
# 모종 변형 USD (world/variants/v2) 배치
# ---------------------------------------------------------------------------
@dataclass
class PlantSlot:
    """모종 1포기를 심을 자리. variant = 그 자리에 참조할 변형 파일 이름."""

    id: int
    row: int
    line: int  # -1 / +1 (베드 중심 기준 식재 줄)
    index: int  # 줄 안 순번 (populate_x 로 일부만 만들어도 바뀌지 않는다)
    position: tuple[float, float, float]  # 모종 USD 원점 [m]
    yaw_deg: float  # Z 회전. 모종 원본은 딸기가 -y 로 늘어지므로 +1 줄은 180° 돌려 통로 쪽을 보게 한다
    variant: str


def load_variants(variants_dir: str | Path) -> list[dict]:
    """variants.json 의 변형 목록 (파일 이름 순). 과실마다 berries.json 의 성숙도·크기를 붙인다.

    반환 항목: {"file", "n", "k", "fruits": [{"truss", "index", "berry", "order", "ripe", "ripeness",
               "shape_class", "length", "max_radius"}]}
    """
    variants_dir = Path(variants_dir)
    with (variants_dir / "variants.json").open(encoding="utf-8") as f:
        data = json.load(f)
    with (variants_dir / data["berries_dir"] / "berries.json").open(encoding="utf-8") as f:
        berry_info = {b["file"]: b for b in json.load(f)["berries"]}
    out = []
    for v in sorted(data["variants"], key=lambda v: v["file"]):
        if not (variants_dir / v["file"]).is_file():
            raise FileNotFoundError(f"variants.json 에 있는 모종 USD 가 없습니다: {variants_dir / v['file']}")
        fruits = []
        for truss in v["trusses"]:
            for j, fr in enumerate(truss["fruits"]):
                info = berry_info[fr["berry"]]
                fruits.append({"truss": truss["index"], "index": j, "berry": fr["berry"], "order": fr["order"],
                               "ripe": bool(fr["ripe"]), "ripeness": info["ripeness"], "shape_class": info["shape_class"],
                               "length": info["length"], "max_radius": info["max_radius"]})
        out.append({"file": v["file"], "n": v["n"], "k": v["k"], "fruits": fruits})
    if not out:
        raise ValueError(f"모종 변형이 없습니다: {variants_dir}")
    return out


def plant_slots(cfg: FarmConfig, row: int, variant_files: list[str], first_plant_id: int = 0) -> list[PlantSlot]:
    """베드 한 줄의 자리마다 변형 하나를 고른다.

    자리마다 독립 난수열 키 [seed, row, line, i] 를 쓰므로 같은 seed 는 항상 같은 하우스이고,
    populate_x 로 일부 구간만 만들어도 그 구간의 모종은 전체를 만들 때와 같다.
    """
    if not variant_files:
        raise ValueError("variant_files 가 비어 있습니다")
    z = cfg.gutter_height + cfg.plant_z_offset
    out = []
    for line, i, x, y in bed_plant_slots(cfg, row):
        rng = np.random.default_rng([cfg.seed, row, 0 if line < 0 else 1, i])
        variant = variant_files[int(rng.integers(len(variant_files)))]
        out.append(PlantSlot(first_plant_id + len(out), row, line, i, (x, y, z), 0.0 if line < 0 else 180.0, variant))
    return out
