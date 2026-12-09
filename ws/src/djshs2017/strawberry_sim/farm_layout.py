"""고설(tabletop) 재배 온실의 포기·딸기 랜덤 배치.

    거터(재배 베드)  : 기둥 위 높이 gutter_height, X축 방향으로 n_rows 줄
    포기(plant)     : 거터 중심선을 따라 plant_spacing 간격 (+지터)
    포기 하나       : plant_model.grow_plant 가 잎·화방·과실을 키운다

재현성: 포기마다 독립 난수열 default_rng([seed, row, plant]) 을 쓴다.
         → 같은 seed 는 항상 같은 농장 (과실 겹침 검사는 앞 포기 결과에 영향을 받음).
pxr 없이 동작하며, 결과(Plant 리스트)를 build_scene.py 가 USD 로 만든다.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from plant_model import BerrySpec, Plant, _Occupancy, grow_plant  # noqa: F401  (BerrySpec 재노출)


@dataclass
class FarmConfig:
    # --- 온실 구조 ---
    n_rows: int = 2  # 거터 줄 수
    row_length: float = 6.0  # 거터 길이 [m]
    row_pitch: float = 1.5  # 거터 중심 간 거리 [m] (통로 포함)
    gutter_height: float = 1.0  # 거터 윗면 높이 [m]
    gutter_width: float = 0.30
    gutter_depth: float = 0.20
    post_spacing: float = 1.5
    plant_spacing: float = 0.25
    # --- 잎 ---
    leaves_per_plant: tuple = (10, 16)
    petiole_len: tuple = (0.10, 0.22)  # 잎자루 [m]
    leaflet_len: tuple = (0.060, 0.090)  # 가운데 소엽 길이 [m]
    # --- 화방 / 과실 ---
    trusses_per_plant: tuple = (1, 3)
    fruits_per_truss: tuple = (2, 6)
    truss_drop: tuple = (0.04, 0.14)  # 가장자리를 넘은 뒤 늘어지는 깊이 [m]
    pedicel_len: tuple = (0.03, 0.08)  # 분기점 → 꽃받침 [m]
    cut_offset: float = 0.015  # 꽃받침 위 절단 위치 [m]
    ripeness_beta: tuple = (2.5, 1.0)  # 1번과 성숙도 Beta 분포 (익은 쪽으로 치우침)
    seed: int = 0


def row_center_y(cfg: FarmConfig, row: int) -> float:
    return (row - (cfg.n_rows - 1) / 2.0) * cfg.row_pitch


def aisle_waypoints(cfg: FarmConfig, margin: float = 0.6) -> list[dict]:
    """거터 사이(및 바깥) 통로 중심선의 시작/끝 웨이포인트. 로봇 주행 경로용."""
    ys = [row_center_y(cfg, 0) - cfg.row_pitch / 2]
    ys += [row_center_y(cfg, r) + cfg.row_pitch / 2 for r in range(cfg.n_rows)]
    out = []
    for i, y in enumerate(ys):
        out.append(
            {
                "aisle": i,
                "start": [-margin, float(y), 0.0],
                "end": [cfg.row_length + margin, float(y), 0.0],
                # 이 통로에서 수확 가능한 (row, side) 조합
                "serves": [
                    [r, s]
                    for r in range(cfg.n_rows)
                    for s in (-1, 1)
                    if abs(row_center_y(cfg, r) + s * cfg.gutter_width / 2 - y) < cfg.row_pitch / 2
                ],
            }
        )
    return out


def generate_farm(cfg: FarmConfig) -> list[Plant]:
    gutters = [(row_center_y(cfg, r), cfg.gutter_width / 2, cfg.gutter_height, cfg.gutter_depth) for r in range(cfg.n_rows)]
    occ = _Occupancy(gutters)
    plants: list[Plant] = []
    n_berry = n_truss = 0
    n_plants = int(cfg.row_length / cfg.plant_spacing)
    for row in range(cfg.n_rows):
        y0 = row_center_y(cfg, row)
        for p in range(n_plants):
            rng = np.random.default_rng([cfg.seed, row, p])
            crown = [
                (p + 0.5) * cfg.plant_spacing + rng.uniform(-0.03, 0.03),
                y0 + rng.uniform(-0.02, 0.02),
                cfg.gutter_height + 0.008,
            ]
            plant = grow_plant(rng, cfg, len(plants), row, crown, y0, occ, n_berry, n_truss)
            n_berry += len(plant.berries)
            n_truss += plant.n_trusses
            plants.append(plant)
    return plants


def generate_berries(cfg: FarmConfig) -> list[BerrySpec]:
    return [b for p in generate_farm(cfg) for b in p.berries]
