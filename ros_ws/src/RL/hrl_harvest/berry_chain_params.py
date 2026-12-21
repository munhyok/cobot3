"""합성 탄성 줄기 체인의 순수 계산 (pxr 없음): 변형 파라미터 샘플링, 기울기 회전, 실측 줄기 길이·기울기.

체인 좌표: 고정점(anchor) = 원점, 체인은 chain_direction(tilt, azimuth) 방향(아래쪽)으로 매달린다.
모든 링크·과실 프레임은 같은 회전 tilt_quat_wxyz 를 쓰고, 로컬 +Z 가 위(고정점 쪽)를 향한다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

N_LINKS = 4
LINK_RADIUS = 0.0016          # 줄기 반지름 [m] (strawberry_rig 기본값)
LINK_MASS = 0.002             # 링크 1개 질량 [kg] (strawberry_rig 기본값)
FRUIT_DENSITY = 1000.0        # 과실 밀도 [kg/m^3] (제안값)
# 굽힘 스프링 (USD 각 드라이브 단위 N·m/deg, N·m·s/deg). strawberry_rig soft~medium 범위 (제안값)
STIFFNESS_RANGE = (0.00014, 0.00045)
DAMPING_RANGE = (0.00003, 0.00006)
JOINT_LIMIT_DEG = 45.0
# 실측 줄기: 꽃받침 위쪽 원뿔(수직에서 반각) 안, 최대 거리 안의 Stalk 정점만 본다 (제안값)
MEASURE_CONE_DEG = 35.0
MEASURE_MAX_DIST = 0.12


@dataclass(frozen=True)
class ChainParams:
    stem_length: float       # 고정점 -> 꽃받침 [m]
    tilt_deg: float          # 체인 방향과 수직 아래 사이 각
    tilt_azimuth_deg: float  # 기울어진 방향 (XY 평면, +X 기준)
    stiffness: float         # 조인트마다 같은 값 [N·m/deg]
    damping: float           # [N·m·s/deg]
    fruit_length: float      # 과실 전체 길이 [m] (타원체 반축 = length/2)
    fruit_radius: float      # 과실 반지름 [m]
    fruit_mass: float        # [kg]
    n_links: int = N_LINKS
    link_radius: float = LINK_RADIUS
    link_mass: float = LINK_MASS
    joint_limit_deg: float = JOINT_LIMIT_DEG

    @property
    def link_length(self) -> float:
        return self.stem_length / self.n_links


def _section(stats: dict, name: str, keys: tuple) -> dict:
    sec = stats.get(name)
    if not isinstance(sec, dict) or any(k not in sec for k in keys):
        msg = f"berry_stats 에 '{name}' 항목({', '.join(keys)})이 없습니다."
        if name == "stem":
            msg += " 먼저 envs/berry_chain.py --measure 로 측정하세요."
        raise KeyError(msg)
    return sec


def _uniform(rng: np.random.Generator, lo_hi) -> float:
    lo, hi = float(lo_hi[0]), float(lo_hi[1])
    return float(rng.uniform(lo, hi)) if hi > lo else lo


def sample_chain_params(stats: dict, rng: np.random.Generator) -> ChainParams:
    stem = _section(stats, "stem", ("length", "tilt_deg"))
    fruit = _section(stats, "fruit", ("length", "radius"))
    f_len = _uniform(rng, fruit["length"])
    f_rad = _uniform(rng, fruit["radius"])
    volume = 4.0 / 3.0 * math.pi * f_rad * f_rad * (0.5 * f_len)
    return ChainParams(
        stem_length=_uniform(rng, stem["length"]),
        tilt_deg=_uniform(rng, stem["tilt_deg"]),
        tilt_azimuth_deg=float(rng.uniform(0.0, 360.0)),
        stiffness=_uniform(rng, STIFFNESS_RANGE),
        damping=_uniform(rng, DAMPING_RANGE),
        fruit_length=f_len,
        fruit_radius=f_rad,
        fruit_mass=FRUIT_DENSITY * volume,
    )


def sample_chain_variants(stats: dict, n: int, seed: int) -> list[ChainParams]:
    rng = np.random.default_rng(seed)
    return [sample_chain_params(stats, rng) for _ in range(int(n))]


def chain_direction(tilt_deg: float, azimuth_deg: float) -> np.ndarray:
    """고정점에서 과실 쪽(아래) 단위 벡터."""
    t, a = math.radians(tilt_deg), math.radians(azimuth_deg)
    return np.array([math.sin(t) * math.cos(a), math.sin(t) * math.sin(a), -math.cos(t)])


def tilt_quat_wxyz(tilt_deg: float, azimuth_deg: float) -> np.ndarray:
    """로컬 -Z 를 chain_direction 으로 보내는 회전 (w, x, y, z)."""
    t, a = math.radians(tilt_deg), math.radians(azimuth_deg)
    axis = np.array([math.sin(a), -math.cos(a), 0.0])
    s = math.sin(0.5 * t)
    return np.array([math.cos(0.5 * t), axis[0] * s, axis[1] * s, axis[2] * s])


def stem_metrics(calyx, stalk_points, cone_deg: float = MEASURE_CONE_DEG,
                 max_dist: float = MEASURE_MAX_DIST):
    """실측 줄기 근사: 꽃받침 위 원뿔(수직 반각 cone_deg) 안, max_dist 이내 Stalk 정점 중 가장 먼 점까지.

    반환 (길이 [m], 수직 아래에서 기운 각 [deg]) 또는 해당 정점이 없으면 None.
    """
    c = np.asarray(calyx, dtype=float).reshape(3)
    v = np.asarray(stalk_points, dtype=float).reshape(-1, 3) - c
    dist = np.linalg.norm(v, axis=1)
    with np.errstate(invalid="ignore", divide="ignore"):
        cos_up = np.where(dist > 0, v[:, 2] / dist, -1.0)
    ok = (dist > 1e-9) & (dist <= max_dist) & (cos_up >= math.cos(math.radians(cone_deg)))
    if not np.any(ok):
        return None
    i = int(np.argmax(np.where(ok, dist, -1.0)))
    tilt = math.degrees(math.acos(min(1.0, max(-1.0, float(cos_up[i])))))
    return float(dist[i]), tilt
