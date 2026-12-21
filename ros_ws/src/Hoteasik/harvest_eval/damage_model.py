"""열매 접촉 → 손상 누적과 정점 칠하기 (순수 로직, numpy만).

- 그리퍼 압축 멍: ΔD = max(0, F − f_grip_n) · dt · k_grip, F = |impulse| / dt (지속 압력, 매 스텝)
- 충격 멍 (베드·바닥·바구니·다른 열매): 접촉이 처음 생길 때(found)만 ΔD = max(0, J − j_impact_ns) · k_impact
- 표시값 display = min(1, D / d_full). 정점: v += w · ΔD / d_full, w = exp(−(r/σ)²)을 최대 1로 정규화
D는 실제 손상량(mm³ 등)이 아니라 상대 비교용 지수다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, fields
from typing import Optional

import numpy as np

KINDS = ('gripper', 'fruit', 'other')


@dataclass
class DamageConfig:
    f_grip_n: float = 10.0          # 그리퍼 압축 임계 힘 (N), 문헌: 과육 파지 안전 힘 < 10 N
    k_grip: float = 0.1             # 압축 손상 계수 (1 / N·s)
    j_impact_ns: float = 0.02       # 충격 임계 충격량 (N·s)
    k_impact: float = 10.0          # 충격 손상 계수 (1 / N·s)
    d_full: float = 1.0             # 표시값 1(완전 갈색)이 되는 D
    sigma_m: float = 0.006          # 접촉점 주변 칠하기 반경 (m)
    update_hz: float = 5.0          # primvar 쓰기 주기
    drop_z_m: float = 0.15          # 절단 높이보다 이만큼 아래면 낙하
    held_radius_m: float = 0.05     # 그리퍼 중심과 이 거리 안이면 쥐고 있음
    grade_bounds: tuple = (0.1, 0.5)  # display 기준 none < b0 <= light < b1 <= severe
    # USD scene bindings; override these in config/damage.yaml for another robot or asset.
    gripper_prefixes: tuple = (
        '/World/M0609/left_inner_finger',
        '/World/M0609/right_inner_finger',
        '/World/M0609/left_grip_pad',
        '/World/M0609/right_grip_pad',
    )
    gripper_pad_paths: tuple = ('/World/M0609/left_grip_pad', '/World/M0609/right_grip_pad')
    berry_child_name: str = 'Berry'
    body_mesh_child_name: str = 'Body'


def load_config(path: Optional[str]) -> DamageConfig:
    """yaml 키 = DamageConfig 필드 이름. 없는 키는 기본값."""
    if path is None:
        return DamageConfig()
    import yaml
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    names = {fl.name for fl in fields(DamageConfig)}
    unknown = set(data) - names
    if unknown:
        raise ValueError(f'damage config 에 모르는 키: {sorted(unknown)}')
    for key in ('grade_bounds', 'gripper_prefixes', 'gripper_pad_paths'):
        if key in data:
            data[key] = tuple(data[key])
    return DamageConfig(**data)


def _under(path: str, prefix: str) -> bool:
    return path == prefix or path.startswith(prefix.rstrip('/') + '/')


def classify_partner(partner_path: str, fruit_paths: set, cfg: DamageConfig) -> str:
    """상대 collider 경로 → 'gripper' | 'fruit' | 'other'. 접두사는 '/' 경계로 비교."""
    if any(_under(partner_path, p) for p in cfg.gripper_prefixes):
        return 'gripper'
    if any(_under(partner_path, f) for f in fruit_paths):
        return 'fruit'
    return 'other'


def vertex_weights(vertices_local: np.ndarray, point_local: np.ndarray, sigma: float) -> np.ndarray:
    """exp(−(r/σ)²)를 최대값 1로 정규화. 접촉점이 메시에서 멀어도 가장 가까운 정점은 1."""
    d2 = np.sum((np.asarray(vertices_local, float) - np.asarray(point_local, float)) ** 2, axis=1)
    # exp(-(d2 - d2min)/σ²) = exp(-d2/σ²) / max — 언더플로 없이 정규화
    return np.exp(-(d2 - d2.min()) / (sigma * sigma))


class DamageAccumulator:
    def __init__(self, cfg: DamageConfig) -> None:
        self.cfg = cfg
        self._verts: dict[str, np.ndarray] = {}
        self._vdmg: dict[str, np.ndarray] = {}
        self._grip: dict[str, float] = {}
        self._impact: dict[str, float] = {}
        self._dirty: set[str] = set()

    def register(self, fruit_id: str, vertices_local: np.ndarray) -> None:
        self._verts[fruit_id] = np.asarray(vertices_local, float)
        self._vdmg[fruit_id] = np.zeros(len(self._verts[fruit_id]), np.float32)
        self._grip[fruit_id] = 0.0
        self._impact[fruit_id] = 0.0

    def add_contact(self, fruit_id: str, kind: str, point_local: np.ndarray,
                    impulse_ns: float, dt: float, found: bool) -> float:
        if kind not in KINDS:
            raise ValueError(f'kind: {kind}')
        if not (math.isfinite(impulse_ns) and math.isfinite(dt)) or dt <= 0.0:
            return 0.0
        c = self.cfg
        j = abs(impulse_ns)
        if kind == 'gripper':
            delta = max(0.0, j / dt - c.f_grip_n) * dt * c.k_grip
            self._grip[fruit_id] += delta
        else:
            delta = max(0.0, j - c.j_impact_ns) * c.k_impact if found else 0.0
            self._impact[fruit_id] += delta
        if delta > 0.0:
            w = vertex_weights(self._verts[fruit_id], point_local, c.sigma_m)
            v = self._vdmg[fruit_id]
            np.clip(v + (w * (delta / c.d_full)).astype(np.float32), 0.0, 1.0, out=v)
            self._dirty.add(fruit_id)
        return delta

    def damage(self, fruit_id: str) -> dict:
        g, i = self._grip[fruit_id], self._impact[fruit_id]
        total = g + i
        return {'total': total, 'grip': g, 'impact': i, 'display': min(1.0, total / self.cfg.d_full)}

    def vertex_damage(self, fruit_id: str) -> np.ndarray:
        return self._vdmg[fruit_id]

    def pop_dirty(self) -> set:
        out, self._dirty = self._dirty, set()
        return out

    def reset(self) -> None:
        for fid in self._verts:
            self._vdmg[fid][:] = 0.0
            self._grip[fid] = 0.0
            self._impact[fid] = 0.0
        self._dirty = set(self._verts)
