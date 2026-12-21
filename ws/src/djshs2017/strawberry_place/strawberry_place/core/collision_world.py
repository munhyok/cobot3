"""충돌 검사: 팔 충돌 구 + 손가락(닫힘/놓기 폭) + 매달린 딸기 ↔ 상자 (numpy만 사용).

    Box                       : 방향이 있는 상자 (팔 베이스 기준)
    crate_boxes(...)          : 적재 상자의 벽 4개 + 바닥 → Box 목록
    zone_pile_boxes(...)      : 놓는 구역 말고 다른 구역에 쌓인 딸기 더미 → Box 목록 (기울여 놓을 때 이웃 구역 여유 검사)
    ToolShape                 : 손가락·니퍼 팁·칼날·딸기 + 손목 카메라(D455) 충돌 구
    CollisionWorld.check(q)   : 한 관절각에서 부딪히는 것 목록 (없으면 빈 목록)
    CollisionWorld.path_free  : 관절각 열 전체가 비어 있는지

팔 자신끼리의 충돌(자기 충돌)은 검사하지 않는다 → 관절 한계와 실행 쪽(Isaac·제어기)에 맡긴다.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable, Sequence

import numpy as np

from .arm_kinematics import ArmModel


@dataclass(frozen=True)
class Box:
    name: str
    center: np.ndarray  # (3,)
    half: np.ndarray  # (3,) 반 크기
    rotation: np.ndarray = field(default_factory=lambda: np.eye(3))  # 상자 축 → 팔 베이스

    def distance(self, points: np.ndarray) -> np.ndarray:
        """점들 (N, 3)에서 상자 겉면까지 거리. 안쪽이면 음수."""
        local = (np.asarray(points, dtype=float) - self.center) @ self.rotation
        d = np.abs(local) - self.half
        outside = np.linalg.norm(np.maximum(d, 0.0), axis=1)
        inside = np.minimum(d.max(axis=1), 0.0)
        return outside + inside


def box_in_frame(name: str, frame: np.ndarray, center: Sequence[float], half: Sequence[float]) -> Box:
    """frame(4×4, 예: 팔 베이스 → 상자) 좌표로 준 상자를 팔 베이스 기준 Box로."""
    return Box(name, frame[:3, :3] @ np.asarray(center, dtype=float) + frame[:3, 3],
               np.asarray(half, dtype=float), frame[:3, :3].copy())


def plant_box(cut_pose: np.ndarray, clearance: float = 0.05, size: float = 2.0) -> Box:
    """식물 쪽 금지 영역: 자른 자세(z = 손끝 방향)의 파지점에서 손 쪽으로 clearance 물러난 면 너머 전부.

    거터·잎·남은 줄기는 모두 이 면 뒤에 있으므로 베드 모양을 몰라도 된다 (2026-12-14: 자른 뒤 촬영 자세로 가다
    손가락이 거터를 쳐 딸기를 떨어뜨린 것을 막으려고 넣음). 직선 후퇴는 들어간 길로 나오는 것이라 검사하지 않는다.
    """
    return box_in_frame("plant", cut_pose, (0.0, 0.0, size - clearance), (size, size, size))


def crate_boxes(t_arm_crate: np.ndarray, inner_x: float, inner_y: float, depth: float,
                wall: float = 0.015, floor: float = 0.015, prefix: str = "crate") -> list[Box]:
    """상자 좌표(원점 = 안쪽 바닥 중심, z 위)의 벽 4개와 바닥.

    벽은 안쪽 바닥 치수 자리에 수직으로 세운다. 실제 상자는 벽이 바깥으로 기울어 위쪽이 더 넓으므로 안전한 쪽이다.
    """
    hx, hy, hz = inner_x / 2, inner_y / 2, (depth + floor) / 2
    zc = (depth - floor) / 2
    return [
        box_in_frame(f"{prefix}_wall_x+", t_arm_crate, (hx + wall / 2, 0, zc), (wall / 2, hy + wall, hz)),
        box_in_frame(f"{prefix}_wall_x-", t_arm_crate, (-hx - wall / 2, 0, zc), (wall / 2, hy + wall, hz)),
        box_in_frame(f"{prefix}_wall_y+", t_arm_crate, (0, hy + wall / 2, zc), (hx + wall, wall / 2, hz)),
        box_in_frame(f"{prefix}_wall_y-", t_arm_crate, (0, -hy - wall / 2, zc), (hx + wall, wall / 2, hz)),
        box_in_frame(f"{prefix}_floor", t_arm_crate, (0, 0, -floor / 2), (hx + wall, hy + wall, floor / 2)),
    ]


def zone_pile_boxes(t_arm_crate: np.ndarray, zone_centers: Sequence[Sequence[float]], pitch: Sequence[float],
                    heights: float | Sequence[float], skip: int | None = None, prefix: str = "pile") -> list[Box]:
    """구역마다 바닥에서 heights까지 찬 더미 상자 (상자 좌표). skip = 지금 놓으려는 구역 id (비워 둔다).

    pitch: 구역 간격 (x, y). heights: 모든 구역에 같은 높이 하나, 또는 구역별 높이 (0 이하·NaN이면 그 구역은 뺀다).
    """
    px, py = float(pitch[0]) / 2, float(pitch[1]) / 2
    hs = [float(heights)] * len(zone_centers) if np.isscalar(heights) else [float(h) for h in heights]
    if len(hs) != len(zone_centers):
        raise ValueError("heights 개수가 구역 수와 다름")
    return [box_in_frame(f"{prefix}_{i}", t_arm_crate, (c[0], c[1], h / 2), (px, py, h / 2))
            for i, (c, h) in enumerate(zip(zone_centers, hs)) if i != skip and h > 0]


# 손목 카메라(D455) 몸체 중심: 파지 좌표(원점 = 패드 중심, z = 손끝 방향, x = 손가락 벌어지는 방향).
# m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd의 RSD455/Visual 경계 상자에서 읽은 값 (2026-12-14):
#   link_6 기준 x ±0.062, y 0.030 ~ 0.060, z 0.027 ~ 0.053 → 몸체 중심 (0, 0.045, 0.040). 파지 좌표 = link_6 + z 0.244.
#   칼날이 있는 쪽(+y)에 달려 있고, 패드 중심보다 손목 쪽으로 0.204 m 뒤다. (12-13까지의 가정값은 (0, −0.06, −0.15))
CAMERA_OFFSET = (0.0, 0.055, -0.204)  # y: 장착 모델(world/robot/novacarter_m0609_mounted.usd)이 카메라를 0.045 → 0.055로 옮김
# 컬러 렌즈(Camera_OmniVision_OV9782_Color) 위치와 광학 프레임 (파지 좌표 기준, 같은 USD).
# 손끝 방향(+z)을 보고, 영상 오른쪽 = 파지 −x, 영상 아래 = 파지 −y (칼날 반대쪽이 영상 아래).
CAMERA_OPTICAL_XYZ = (-0.0115, 0.055, -0.1914)
CAMERA_OPTICAL_ROT = ((-1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0))


@dataclass(frozen=True)
class ToolShape:
    """파지 좌표(원점 = 패드 중심, z = 손끝 방향, x = 손가락 벌어지는 방향)의 추가 충돌 구 — 커터 개조 RG2.

    파지 좌표의 원점은 닫힌 패드의 중심 = link_6 + 0.244 (문혁 m0609_kinematics.py와 같은 기준. 12-14까지는 0.2198이었다).
    치수는 m0609_rg2_cutter_sponge_prismatic_nipper.urdf 메시와 Isaac 실측(2026-12-14)에서 잰 값.
    half_closed / half_release: 손가락 바깥면 반폭 — 줄기를 쥔 상태(finger_joint 1.165) / 놓으려고 벌린 상태(0.99)
    finger_radius: 손가락 기둥 구 반지름 (손가락 폭 방향 반폭 15 mm)
    finger_top: 손가락 기둥이 파지 위치 위(−z)로 올라가는 길이 (link_6 + 0.160까지. 그 위는 팔 설정의 그리퍼 몸통 구가 맡는다)
    tip_below: 파지 위치보다 손끝 쪽으로 나온 가장 낮은 점. 니퍼 팁 끝의 실측은 26 mm이고, 기울였을 때 팁 옆 폭만큼
        더 내려오는 것을 덮도록 32 mm로 둔다 (strawberry_crate gripper_rg2.yaml의 tool_below_grasp_m과 같은 값)
    blade_y, blade_z: 칼날 판의 중심 (Isaac 실측: 패드보다 +y로 6 mm, 손끝 방향으로 −11 ~ +12 mm 범위)
    berry_top / berry_bottom: 줄기를 쥐었을 때 딸기가 매달린 범위 (파지 위치 아래 15 ~ 65 mm), berry_radius: 딸기 반지름
    camera_center: 손목 카메라 몸체 중심 (CAMERA_OFFSET, USD에서 읽은 값). None이면 카메라 구를 넣지 않는다
    camera_half_width: 카메라 몸체 반폭 (D455 124 × 29 × 26 mm, 긴 변이 손가락 벌어지는 방향 — USD 확인)
    camera_radius: 카메라 구 반지름 (몸체 단면 29 × 26 mm의 대각 반 + 여유)
    bracket: 카메라와 그리퍼 몸통 사이 브래킷 구를 넣을지 (⚠ 브래킷 모양은 모름 — 카메라 중심과 공구 축의 가운데에 구 1개)
    """

    half_closed: float = 0.0252
    half_release: float = 0.0347
    finger_radius: float = 0.015
    finger_top: float = 0.084
    tip_below: float = 0.032
    tip_radius: float = 0.004
    blade_y: float = 0.006
    blade_z: float = 0.0
    blade_radius: float = 0.008
    berry_top: float = 0.015
    berry_bottom: float = 0.065
    berry_radius: float = 0.018
    camera_center: tuple[float, float, float] | None = CAMERA_OFFSET
    camera_half_width: float = 0.062
    camera_radius: float = 0.020
    bracket: bool = True

    def spheres(self, with_berry: bool, released: bool = False) -> tuple[np.ndarray, np.ndarray, tuple[str, ...]]:
        """released = True면 놓으려고 벌린 상태의 손가락 폭."""
        half = self.half_release if released else self.half_closed
        r = self.finger_radius
        x = max(half - r, 0.0)
        pts, rad, names = [], [], []
        n = max(2, int(np.ceil(self.finger_top / (1.5 * r))) + 1)
        for z in np.linspace(0.0, -self.finger_top, n):  # 손가락 기둥 (파지 위치에서 위로)
            for sx in (x, -x):
                pts.append((sx, 0.0, float(z)))
                rad.append(r)
                names.append("finger")
        tx = max(half - self.half_closed, 0.0) + self.tip_radius  # 니퍼 팁: 패드 안쪽 면 근처
        for sx in (tx, -tx):
            pts.append((sx, 0.0, self.tip_below - self.tip_radius))
            rad.append(self.tip_radius)
            names.append("fingertip")
            pts.append((sx, self.blade_y, self.blade_z))
            rad.append(self.blade_radius)
            names.append("blade")
        if self.camera_center is not None:
            cx, cy, cz = self.camera_center
            reach = max(self.camera_half_width - self.camera_radius, 0.0)
            k = max(2, int(np.ceil(2 * reach / (1.5 * self.camera_radius))) + 1)
            for dx in np.linspace(-reach, reach, k):
                pts.append((cx + float(dx), cy, cz))
                rad.append(self.camera_radius)
                names.append("camera")
            if self.bracket:
                pts.append((cx, cy / 2, cz))
                rad.append(self.camera_radius)
                names.append("camera")
        if with_berry:
            span = self.berry_bottom - self.berry_top
            m = max(2, int(np.ceil(span / (1.5 * self.berry_radius))))
            for z in np.linspace(self.berry_top + self.berry_radius, self.berry_bottom - self.berry_radius, m):
                pts.append((0.0, 0.0, float(z)))
                rad.append(self.berry_radius)
                names.append("berry")
        return np.array(pts), np.array(rad), tuple(names)

    @property
    def lowest(self) -> float:
        """그리퍼(딸기 제외)의 가장 낮은 점이 파지 위치보다 내려온 양."""
        return self.tip_below


@dataclass(frozen=True)
class Hit:
    part: str  # 링크 이름, "finger", "fingertip", "blade", "camera", "berry"
    box: str
    penetration: float  # 여유를 포함해 파고든 깊이 (m)


class CollisionWorld:
    def __init__(self, arm: ArmModel, boxes: Iterable[Box], tool: ToolShape | None = None,
                 margin: float = 0.010, ignore_links: Iterable[str] = ("base_link",)) -> None:
        self.arm = arm
        self.boxes = list(boxes)
        self.tool = tool or ToolShape()
        self.margin = margin
        self._keep = np.array([n not in set(ignore_links) for n in arm.sphere_links], dtype=bool)
        self._links = tuple(n for n, k in zip(arm.sphere_links, self._keep) if k)

    def with_boxes(self, extra: Iterable[Box]) -> "CollisionWorld":
        """같은 팔·공구·여유에 상자만 더한 새 충돌 세계."""
        w = CollisionWorld.__new__(CollisionWorld)
        w.__dict__.update(self.__dict__)
        w.boxes = [*self.boxes, *extra]
        return w

    def check(self, q: Sequence[float], with_berry: bool = True, tool_margin: float | None = None,
              released: bool = False) -> list[Hit]:
        """부딪히는 (부위, 상자) 목록. tool_margin: 딸기·손가락에 쓰는 여유 (없으면 margin).

        released: 손가락을 놓기 폭으로 벌린 상태로 검사.
        """
        centers, radii = self.arm.sphere_world(q)
        centers, radii = centers[self._keep], radii[self._keep]
        tcp = self.arm.fk(q)
        tp, tr, tn = self.tool.spheres(with_berry, released)
        tool_centers = tp @ tcp[:3, :3].T + tcp[:3, 3]
        tm = self.margin if tool_margin is None else tool_margin
        hits: dict[tuple[str, str], float] = {}
        for box in self.boxes:
            for names, c, r, m in ((self._links, centers, radii, self.margin), (tn, tool_centers, tr, tm)):
                if not len(c):
                    continue
                pen = r + m - box.distance(c)
                for i in np.nonzero(pen > 0)[0]:
                    key = (names[i], box.name)
                    hits[key] = max(hits.get(key, 0.0), float(pen[i]))
        return [Hit(p, b, v) for (p, b), v in hits.items()]

    def path_free(self, q_path: Sequence[Sequence[float]], with_berry: bool = True,
                  tool_margin: float | None = None, released: bool = False) -> tuple[bool, list[Hit]]:
        for q in q_path:
            hits = self.check(q, with_berry, tool_margin, released)
            if hits:
                return False, hits
        return True, []
