"""수확 로직 공용 유틸 (numpy만 사용 → Isaac Sim / ROS2 노드 / 단위 테스트에서 같이 쓴다).

    classify_stage   : 착색률 → 성숙 단계/수확 여부
    harvest_waypoints: 절단점 기준 그리퍼 경로 (접근 → 절단 → 후퇴 → 상자 위 → 내려놓기)
    CrateSlots       : 상자 안 한 층 격자 슬롯 (겹쳐 쌓지 않음 → 눌림 방지), 가득 차면 교환 신호
    DamageMonitor    : 과실 접촉력/낙하 높이 감시 → 손상 판정
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

# 수확 기준(착색 80%)은 국내 생식용 출하에서 흔히 쓰는 '착색 80% 전후'를 기본값으로 둠. 품종/출하거리에 맞게 조정.
HARVEST_THRESHOLD = 0.80
TURNING_THRESHOLD = 0.05
STAGE_NAMES = ["green", "white", "turning", "ripe", "overripe"]  # 미숙 / 백숙 / 착색중 / 적숙 / 과숙


def classify_stage(color_ratio: float, ripeness: float | None = None, threshold: float = HARVEST_THRESHOLD):
    """(stage, harvestable).

    color_ratio: 과실 표면 중 붉은 면적 비율 (카메라 HSV 분할 또는 GT).
    ripeness   : 시뮬레이션 내부 성숙도(GT). 착색 0% 인 녹색/백색 구분, 과숙 판정에만 쓴다.
                 실제 인식 파이프라인에서는 None 으로 두면 된다.
    """
    if color_ratio >= threshold:
        stage = "ripe"
    elif color_ratio >= TURNING_THRESHOLD:
        stage = "turning"
    elif ripeness is not None and ripeness >= 0.25:
        stage = "white"
    else:
        stage = "green"
    if ripeness is not None and ripeness > 0.95:
        stage = "overripe"  # 수확은 하되 등급 낮음
    return stage, bool(color_ratio >= threshold)


# ---------------------------------------------------------------------------
# 자세 헬퍼
# ---------------------------------------------------------------------------
def quat_from_matrix(R: np.ndarray) -> np.ndarray:
    """회전행렬 → 쿼터니언 (w, x, y, z)."""
    m = R
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def tool_orientation(approach_dir, stem_dir=(0.0, 0.0, -1.0)) -> np.ndarray:
    """그리퍼 자세 (w,x,y,z).

    툴 좌표계 규약 (Isaac/MoveIt 에서 흔한 형태):
        tool +Z : 접근 방향 (손가락이 뻗은 방향)
        tool +Y : 손가락이 닫히는 방향 → 과경과 직각이 되도록 수평
        tool +X : 나머지 (과경과 대략 평행)
    과경(대략 수직)이 두 손가락(가위 날) 사이에 들어오도록 닫힘축을 수평으로 맞춘다.
    """
    z = np.asarray(approach_dir, float)
    z /= np.linalg.norm(z)
    s = np.asarray(stem_dir, float)
    y = np.cross(z, s)
    if np.linalg.norm(y) < 1e-6:  # 위/아래에서 접근하는 특이 경우
        y = np.cross(z, [1.0, 0.0, 0.0])
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    return quat_from_matrix(np.stack([x, y, z], axis=1))


@dataclass
class Waypoint:
    name: str
    pos: np.ndarray
    quat: np.ndarray  # (w,x,y,z)
    gripper: str  # "open" | "close" | "keep"
    max_speed: float  # [m/s] 이 구간 TCP 속도 상한
    action: str | None = None  # "cut" | "release" 등 이벤트


def harvest_waypoints(
    cut_point,
    approach_dir,
    crate_slot_world,
    stem_dir=(0.0, 0.0, -1.0),
    pre_dist: float = 0.10,
    retreat_dist: float = 0.12,
    place_height: float = 0.03,
    transit_z: float | None = None,
) -> list[Waypoint]:
    """절단점 하나에 대한 수확 시퀀스.

    딸기 손상 최소화 원칙
        1) 과실이 아니라 과경(꽃받침 위 1~2 cm)만 잡고 자른다 → 과실 접촉력 0 이 기본.
        2) 접근은 과경 높이에서 수평으로 → 과실을 밀지 않음. 마지막 10 cm 는 저속.
        3) 운반 중 흔들림(진자 운동)을 줄이려고 저속·저가속, 들어 올릴 때 먼저 바깥으로 빼낸다.
        4) 상자에는 바닥 바로 위(place_height)까지 내려서 놓는다 → 낙하 충격 최소.
    """
    c = np.asarray(cut_point, float)
    a = np.asarray(approach_dir, float)
    a /= np.linalg.norm(a)
    q = tool_orientation(a, stem_dir)
    slot = np.asarray(crate_slot_world, float)
    # 매달린 과실 길이만큼 아래로 늘어지므로, 놓을 때 TCP 는 과실 길이 + place_height 위
    hang = 0.06  # 과경 끝~과실 끝 대략 길이
    place = slot + np.array([0, 0, hang + place_height])
    tz = transit_z if transit_z is not None else max(c[2], place[2] + 0.10)
    retreat = c - a * retreat_dist
    q_down = tool_orientation([0, 0, -1.0], stem_dir=[1.0, 0, 0])  # 상자 위에서는 아래를 보게
    return [
        Waypoint("pre_cut", c - a * pre_dist, q, "open", 0.25),
        Waypoint("cut", c, q, "close", 0.05, action="cut"),  # 닫힘 = 잡기 + 자르기
        Waypoint("retreat", retreat, q, "keep", 0.10),
        Waypoint("transit", np.array([retreat[0], retreat[1], tz]), q, "keep", 0.15),
        Waypoint("above_crate", np.array([place[0], place[1], tz]), q_down, "keep", 0.15),
        Waypoint("place", place, q_down, "keep", 0.05),
        Waypoint("release", place, q_down, "open", 0.0, action="release"),
        Waypoint("leave", np.array([place[0], place[1], tz]), q_down, "open", 0.25),
    ]


@dataclass
class CrateSlots:
    """상자 안 한 층 격자 슬롯 (상자 바닥 윗면 중심 기준 로컬 좌표)."""

    size: tuple = (0.40, 0.30, 0.10)
    pitch: float = 0.055  # 딸기 지름 ~35 mm + 여유
    margin: float = 0.03
    used: int = 0
    slots: np.ndarray = field(init=False)

    def __post_init__(self):
        sx, sy, _ = self.size
        nx = int((sx - 2 * self.margin) // self.pitch) + 1
        ny = int((sy - 2 * self.margin) // self.pitch) + 1
        xs = (np.arange(nx) - (nx - 1) / 2) * self.pitch
        ys = (np.arange(ny) - (ny - 1) / 2) * self.pitch
        self.slots = np.array([[x, y, 0.0] for y in ys for x in xs])

    @property
    def capacity(self) -> int:
        return len(self.slots)

    @property
    def full(self) -> bool:
        return self.used >= self.capacity

    def next_slot(self) -> np.ndarray:
        if self.full:
            raise RuntimeError("상자가 가득 참 → 교환 구역으로 이동 필요")
        s = self.slots[self.used]
        self.used += 1
        return s.copy()

    def reset(self):
        self.used = 0


@dataclass
class DamageMonitor:
    """손상 판정 기준.

    force_limit: 과실에 걸린 접촉력 상한 [N]. 딸기 멍 발생 하중은 품종·숙도에 따라 다르므로
                 문헌값/실측으로 조정 (기본 3 N 은 보수적 출발점).
    drop_limit:  상자에 놓을 때 허용 낙하 높이 [m].
    """

    force_limit: float = 3.0
    drop_limit: float = 0.05
    records: dict = field(default_factory=dict)

    def update_force(self, berry_id: int, force_n: float):
        r = self.records.setdefault(berry_id, {"max_force": 0.0, "drop": 0.0})
        r["max_force"] = max(r["max_force"], float(force_n))

    def update_drop(self, berry_id: int, drop_m: float):
        r = self.records.setdefault(berry_id, {"max_force": 0.0, "drop": 0.0})
        r["drop"] = max(r["drop"], float(drop_m))

    def damaged(self, berry_id: int) -> bool:
        r = self.records.get(berry_id)
        return bool(r and (r["max_force"] > self.force_limit or r["drop"] > self.drop_limit))

    def summary(self) -> dict:
        n = len(self.records)
        bad = sum(self.damaged(i) for i in self.records)
        return {"harvested": n, "damaged": bad, "damage_rate": (bad / n if n else 0.0)}
