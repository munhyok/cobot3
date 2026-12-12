"""상자 적재: 슬롯 없이 높이맵(depth)으로 '놓을 위치'와 '가득 참'을 판정한다. (numpy 만 사용)

슬롯(고정 격자) 대신 실제처럼 그냥 상자에 담는다. 매 적재 전후로 상자를 위에서 본 깊이 정보를
높이맵(바닥에서 딸기 윗면까지의 높이, 1 cm 격자)으로 바꿔서 쓴다.

    높이맵 만들기   from_points()   : RGB-D 포인트 클라우드(상자 좌표계) → 높이맵 (빈 칸 보수적으로 채움 + 튀는 값 제거)
                    from_berries()  : 시뮬레이션 GT(딸기 중심·반지름) → 높이맵. 로직 검증용
    놓을 위치       choose_place()  : 벽에서 떨어진 칸 중 '딸기를 올렸을 때 받쳐지는 높이'가 가장 낮은 곳
    가득 참         fill_status()   : 허용 높이 아래에 놓을 곳이 없으면 가득 참 (주 기준)
                                      + 높이 90 퍼센타일, 적재 개수 상한 (보조 기준)
    적재 확인       verify_place()  : 놓기 전후 높이맵 차이로 제자리 / 굴러감 / 상자 밖 판정

최고 높이(max)를 기준으로 쓰지 않는 이유: 딸기 하나가 얹혀 튀어나오거나, 깊이값이 튀는 점 하나만 있어도
상자 대부분이 비어 있는데 '가득 참'이 된다.

상자 좌표계: 원점 = 상자 안쪽 바닥 중심, +Z 위, X = 상자 긴 변(380), Y = 짧은 변(240).
가로 적재(robot_a_conveyor)에서는 X 가 적재 로봇의 좌우 방향이고, 암은 상자 Y 쪽(수확 로봇 쪽)에 있다.
TF `robot_a/crate`, `robot_b/crate` 도 이 축으로 게시한다 (로봇 기준 90° 회전).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class FillConfig:
    inner: tuple = (0.38, 0.24)  # 상자 안쪽 바닥 (X, Y) [m] — 외곽 400 × 260 mm, 벽 두께 ~1 cm
    inner_h: float = 0.095  # 상자 안쪽 높이 [m]
    cell: float = 0.01  # 높이맵 격자 [m]
    berry_r: float = 0.016  # 대표 딸기 반지름 (지름 ~32 mm)
    wall_gap: float = 0.01  # 딸기 가장자리 ~ 벽 최소 간격
    max_layers: float = 2.0  # 쌓는 층 수 상한 (아래 딸기 눌림 방지)
    top_margin: float = 0.015  # 상자 윗면 아래로 남길 여유
    release_gap: float = 0.025  # 놓을 때 딸기 아랫면 ~ 받침면 높이
    footprint_ratio: float = 1.0  # 받침 높이를 볼 원의 반경 = berry_r × 이 값 (1.0 = 옆 딸기와 겹치지 않게)
    level_full_ratio: float = 0.85  # 높이 중앙값(p50) ≥ h_max × 이 값 → 가득 참 (보조).
    # p90 으로 하면 2층이 1/3 쯤 찼을 때 멈춘다 (시뮬레이션: 74개 vs 중앙값 기준 86~95개)
    max_count: int = 120  # 적재 개수 상한 (안전장치. 2층 기준 정상 적재량보다 크게)
    height_tol: float = 0.003  # 허용 높이 비교 여유

    @property
    def h_max(self) -> float:
        """딸기 윗면이 넘으면 안 되는 높이."""
        return min(self.max_layers * 2 * self.berry_r, self.inner_h - self.top_margin)

    @property
    def shape(self) -> tuple[int, int]:
        return int(round(self.inner[0] / self.cell)), int(round(self.inner[1] / self.cell))

    def cell_centers(self) -> tuple[np.ndarray, np.ndarray]:
        nx, ny = self.shape
        xs = (np.arange(nx) + 0.5) * self.cell - self.inner[0] / 2
        ys = (np.arange(ny) + 0.5) * self.cell - self.inner[1] / 2
        return np.meshgrid(xs, ys, indexing="ij")


# ---------------------------------------------------------------------------
# 높이맵 만들기
# ---------------------------------------------------------------------------
def _neighborhood_stack(a: np.ndarray, radius_cells: int, disk: bool = False) -> np.ndarray:
    """각 칸 주변(반경 radius_cells) 값을 쌓은 (K, nx, ny) 배열. 밖은 NaN."""
    nx, ny = a.shape
    pad = np.pad(a, radius_cells, constant_values=np.nan)
    out = []
    for dx in range(-radius_cells, radius_cells + 1):
        for dy in range(-radius_cells, radius_cells + 1):
            if disk and dx * dx + dy * dy > radius_cells * radius_cells:
                continue
            out.append(pad[radius_cells + dx : radius_cells + dx + nx, radius_cells + dy : radius_cells + dy + ny])
    return np.stack(out)


def from_points(points: np.ndarray, cfg: FillConfig, spike_thresh: float = 0.015) -> np.ndarray:
    """상자 좌표계 포인트 (N,3) → 높이맵 (nx, ny).

    1) 칸마다 가장 높은 점 2) 측정 안 된 칸(가림)은 주변 최댓값으로 보수적으로 채움
    3) 주변보다 spike_thresh 이상 솟은 외딴 칸(반사 등으로 튄 값) 제거
    """
    nx, ny = cfg.shape
    p = np.asarray(points, float)
    keep = (
        (np.abs(p[:, 0]) < cfg.inner[0] / 2)
        & (np.abs(p[:, 1]) < cfg.inner[1] / 2)
        & (p[:, 2] > -0.01)
        & (p[:, 2] < cfg.inner_h + 0.05)
    )
    p = p[keep]
    hm = np.full((nx, ny), np.nan)
    if len(p):
        ix = np.clip(((p[:, 0] + cfg.inner[0] / 2) / cfg.cell).astype(int), 0, nx - 1)
        iy = np.clip(((p[:, 1] + cfg.inner[1] / 2) / cfg.cell).astype(int), 0, ny - 1)
        hm_init = np.full((nx, ny), -np.inf)
        np.maximum.at(hm_init, (ix, iy), np.clip(p[:, 2], 0.0, None))
        hm = np.where(np.isfinite(hm_init), hm_init, np.nan)
    for _ in range(3):  # 가림 칸 채우기 (가림은 보통 높은 딸기 옆 → 주변 최댓값이 안전)
        if not np.isnan(hm).any():
            break
        st = _neighborhood_stack(hm, 1)
        nb = np.max(np.where(np.isnan(st), -np.inf, st), axis=0)
        hm = np.where(np.isnan(hm) & np.isfinite(nb), nb, hm)
    hm = np.where(np.isnan(hm), 0.0, hm)
    # 튀는 값 제거: 주변 8칸 중 3번째로 높은 값보다 spike_thresh 이상 솟은 칸만 그 값으로 낮춘다.
    # (붙어 있는 튄 점 2개까지 잡음. 딸기 꼭대기는 주변 3칸 이상이 몇 mm 차이라 유지된다.
    #  3×3 중앙값 필터를 통째로 쓰면 지름 3칸짜리 딸기 윤곽까지 깎여 오차가 커진다)
    st = _neighborhood_stack(hm, 1)
    st = np.delete(st, st.shape[0] // 2, axis=0)  # 자기 자신 제외
    st = np.sort(np.where(np.isnan(st), -np.inf, st), axis=0)
    ref = st[-3]
    spike = np.isfinite(ref) & (hm - ref > spike_thresh)
    return np.where(spike, ref, hm)


def from_berries(centers, radii, cfg: FillConfig) -> np.ndarray:
    """GT 딸기(구 근사) → 높이맵. 각 칸 = 그 위치 딸기 윗면 높이의 최댓값, 없으면 0(바닥)."""
    X, Y = cfg.cell_centers()
    hm = np.zeros(cfg.shape)
    for c, r in zip(np.atleast_2d(centers), np.atleast_1d(radii)):
        d2 = (X - c[0]) ** 2 + (Y - c[1]) ** 2
        top = np.where(d2 < r * r, c[2] + np.sqrt(np.clip(r * r - d2, 0, None)), 0.0)
        hm = np.maximum(hm, top)
    return hm


# ---------------------------------------------------------------------------
# 놓을 위치 / 가득 참 / 적재 확인
# ---------------------------------------------------------------------------
def support_map(hm: np.ndarray, cfg: FillConfig) -> np.ndarray:
    """각 칸 중심에 딸기를 놓았을 때 받쳐지는 높이 = 딸기 밑면 원 안의 최대 높이."""
    k = max(1, int(round(cfg.berry_r * cfg.footprint_ratio / cfg.cell)))
    return np.nanmax(_neighborhood_stack(hm, k, disk=True), axis=0)


def valid_region(cfg: FillConfig) -> np.ndarray:
    """딸기 중심이 올 수 있는 칸 (벽에서 berry_r + wall_gap 이상)."""
    X, Y = cfg.cell_centers()
    m = cfg.berry_r + cfg.wall_gap
    return (np.abs(X) <= cfg.inner[0] / 2 - m) & (np.abs(Y) <= cfg.inner[1] / 2 - m)


def choose_place(hm: np.ndarray, cfg: FillConfig, arm_xy=None, berry_r: float | None = None) -> dict | None:
    """놓을 위치. 없으면 None (= 가득 참).

    순서: ① 받쳐지는 높이가 낮은 곳(5 mm 단위로 묶음) ② 같은 높이면 암에서 먼 곳
          (가까운 곳부터 채우면 나중에 먼 곳으로 갈 때 이미 놓인 딸기 위를 낮게 지나가게 됨)
    반환 place_point = (x, y, 받침면 z) — harvest_waypoints() 의 crate_slot 자리에 넣으면 된다
    (그 함수가 매달린 길이 + place_height 를 더해 TCP 높이를 만든다).
    """
    r = berry_r or cfg.berry_r
    S = support_map(hm, cfg)
    ok = valid_region(cfg) & (S + 2 * r <= cfg.h_max + cfg.height_tol)
    if not ok.any():
        return None
    X, Y = cfg.cell_centers()
    level = np.round(S / 0.005)
    far = np.hypot(X - arm_xy[0], Y - arm_xy[1]) if arm_xy is not None else np.zeros_like(X)
    idx = np.flatnonzero(ok.ravel())
    order = np.lexsort((-far.ravel()[idx], level.ravel()[idx]))
    i = idx[order[0]]
    x, y, s = X.ravel()[i], Y.ravel()[i], S.ravel()[i]
    return {
        "place_point": np.array([x, y, s]),
        "support_z": float(s),
        "release_bottom_z": float(s + cfg.release_gap),
        "expected_top_z": float(s + 2 * r),
        "layer": int(s // (2 * r)) + 1,
    }


def fill_status(hm: np.ndarray, cfg: FillConfig, count: int = 0) -> dict:
    """가득 참 판정. 대표 크기(cfg.berry_r) 딸기를 놓을 곳이 없으면 가득 참.

    더 큰 딸기가 안 들어가는 경우는 choose_place(berry_r=실측 반지름) 가 None 을 돌려주므로,
    호출하는 쪽에서 그때도 교환으로 처리한다 (pipeline 문서 12-3).
    """
    region = valid_region(cfg)
    h = hm[region]
    p50 = float(np.percentile(h, 50))
    cand = choose_place(hm, cfg)
    reasons = []
    if cand is None:
        reasons.append("no_place_candidate")
    if p50 >= cfg.level_full_ratio * cfg.h_max:
        reasons.append("level_high")
    if count >= cfg.max_count:
        reasons.append("max_count")
    return {
        "full": bool(reasons),
        "reasons": reasons,
        "p50_m": p50,
        "p90_m": float(np.percentile(h, 90)),
        "max_m": float(hm.max()),
        "coverage": float(np.mean(h > cfg.berry_r)),  # 바닥 1층이 덮인 비율
        "fill_ratio": float(np.mean(np.clip(h / cfg.h_max, 0, 1))),
        "h_max_m": cfg.h_max,
    }


def verify_place(before: np.ndarray, after: np.ndarray, place_xy, cfg: FillConfig) -> str:
    """'in_place' | 'rolled'(상자 안 다른 곳) | 'missing'(상자 밖 또는 놓지 못함)."""
    X, Y = cfg.cell_centers()
    diff = after - before
    near = np.hypot(X - place_xy[0], Y - place_xy[1]) <= 2 * cfg.berry_r
    if diff[near].max(initial=0) >= 0.5 * cfg.berry_r:
        return "in_place"
    if diff.max() >= 0.5 * cfg.berry_r:
        return "rolled"
    return "missing"


# ---------------------------------------------------------------------------
# 카메라
# ---------------------------------------------------------------------------
def depth_to_points(depth, fx, fy, cx, cy, T_crate_from_cam, min_depth=0.0, max_depth=3.0) -> np.ndarray:
    """깊이 이미지(카메라 광축 거리, m) → 상자 좌표계 포인트 (N,3).

    Isaac 의 distance_to_image_plane 출력과 같은 정의. 카메라 좌표계: +Z 광축, +X 오른쪽, +Y 아래 (OpenCV).
    T_crate_from_cam: 4×4 (카메라 → 상자). min_depth 보다 가까운 값은 실제 센서처럼 버린다.
    """
    d = np.asarray(depth, float)
    v, u = np.indices(d.shape)
    ok = np.isfinite(d) & (d >= min_depth) & (d <= max_depth)
    z = d[ok]
    pts = np.stack([(u[ok] - cx) * z / fx, (v[ok] - cy) * z / fy, z, np.ones_like(z)], axis=0)
    return (np.asarray(T_crate_from_cam) @ pts)[:3].T


def inspection_height(cfg: FillConfig, min_depth: float = 0.52, hfov_deg: float = 87.0, vfov_deg: float = 58.0) -> dict:
    """상자를 바로 위에서 볼 때 카메라가 있어야 하는 바닥 기준 최소 높이.

    기본값 = RealSense D455 깊이 (최소 측정 거리 약 0.52 m, 시야 87° × 58°).
    - 최소 측정 거리: 가장 가까운 면(상자 윗면)까지 min_depth 이상
    - 시야: 상자 안쪽 바닥 전체가 시야 안 (긴 변을 수평 시야에 맞춘다고 가정)
    - 벽 가림: 높이 H 에서 보면 벽 옆 바닥이 inner_h × (반폭 / H) 만큼 가려진다
    """
    h_range = min_depth + cfg.inner_h
    hx = (cfg.inner[0] / 2) / np.tan(np.deg2rad(hfov_deg / 2))
    hy = (cfg.inner[1] / 2) / np.tan(np.deg2rad(vfov_deg / 2))
    H = max(h_range, hx, hy)
    occl = cfg.inner_h * (cfg.inner[0] / 2) / H
    return {"camera_height_m": float(H), "limited_by": ["range", "fov_x", "fov_y"][int(np.argmax([h_range, hx, hy]))], "wall_shadow_m": float(occl)}
