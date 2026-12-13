"""Isaac 상자 장면의 치수·자세 계산 (numpy, PyYAML만. Isaac·ROS 없이 시험 가능).

crate_scene.py(Isaac)가 이 모듈로 prim 위치를 정하고, test/test_isaac_scene_layout.py가 단독으로 확인한다.
설계: docs/flowchart/crate_height_map_camera_design.md 3.2, 4.1, 7.3

좌표 (모두 m)
    base     : MiR base_link. 원점 = 구동 바퀴 축 아래 바닥, X = MiR 길이 방향, Z = 위
    seat     : <r>/crate_seat. 원점 = 상자 안쪽 바닥면 중심, X = MiR 길이 방향, Z = 위
    optical  : ROS 광학 프레임 (x 오른쪽, y 아래, z 앞). crate_cam.yaml의 장착값이 이 프레임
    usd cam  : USD Camera (−Z 앞, +Y 위, +X 오른쪽) = optical을 x축으로 180° 돌린 것

카메라 장착은 crate_cam.yaml이 유일한 기준이다. 측정 노드가 TF가 아니라 이 YAML로 역투영하므로,
장면 인자(--mast-height, --mast-side)가 YAML과 다르면 LayoutError로 거부한다.
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

PKG_DIR = Path(__file__).resolve().parents[1]  # strawberry_crate 패키지 폴더 (config/, strawberry_crate/)
if str(PKG_DIR) not in sys.path:
    sys.path.insert(0, str(PKG_DIR))

from strawberry_crate.core.camera_model import Intrinsics, pose_from_config  # noqa: E402

CONFIG_DIR = PKG_DIR / "config"
H_APERTURE_MM = 20.955  # USD Camera 기본 horizontalAperture. 화각은 focalLength로 맞춘다
_OPT_TO_USD = np.diag([1.0, -1.0, -1.0])  # optical → USD camera 축 (x축 180° 회전)

# MiR250 치수 (strawberry_sim/mir250_asset.MIR250, robot_a_conveyor.RobotAConfig와 같은 값)
MIR_BODY_LEN = 0.800
MIR_BODY_WID = 0.580
MIR_TOP_Z = 0.300
MIR_BODY_CENTER_X = -0.004485  # base_link 원점 → 차체 메시 중심 X
MODULE_H = 0.20  # 상단 컨베이어 모듈 높이 (팀 RobotAConfig.module_h, 개념값)

# D435 외형 (가로 × 세로 × 앞뒤). 광학 중심을 앞면에 둔다 (시각·충돌 검사용 근사)
D435_BODY = (0.090, 0.025, 0.025)


class LayoutError(ValueError):
    """장면 인자와 설정(YAML)이 맞지 않음."""


@dataclass(frozen=True)
class Box:
    """축 정렬 직육면체 (부모 프레임 기준). rotation이 있으면 부모 기준 회전 3×3."""

    name: str
    center: tuple[float, float, float]
    size: tuple[float, float, float]
    rotation: tuple[tuple[float, ...], ...] | None = None

    def corners(self) -> np.ndarray:
        """(8, 3) 꼭짓점 (부모 프레임)."""
        half = np.asarray(self.size) / 2
        signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], dtype=float)
        local = signs * half
        r = np.eye(3) if self.rotation is None else np.asarray(self.rotation)
        return local @ r.T + np.asarray(self.center)


@dataclass(frozen=True)
class SceneParams:
    robot: str = "robot_a"
    inner: tuple[float, float, float] = (0.570, 0.370, 0.100)  # 안쪽 X, Y, 깊이 (crate_type.yaml)
    outer_xy: tuple[float, float] = (0.600, 0.400)  # 바깥 X, Y
    floor_thickness: float = 0.010
    mir_top: float = MIR_TOP_Z
    module_h: float = MODULE_H
    body_center_x: float = MIR_BODY_CENTER_X
    crate_offset_x: float = 0.0  # 상자 중심의 차체 중심 대비 X (MiR 길이 방향)
    mast_side: int = 1  # +1 = +Y, −1 = −Y
    mast_size: float = 0.020  # 기둥 단면 (정사각)
    cam_cfg: dict[str, Any] = field(default_factory=dict)  # crate_cam.yaml 전체

    @property
    def wall_thickness(self) -> tuple[float, float]:
        """(X 벽 두께, Y 벽 두께)."""
        return ((self.outer_xy[0] - self.inner[0]) / 2, (self.outer_xy[1] - self.inner[1]) / 2)


# ---------------------------------------------------------------------------
# 설정 읽기
# ---------------------------------------------------------------------------
def read_yaml(path: str | Path) -> dict[str, Any]:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise LayoutError(f"YAML 최상위가 사전이 아님: {path}")
    return data


def crate_inner_from_config(crate_cfg: dict[str, Any]) -> tuple[float, float, float]:
    return (float(crate_cfg["inner_x_m"]), float(crate_cfg["inner_y_m"]), float(crate_cfg["depth_m"]))


def mount_cfg(cam_cfg: dict[str, Any], robot: str) -> dict[str, Any]:
    robots = cam_cfg.get("robots", {})
    if robot not in robots:
        raise LayoutError(f"crate_cam.yaml에 {robot} 없음: {sorted(robots)}")
    return robots[robot]["mount"]


def camera_pose_seat(cam_cfg: dict[str, Any], robot: str) -> np.ndarray:
    """T_seat_optical (4×4). crate_cam.yaml의 장착값 그대로."""
    return pose_from_config(mount_cfg(cam_cfg, robot))


def check_mount_args(cam_cfg: dict[str, Any], robot: str, mast_height: float | None,
                     mast_side: int | None, tol: float = 1e-6) -> tuple[float, int]:
    """인자와 YAML 장착값 대조. 반환 (마스트 높이 = eye z, 측면 = eye y 부호).

    mast_height/mast_side가 None이면 YAML 값을 쓴다. 다르면 LayoutError (YAML에 넣을 값 안내).
    """
    eye = camera_pose_seat(cam_cfg, robot)[:3, 3]
    yaml_h = float(eye[2])
    yaml_side = 1 if eye[1] >= 0 else -1
    problems = []
    if mast_height is not None and abs(mast_height - yaml_h) > tol:
        new_eye = [float(eye[0]), float(eye[1]), float(mast_height)]
        problems.append(f"--mast-height {mast_height} ≠ crate_cam.yaml {robot} eye z {yaml_h} "
                        f"→ YAML을 eye_m: {new_eye}로 바꾸거나 --cam-yaml로 다른 파일을 주거나 --allow-yaml-mismatch")
    if mast_side is not None and int(mast_side) != yaml_side:
        problems.append(f"--mast-side {mast_side:+d} ≠ crate_cam.yaml {robot} eye y 부호 {yaml_side:+d} "
                        f"→ YAML의 eye_m y 부호를 바꿀 것")
    if problems:
        raise LayoutError("; ".join(problems))
    return yaml_h, yaml_side


# ---------------------------------------------------------------------------
# 상자·상판·마스트 (seat 또는 base 기준)
# ---------------------------------------------------------------------------
def seat_in_base(p: SceneParams) -> np.ndarray:
    """T_base_seat. crate_pose.yaml base_to_crate_seat에 넣을 값 (회전 없음)."""
    t = np.eye(4)
    t[:3, 3] = [p.body_center_x + p.crate_offset_x, 0.0, p.mir_top + p.module_h + p.floor_thickness]
    return t


def module_box(p: SceneParams) -> Box:
    """상단 컨베이어 모듈 (base 기준). MiR 차체 윗면 위, 차체와 같은 바닥 면적."""
    return Box("crate_module", (p.body_center_x, 0.0, p.mir_top + p.module_h / 2),
               (MIR_BODY_LEN, MIR_BODY_WID, p.module_h))


def crate_boxes(p: SceneParams) -> list[Box]:
    """상자 판 5개 (seat 기준). 안쪽 바닥 윗면 = z 0, 벽 안쪽 면 = ±inner/2, 벽 윗면 = 깊이."""
    ix, iy, depth = p.inner
    ox, oy = p.outer_xy
    tx, ty = p.wall_thickness
    if tx <= 0 or ty <= 0:
        raise LayoutError(f"바깥 치수 {p.outer_xy}가 안쪽 치수 {p.inner[:2]}보다 커야 함")
    ft = p.floor_thickness
    return [
        Box("floor", (0.0, 0.0, -ft / 2), (ox, oy, ft)),
        Box("wall_px", (ix / 2 + tx / 2, 0.0, depth / 2), (tx, oy, depth)),
        Box("wall_nx", (-ix / 2 - tx / 2, 0.0, depth / 2), (tx, oy, depth)),
        Box("wall_py", (0.0, iy / 2 + ty / 2, depth / 2), (ix, ty, depth)),
        Box("wall_ny", (0.0, -iy / 2 - ty / 2, depth / 2), (ix, ty, depth)),
    ]


def rim_corners(p: SceneParams) -> dict[str, np.ndarray]:
    """테두리 윗면 모서리 (seat 기준): inner·outer 각 4점, floor = 안쪽 바닥 4점."""
    ix, iy, depth = p.inner
    ox, oy = p.outer_xy

    def four(hx: float, hy: float, z: float) -> np.ndarray:
        return np.array([[sx * hx, sy * hy, z] for sx in (-1, 1) for sy in (-1, 1)])

    return {"floor": four(ix / 2, iy / 2, 0.0), "rim_inner": four(ix / 2, iy / 2, depth),
            "rim_outer": four(ox / 2, oy / 2, depth)}


def mast_boxes(p: SceneParams) -> list[Box]:
    """마스트 기둥·받침·카메라 몸체 (seat 기준).

    기둥: 카메라 바로 바깥쪽(벽에서 먼 쪽)에, 상판 윗면(z = −바닥 두께)부터 카메라 높이 + 2 cm까지.
    받침: 기둥 → 카메라 몸체 뒷면.
    카메라 몸체: D435 외형, 앞면 중심 = 광학 중심, 광학 프레임과 같은 회전.
    """
    t = camera_pose_seat(p.cam_cfg, p.robot)
    eye, r = t[:3, 3], t[:3, :3]
    w, h, d = D435_BODY
    body_center = eye - r[:, 2] * (d / 2)  # 앞면이 광학 중심
    side = 1.0 if eye[1] >= 0 else -1.0
    s = p.mast_size
    # 카메라 몸체의 가장 바깥 Y + 기둥 반폭 → 기둥 중심 (몸체와 겹치지 않게)
    body = Box("camera_body", tuple(body_center), (w, h, d), tuple(map(tuple, r)))
    outer_y = float(np.max(side * body.corners()[:, 1])) * side
    pole_y = outer_y + side * s / 2
    z0 = -p.floor_thickness
    z1 = float(eye[2]) + 0.02
    pole = Box("pole", (float(eye[0]), pole_y, (z0 + z1) / 2), (s, s, z1 - z0))
    bracket_len = abs(pole_y - float(body_center[1]))
    bracket = Box("bracket", (float(eye[0]), (pole_y + float(body_center[1])) / 2, float(eye[2]) + 0.0125 + 0.005),
                  (s, bracket_len, 0.010))
    return [pole, bracket, body]


def seat_to_base_points(p: SceneParams, pts: np.ndarray) -> np.ndarray:
    t = seat_in_base(p)
    return np.asarray(pts) @ t[:3, :3].T + t[:3, 3]


def inside_mir_footprint(p: SceneParams, pts_base: np.ndarray, tol: float = 1e-9) -> bool:
    """점들이 MiR 차체 바닥 면적(XY) 안에 있는지 (base 기준)."""
    pts = np.asarray(pts_base)
    dx = np.abs(pts[:, 0] - p.body_center_x)
    dy = np.abs(pts[:, 1])
    return bool(np.all(dx <= MIR_BODY_LEN / 2 + tol) and np.all(dy <= MIR_BODY_WID / 2 + tol))


# ---------------------------------------------------------------------------
# 카메라 (USD Camera ↔ 핀홀)
# ---------------------------------------------------------------------------
def optical_to_usd_camera(t_seat_optical: np.ndarray) -> np.ndarray:
    """T_seat_optical → T_seat_usdcam (USD Camera prim의 seat 기준 자세)."""
    t = np.array(t_seat_optical, dtype=float, copy=True)
    t[:3, :3] = t[:3, :3] @ _OPT_TO_USD
    return t


def usd_camera_to_optical(t_seat_usdcam: np.ndarray) -> np.ndarray:
    t = np.array(t_seat_usdcam, dtype=float, copy=True)
    t[:3, :3] = t[:3, :3] @ _OPT_TO_USD  # 대각 ±1 행렬은 자기 자신의 역
    return t


@dataclass(frozen=True)
class Lens:
    focal_length: float  # mm (USD focalLength)
    h_aperture: float  # mm
    v_aperture: float  # mm (정사각 픽셀: h_aperture × H / W)
    width: int
    height: int


def lens_for_hfov(width: int, height: int, hfov_deg: float, h_aperture: float = H_APERTURE_MM) -> Lens:
    """수평 화각에 맞는 USD 렌즈. Isaac RTX는 정사각 픽셀이므로 세로 화각은 영상 비율로 정해진다."""
    focal = (h_aperture / 2) / math.tan(math.radians(hfov_deg) / 2)
    return Lens(focal, h_aperture, h_aperture * height / width, int(width), int(height))


def intrinsics_from_lens(lens: Lens) -> Intrinsics:
    """USD 렌즈 → 핀홀 K. 픽셀 (0, 0) 중심 = 좌표 0 (CameraInfo 규칙)이므로 주점은 (W−1)/2, (H−1)/2."""
    f = lens.focal_length / lens.h_aperture * lens.width
    return Intrinsics(lens.width, lens.height, f, f, (lens.width - 1) / 2, (lens.height - 1) / 2)


def intrinsics_from_cam_cfg(cam_cfg: dict[str, Any]) -> tuple[Lens, Intrinsics]:
    i = cam_cfg["intrinsics"]
    lens = lens_for_hfov(int(i["width"]), int(i["height"]), float(i["hfov_deg"]))
    return lens, intrinsics_from_lens(lens)


# ---------------------------------------------------------------------------
# 딸기 배치
# ---------------------------------------------------------------------------
def parse_berries(spec: str, n_zones: int) -> list[int]:
    """"2,12,7" → [2, 12, 7]. 같은 구역을 여러 번 쓰면 쌓기. 빈 문자열 = 없음."""
    spec = (spec or "").strip()
    if not spec:
        return []
    out = []
    for tok in spec.split(","):
        tok = tok.strip()
        if not tok:
            continue
        z = int(tok)
        if not 0 <= z < n_zones:
            raise LayoutError(f"구역 번호 {z}가 범위 밖 (0~{n_zones - 1})")
        out.append(z)
    return out


def berry_spawn_points(zone_centers: dict[int, tuple[float, float]], berries: list[int],
                       base_z: float = 0.05, stack_dz: float = 0.045) -> list[tuple[int, np.ndarray]]:
    """구역별 떨어뜨릴 위치 (seat 기준). 같은 구역 k번째는 stack_dz × k만큼 위에서."""
    seen: dict[int, int] = {}
    out = []
    for z in berries:
        k = seen.get(z, 0)
        seen[z] = k + 1
        cx, cy = zone_centers[z]
        out.append((z, np.array([cx, cy, base_z + stack_dz * k])))
    return out


# ---------------------------------------------------------------------------
# 미리 채운 상자 샘플 (--prefill)
# ---------------------------------------------------------------------------
# 이름 → 층 목록. 층 = (그 층 자리 중 채우는 비율, 채우는 X 범위 [u0, u1], u = 0은 −X 벽·1은 +X 벽)
PREFILL_PRESETS: dict[str, tuple[tuple[float, tuple[float, float]], ...]] = {
    "floor70": ((0.70, (0.0, 1.0)),),  # 바닥의 약 70 %가 가려짐
    "floor100": ((1.00, (0.0, 1.0)),),  # 바닥이 다 가려진 한 층
    "layer1_half2": ((1.00, (0.0, 1.0)), (0.50, (0.0, 1.0))),  # 한 층 + 2층 절반
    "slope": ((1.00, (0.0, 0.75)), (1.00, (0.0, 0.40))),  # −X 쪽은 2층, +X 쪽은 바닥이 보임
}
PREFILL_LEVELS = 3  # 한 층을 3번에 나눠 떨어뜨린다 (육각 격자 3색 = 같은 높이끼리는 서로 안 닿음)


def prefill_points(inner_xy: tuple[float, float], preset: str, seed: int = 0, pitch: float = 0.036,
                   jitter: float = 0.005, margin: float = 0.030, base_z: float = 0.030,
                   level_dz: float = 0.055) -> list[np.ndarray]:
    """미리 채울 딸기 중심 위치 (seat 기준, 아래 층부터). 같은 preset·seed면 같은 결과.

    한 층 = 간격 pitch 육각 격자 (벽에서 margin 안쪽) + 칸마다 반경 jitter 안에서 흔듦. 위층은 아래층의 골 위로 반 칸 옮긴다.
    시작할 때 딸기끼리 겹치면 물리가 튀므로, 육각 격자를 3색으로 나눠 색마다 level_dz씩 높이를 달리한다.
    같은 높이의 딸기는 pitch·√3 − 2·jitter 이상 떨어져 있어 (기본 52 mm = 딸기 최대 길이) 서로 닿지 않고,
    level_dz(55 mm)는 누운 딸기의 최대 세로 크기(약 52 mm)보다 크다. 물리를 돌리면 아래부터 차례로 내려앉는다.
    """
    if preset not in PREFILL_PRESETS:
        raise LayoutError(f"--prefill은 {sorted(PREFILL_PRESETS)} 중 하나: {preset!r}")
    if not (pitch > 0 and jitter >= 0 and margin >= 0 and level_dz > 0):
        raise LayoutError("pitch·level_dz는 양수, jitter·margin은 0 이상")
    hx, hy = inner_xy[0] / 2 - margin, inner_xy[1] / 2 - margin
    if hx <= 0 or hy <= 0:
        raise LayoutError(f"margin {margin}이 상자 안쪽 {inner_xy}보다 큼")
    rng = np.random.default_rng(seed)
    row_dy = pitch * math.sqrt(3) / 2
    n_rows = int(2 * hy / row_dy) + 1
    n_cols = int(2 * hx / pitch) + 1
    x0, y0 = -(n_cols - 1) * pitch / 2, -(n_rows - 1) * row_dy / 2
    out: list[np.ndarray] = []
    for layer, (fraction, (u0, u1)) in enumerate(PREFILL_PRESETS[preset]):
        sx, sy = (pitch / 2, row_dy / 3) if layer % 2 else (0.0, 0.0)  # 위층은 아래층의 골 위
        for row in range(n_rows):
            for col in range(n_cols):
                x = x0 + col * pitch + (pitch / 2 if row % 2 else 0.0) + sx  # 홀수 줄은 반 칸 옆
                y = y0 + row * row_dy + sy
                q = col - (row - (row & 1)) // 2  # 육각 격자 축 좌표 → (q − row) % 3 = 이웃끼리 다른 3색
                level = PREFILL_LEVELS * layer + (q - row) % 3
                jr, ja = jitter * math.sqrt(rng.random()), rng.uniform(0, 2 * math.pi)  # 반경 jitter 원 안
                dx, dy = jr * math.cos(ja), jr * math.sin(ja)
                keep = rng.random() < fraction  # 난수는 자리마다 같은 수만큼 뽑는다 (preset끼리 자리 일치)
                u = (x + inner_xy[0] / 2) / inner_xy[0]
                if keep and u0 <= u <= u1 and abs(x) <= hx + 1e-9 and abs(y) <= hy + 1e-9:
                    out.append(np.array([x + dx, y + dy, base_z + level_dz * level]))
    out.sort(key=lambda v: v[2])
    return out


def nearest_zone(zone_centers: dict[int, tuple[float, float]], x: float, y: float) -> int:
    """(x, y)에 가장 가까운 구역 중심의 번호 (떨어뜨린 구역 기록용)."""
    return min(zone_centers, key=lambda k: (zone_centers[k][0] - x) ** 2 + (zone_centers[k][1] - y) ** 2)


def zone_of_point(zone_cells: dict[int, tuple[float, float, float, float]], x: float, y: float) -> int:
    """점 (x, y)가 들어 있는 구역. zone_cells = {id: 측정 창 [xmin, xmax, ymin, ymax]} (Rect.as_list). 없으면 −1."""
    for zid, (x0, x1, y0, y1) in zone_cells.items():
        if x0 <= x <= x1 and y0 <= y <= y1:
            return zid
    return -1
