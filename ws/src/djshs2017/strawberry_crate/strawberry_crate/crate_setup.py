"""설정 폴더(config/) → 측정에 필요한 객체들 (ROS 없음).

노드(crate_height_mapper)와 테스트가 같은 방법으로 설정을 읽게 한다.

    load_crate_setup(config_dir, robot)
        crate_type.yaml      → 상자 치수
        zones_<type>.yaml    → 구역 격자 (입력값으로 다시 계산해 확인, 상자 치수와도 대조)
        crate_cam.yaml       → 카메라 공칭 intrinsics·장착 자세, depth_scale
        crate_segmenter.yaml → 딸기 마스크 방식
        crate_measurement.yaml → 측정 흐름 파라미터
        zone_selector.yaml   → 로봇별 채우는 순서 (노드가 아닌 slot_manager에서 씀, 함께 읽어 둠)
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from .core.camera_model import CameraModel, Intrinsics, camera_from_config
from .core.crate_measurement import MeasureParams, measure_params_from_config
from .core.crate_segmenter import CrateSegmenter, SegmentModel, segmenter_from_config
from .core.types import CrateGeometry, ZoneGrid
from .core.zone_grid import ZONE_GRID_MISMATCH, ZoneGridError, load_zone_grid


def _read(path: Path) -> dict[str, Any]:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"YAML 최상위가 사전이 아님: {path}")
    return data


@dataclass(frozen=True)
class CrateSetup:
    robot: str
    crate_type: str
    crate: CrateGeometry
    grid: ZoneGrid
    camera_cfg: dict[str, Any]
    depth_scale: float
    segmenter_cfg: dict[str, Any]
    measure_params: MeasureParams
    selector_cfg: dict[str, Any]
    zones_path: Path

    def camera(self, intrinsics: Intrinsics | None = None) -> CameraModel:
        """intrinsics를 주면(실행 중 CameraInfo) 공칭값 대신 쓴다."""
        return camera_from_config(self.camera_cfg, self.robot, intrinsics)

    def segmenter(self, camera: CameraModel, berry_ids: tuple[int, ...] | None = None,
                  model: SegmentModel | None = None) -> CrateSegmenter:
        return segmenter_from_config(self.segmenter_cfg, camera, self.crate, berry_ids, model)


def load_crate_setup(config_dir: str | Path, robot: str, zones_file: str | None = None) -> CrateSetup:
    d = Path(config_dir)
    crate_cfg = _read(d / "crate_type.yaml")
    crate_type = str(crate_cfg["crate_type"])
    crate = CrateGeometry(float(crate_cfg["inner_x_m"]), float(crate_cfg["inner_y_m"]), float(crate_cfg["depth_m"]))
    zones_path = d / (zones_file or f"zones_{crate_type}.yaml")
    grid = load_zone_grid(zones_path)
    if grid.crate != crate:
        raise ZoneGridError(ZONE_GRID_MISMATCH,
                            f"{zones_path.name}의 상자 치수 {grid.crate} ≠ crate_type.yaml {crate} → 구역 YAML을 다시 만들 것")
    cam_cfg = _read(d / "crate_cam.yaml")
    if robot not in cam_cfg.get("robots", {}):
        raise ValueError(f"crate_cam.yaml에 {robot} 없음: {sorted(cam_cfg.get('robots', {}))}")
    return CrateSetup(
        robot=robot, crate_type=crate_type, crate=crate, grid=grid, camera_cfg=cam_cfg,
        depth_scale=float(cam_cfg.get("depth_scale", 0.001)),
        segmenter_cfg=_read(d / "crate_segmenter.yaml"),
        measure_params=measure_params_from_config(_read(d / "crate_measurement.yaml")),
        selector_cfg=_read(d / "zone_selector.yaml"),
        zones_path=zones_path,
    )
