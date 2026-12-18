"""손목 D455 영상으로 상자를 재는 측정 (place_demo.py --measure camera). 2026-12-18.

DemoServices 는 구역 높이를 "놓은 딸기의 정답 자세" 로 만든다. 여기서는 그 대신 팔 손목 카메라의 컬러·깊이 영상을
Isaac 에서 실제로 렌더링해서 strawberry_crate 의 측정 흐름(CrateMeasurementSession: 5프레임 묶음, 안정화, 바닥 평면,
딸기 마스크, 구역 높이, 적재 확인)에 그대로 넣는다. 정답값은 비교 기록(compare)에만 쓰고 제어에는 쓰지 않는다.

    카메라 자세 : 손목(link_6) 자세 × 장착 변환(T_link6_cam, 시작할 때 USD 에서 한 번 읽는 보정값)
    자기 가림   : depth_min 보다 가까운 픽셀(집게·쥔 딸기)은 측정 실패로 둔다. D455 는 0.52 m 보다 가까우면 못 잰다
    깊이 잡음   : 표준편차 = depth_noise × (z / 0.5 m)²  (스테레오 깊이 오차는 거리 제곱에 비례)
    기준 측정   : 상자를 처음 볼 때(빈 상자) BASELINE, 그 뒤로는 PRE_SELECT + 직전에 놓은 구역의 적재 확인

⚠ 상자 자세(crate_pose)는 아직 정답값이다 (카메라 검출은 다음 단계).
쓰는 법: SimulationApp 을 띄우고 place_isaac.configure(...) 를 부른 뒤에 import 한다.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from pxr import UsdGeom

import place_demo_logic as L
import place_isaac as P
from strawberry_crate.core.camera_model import CameraModel, Intrinsics, look_at
from strawberry_crate.core.crate_measurement import BASELINE, PRE_SELECT, CrateMeasurementSession, Frame, RobotState
from strawberry_crate.core.floor_plane import FloorCheckParams
from strawberry_crate.core.zone_book import OCCUPIED, QUARANTINED, map_view
from strawberry_crate.crate_setup import load_crate_setup
from strawberry_place.core.place_sequence import PLACED, Measurement

CAMERA_REL = "angle_bracket/realsense_d455/RSD455/Camera_OmniVision_OV9782_Color"
USD_TO_OPTICAL = np.diag([1.0, -1.0, -1.0, 1.0])  # USD 카메라(−z 앞, +y 위) → 광학 프레임(z 앞, y 아래)


class WristCamera:
    """손목 D455 컬러 카메라의 컬러·깊이 영상 (848 × 480). 깊이는 컬러에 정렬된 것으로 본다 (같은 렌즈에서 렌더링)."""

    def __init__(self, sim, size=(848, 480), depth_min: float = 0.35, depth_max: float = 3.0,
                 depth_noise: float = 0.001, seed: int = 0) -> None:
        import omni.replicator.core as rep
        self.sim = sim
        self.path = f"{P.ROBOT}/{CAMERA_REL}"
        prim = sim.stage.GetPrimAtPath(self.path)
        if not prim.IsValid():
            raise RuntimeError(f"손목 카메라가 없음: {self.path}")
        cam = UsdGeom.Camera(prim)
        w, h = size
        f = float(cam.GetFocalLengthAttr().Get()) / float(cam.GetHorizontalApertureAttr().Get()) * w  # 정사각 픽셀
        self.intrinsics = Intrinsics(w, h, f, f, (w - 1) / 2, (h - 1) / 2)
        self.t_link6_cam = np.linalg.inv(sim.link6()) @ P.world_matrix(sim.stage, self.path) @ USD_TO_OPTICAL
        self.depth_min, self.depth_max, self.depth_noise = float(depth_min), float(depth_max), float(depth_noise)
        self.rng = np.random.default_rng(seed)
        self._rp = rep.create.render_product(self.path, (w, h))
        self._rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self._depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        self._rgb.attach([self._rp])
        self._depth.attach([self._rp])
        self.last_raw: tuple[np.ndarray, np.ndarray] | None = None
        for _ in range(8):  # 렌더러 준비
            P.simulation_app.update()

    def pose_in_arm(self) -> np.ndarray:
        """팔 베이스 ← 카메라 광학 프레임."""
        return self.sim.link6() @ self.t_link6_cam

    def warm(self, n: int = 3) -> None:
        for _ in range(n):
            P.simulation_app.update()

    def grab(self):
        """(rgb uint8 (H, W, 3), depth m (H, W) NaN = 실패, self_mask) 또는 None (영상이 아직 없음)."""
        self.sim.run(1.0 / 30.0)
        P.simulation_app.update()
        rgb, depth = self._rgb.get_data(), self._depth.get_data()
        w, h = self.intrinsics.width, self.intrinsics.height
        if rgb is None or depth is None or np.shape(depth) != (h, w) or np.shape(rgb)[:2] != (h, w):
            return None
        rgb = np.asarray(rgb)[..., :3].copy()
        d = np.asarray(depth, dtype=np.float64).copy()
        self.last_raw = (rgb, d.copy())
        if self.depth_noise > 0:
            d += self.rng.normal(0.0, 1.0, d.shape) * self.depth_noise * (d / 0.5) ** 2
        near = np.isfinite(d) & (d < self.depth_min)
        d[~np.isfinite(d) | near | (d > self.depth_max)] = np.nan
        return rgb, d, near


class CameraServices(P.DemoServices):
    """DemoServices 와 같되 측정만 손목 카메라로 한다."""

    def __init__(self, sim, placed_centers, crate_path=None, depth_min: float = 0.35, depth_noise: float = 0.001,
                 dump_dir: str | Path | None = None, name: str = "A") -> None:
        self.session = None
        super().__init__(sim, placed_centers, crate_path)
        self.name = name
        self.cam = WristCamera(sim, depth_min=depth_min, depth_noise=depth_noise)
        setup = load_crate_setup(P.CRATE_PKG / "config", "robot_a")
        nominal = CameraModel(self.cam.intrinsics, look_at(L.LONG_SHOOT_EYES[0], (0.0, 0.0, 0.0)))
        self.session = CrateMeasurementSession(
            camera=nominal, grid=setup.grid, segmenter=setup.segmenter(nominal), clock=lambda: self.sim.time,
            sleep=self.sim.run, get_frame=self._frame, get_state=lambda: RobotState(True, True, True),
            params=setup.measure_params,
            # 실제 상자(호태식 모델)의 끝 벽은 평면이 아니라 가운데가 9.5 mm 들어간 홈이다 (12-18 카메라 측정으로 확인).
            # 기본 허용값 5 mm 로는 빈 상자 점검이 CRATE_POSE_INVALID 로 떨어져서 15 mm 로 넓힌다
            floor_params=FloorCheckParams(max_wall_offset=0.015))
        self.last_zone = -1  # 직전에 놓은 구역 (다음 측정에서 적재 확인)
        self.compare: list[dict] = []
        self.dump_dir = Path(dump_dir) if dump_dir else None
        self.n_measure = 0
        self._last_frame = None

    # ---- 영상
    def _frame(self):
        got = self.cam.grab()
        if got is None:
            return None
        rgb, depth, near = got
        t_seat_cam = np.linalg.inv(self.crate_pose()) @ self.cam.pose_in_arm()
        self._last_frame = (rgb, depth)
        return Frame(stamp=self.sim.time, depth=depth, rgb=rgb, t_seat_cam=t_seat_cam, self_mask=near)

    def _dump(self, tag: str) -> None:
        if self.dump_dir is None or self._last_frame is None:
            return
        try:
            from PIL import Image
            self.dump_dir.mkdir(parents=True, exist_ok=True)
            rgb, depth = self._last_frame
            Image.fromarray(rgb).save(self.dump_dir / f"{tag}_rgb.png")
            d = np.nan_to_num(depth, nan=0.0)
            Image.fromarray(np.clip((d - 0.3) / 0.5 * 255, 0, 255).astype(np.uint8)).save(self.dump_dir / f"{tag}_depth.png")
            i = self.cam.intrinsics
            np.savez_compressed(self.dump_dir / f"{tag}.npz", rgb=rgb, depth=depth, t_arm_cam=self.cam.pose_in_arm(),
                                t_arm_seat_truth=self.crate_pose(), k=np.array([i.fx, i.fy, i.cx, i.cy]))
        except Exception as e:  # noqa: BLE001
            print(f"    [카메라] 영상 저장 실패: {e!r}")

    # ---- PlaceServices
    def _publish(self, reason: str) -> None:
        """정답값으로 높이맵을 만들지 않는다. 장부에는 카메라로 잰 것만 들어간다 (measure)."""

    def measure(self, task_id: str) -> Measurement:
        s = self.session
        reason = PRE_SELECT if s.ready else BASELINE
        target = self.last_zone if s.ready else -1
        self.cam.warm()
        r = s.measure(reason, target_zone=target, request_id=task_id, crate_id=P.CRATE_ID)
        self.n_measure += 1
        self._dump(f"{self.name}_{self.n_measure:03d}_{reason}")
        truth_peak, _ = L.zone_heights(self.placed_centers(self.crate_pose()), P.FRUIT_RADIUS, self.cells,
                                       min_fill_height=0.008)
        row = {"task": task_id, "reason": reason, "success": bool(r.success), "error_code": r.error_code,
               "message": r.message, "uncertain": bool(r.uncertain), "target_zone": target,
               "placement_result": r.placement_result, "detected_zone": r.detected_zone_index,
               "truth_peak_mm": [round(v * 1000, 1) for v in truth_peak]}
        self.compare.append(row)
        if not r.success:
            print(f"    [카메라 측정] {reason} 실패: {r.error_code} {r.message}")
            return Measurement(False, r.error_code, r.message)
        peak, mean = np.asarray(r.zone_height, float), np.asarray(r.zone_mean_height, float)
        row["camera_peak_mm"] = [None if np.isnan(v) else round(float(v) * 1000, 1) for v in peak]
        row["unknown_zones"] = [int(i) for i in np.flatnonzero(np.asarray(r.zone_state) == 1)]
        diff = [abs(float(c) - t) * 1000 for c, t in zip(peak, truth_peak) if not np.isnan(c)]
        row["max_abs_diff_mm"] = round(max(diff), 1) if diff else None
        self.last_heights = ([float(v) for v in peak], [float(v) for v in mean])
        self.book.update_map(map_view(r.stamp, P.CRATE_ID, reason, r.valid, r.uncertain, peak, mean,
                                      zone_state=r.zone_state, grid_hash=self.grid.grid_hash))
        if target >= 0:
            self.last_zone = -1
            if self.book.apply_verification(task_id, P.CRATE_ID, r.placement_result):
                print(f"    [적재 확인] 구역 {target} 에 놓은 딸기가 상자에 없음 → 적재 수를 하나 줄임")
            elif r.placement_result not in ("", "OCCUPIED"):
                print(f"    [적재 확인] 구역 {target}: {r.placement_result} → 구역 {r.detected_zone_index}")
        print(f"    [카메라 측정] {reason}{' (불안정)' if r.uncertain else ''}: 정답과 최대 차이 {row['max_abs_diff_mm']} mm, "
              f"모르는 구역 {row['unknown_zones']}" + (f", 직전 구역 {target} = {r.placement_result}" if target >= 0 else ""))
        for w in self.book.warnings:
            print(f"    [장부] {w}")
        self.book.warnings.clear()
        return Measurement(True)

    def commit(self, token: str, result: str) -> None:
        r = self.book.commit(token, OCCUPIED if result == PLACED else QUARANTINED)
        if r.success and result == PLACED:
            self.last_zone = int(r.zone_id)
