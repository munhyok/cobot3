"""crate_measurement 단독 테스트 (설계 문서 5.1, 5.2, 5.4, 6.1).

가짜 시계 + 합성 프레임 공급기(World)로 ROS 없이 측정 흐름 전체를 돌린다.
프레임 하나를 가져올 때마다 시계가 1/30 s 흐른다 (30 fps). 깊이에는 D435 노이즈(k = 3)를 넣는다.
    python3 test/test_crate_measurement.py      # pytest 없이 실행
    python3 -m pytest test/test_crate_measurement.py -q
"""

from __future__ import annotations

import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, Path(__file__).resolve().parent):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402

from strawberry_crate.core.camera_model import CameraModel, Intrinsics, look_at  # noqa: E402
from strawberry_crate.core.crate_measurement import (  # noqa: E402
    BASELINE,
    POST_PLACE,
    PRE_SELECT,
    CrateMeasurementSession,
    Frame,
    MeasureParams,
    RobotState,
    measure_params_from_config,
)
from strawberry_crate.core.crate_segmenter import CrateSegmenter  # noqa: E402
from strawberry_crate.core.error_codes import (  # noqa: E402
    ARM_CLEARANCE_FAILED,
    BERRY_DROPPED,
    CAMERA_INVALID,
    CRATE_POSE_INVALID,
    HEIGHTMAP_UNCERTAIN,
    MOTION_LOCKED,
)
from strawberry_crate.core.noise_model import apply_noise  # noqa: E402
from strawberry_crate.core.placement_verifier import (  # noqa: E402
    NOT_FOUND,
    OCCUPIED,
    ROLLED,
    UNCERTAIN,
)
from strawberry_crate.core.types import CrateGeometry, GripperFootprint  # noqa: E402
from strawberry_crate.core.zone_grid import generate_zone_grid  # noqa: E402
from synthetic_scene import Berry, CrateScene, berry_on, calyx_of, render_rgb  # noqa: E402

CRATE = CrateGeometry(0.570, 0.370, 0.100)
GRID = generate_zone_grid(CRATE, GripperFootprint(0.0736, 0.0428))
CAM = CameraModel(Intrinsics.from_fov(848, 480, 69.4, 42.5), look_at((0.0, 0.225, 0.6), (0.0, 0.0, 0.0)))
SEG = CrateSegmenter("hsv", CAM, CRATE)
TARGET = 7
CAM2 = CAM.with_pose(look_at((0.04, 0.20, 0.62), (0.01, 0.0, 0.0)))  # 조금 다른 촬영 자세
HELD = Berry((-0.15, 0.05, 0.30), (0.02, 0.018, 0.018), kind="held")  # 카메라와 상자 사이에 매달린 쥔 딸기 (그림자는 상자 밖)
BLOCK = Berry((0.0, 0.0, 0.25), (0.16, 0.12, 0.05), color=(0.6, 0.6, 0.6), kind="arm")  # 상자를 넓게 가리는 팔


def _c(zid):
    return GRID.zones[zid].center


def _with_calyx(bs):
    out = []
    for b in bs:
        out += [b, calyx_of(b)]
    return tuple(out)


EXISTING = _with_calyx([berry_on(*_c(2), 0.030, 0.040, 0.4), berry_on(*_c(12), 0.033, 0.045, 2.0)])
NEW_AT = {z: _with_calyx([berry_on(*_c(z), 0.028, 0.036, 0.7)]) for z in (TARGET, 8, 13)}


class World:
    """가짜 시계·카메라·로봇 상태. scene(w)/rgb_scene(w)/state(w)는 w.t(시각), w.n(프레임 번호)으로 장면을 정한다."""

    def __init__(self, seed: int = 0, crate: CrateScene | None = None) -> None:
        self.t = 100.0
        self.n = 0
        self.rng = np.random.default_rng(seed)
        self.crate = crate or CrateScene()
        self.scene = lambda w: ()
        self.rgb_scene = None
        self.state = lambda w: RobotState(True, True)
        self.cam = lambda w: CAM  # 프레임을 찍는 카메라 (자세 포함)
        self.send_pose = False  # True면 Frame.t_seat_cam을 채운다
        self.self_mask = None
        self.camera_on = True
        self.frame_delay = 0.0
        self.depth_dropout = 0.0
        self._cache: dict = {}

    def clock(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        self.t += dt

    def _render(self, objs):
        cam = self.cam(self)
        key = (id(cam), tuple(objs))
        if key not in self._cache:
            self._cache[key] = render_rgb(cam, self.crate, key[1], rng=np.random.default_rng(len(self._cache)))
        return self._cache[key]

    def get_frame(self) -> Frame | None:
        self.t += 1 / 30
        self.n += 1
        if not self.camera_on:
            return None
        rgb, depth, _ = self._render(self.scene(self))
        if self.rgb_scene is not None:
            rgb = self._render(self.rgb_scene(self))[0]
        d = apply_noise(depth, rng=self.rng)
        if self.depth_dropout:
            d[self.rng.random(d.shape) < self.depth_dropout] = np.nan
        pose = self.cam(self).t_seat_cam if self.send_pose else None
        return Frame(self.t - self.frame_delay, d, rgb, t_seat_cam=pose, self_mask=self.self_mask)

    def get_state(self) -> RobotState:
        return self.state(self)

    def session(self, **params) -> CrateMeasurementSession:
        return CrateMeasurementSession(CAM, GRID, SEG, self.clock, self.sleep, self.get_frame, self.get_state,
                                       MeasureParams(**params))


def _ready_world(scene=EXISTING, seed=0):
    """T0(빈 상자) 후 scene을 놓고 한 번 잰 (world, session)."""
    w = World(seed)
    s = w.session()
    assert s.measure(BASELINE).success
    w.scene = lambda _w: scene
    s.notify_placement()  # 사람이 기존 딸기를 넣은 상황
    r = s.measure(PRE_SELECT)
    assert r.success and not r.uncertain and r.placement_result == "", r.message
    return w, s


def test_baseline_makes_ready():
    w = World(1)
    s = w.session()
    t0 = w.t
    r = s.measure(BASELINE, request_id="req-1", crate_id="c1")
    assert r.success and s.ready and r.valid and not r.uncertain and r.error_code == ""
    assert r.request_id == "req-1" and r.crate_id == "c1" and r.mask_source == "hsv"
    assert np.all(np.abs(r.zone_height) < 0.003) and not r.zone_state.any()
    assert np.all(r.zone_mean_height < 1e-9)
    assert r.berry_instance_count == 0
    assert w.t - t0 < 0.4  # 묶음 두 개 (약 0.33 s)


def test_shifted_crate_is_not_ready():
    w = World(2, CrateScene(dx=0.010))
    s = w.session()
    r = s.measure(BASELINE)
    assert not r.success and r.error_code == CRATE_POSE_INVALID and not s.ready, r.message
    r2 = s.measure(PRE_SELECT)
    assert not r2.success and r2.error_code == CRATE_POSE_INVALID and "READY" in r2.message


def test_pre_select_always_measures_fresh():
    """딸기를 들고 올 때마다 새로 잰다 (저장된 높이맵을 다시 쓰지 않는다)."""
    w, s = _ready_world()
    n0 = w.n
    r = s.measure(PRE_SELECT, request_id="again")
    assert r.success and not r.reused and r.request_id == "again" and w.n >= n0 + 10
    assert abs(r.zone_height[2] - 0.030) < 0.005 and r.berry_instance_count == 2
    assert r.zone_mean_height[2] > 0.002 and r.zone_mean_height[TARGET] < 1e-9


def test_pre_select_verifies_previous_placement():
    """다음 딸기를 들고 왔을 때의 측정으로 직전에 놓은 딸기를 확인한다."""
    for scene, status, zone in ((NEW_AT[TARGET], OCCUPIED, TARGET), (NEW_AT[8], ROLLED, 8), ((), NOT_FOUND, -1)):
        w, s = _ready_world(seed=3)
        w.scene = lambda w_, extra=scene: EXISTING + extra
        r = s.measure(PRE_SELECT, TARGET)
        assert r.success and r.placement_result == status and r.detected_zone_index == zone, (status, r)
        if status == NOT_FOUND:
            assert r.error_code == BERRY_DROPPED and r.rise_volume < 3e-6
        else:
            assert r.rise_volume > 5e-6
        assert s.latest_valid()  # 이번 측정이 다음 비교 기준으로 저장됨


def test_arm_stops_late():
    w, s = _ready_world()
    t_stop = w.t + 1.0
    w.state = lambda w_: RobotState(True, True, arm_stopped=w_.t >= t_stop)
    w.scene = lambda w_: EXISTING + NEW_AT[TARGET]
    r = s.measure(PRE_SELECT, TARGET)
    assert r.success and r.placement_result == OCCUPIED and r.detected_zone_index == TARGET, r.message
    assert w.t >= t_stop


def test_arm_never_stops():
    w, s = _ready_world()
    w.state = lambda w_: RobotState(True, True, arm_stopped=False)
    t0 = w.t
    r = s.measure(POST_PLACE, TARGET)
    assert not r.success and r.error_code == ARM_CLEARANCE_FAILED and "촬영 자세" in r.message
    assert 3.0 <= w.t - t0 < 3.2
    assert not s.latest_valid()  # 적재 후 측정 실패 → 비교 기준 무효


def test_held_berry_in_view_does_not_block():
    """쥔 딸기가 영상에 들어와 있어도 잰다. 상자를 넓게 가리면 무효, 치우면 다시 성공."""
    w, s = _ready_world()
    w.scene = lambda w_: EXISTING + (HELD,)
    r = s.measure(PRE_SELECT)
    assert r.success and not r.uncertain and abs(r.zone_height[2] - 0.030) < 0.005, r.message
    w.scene = lambda w_: EXISTING + (BLOCK,)
    r = s.measure(PRE_SELECT)
    assert not r.success and r.error_code == ARM_CLEARANCE_FAILED, r
    n0 = w.n  # 묶음 두 개 동안만 가렸다 빠지면 측정 성공
    w.scene = lambda w_: EXISTING + ((BLOCK,) if w_.n < n0 + 10 else ())
    r = s.measure(PRE_SELECT)
    assert r.success and not r.uncertain


def test_frame_pose_replaces_nominal_camera():
    """프레임에 실린 카메라 자세(FK)로 역투영한다. 공칭 자세와 달라도 결과가 같다."""
    w = World(7)
    w.cam, w.send_pose = (lambda w_: CAM2), True
    s = w.session()
    assert s.measure(BASELINE).success
    w.scene = lambda w_: EXISTING
    r = s.measure(PRE_SELECT)
    assert r.success and abs(r.zone_height[2] - 0.030) < 0.005 and abs(r.zone_height[12] - 0.033) < 0.005
    # 자세를 안 실으면 공칭 자세(CAM)로 역투영 → 다른 카메라로 찍은 영상이라 엉뚱한 결과 (실패하거나 높이가 틀림)
    w.send_pose = False
    bad = s.measure(PRE_SELECT)
    assert not bad.success or abs(bad.zone_height[2] - 0.030) > 0.005 or bad.zone_state.any()


def test_camera_moving_during_group_is_invalid():
    w = World(8)
    w.send_pose = True
    s = w.session()
    assert s.measure(BASELINE).success
    w.cam = lambda w_: CAM if w_.n % 2 else CAM2  # 프레임마다 자세가 바뀜 = 팔이 움직이는 중
    r = s.measure(PRE_SELECT)
    assert not r.success and r.error_code == CAMERA_INVALID and "움직임" in r.message


def test_self_mask_from_frame_is_applied():
    w, s = _ready_world()
    yy, xx = np.mgrid[0:480, 0:848]
    w.self_mask = np.ones((480, 848), dtype=bool)  # 영상 전체가 자기 몸 → 상자를 다 가림
    r = s.measure(PRE_SELECT)
    assert not r.success and r.error_code == ARM_CLEARANCE_FAILED
    w.self_mask = (xx > 800) & (yy > 440)  # 구석의 작은 영역만
    assert s.measure(PRE_SELECT).success


def test_mir_not_stopped_is_motion_locked():
    w, s = _ready_world()
    w.state = lambda w_: RobotState(False, True)
    r = s.measure(PRE_SELECT, timeout_sec=0.5)
    assert not r.success and r.error_code == MOTION_LOCKED


def _bounce(start_n, until_n=None):
    """새 딸기가 묶음(5프레임)마다 12 mm 떴다 앉음. until_n 이후 멈춤."""
    def scene(w_):
        moving = until_n is None or w_.n < until_n
        z = 0.012 if moving and ((w_.n - start_n) // 5) % 2 == 0 else 0.0
        return EXISTING + _with_calyx([berry_on(*_c(TARGET), 0.028, 0.036, 0.7, z_base=z)])
    return scene


def test_settling_berry_becomes_stable():
    w, s = _ready_world()
    n0 = w.n
    w.scene = _bounce(n0, until_n=n0 + 15)  # 세 번째 묶음(프레임 10~14)까지 떠 있음
    r = s.measure(POST_PLACE, TARGET)
    assert r.success and not r.uncertain and r.placement_result == OCCUPIED, r.message
    assert w.n - n0 >= 25  # 멈춘 뒤 묶음 두 개를 보고서야 안정 판정


def test_never_stable_is_heightmap_uncertain():
    w, s = _ready_world()
    w.scene = _bounce(w.n)
    t0 = w.t
    r = s.measure(POST_PLACE, TARGET)
    assert r.success and r.uncertain and r.error_code == HEIGHTMAP_UNCERTAIN, r
    assert 1.0 <= w.t - t0 < 1.4
    assert not s.latest_valid()  # 불안정한 측정은 비교 기준으로 쓰지 않음


def test_camera_failures():
    w, s = _ready_world()
    w.camera_on = False
    assert s.measure(PRE_SELECT).error_code == CAMERA_INVALID
    w.camera_on, w.frame_delay = True, 1.0
    assert s.measure(PRE_SELECT).error_code == CAMERA_INVALID
    w.frame_delay, w.depth_dropout = 0.0, 0.7
    r = s.measure(PRE_SELECT)
    assert r.error_code == CAMERA_INVALID and "유효 깊이" in r.message, r.message
    w.depth_dropout = 0.0
    assert s.measure(PRE_SELECT).success


def test_post_place_occupied_rolled_not_found():
    for scene, status, zone in ((NEW_AT[TARGET], OCCUPIED, TARGET), (NEW_AT[8], ROLLED, 8), ((), NOT_FOUND, -1)):
        w, s = _ready_world(seed=3)
        w.scene = lambda w_, extra=scene: EXISTING + extra
        r = s.measure(POST_PLACE, TARGET)
        assert r.success and r.placement_result == status and r.detected_zone_index == zone, (status, r)
        if status == NOT_FOUND:
            assert r.error_code == BERRY_DROPPED
        assert s.latest_valid()


def test_verify_without_valid_previous_measurement():
    w, s = _ready_world(seed=6)
    s.notify_mir_moved()
    w.scene = lambda w_: EXISTING + NEW_AT[TARGET]
    r = s.measure(POST_PLACE, TARGET)
    assert r.success and r.placement_result == UNCERTAIN and "MiR 이동" in r.message
    assert s.latest_valid()  # 새 측정은 저장됨


def test_crate_exchange_clears_baseline():
    w, s = _ready_world()
    s.notify_crate_exchanged()
    assert not s.ready and s.latest is None
    assert s.measure(PRE_SELECT).error_code == CRATE_POSE_INVALID


def test_invalid_requests_and_config():
    w = World()
    s = w.session()
    for call in (lambda: s.measure("NOW"), lambda: s.measure(POST_PLACE, 15), lambda: s.measure(POST_PLACE),
                 lambda: MeasureParams(group_frames=2), lambda: MeasureParams(pose_tol_m=0),
                 lambda: measure_params_from_config({"max_age": 30.0}),
                 lambda: measure_params_from_config({"timeout": 1})):
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("잘못된 입력을 받아들임")
    import yaml
    cfg = yaml.safe_load((PKG_ROOT / "config" / "crate_measurement.yaml").read_text(encoding="utf-8"))
    assert measure_params_from_config(cfg) == MeasureParams()
    assert measure_params_from_config({"group_frames": 7}).group_frames == 7


def _run_all() -> int:
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL {name}: {e!r}")
    print(f"\n{len(tests) - failed}/{len(tests)} 통과")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(_run_all())
