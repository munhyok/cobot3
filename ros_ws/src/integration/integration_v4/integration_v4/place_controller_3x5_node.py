"""3 × 5 높이맵 방식 적재 노드 (place_controller_node 의 대체). 2026-12-18.

ros_ws/src/djshs2017 의 strawberry_crate(손목 D455 높이맵 · 15구역 장부 · 적재 확인)와 strawberry_place(놓기 순서:
촬영 자세 → 측정 → 구역 예약 → 이송 → 2단 하강 → 조금만 벌리기 → 상승)를 통합 스택의 같은 자리에 끼운다.

바깥에서 보는 인터페이스는 place_controller_node 와 같다 (/motion/place_berry, /motion/place_target,
/adapter/arm_joint_target, /adapter/gripper_joint_target, DROPPED_IN_TRANSIT 응답).

물리 버전으로 한 것:
    - 구역 높이    : 손목 D455 컬러·깊이 영상으로 잰다 (CrateMeasurementSession). 정답값은 쓰지 않는다
    - 상자 자세    : 촬영 자세에서 OpenCV 초록 테두리 검출 + 깊이 (crate_depth_finder.detect_green_crate_pose_3d)
    - 팔 현재 자세 : /joint_states 의 측정값
    - 낙과 감지    : 패드 눌림 변화만 본다 (/sim/berry_holding 은 use_sim_holding=true 일 때만)
    - 닿는 구역    : 그 자리의 상자 자세로 도달 표를 만들어 닿지 않는 구역은 후보에서 뺀다

⚠ 통합 배치에서는 상자 중심이 팔에서 0.94 m 라 15구역 중 팔 쪽 두 열(6구역)만 닿는다 (기울임 35° 까지).
   strawberry_place 단독 데모는 0.69 m 에서 15구역 전부.

integration_v3 의 같은 파일을 옮긴 것. v4 에서 달라진 점:
    - 적재 팀 코드를 ros_ws/src/djshs2017 (복사본) 에서 읽는다
    - 팔·집게 동작의 보간과 대기는 노드 시계로 잰다 (use_sim_time 이면 시뮬레이션 시간).
      측정 묶음의 프레임 나이·안정 판정은 조원이 맞춘 대로 실제 시계 그대로다 (strawberry_crate 가 잰다)
"""

from __future__ import annotations

import dataclasses
import math
import os
from pathlib import Path
import sys
import time
from typing import Optional

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger

from integration_v4.crate_depth_finder import detect_green_crate_pose_3d
from integration_v4.place_controller_node import PlaceControllerNode
from integration_v4.sim_state import wait_clock_started

SHOOT_EYES = ((-0.40, 0.0, 0.50),)  # strawberry_place/isaac/place_demo_logic.CAMERA_SHOOT_EYES 와 같은 값
SHOOT_TARGET = (-0.123, 0.0, 0.0)


def find_repo(hint: str = '') -> Path:
    cands = [hint, os.environ.get('COBOT3_DIR', ''), *[str(p) for p in Path(__file__).resolve().parents],
             str(Path.home() / 'cobot3'), str(Path.home() / 'Desktop' / 'cobot3')]
    for c in cands:
        if c and (Path(c) / 'ros_ws' / 'src' / 'djshs2017' / 'strawberry_place').is_dir():
            return Path(c)
    raise RuntimeError('cobot3 저장소를 찾지 못함 (repo_dir 파라미터 또는 COBOT3_DIR 로 지정)')


def seat_pose(x: float, y: float, z: float, yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    t = np.eye(4)
    t[:3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    t[:3, 3] = [x, y, z]
    return t


def away_yaw(yaw: float, center_xy) -> float:
    """상자 긴 변 방향(yaw, 180° 대칭)을 '팔에서 멀어지는 쪽이 +X' 가 되게 고른다 (팔이 상자 −X 끝 쪽)."""
    d = np.array([math.cos(yaw), math.sin(yaw)])
    return yaw if float(d @ np.asarray(center_xy, dtype=float)[:2]) >= 0.0 else yaw + math.pi


def sample_path(q0: np.ndarray, q_path, duration: float, hz: float):
    """경유점을 지나는 관절 경로를 시간 간격 1/hz 로 나눈다 (경로 길이 기준, 시작·끝 속도 0 인 5차 곡선)."""
    pts = [np.asarray(q0, dtype=float)] + [np.asarray(q, dtype=float) for q in q_path]
    seg = np.array([float(np.max(np.abs(b - a))) for a, b in zip(pts[:-1], pts[1:])])
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(cum[-1])
    n = max(1, int(round(max(duration, 0.0) * hz)))
    for i in range(1, n + 1):
        t = i / n
        d = t * t * t * (10.0 + t * (-15.0 + 6.0 * t)) * total
        k = min(int(np.searchsorted(cum, d, side='right')) - 1, len(seg) - 1)
        a = 0.0 if seg[k] <= 1e-12 else (d - cum[k]) / seg[k]
        yield pts[k] + (pts[k + 1] - pts[k]) * min(max(a, 0.0), 1.0)


class Place3x5Node(PlaceControllerNode):
    """PlaceControllerNode 의 구독·발행·낙과 감지를 그대로 쓰고, 놓기(_on_place)만 3 × 5 방식으로 바꾼다."""

    def __init__(self, **kwargs) -> None:
        super().__init__(**kwargs)
        self.declare_parameter('repo_dir', '')
        self.declare_parameter('depth_min_m', 0.35)  # 이보다 가까운 깊이(집게·쥔 딸기)는 버린다. 실제 D455 한계는 0.52
        self.declare_parameter('use_sim_holding', False)  # true 면 낙과 감지에 시뮬 정답(/sim/berry_holding)을 쓴다
        self.declare_parameter('speed_scale', 1.0)  # 구간 시간 = 계획 시간 / speed_scale
        self.declare_parameter('settle_tol_rad', 0.035)
        # 놓을 때 벌리는 각도. strawberry_place 기본은 0.99 rad 인데, 통합 시뮬(run_full_cycle_sim)의 집게 잠금은
        # 열림 명령이 0.85 rad 미만일 때만 풀린다 → 0.99 로는 집게가 안 열려 딸기를 쥔 채 올라갔다가 공중에서 떨궜다
        self.declare_parameter('release_finger_rad', 0.80)
        self.declare_parameter('open_confirm_timeout_sec', 5.0)  # 집게가 실제로 벌어지기를 기다리는 한도
        # 측정 한 묶음의 프레임 수. strawberry_crate 기본은 5 (30 fps 기준). 통합 시뮬은 손목 카메라가 0.6 Hz 라 2 로 줄인다
        self.declare_parameter('measure_group_frames', 2)
        self._use_sim_holding = bool(self.get_parameter('use_sim_holding').value)
        self._depth_min = float(self.get_parameter('depth_min_m').value)
        self._speed_scale = max(0.1, float(self.get_parameter('speed_scale').value))
        self._settle_tol = float(self.get_parameter('settle_tol_rad').value)
        self._release_finger = float(self.get_parameter('release_finger_rad').value)
        self._open_timeout = float(self.get_parameter('open_confirm_timeout_sec').value)
        self._group_frames = max(1, int(self.get_parameter('measure_group_frames').value))

        repo = find_repo(str(self.get_parameter('repo_dir').value))
        place_pkg = repo / 'ros_ws' / 'src' / 'djshs2017' / 'strawberry_place'
        crate_pkg = repo / 'ros_ws' / 'src' / 'djshs2017' / 'strawberry_crate'
        for p in (place_pkg, crate_pkg):
            if str(p) not in sys.path:
                sys.path.insert(0, str(p))
        import strawberry_crate.core.camera_model as cam_mod
        import strawberry_crate.core.crate_measurement as meas_mod
        import strawberry_crate.core.floor_plane as floor_mod
        import strawberry_crate.core.zone_book as book_mod
        import strawberry_crate.core.zone_selector as sel_mod
        from strawberry_crate.crate_setup import load_crate_setup
        import strawberry_place.core.arm_kinematics as kin_mod
        import strawberry_place.core.collision_world as col_mod
        import strawberry_place.core.place_path as path_mod
        import strawberry_place.core.place_sequence as seq_mod
        import strawberry_place.core.reachability as reach_mod
        self.m_cam, self.m_meas, self.m_floor, self.m_book, self.m_sel = cam_mod, meas_mod, floor_mod, book_mod, sel_mod
        self.m_col, self.m_path, self.m_seq, self.m_reach = col_mod, path_mod, seq_mod, reach_mod
        self._arm_model = kin_mod.ArmModel.load(place_pkg / 'config' / 'arm_m0609_rg2_cutter.yaml')
        self._setup = load_crate_setup(crate_pkg / 'config', 'robot_a')
        self._stations: dict[str, dict] = {}
        self._task_seq = 0

        class _Seq(seq_mod.PlaceSequence):
            """촬영 자세에서 검출한 상자 자세로 놓기를 계획한다 (접근은 공칭 자세로)."""

            def _plan(self, run, pose, world, measured):
                pose2 = np.asarray(self.services.crate_pose(), dtype=float)
                self._pose_ref = pose2
                world2 = self.world_factory(pose2) if self.world_factory else None
                return super()._plan(run, pose2, world2, measured)

            def _pose_moved(self, a, b):
                return super()._pose_moved(getattr(self, '_pose_ref', a), b)

        self._Seq = _Seq
        # 도달 표: 상자 자세가 1 cm · 1.5° 안에서 같으면 다시 만들지 않는다 (검출 자세가 매번 조금씩 흔들린다).
        # 경계에서 판정이 달라져도 놓기 계획이 실패하면 PlaceSequence 가 그 구역을 빼고 다시 예약한다
        self._reach_cache = reach_mod.ReachCache(self._build_reach, pos_tol=0.010, rot_tol_deg=1.5, size=8)
        self.create_subscription(String, '/sim/exchange_status', self._on_exchange_3x5, 10, callback_group=self._cb)
        c = self._setup.crate
        self.get_logger().info(
            f'place_controller_3x5 시작: 구역 {len(self._setup.grid.zones)}개 (3 × 5), 상자 안쪽 '
            f'{c.inner_x:.3f} × {c.inner_y:.3f} × {c.depth:.3f} m, depth_min={self._depth_min:.2f} m, '
            f'낙과 감지={"시뮬 정답 + 패드" if self._use_sim_holding else "패드 눌림만"}')

    # ------------------------------------------------------------------ 도달 표
    def _build_reach(self, pose: np.ndarray):
        """닿는 구역 표. 먼 구역을 먼저 거른다: 수직(0°)과 최대 기울기 어느 쪽으로도 대기 자세 IK 가 안 풀리면
        중간 기울기도 풀리지 않는 것으로 보고 건너뛴다 (실패하는 IK 가 가장 오래 걸린다. 전수 검사는 20 s)."""
        R, arm, crate, grid = self.m_reach, self._arm_model, self._setup.crate, self._setup.grid
        world = self.m_col.CollisionWorld(arm, self.m_col.crate_boxes(pose, crate.inner_x, crate.inner_y, crate.depth))
        p = R.ReachParams()
        axis_yaw = 0.0 if grid.open_axis == 'x' else math.pi / 2
        away = R.tilt_direction(pose, axis_yaw)
        tilts = sorted(p.tilt_options)
        ends = [tilts[0]] + ([tilts[-1]] if away is not None and len(tilts) > 1 else [])

        def is_free(q) -> bool:
            return not world.check(q, with_berry=False, tool_margin=0.003, released=True)

        zones = []
        for i, z in enumerate(grid.zones):
            quick = False
            for tilt in ends:
                for extra in p.yaw_options:
                    hover = R.tool_tilt_pose(pose, z.center, p.z_hover, axis_yaw + extra, tilt, away, p.tilt_shift)
                    if R.solve_ik(arm, hover, R.default_seeds(hover)).success:
                        quick = True
                        break
                if quick:
                    break
            zones.append(R.reach_zone(arm, pose, i, z.center, axis_yaw, p, is_free) if quick
                         else R.ZoneReach(i, False, reason='IK_HOVER'))
        return R.ReachTable(tuple(zones))

    # ------------------------------------------------------------------ 구독
    def _on_sim_holding(self, msg: Bool) -> None:
        if self._use_sim_holding:
            super()._on_sim_holding(msg)

    def _on_exchange_3x5(self, msg: String) -> None:
        raw = msg.data.strip()
        lid, st = (raw.split(':', 1) + [''])[:2] if ':' in raw else ('front', raw)
        lid, st = lid.strip().lower(), st.strip().upper()
        if st == 'DONE' and lid in self._stations:
            old = self._stations.pop(lid)
            self.get_logger().info(f'[3x5][{lid}] 상자 교환 완료 → 장부·기준 측정을 지운다 '
                                   f'(이전 상자 적재 {old["book"].status().loaded_count}개)')

    # ------------------------------------------------------------------ 상자별 상태
    def _station(self, lid: str) -> dict:
        st = self._stations.get(lid)
        if st is None:
            setup = self._setup
            sel = setup.selector_cfg
            side = sel['robots']['robot_a']
            selector = self.m_sel.ZoneSelector.for_robot(
                setup.grid, int(side['camera_side']), int(side['arm_side']),
                self.m_sel.params_from_config(sel), bool(sel.get('far_column_first', False)))
            self._task_seq += 1
            st = {'book': self.m_book.ZoneBook('robot_a', selector, time.monotonic), 'session': None,
                  'last_zone': -1, 'crate_id': f'{lid}-{self._task_seq:04d}', 'z_meas': None, 'z_off': 0.0}
            self._stations[lid] = st
        return st

    # ------------------------------------------------------------------ 놓기
    def _on_place(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        wait_clock_started(self._now, rclpy.ok)
        with self._lock:
            q_cur = None if self._current_arm is None else self._current_arm.copy()
            slot_xyz = None if self._target_xyz is None else self._target_xyz.copy()
            pad_ref = float(self._current_pad_comp)
        if q_cur is None or slot_xyz is None:
            res.success, res.message = False, 'NO_JOINT_STATES_OR_PLACE_TARGET'
            return res
        lid = 'back' if float(slot_xyz[0]) < 0.0 else 'front'
        log = self.get_logger()
        drop_state: dict = {'lost_since': None}
        guard = (pad_ref, drop_state)

        def dropped(tag: str, reason: str) -> Trigger.Response:
            log.warn(f'[3x5][{lid}] 이송 중 딸기 탈락 감지 ({tag}: {reason}) → 놓기 중단, 그리퍼 개방')
            self._call_release()
            res.success, res.message = False, f'DROPPED_IN_TRANSIT({tag}:{reason})'
            return res

        # 0. 통로 안에서 접고 → 돌고 → 상자를 보는 자세로 (place_controller_node 와 같은 순서. 좁은 통로에서 검증된 경로)
        transit = self._transit_by_loader[lid]
        q_pull = np.array([float(q_cur[0]), math.radians(-45.0), math.radians(115.0), 0.0, math.radians(60.0),
                           math.radians(90.0)])
        q_turn = q_pull.copy()
        q_turn[0] = q_pull[0] + ((float(transit[0]) - q_pull[0] + math.pi) % (2.0 * math.pi) - math.pi)
        q_transit = q_turn + ((transit - q_turn + math.pi) % (2.0 * math.pi) - math.pi)
        for tag, a, b, dur in (('PULL_BACK', q_cur, q_pull, 1.2), ('CENTER_TURN', q_pull, q_turn, 1.8),
                               ('TRANSIT', q_turn, q_transit, 1.4)):
            ok, why = self._ramp(a, b, min_dur=dur, speed_rad_s=self._carry_spd_rad, drop_guard=guard)
            if not ok:
                return dropped(tag, why)

        # 1. 3 × 5 놓기 순서
        st = self._station(lid)
        self._task_seq += 1
        task_id = f'{lid}-task-{self._task_seq:04d}'
        services = _Services(self, st, lid)
        executor = _RosExecutor(self, guard)
        crate = self._setup.crate
        arm = self._arm_model
        params = self.m_path.PlaceParams(crate_depth=crate.depth, plant_clearance=None, retreat=0.02,
                                         release_finger_joint=self._release_finger)
        shoot = self.m_reach.ShootParams(eyes=SHOOT_EYES, target=SHOOT_TARGET)
        seq = self._Seq(arm, services, executor, params,
                        lambda pose: self.m_col.CollisionWorld(arm, self.m_col.crate_boxes(pose, crate.inner_x, crate.inner_y,
                                                                                         crate.depth)),
                        shoot=shoot, on_step=lambda name: log.info(f'[3x5][{lid}] {name}'))
        t0 = time.monotonic()
        try:
            out = seq.run(task_id)
        except Exception as e:  # noqa: BLE001
            log.error(f'[3x5][{lid}] 놓기 중 예외: {e!r}')
            res.success, res.message = False, f'PLACE_3X5_ERROR: {e!r}'
            return res
        if executor.dropped:
            return dropped(executor.dropped_at, executor.dropped)
        bs = st['book'].status()
        fill = 'nan' if math.isnan(bs.fill_ratio) else f'{bs.fill_ratio:.3f}'
        steps = ' → '.join(out.steps)
        if out.success:
            res.success = True
            res.message = (f'PLACED_3X5 zone={out.zone_id} loaded={bs.loaded_count} fill={fill} '
                           f'blind={out.blind} replans={out.replans}')
            log.info(f'[3x5][{lid}] 놓기 완료: 구역 {out.zone_id}, 장부 {bs.loaded_count}개, 채움 비율 {fill}, '
                     f'{time.monotonic() - t0:.1f} s | {steps}')
        else:
            res.success = False
            res.message = f'{out.error_code}: {out.message}'
            log.warn(f'[3x5][{lid}] 놓기 실패 {out.error_code}: {out.message} | {steps}')
            if not out.holding_berry:
                self._call_release()
        return res


class _RosExecutor:
    """PlaceSequence 의 ArmExecutor: 계획된 관절 경유점을 50 Hz 로 나눠 /adapter/arm_joint_target 에 보낸다."""

    def __init__(self, node: Place3x5Node, guard) -> None:
        self.node, self.guard = node, guard
        self.released = False
        self.dropped = ''
        self.dropped_at = ''
        self.q_cmd: Optional[np.ndarray] = None
        self.n_moves = 0

    def _measured(self) -> np.ndarray:
        with self.node._lock:
            return self.node._current_arm.copy()

    def current_joints(self):
        return self._measured()

    def _lost(self, tag: str) -> bool:
        if self.released or self.dropped:
            return bool(self.dropped)
        hit, why = self.node._check_drop(self.guard[0], self.guard[1])
        if hit:
            self.dropped, self.dropped_at = why, tag
        return hit

    def _move(self, q_path, duration: float) -> bool:
        n = self.node
        self.n_moves += 1
        tag = f'MOVE_{self.n_moves}'
        q0 = self._measured() if self.q_cmd is None else self.q_cmd
        dt = 1.0 / n._hz
        t0 = n._now()
        for i, q in enumerate(sample_path(q0, q_path, duration / n._speed_scale, n._hz), start=1):
            if self._lost(tag):
                return False
            n._publish_arm(q)
            self.q_cmd = q
            n._sleep(t0 + i * dt - n._now())  # 시작 시각 기준 (스텝마다 쉬면 시계 갱신 간격만큼 밀린다)
        goal = np.asarray(q_path[-1], dtype=float)
        n._wait_settled(goal, tol_rad=0.02, timeout_s=3.0)
        err = float(np.max(np.abs(self._measured() - goal)))
        if err > n._settle_tol:
            n.get_logger().warn(f'[3x5] 관절이 목표에 닿지 못함 (최대 오차 {math.degrees(err):.1f}°)')
            return False
        return True

    def move_joints(self, q_path, duration: float) -> bool:
        return self._move(q_path, duration)

    def move_linear(self, q_path, duration: float, tcp_speed: float) -> bool:
        return self._move(q_path, duration)

    def _state(self) -> str:
        n = self.node
        with n._lock:
            f, pad, q = float(n._current_finger), float(n._current_pad_comp), n._current_arm.copy()
        z = float(n._arm_model.fk(q)[2, 3])
        return f'집게 {f:.3f} rad, 패드 눌림 {pad * 1000:.2f} mm, 파지점 높이 z={z:.3f} m'

    def gripper(self, mode: str, finger_joint) -> bool:
        """집게를 벌린다. 놓을 때(release)는 명령만 보내고 넘어가지 않고, /joint_states 로 집게가 실제로
        벌어진 것을 확인한 뒤에 돌아간다 (확인 없이 0.3 s 뒤 상승해서 딸기를 쥔 채 올라갔다가 공중에서 떨궜다, 12-18).

        통합 시뮬에서는 목표 0.80 rad 를 보내도 집게가 잠금 한계(닫힌 각 − 0.5°)에서 멈춘 것이 기록됐다.
        그래서 집게가 움직이지 않으면 명령을 0.15 rad 씩 더 낮추고(최저 0.0), 원하는 벌림에 닿으면 그 각도로 되돌려 붙든다.
        """
        n = self.node
        log = n.get_logger()
        release = mode == 'release' and finger_joint is not None
        target = float(finger_joint) if release else 0.0
        with n._lock:
            start = float(n._current_finger)
        if release:
            log.info(f'[3x5] 놓기: 집게 벌림 시작 → 목표 {target:.2f} rad | {self._state()}')
        steps = max(1, int(round(0.3 * n._hz)))
        for i in range(1, steps + 1):
            n._gripper_pub.publish(Float64(data=start + (target - start) * i / steps))
            n._sleep(1.0 / n._hz)
        self.released = True
        if not release:
            return True
        t0 = t_step = n._now()
        cmd, opened = target, False
        while n._now() - t0 < n._open_timeout:
            n._gripper_pub.publish(Float64(data=cmd))
            with n._lock:
                f = float(n._current_finger)
            if f <= target + 0.03:
                opened = True
                break
            if n._now() - t_step > 0.4 and cmd > 0.0:
                cmd, t_step = max(0.0, cmd - 0.15), n._now()
            n._sleep(0.02)
        n._gripper_pub.publish(Float64(data=target))
        msg = (f'[3x5] 놓기: 집게 벌림 {"확인" if opened else "미확인(시간 초과)"} {n._now() - t0:.1f} s, '
               f'열린 명령 {cmd:.2f} rad | {self._state()}')
        (log.info if opened else log.warn)(msg)
        return True

    def wait(self, seconds: float) -> None:
        n = self.node
        end = n._now() + max(float(seconds), 0.0)
        while n._now() < end:
            if self._lost('WAIT'):
                return
            n._sleep(0.02)

    def stop(self) -> None:
        self.node._publish_arm(self._measured())


class _Services:
    """PlaceSequence 의 PlaceServices: 상자 자세 = 카메라 검출, 측정 = 손목 D455, 구역 = strawberry_crate 장부."""

    def __init__(self, node: Place3x5Node, st: dict, lid: str) -> None:
        self.node, self.st, self.lid = node, st, lid
        cx, cy, cz = node._crate_center_by_loader[lid]
        yaw = away_yaw(0.0, (cx, cy))
        self.nominal = (float(cx), float(cy), float(cz))
        self.pose_meas = seat_pose(cx, cy, st['z_meas'] if st['z_meas'] is not None else cz, yaw)  # 측정에 쓰는 자세
        self._last_stamp = 0.0
        self.detected = False

    # ---- 자세
    def crate_pose(self) -> np.ndarray:
        """놓기에 쓰는 자세 = 측정 자세 + 기준 측정에서 본 바닥 높이 어긋남."""
        pose = self.pose_meas.copy()
        pose[2, 3] += float(self.st['z_off'])
        return pose

    def _detect(self) -> None:
        n = self.node
        snap = n._snapshot_depth_and_tf()
        with n._lock:
            rgb = n._latest_rgb
        if snap is None or rgb is None:
            n.get_logger().warn(f'[3x5][{self.lid}] 상자 검출에 쓸 영상·TF 가 없음 → 공칭 자세 사용')
            return
        depth, (fx, fy, cx, cy), t_base_cam = snap
        det = detect_green_crate_pose_3d(bgr=rgb[0], depth_m=depth, fx=fx, fy=fy, cx=cx, cy=cy, T_base_cam=t_base_cam,
                                         expected_center_xyz=self.nominal, draw_debug=True)
        if det is None:
            n.get_logger().warn(f'[3x5][{self.lid}] 초록 상자 미검출 → 공칭 자세 사용')
            return
        c = det['center_xyz']
        yaw = away_yaw(float(det['yaw_rad']), c)
        if self.st['z_meas'] is None:
            self.st['z_meas'] = float(c[2])
        self.pose_meas = seat_pose(float(c[0]), float(c[1]), float(self.st['z_meas']), yaw)
        self.detected = True
        dbg = det.get('debug_bgr')
        if dbg is not None:
            n._publish_debug_bgr(dbg)
        n.get_logger().info(
            f'[3x5][{self.lid}] 상자 검출: 중심 ({c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f}), 방향 {math.degrees(yaw):+.1f}°, '
            f'크기 {det["size_xy"][0]:.3f} × {det["size_xy"][1]:.3f} m')

    # ---- 영상
    def _frame(self):
        n = self.node
        deadline = time.monotonic() + 1.5
        while True:
            with n._lock:
                d, rgb = n._latest_depth, n._latest_rgb
            if d is not None and rgb is not None and d[2] > self._last_stamp:
                break
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.01)
        snap = n._snapshot_depth_and_tf()
        if snap is None:
            return None
        self._last_stamp = d[2]
        depth_m, _intr, t_base_cam = snap
        depth = np.asarray(depth_m, dtype=np.float64).copy()
        if rgb[0].shape[:2] != depth.shape:
            return None
        finite = np.isfinite(depth)
        near = finite & (depth < n._depth_min)
        depth[~finite | near | (depth <= 0.0) | (depth > 3.0)] = np.nan
        return n.m_meas.Frame(stamp=time.monotonic(), depth=depth, rgb=rgb[0][..., ::-1].copy(),
                              t_seat_cam=np.linalg.inv(self.pose_meas) @ t_base_cam, self_mask=near)

    def _session(self):
        n, st = self.node, self.st
        if st['session'] is not None:
            st['session'].get_frame = self._frame
            return st['session']
        with n._lock:
            intr, d = n._intrinsics, n._latest_depth
        if intr is None or d is None:
            return None
        h, w = d[0].shape
        cam = n.m_cam.CameraModel(n.m_cam.Intrinsics(w, h, intr[0], intr[1], intr[2], intr[3]),
                                  n.m_cam.look_at(SHOOT_EYES[0], SHOOT_TARGET))
        setup = n._setup
        g = n._group_frames  # 통합 시뮬의 영상 주기가 길다 (0.6 Hz) → 묶음을 줄이고 프레임 나이 허용을 늘린다
        mp = dataclasses.replace(setup.measure_params, group_frames=g, min_valid_frames=min(g, setup.measure_params.min_valid_frames),
                                 max_frame_age=4.0 * g, stable_window=2.0)
        st['session'] = n.m_meas.CrateMeasurementSession(
            camera=cam, grid=setup.grid, segmenter=setup.segmenter(cam), clock=time.monotonic, sleep=time.sleep,
            get_frame=self._frame, get_state=lambda: n.m_meas.RobotState(True, True, True), params=mp,
            # 상자 자세를 카메라 검출로 잡으므로 바닥·벽 어긋남 허용값을 넓힌다 (끝 벽의 홈 9.5 mm 포함)
            floor_params=n.m_floor.FloorCheckParams(max_offset=0.030, max_tilt_deg=3.0, max_wall_offset=0.030,
                                                    max_wall_angle_deg=3.0))
        return st['session']

    # ---- PlaceServices
    def measure(self, task_id: str):
        n, st, M = self.node, self.st, self.node.m_seq.Measurement
        log = n.get_logger()
        self._detect()
        sess = self._session()
        if sess is None:
            return M(False, 'CAMERA_INVALID', '카메라 영상·내부 파라미터 없음')
        reason = n.m_meas.PRE_SELECT if sess.ready else n.m_meas.BASELINE
        target = st['last_zone'] if sess.ready else -1
        t_meas = time.monotonic()
        r = sess.measure(reason, target_zone=target, request_id=task_id, crate_id=st['crate_id'])
        for k in range(2):  # 딸기가 아직 구르는 중이면(연속 두 묶음이 다름) 잠깐 기다렸다가 다시 잰다
            if not (r.success and r.uncertain and reason == n.m_meas.PRE_SELECT):
                break
            log.info(f'[3x5][{self.lid}] 측정이 불안정 → 다시 잰다 ({k + 1}/2)')
            n._sleep(1.0)
            r = sess.measure(reason, target_zone=-1, request_id=f'{task_id}-r{k + 1}', crate_id=st['crate_id'])
        if not r.success:
            log.warn(f'[3x5][{self.lid}] 측정 {reason} 실패: {r.error_code} {r.message}')
            return M(False, r.error_code, r.message)
        if reason == n.m_meas.BASELINE:
            st['z_off'] = float(sess.baseline.plane.offset)
        peak = np.asarray(r.zone_height, dtype=float)
        mean = np.asarray(r.zone_mean_height, dtype=float)
        book = st['book']
        book.update_map(n.m_book.map_view(r.stamp, st['crate_id'], reason, r.valid, r.uncertain, peak, mean,
                                          zone_state=r.zone_state, grid_hash=n._setup.grid.grid_hash))
        if target >= 0:
            st['last_zone'] = -1
            if book.apply_verification(task_id, st['crate_id'], r.placement_result):
                log.warn(f'[3x5][{self.lid}] 적재 확인: 구역 {target} 에 놓은 딸기가 상자에 없음 → 적재 수를 하나 줄임')
        # 이 자리에서 닿지 않는 구역은 후보에서 뺀다 (적재 로봇이 설 때마다 상자 자세가 조금씩 다르다)
        pose = self.crate_pose()
        t_reach = time.monotonic()
        builds = n._reach_cache.builds
        table = n._reach_cache.get(pose)
        reach_note = (f'새로 계산 {time.monotonic() - t_reach:.1f} s' if n._reach_cache.builds > builds else '재사용')
        book.unreachable.clear()
        book.unreachable.update(table.unreachable_ids)
        log.info(
            f'[3x5][{self.lid}] 측정 {reason}{" (불안정)" if r.uncertain else ""}: 구역 최고 높이(mm) '
            f'{[None if np.isnan(v) else round(float(v) * 1000) for v in peak]}, 바닥 어긋남 {st["z_off"] * 1000:+.1f} mm, '
            f'닿는 구역 {list(table.reachable_ids)} ({reach_note}), 측정 {time.monotonic() - t_meas:.1f} s'
            + (f', 직전 구역 {target} = {r.placement_result} (본 구역 {r.detected_zone_index})' if target >= 0 else ''))
        return M(True)

    def reserve(self, task_id: str, allow_blind: bool):
        R = self.node.m_seq.Reservation
        r = self.st['book'].reserve(self.st['crate_id'], task_id, allow_blind=allow_blind)
        if not r.success:
            return R(False, error_code=r.error_code, message=r.message)
        return R(True, r.token, r.zone_id, tuple(r.place_point), float(r.grasp_height), float(r.yaw), bool(r.blind),
                 message=r.message)

    def release(self, token: str, unreachable: bool) -> None:
        self.st['book'].release(token, unreachable)

    def commit(self, token: str, result: str) -> None:
        placed = result == self.node.m_seq.PLACED
        r = self.st['book'].commit(token, self.node.m_book.OCCUPIED if placed else self.node.m_book.QUARANTINED)
        if r.success and placed:
            self.st['last_zone'] = int(r.zone_id)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Place3x5Node()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
