"""Y자 컨베이어 상자 교환대 Isaac Sim 물리 구동 드라이버 (front / back 듀얼 로더 대응).

isaac_ws/world/y_station/y_station_sim.py (ExchangeController, TransferCoordinator)와
isaac_ws/world/y_station/docking.py (DockingController)를 그대로 재사용해:
  1. 정밀 도킹 (±3 mm, ±0.5°)
  2. PhysxSurfaceVelocityAPI 벨트 표면 속도 구동 (deck/stem/pivot/a_out/b_feed/b_store)
  3. 피벗 턴테이블 회전 (0° -> -30° 가지 A 배출 -> +30° 가지 B 빈 상자 수령 -> 0° 복귀)
  4. 적재 로봇 덱 Lock FixedJoint 해제 / 새 빈 상자 재체결
  5. 벨트 가로줄(Slats) 시각 애니메이션 + 출차 후 가지 B 자동 REFILL
을 프레임 단위로 비동기 실행한다.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import Callable, Dict, Optional, Tuple

import numpy as np

SV_ENABLED = 'physxSurfaceVelocity:surfaceVelocityEnabled'
SV_VELOCITY = 'physxSurfaceVelocity:surfaceVelocity'


def _ensure_y_station_on_path(repo_dir: Path) -> None:
    ys_dir = str((repo_dir / 'isaac_ws' / 'world' / 'y_station').resolve())
    if ys_dir not in sys.path:
        sys.path.insert(0, ys_dir)


def _quat_wxyz_yaw(q) -> float:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class YStationConveyorDriver:
    """Isaac Sim 스테이지의 /World/YStation 물리 벨트·피벗·상자 Lock 제어기."""

    def __init__(
        self,
        stage,
        yinfo: dict,
        repo_dir: Path,
        belt_speed: Optional[float] = None,
        pivot_rate_deg_s: Optional[float] = None,
        on_crate_recycled: Optional[Callable[[str, float, float, float], None]] = None,
    ) -> None:
        _ensure_y_station_on_path(repo_dir)
        from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402
        from y_station_layout import YStationConfig, YStationLayout  # noqa: E402
        from y_station_sim import ExchangeController, Phase, TransferCoordinator  # noqa: E402

        self._Gf = Gf
        self._Usd = Usd
        self._UsdGeom = UsdGeom
        self._UsdPhysics = UsdPhysics
        self._Phase = Phase
        self._TransferCoordinator = TransferCoordinator

        self._stage = stage
        self._yinfo = yinfo
        self._on_crate_recycled = on_crate_recycled
        self._xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        self._crate_rbs: Dict[str, object] = {}
        self._pivot_lock_path = '/World/YStation/PivotLock'
        self._pivot_locked_crate: Optional[str] = None
        self._parked_empty_crates: List[str] = []

        # 팀원 기본값(isaac_ws/world/y_station/y_station_layout.py, y_station_usd.py) 그대로 사용:
        # 물리 재질(Belt 1.0/0.9, Crate 0.6/0.5, Wall 0.1/0.05), 상자 충돌체, 벨트 속도(0.25 m/s),
        # 피벗 속도(20 deg/s), 대기시간 및 안착 오차를 별도 덮어쓰지 않는다.
        cfg_dict = yinfo.get('layout', {}).get('config', {}) or {}
        cfg = YStationConfig()
        for k, v in cfg_dict.items():
            if hasattr(cfg, k):
                setattr(cfg, k, tuple(v) if isinstance(v, list) else v)
        if belt_speed is not None and float(belt_speed) > 0.0:
            cfg.belt_speed = float(belt_speed)
        if pivot_rate_deg_s is not None and float(pivot_rate_deg_s) > 0.0:
            cfg.pivot_rate_deg_s = float(pivot_rate_deg_s)
        self.layout = YStationLayout(cfg)

        st_info = yinfo['station']
        self.dock_pos = np.array(st_info['dock_pos'], dtype=float)
        self.dock_yaw_deg = float(st_info['dock_yaw_deg'])
        yaw0 = math.radians(self.dock_yaw_deg)
        self._yaw0 = yaw0
        self._R = np.array([[math.cos(yaw0), -math.sin(yaw0)], [math.sin(yaw0), math.cos(yaw0)]], dtype=float)

        self._belts: Dict[str, dict] = dict(st_info['belts'])
        self._pivot: dict = self._belts['pivot']
        self._crates: Dict[str, str] = dict(yinfo['crates'])
        self._crate_prims = {cid: stage.GetPrimAtPath(path) for cid, path in self._crates.items()}

        # 피벗 턴테이블 회전 중 상자 미끄러짐·틀어짐 방지용 임시 클램프 FixedJoint (인메모리 정의, 원본 USD 무수정)
        # collisionEnabled=True 필수: 해제 후에도 상자와 피벗 벨트 충돌이 유지되도록 한다.
        if self._pivot.get('prim') and stage.GetPrimAtPath(self._pivot['prim']).IsValid():
            plock = UsdPhysics.FixedJoint.Define(stage, self._pivot_lock_path)
            plock.CreateBody0Rel().SetTargets([self._pivot['prim']])
            plock.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.0))
            plock.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
            plock.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
            plock.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
            plock.CreateJointEnabledAttr(False)
            plock.CreateCollisionEnabledAttr(True)
            plock.CreateExcludeFromArticulationAttr(True)

        # 각 로더(front/back)의 덱 벨트, Lock prim, 현재 적재된 상자 ID 추적
        self._loader_deck: Dict[str, dict] = {}
        self._loader_lock: Dict[str, str] = {}
        self._loader_crate: Dict[str, str] = {}
        raw_loaders = yinfo.get('loaders') or {}
        if 'front' in raw_loaders:
            for lid, linfo in raw_loaders.items():
                if 'deck' in linfo:
                    self._loader_deck[lid] = linfo['deck']
                if 'lock' in linfo:
                    self._loader_lock[lid] = linfo['lock']
                if 'crate_id' in linfo:
                    self._loader_crate[lid] = linfo['crate_id']
        elif 'robot' in yinfo:
            self._loader_deck['front'] = yinfo['robot']['deck']
            self._loader_lock['front'] = yinfo['robot']['lock']
            self._loader_crate['front'] = yinfo.get('full_on_robot', 'full_0')

        # 슬랫(벨트 가로줄) 초기 위치 캐싱
        self._belt_v: Dict[str, float] = {}
        self._slat_x0: Dict[str, object] = {}
        self._slat_off: Dict[str, float] = {}
        for bname, binfo in self._belts.items():
            for sp in binfo.get('slats', []):
                p = stage.GetPrimAtPath(sp)
                if p.IsValid():
                    self._slat_x0[sp] = p.GetAttribute('xformOp:translate').Get()
            self._slat_off[bname] = 0.0
        for lid, dinfo in self._loader_deck.items():
            for sp in dinfo.get('slats', []):
                if sp not in self._slat_x0:
                    p = stage.GetPrimAtPath(sp)
                    if p.IsValid():
                        self._slat_x0[sp] = p.GetAttribute('xformOp:translate').Get()

        init_full = self._loader_crate.get('front', yinfo.get('full_on_robot', 'full_0'))
        self.ctrl = ExchangeController(self.layout, on_robot=init_full, b_queue=list(yinfo.get('b_queue', [])))
        self.pivot_yaw_deg: float = 0.0
        self._active_loader: Optional[str] = None
        self._active_lock_state: Dict[str, Optional[str]] = dict(self._loader_crate)
        self._coord = None
        self._cycle_count = 0
        self._elapsed = 0.0
        self._last_step = None
        self._timeout_s = 120.0

    def invalidate_handles(self) -> None:
        """PhysX SimulationView 무효화(Stop/Play 등) 시 SingleRigidPrim 핸들을 비워 다음 스텝에 재생성한다."""
        self._crate_rbs.clear()

    def _ensure_crate_rbs(self) -> None:
        if len(self._crate_rbs) == len(self._crates):
            return
        try:
            from isaacsim.core.prims import SingleRigidPrim  # noqa: E402
        except Exception:
            return
        for cid, path in self._crates.items():
            if cid in self._crate_rbs:
                continue
            prim = self._stage.GetPrimAtPath(path)
            if not prim or not prim.IsValid():
                continue
            try:
                rb = SingleRigidPrim(path)
                rb.initialize()
                self._crate_rbs[cid] = rb
            except Exception:
                pass

    def reset(self) -> None:
        self._parked_empty_crates.clear()
        self._set_pivot_lock(None)
        self._set_belts({})
        self._crate_rbs.clear()
        self._active_loader = None
        self._coord = None
        self._elapsed = 0.0
        self._last_step = None
        self.pivot_yaw_deg = 0.0
        self._set_pivot(0.0)
        raw_loaders = self._yinfo.get('loaders') or {}
        if 'front' in raw_loaders:
            for lid, linfo in raw_loaders.items():
                if 'crate_id' in linfo:
                    self._loader_crate[lid] = linfo['crate_id']
        elif 'robot' in self._yinfo:
            self._loader_crate['front'] = self._yinfo.get('full_on_robot', 'full_0')
        self._active_lock_state = dict(self._loader_crate)
        from y_station_sim import ExchangeController  # noqa: E402
        init_full = self._loader_crate.get('front', self._yinfo.get('full_on_robot', 'full_0'))
        self.ctrl = ExchangeController(self.layout, on_robot=init_full, b_queue=list(self._yinfo.get('b_queue', [])))

    def _read_poses(self) -> Dict[str, Tuple[float, float, float]]:
        """실시간 PhysX 텐서(SingleRigidPrim)에서 상자 자세를 읽어 교환대 좌표계 (x, y, yaw_deg)로 변환한다."""
        self._ensure_crate_rbs()
        self._xform_cache.Clear()
        out: Dict[str, Tuple[float, float, float]] = {}
        for cid, prim in self._crate_prims.items():
            if not prim or not prim.IsValid():
                continue
            rb = self._crate_rbs.get(cid)
            pos_xy = None
            yaw_world = None
            if rb is not None:
                try:
                    p_vec, q_vec = rb.get_world_pose()
                    pos_xy = np.array([float(p_vec[0]), float(p_vec[1])], dtype=float)
                    yaw_world = _quat_wxyz_yaw(q_vec)
                except Exception:
                    self._crate_rbs.pop(cid, None)
            if pos_xy is None or yaw_world is None:
                mat = self._xform_cache.GetLocalToWorldTransform(prim)
                tr = mat.ExtractTranslation()
                rot_q = mat.ExtractRotationQuat()
                im = rot_q.GetImaginary()
                pos_xy = np.array([float(tr[0]), float(tr[1])], dtype=float)
                yaw_world = _quat_wxyz_yaw((float(rot_q.GetReal()), float(im[0]), float(im[1]), float(im[2])))
            xy = self._R.T @ (pos_xy - self.dock_pos[:2])
            yaw = yaw_world - self._yaw0
            yaw_deg = math.degrees((yaw + math.pi) % (2.0 * math.pi) - math.pi)
            out[cid] = (float(xy[0]), float(xy[1]), float(yaw_deg))
        return out

    def _set_belts(self, cmd_belts: Dict[str, float]) -> None:
        for name, b in self._belts.items():
            v = float(cmd_belts.get(name, 0.0))
            if self._belt_v.get(name) == v:
                continue
            self._belt_v[name] = v
            prim = self._stage.GetPrimAtPath(b['prim'])
            if not prim.IsValid():
                continue
            prim.GetAttribute(SV_ENABLED).Set(v != 0.0)
            prim.GetAttribute(SV_VELOCITY).Set(self._Gf.Vec3f(v * float(b.get('sv_sign', 1.0)), 0.0, 0.0))

    def _set_pivot(self, yaw_deg: float) -> None:
        for path in (self._pivot['prim'], self._pivot['visual']):
            prim = self._stage.GetPrimAtPath(path)
            if prim.IsValid():
                prim.GetAttribute('xformOp:rotateZ').Set(float(yaw_deg))

    def _animate_belts(self, cmd_belts: Dict[str, float], dt: float) -> None:
        for name, v in cmd_belts.items():
            if not v or name not in self._belts:
                continue
            b = self._belts[name]
            self._slat_off[name] = self._slat_off.get(name, 0.0) + float(v) * dt
            span = float(b['slat_span'])
            for sp in b.get('slats', []):
                x0 = self._slat_x0.get(sp)
                if x0 is None:
                    continue
                x = (float(x0[0]) + self._slat_off[name] + span / 2.0) % span - span / 2.0
                p = self._stage.GetPrimAtPath(sp)
                if p.IsValid():
                    p.GetAttribute('xformOp:translate').Set(self._Gf.Vec3d(x, float(x0[1]), float(x0[2])))

    def _set_pivot_lock(self, crate_id: Optional[str]) -> None:
        """피벗 턴테이블 회전 중에만 상자를 현재 상대 자세 그대로 FixedJoint로 임시 고정하고, 벨트 구동 시 즉시 해제한다."""
        if self._pivot_locked_crate == crate_id:
            return
        plock = self._stage.GetPrimAtPath(self._pivot_lock_path)
        if not plock or not plock.IsValid():
            self._pivot_locked_crate = None
            return
        if crate_id is None or crate_id not in self._crates:
            plock.GetAttribute('physics:jointEnabled').Set(False)
            self._pivot_locked_crate = None
            return

        # 현재 피벗(키네마틱 Xform) <-> 상자(실시간 PhysX SingleRigidPrim) 월드 자세에서
        # 정확한 상대 localPos0 / localRot0를 계산해 튐(snap) 없이 클램프 체결.
        # 주의: 피벗 프림에는 SingleRigidPrim을 절대 감싸지 않는다(감싸면 xformOp:rotateZ가 orient로 치환됨).
        self._ensure_crate_rbs()
        self._xform_cache.Clear()
        m0 = self._xform_cache.GetLocalToWorldTransform(self._stage.GetPrimAtPath(self._pivot['prim']))
        m0_clean = self._Gf.Matrix4d(m0).RemoveScaleShear()
        p0 = m0_clean.ExtractTranslation()
        q0 = m0_clean.ExtractRotationQuat()

        p1, q1 = None, None
        crb = self._crate_rbs.get(crate_id)
        if crb is not None:
            try:
                cv, cqv = crb.get_world_pose()
                p1 = self._Gf.Vec3d(float(cv[0]), float(cv[1]), float(cv[2]))
                q1 = self._Gf.Quatd(float(cqv[0]), self._Gf.Vec3d(float(cqv[1]), float(cqv[2]), float(cqv[3])))
            except Exception:
                self._crate_rbs.pop(crate_id, None)

        if p1 is None or q1 is None:
            m1 = self._xform_cache.GetLocalToWorldTransform(self._crate_prims[crate_id])
            m_rel = self._Gf.Matrix4d(m1 * m0.GetInverse()).RemoveScaleShear()
            p_rel = m_rel.ExtractTranslation()
            q_rel = m_rel.ExtractRotationQuat()
        else:
            q0_inv = q0.GetInverse()
            p_rel = q0_inv.Transform(p1 - p0)
            q_rel = q0_inv * q1

        plock.GetRelationship('physics:body1').SetTargets([self._crates[crate_id]])
        plock.GetAttribute('physics:localPos0').Set(self._Gf.Vec3f(float(p_rel[0]), float(p_rel[1]), float(p_rel[2])))
        plock.GetAttribute('physics:localRot0').Set(
            self._Gf.Quatf(
                float(q_rel.GetReal()),
                float(q_rel.GetImaginary()[0]),
                float(q_rel.GetImaginary()[1]),
                float(q_rel.GetImaginary()[2]),
            )
        )
        plock.GetAttribute('physics:localPos1').Set(self._Gf.Vec3f(0.0, 0.0, 0.0))
        plock.GetAttribute('physics:localRot1').Set(self._Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        plock.GetAttribute('physics:jointEnabled').Set(True)
        self._pivot_locked_crate = crate_id

    def _teleport_station_crate(self, crate_id: str, local_x: float, local_y: float, local_yaw_deg: float, z_world: float) -> None:
        """교환대 로컬 좌표 (x, y, yaw_deg)로 상자 RigidBody를 순간 정위치 배치하고 속도를 0으로 초기화한다."""
        w_xy = self.dock_pos[:2] + self._R @ np.array([float(local_x), float(local_y)], dtype=float)
        w_yaw = self._yaw0 + math.radians(float(local_yaw_deg))
        q_wxyz = np.array([math.cos(0.5 * w_yaw), 0.0, 0.0, math.sin(0.5 * w_yaw)], dtype=float)
        pos_xyz = np.array([float(w_xy[0]), float(w_xy[1]), float(z_world)], dtype=float)
        rb = self._crate_rbs.get(crate_id)
        if rb is not None:
            try:
                rb.set_world_pose(position=pos_xyz, orientation=q_wxyz)
                rb.set_linear_velocity(np.zeros(3, dtype=float))
                rb.set_angular_velocity(np.zeros(3, dtype=float))
                return
            except Exception:
                self._crate_rbs.pop(crate_id, None)
        prim = self._crate_prims.get(crate_id)
        if prim and prim.IsValid():
            tr_attr = prim.GetAttribute('xformOp:translate')
            if tr_attr and tr_attr.IsValid():
                tr_attr.Set(self._Gf.Vec3d(float(pos_xyz[0]), float(pos_xyz[1]), float(pos_xyz[2])))

    def _park_crate_offstage(self, crate_id: str) -> None:
        rb = self._crate_rbs.get(crate_id)
        if rb is not None:
            try:
                rb.set_world_pose(position=np.array([-60.0, -60.0, -20.0], dtype=float))
                rb.set_linear_velocity(np.zeros(3, dtype=float))
                rb.set_angular_velocity(np.zeros(3, dtype=float))
                return
            except Exception:
                self._crate_rbs.pop(crate_id, None)
        prim = self._crate_prims.get(crate_id)
        if prim and prim.IsValid():
            tr_attr = prim.GetAttribute('xformOp:translate')
            if tr_attr and tr_attr.IsValid():
                tr_attr.Set(self._Gf.Vec3d(-60.0, -60.0, -20.0))

    def _belt_crate_world_z(self) -> float:
        """벨트 위 상자의 기준 월드 Z 높이를 읽는다."""
        min_z = float(self.dock_pos[2]) + float(self.layout.cfg.lane_z) + 0.005
        for cid in (*self.ctrl.a_stored, *self.ctrl.b_queue):
            rb = self._crate_rbs.get(cid)
            if rb is not None:
                try:
                    p_vec, _q = rb.get_world_pose()
                    if float(p_vec[2]) >= min_z - 0.02:
                        return max(min_z, float(p_vec[2]))
                except Exception:
                    pass
        return min_z

    def _recycle_crates_if_needed(self) -> None:
        """가지 A가 가득 찼거나 가지 B 빈 상자가 비었을 때 가장 먼저 들어온 찬 상자를 비워 가지 B로 재순환한다."""
        z_world = self._belt_crate_world_z()
        while self._parked_empty_crates and len(self.ctrl.b_queue) < self.layout.b_capacity:
            parked_id = self._parked_empty_crates.pop(0)
            target_s = self.layout.b_queue_s(len(self.ctrl.b_queue))
            bx, by, byaw = self.layout.spot('B', target_s)
            self._teleport_station_crate(parked_id, bx, by, byaw, z_world)
            self.ctrl.b_queue.append(parked_id)
            print(
                f'[YStation][Recycle] 대기 빈 상자({parked_id}) 가지 B 복귀 '
                f'(B={list(self.ctrl.b_queue)})'
            )

        need_a_room = len(self.ctrl.a_stored) >= self.layout.a_capacity
        need_b_crate = len(self.ctrl.b_queue) == 0
        if not (need_a_room or need_b_crate) or not self.ctrl.a_stored:
            return

        poses = self._read_poses()

        while (len(self.ctrl.a_stored) >= self.layout.a_capacity or len(self.ctrl.b_queue) == 0) and self.ctrl.a_stored:
            recycled_id = self.ctrl.a_stored.pop(0)
            self.ctrl.full_ids.discard(recycled_id)
            old_pose = poses.get(recycled_id)
            if old_pose is not None and self._on_crate_recycled is not None:
                try:
                    w_old = self.dock_pos[:2] + self._R @ np.array(
                        [float(old_pose[0]), float(old_pose[1])], dtype=float
                    )
                    self._on_crate_recycled(recycled_id, float(w_old[0]), float(w_old[1]), float(z_world))
                except Exception as exc:
                    print(f'[YStation][Recycle] 딸기 정리 콜백 오류({recycled_id}): {exc}')

            # 가지 A에 남은 상자들을 맨 끝 자리(a_park_s(0), ...)부터 한 칸씩 앞으로 당긴다
            for idx, remain_id in enumerate(self.ctrl.a_stored):
                ax, ay, ayaw = self.layout.spot('A', self.layout.a_park_s(idx))
                self._teleport_station_crate(remain_id, ax, ay, ayaw, z_world)

            if len(self.ctrl.b_queue) < self.layout.b_capacity:
                # 가지 B에 남은 상자들을 앞 자리(b_queue_s(0), ...)부터 정렬해 겹침 방지
                for idx, b_id in enumerate(self.ctrl.b_queue):
                    bx_i, by_i, byaw_i = self.layout.spot('B', self.layout.b_queue_s(idx))
                    self._teleport_station_crate(b_id, bx_i, by_i, byaw_i, z_world)
                    poses[b_id] = (float(bx_i), float(by_i), float(byaw_i))

                target_s = self.layout.b_queue_s(len(self.ctrl.b_queue))
                bx, by, byaw = self.layout.spot('B', target_s)
                self._teleport_station_crate(recycled_id, bx, by, byaw, z_world)
                self.ctrl.b_queue.append(recycled_id)
                poses[recycled_id] = (float(bx), float(by), float(byaw))
                print(
                    f'[YStation][Recycle] 가지 A 만차/가지 B 보충 -> 선입 상자({recycled_id}) 비움·재순환 '
                    f'(A={list(self.ctrl.a_stored)}, B={list(self.ctrl.b_queue)})'
                )
            else:
                # 가지 B가 이미 정원(b_capacity)이면 겹치지 않게 임시 대기 버퍼로 치웠다가 빈 자리 생기면 투입
                self._park_crate_offstage(recycled_id)
                self._parked_empty_crates.append(recycled_id)
                print(
                    f'[YStation][Recycle] 가지 B 만차({len(self.ctrl.b_queue)}/{self.layout.b_capacity}) -> '
                    f'상자({recycled_id}) 임시 대기(겹침 방지)'
                )

    def _set_lock(self, loader_id: str, crate_id: Optional[str]) -> None:
        if self._active_lock_state.get(loader_id) == crate_id:
            return
        self._active_lock_state[loader_id] = crate_id
        lock_path = self._loader_lock.get(loader_id)
        if not lock_path:
            return
        lock = self._stage.GetPrimAtPath(lock_path)
        if not lock.IsValid():
            return
        if crate_id is not None and crate_id in self._crates:
            rb = self._crate_rbs.get(crate_id)
            if rb is not None:
                try:
                    rb.set_linear_velocity(np.zeros(3, dtype=float))
                    rb.set_angular_velocity(np.zeros(3, dtype=float))
                except Exception:
                    pass
            body0_targets = lock.GetRelationship('physics:body0').GetTargets()
            c_prim = self._crate_prims.get(crate_id)
            if body0_targets and c_prim and c_prim.IsValid():
                b0_prim = self._stage.GetPrimAtPath(body0_targets[0])
                if b0_prim.IsValid():
                    self._xform_cache.Clear()
                    m0 = self._xform_cache.GetLocalToWorldTransform(b0_prim)
                    m1 = self._xform_cache.GetLocalToWorldTransform(c_prim)
                    m_rel = self._Gf.Matrix4d(m1 * m0.GetInverse()).RemoveScaleShear()
                    p_rel = m_rel.ExtractTranslation()
                    # 상자가 실제로 로더 덱 위(수평 거리 0.35 m 이내)에 있을 때만 잠금 체결
                    if math.hypot(float(p_rel[0]), float(p_rel[1])) > 0.35:
                        self._active_lock_state[loader_id] = None
                        lock.GetAttribute('physics:jointEnabled').Set(False)
                        return
                    q_rel = m_rel.ExtractRotationQuat()
                    # 미세 침투 반발 방지를 위해 Z 여유 +2 mm 부여 후 현재 상대 포즈 그대로 잠금
                    lock.GetAttribute('physics:localPos0').Set(
                        self._Gf.Vec3f(float(p_rel[0]), float(p_rel[1]), float(p_rel[2]) + 0.002)
                    )
                    lock.GetAttribute('physics:localRot0').Set(
                        self._Gf.Quatf(
                            float(q_rel.GetReal()),
                            float(q_rel.GetImaginary()[0]),
                            float(q_rel.GetImaginary()[1]),
                            float(q_rel.GetImaginary()[2]),
                        )
                    )
                    lock.GetAttribute('physics:localPos1').Set(self._Gf.Vec3f(0.0, 0.0, 0.0))
                    lock.GetAttribute('physics:localRot1').Set(self._Gf.Quatf(1.0, 0.0, 0.0, 0.0))
            lock.GetRelationship('physics:body1').SetTargets([self._crates[crate_id]])
        lock.GetAttribute('physics:jointEnabled').Set(crate_id is not None)

    def start_exchange(self, loader_id: str) -> Tuple[bool, str]:
        """도킹 완료된 loader_id(front/back)에 대해 실제 Y자 컨베이어 상자 교환을 시작한다."""
        if loader_id not in self._loader_deck or loader_id not in self._loader_crate:
            return False, f'NO_LOADER_DECK_OR_CRATE ({loader_id})'

        # 교환대가 구동할 deck 벨트를 현재 도킹된 로더(front/back)의 덱으로 전환
        self._set_pivot_lock(None)
        self._set_belts({})
        self._belts['deck'] = self._loader_deck[loader_id]
        self._belt_v.pop('deck', None)
        self._slat_off['deck'] = 0.0

        # SingleRigidPrim 상자 핸들 미리 워밍업
        self._ensure_crate_rbs()
        # 가지 A 만차 또는 가지 B 빈 상자 소진 시 가장 오래된 상자를 비워 가지 B 대기열 끝으로 자동 재순환 (무제한 교환)
        self._recycle_crates_if_needed()

        full_id = self._loader_crate[loader_id]
        # 이전 교환 실패(FAULT) 상태가 남아 있으면 안전 복구 후 새 교환 수락
        if self.ctrl.phase is self._Phase.FAULT:
            self.ctrl.phase = self._Phase.IDLE
            self.ctrl.error = None
            self.ctrl._jam = False
            self.ctrl._fault = None
        self.ctrl.docked = True
        if self.ctrl.on_robot != full_id:
            self.ctrl.on_robot = full_id
            self.ctrl.locked = True
            self.ctrl.lock_id = full_id

        self._cycle_count += 1
        coord = self._TransferCoordinator(self.ctrl, f'full_cycle_{loader_id}_{self._cycle_count}')
        if not coord.start(full_id):
            err = coord.error or 'CANNOT_START'
            print(f'[YStation][{loader_id}] 물리 교환 시작 불가 ({err}) -> 대기/가상 교환 폴백')
            return False, err

        self._active_loader = loader_id
        self._coord = coord
        self._elapsed = 0.0
        self._last_step = None
        print(
            f'[YStation][{loader_id}] 물리 컨베이어 상자 교환 시작: '
            f'배출={full_id}, 대기 빈상자={list(self.ctrl.b_queue)}'
        )
        return True, 'STARTED'

    def step_exchange(self, dt: float) -> Tuple[bool, bool, str]:
        """진행 중인 교환 1스텝 수행. 반환: (done, success, summary)."""
        if self._coord is None or self._active_loader is None:
            return True, False, 'NOT_ACTIVE'

        lid = self._active_loader
        poses = self._read_poses()
        cmd = self.ctrl.step(poses, dt, self.pivot_yaw_deg)
        self._coord.update()

        if cmd.step != self._last_step:
            where = poses.get(self.ctrl._crate or '', (0.0, 0.0, 0.0))
            print(
                f'[YStation][{lid}] t={self._elapsed:5.2f}s  {cmd.status.transfer_phase:14s} '
                f'{cmd.step.value:14s} 피벗={self.pivot_yaw_deg:+5.1f}° '
                f'상자=({where[0]:+.3f},{where[1]:+.3f},{where[2]:+5.1f}°)'
            )
            self._last_step = cmd.step

        # 피벗이 상자를 싣고 제자리 회전하는 단계(PIVOT_TO_A, PIVOT_TO_STEM)에서만 임시 FixedJoint로 고정하고,
        # 컨베이어 벨트가 움직이는 모든 단계에서는 즉시 해제한다.
        want_pivot_lock = (
            cmd.step.value in ('PIVOT_TO_A', 'PIVOT_TO_STEM')
            and (not cmd.belts)
            and (self.ctrl._crate in self._crates)
        )
        if not want_pivot_lock:
            self._set_pivot_lock(None)

        rate = float(self.layout.cfg.pivot_rate_deg_s) * dt
        self.pivot_yaw_deg += float(np.clip(cmd.pivot_yaw_deg - self.pivot_yaw_deg, -rate, rate))
        belts_out = dict(cmd.belts)
        # IN_TO_PIVOT(가지 B -> 피벗) 중 2번째 빈 상자가 b_feed 경계에 걸쳐 2겹 투입되지 않도록 보호
        if cmd.step.value == 'IN_TO_PIVOT' and 'b_feed' in belts_out:
            if abs(belts_out['b_feed']) > 0.28:
                belts_out['b_feed'] = math.copysign(0.28, belts_out['b_feed'])
            if len(self.ctrl.b_queue) >= 2:
                c2 = self.ctrl.b_queue[1]
                if c2 in poses:
                    s_boundary = self.layout.s_b0 + self.layout.cfg.b_feed_len
                    s2_front = self.layout.path_s('B', poses[c2]) - 0.5 * self.layout.cfg.crate[0]
                    if s2_front <= s_boundary + 0.06:
                        belts_out['b_store'] = +0.06  # 2번째 상자를 뒤쪽(b_store)으로 미세 홀드
        self._set_lock(lid, cmd.lock_id)
        self._set_belts(belts_out)
        if want_pivot_lock:
            self._set_pivot_lock(self.ctrl._crate)
        self._set_pivot(self.pivot_yaw_deg)
        self._animate_belts(belts_out, dt)
        self._elapsed += dt

        if self._coord.done:
            ok = bool(self._coord.ok)
            err = self._coord.error or ''
            # 덱 벨트 정지 및 피벗 클램프 해제 (가지 B REFILL은 background step_idle에서 계속 진행)
            self._set_pivot_lock(None)
            self._set_belts({})
            if ok and self.ctrl.on_robot:
                self._loader_crate[lid] = self.ctrl.on_robot
                self._set_lock(lid, self.ctrl.on_robot)
                msg = f'EXCHANGE_OK (new_crate={self.ctrl.on_robot}, t={self._elapsed:.1f}s)'
                print(f'[YStation][{lid}] 물리 상자 교환 완료: {msg}')
            else:
                # 실패 시 안전을 위해 현재 로봇 위에 남아 있는 상자 잠금 복구
                on_deck_now = self.ctrl._robot_crate(poses) or self._loader_crate.get(lid)
                self._set_lock(lid, on_deck_now)
                msg = f'EXCHANGE_FAIL ({err}, phase={self.ctrl.phase.value})'
                print(f'[YStation][{lid}] 물리 상자 교환 실패: {msg}')
            self._coord = None
            self._active_loader = None
            return True, ok, msg

        return False, False, 'RUNNING'

    def step_idle(self, dt: float) -> None:
        """교환 종료 후 가지 B 자동 리필(REFILL)을 저속 정밀 제어해 2번째 상자가 b_feed에 걸치지 않게 한다."""
        if self._coord is not None:
            return
        step_attr = getattr(self.ctrl, 'step_name', None)
        if not getattr(self.ctrl, '_refill', False) and getattr(step_attr, 'value', '') != 'REFILL':
            return
        poses = self._read_poses()
        cmd = self.ctrl.step(poses, dt, self.pivot_yaw_deg)
        # 덱 벨트는 건드리지 않고 스테이션 벨트만 구동 (리필은 0.20 m/s 정밀 저속 -> 오버슈트 차단)
        st_belts = {}
        for k, v in cmd.belts.items():
            if k == 'deck':
                continue
            v_lim = min(abs(float(v)), 0.20)
            st_belts[k] = math.copysign(v_lim, float(v)) if v != 0.0 else 0.0
        # 2단 분리(singulation): 앞 상자가 b_feed에 완전히 올라왔거나 2번 상자 앞끝이 경계 5.5 cm 이내면
        # b_store를 먼저 정지시키고 b_feed만 끝까지 당겨 상자 간 간격을 충분히 벌린다.
        if 'b_store' in st_belts and self.ctrl.b_queue:
            c0 = self.ctrl.b_queue[0]
            stop_b_store = False
            if c0 in poses:
                s0 = self.layout.path_s('B', poses[c0])
                if s0 <= self.layout.s_feed + 0.04:
                    stop_b_store = True
            if not stop_b_store and len(self.ctrl.b_queue) >= 2:
                c1 = self.ctrl.b_queue[1]
                if c1 in poses:
                    s_boundary = self.layout.s_b0 + self.layout.cfg.b_feed_len
                    s1_front = self.layout.path_s('B', poses[c1]) - 0.5 * self.layout.cfg.crate[0]
                    if s1_front <= s_boundary + 0.055:
                        stop_b_store = True
            if stop_b_store:
                st_belts.pop('b_store', None)
        self._set_belts(st_belts)
        self._animate_belts(st_belts, dt)
