"""Isaac 안에서 도는 수확 평가 측정기.

- 절단 물리가 붙은 열매(PlantVariantCutter._slots)마다 PhysX 접촉 보고를 받아 DamageAccumulator 에 넘긴다.
- 손상을 Body 메시의 primvars:damage 로 써서 world/materials/berry_damage.mdl 이 갈색으로 보이게 한다.
- 열매별 수확 결과(미절단/절단/쥠/낙하)를 판정하고, 결과 표식 구를 띄우고, /eval/fruit_states 로 발행한다.
모든 쓰기는 현재 edit target(run_eval_sim 에서 세션 레이어)으로 간다. 월드 파일은 바뀌지 않는다.
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Optional

import numpy as np

import damage_material as dm
from damage_model import DamageAccumulator, DamageConfig, classify_partner
from fruit_registry import fruit_id, ripe_lookup
from metrics import classify_outcome

FRUIT_STATES_TOPIC = '/eval/fruit_states'
PUBLISH_PERIOD_S = 1.0
CALLBACK_FALLBACK_S = 5.0
MARKER_RADIUS_M = 0.003
MARKER_LIFT_M = 0.01
MARKER_COLORS = {
    (True, True): (0.1, 0.8, 0.1),    # 익음·절단 초록
    (True, False): (0.9, 0.1, 0.1),   # 익음·미절단 빨강
    (False, True): (0.6, 0.1, 0.8),   # 덜 익음·절단 보라
}


def _berry_file(berry_prim) -> Optional[str]:
    """열매 prim 이 참조하는 USD 파일 이름 (domain_gap/capture_sim_gt.py 의 berry_file 과 같은 방식)."""
    for spec in berry_prim.GetPrimStack():
        for ref in spec.referenceList.GetAddedOrExplicitItems():
            if ref.assetPath:
                return Path(ref.assetPath).name
    return None


class _RosPublisher:
    def __init__(self) -> None:
        self._pub = None
        try:
            import rclpy
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String
        except ImportError as exc:
            print(f'[harvest_eval] {FRUIT_STATES_TOPIC} 발행 불가 (rclpy 없음: {exc}) — 파일로만 남김')
            return
        if not rclpy.ok():
            rclpy.init()
        self._rclpy, self._String = rclpy, String
        self._node = rclpy.create_node('isaac_harvest_eval')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self._node.create_publisher(String, FRUIT_STATES_TOPIC, qos)
        print(f'[harvest_eval] {FRUIT_STATES_TOPIC} 발행 시작')

    def publish(self, text: str) -> None:
        if self._pub is not None:
            self._pub.publish(self._String(data=text))

    def close(self) -> None:
        if self._pub is not None:
            self._node.destroy_node()


class DamageProbe:
    def __init__(self, stage, cutters, cfg: DamageConfig, berries_json: str, paint_mode: str = 'mdl',
                 outcome_markers: bool = True, publish: bool = True, zones=()) -> None:
        if paint_mode not in ('mdl', 'whole'):
            raise ValueError(f'paint_mode: {paint_mode}')
        self.stage, self.cutters, self.cfg = stage, cutters, cfg
        self.paint_mode, self.outcome_markers, self.zones = paint_mode, outcome_markers, list(zones)
        self.acc = DamageAccumulator(cfg)
        self._ripe = ripe_lookup(berries_json)
        self._fruits: dict[str, dict] = {}        # slot_path -> 정보
        self._cut: dict[str, tuple[float, float]] = {}   # slot_path -> (cut_z, cut_time)
        self._grip_touch: dict[str, float] = {}   # slot_path -> 마지막 그리퍼 접촉 sim_time
        self._sim_time = 0.0
        self._phys_dt = self._physics_dt()
        self._events = 0
        self._partner_kind_cache: dict[str, str] = {}
        self._perf = {'contact_batches': 0, 'contact_headers': 0, 'contact_points': 0,
                      'contact_seconds': 0.0, 'contact_max_seconds': 0.0,
                      'paint_calls': 0, 'paint_seconds': 0.0, 'paint_max_seconds': 0.0,
                      'painted_fruits': 0}
        self._sub = None
        self._polling = False
        self._play_t0: Optional[float] = None
        self._last_paint = 0.0
        self._last_pub = 0.0
        self._last_pub_text = ''
        self._last_poll_check = 0.0
        self._snapshot: list = []      # Play 중 마지막 판정 (Stop 시 물리가 위치를 되돌린 뒤에도 저장용)
        self._register_all()
        self._subscribe()
        self._pub = _RosPublisher() if publish else None
        print(f'[harvest_eval] 등록 열매 {len(self._fruits)}개 (paint_mode={paint_mode}, physics dt={self._phys_dt:.4f}s)')

    # ---------- 준비 ----------
    def _physics_dt(self) -> float:
        from pxr import PhysxSchema, UsdPhysics
        for prim in self.stage.Traverse():
            if prim.IsA(UsdPhysics.Scene):
                hz = PhysxSchema.PhysxSceneAPI(prim).GetTimeStepsPerSecondAttr().Get()
                if hz:
                    return 1.0 / float(hz)
        return 1.0 / 60.0

    def _register_all(self) -> None:
        from pxr import PhysxSchema, Usd, UsdGeom
        xf = UsdGeom.XformCache(Usd.TimeCode.Default())
        materials: dict[str, object] = {}
        unknown = 0
        for cutter in self.cutters:
            for slot_path in cutter._slots:
                fruit = self.stage.GetPrimAtPath(slot_path)
                berry = fruit.GetChild(self.cfg.berry_child_name)
                body = berry.GetChild(self.cfg.body_mesh_child_name) if berry else None
                if not (body and body.IsValid()):
                    print(f'[harvest_eval] 경고: Body 메시 없음 {slot_path} — 제외')
                    continue
                bfile = _berry_file(berry)
                ripe, ripeness = self._ripe.get(bfile, (None, None))
                if ripe is None:
                    unknown += 1
                    print(f'[harvest_eval] 경고: berries.json 에 없는 열매 {bfile} ({slot_path}) — 익음 분모 제외')
                pts = dm.mesh_points(body)
                body_to_fruit = xf.GetLocalToWorldTransform(body) * xf.GetLocalToWorldTransform(fruit).GetInverse()
                m = np.array(body_to_fruit, dtype=float)       # 행벡터 규약: p' = p · M
                verts_fruit = pts @ m[:3, :3] + m[3, :3]
                fid = fruit_id(slot_path)
                self.acc.register(slot_path, verts_fruit)
                PhysxSchema.PhysxContactReportAPI.Apply(fruit).CreateThresholdAttr().Set(0.0)
                src = dm.source_shader(body)
                if self.paint_mode == 'mdl':
                    key = bfile or slot_path
                    if key not in materials:
                        materials[key] = dm.create_damage_material(
                            self.stage, f'/World/HarvestEval/Looks/{_safe(key)}', src)
                    mat = materials[key]
                    dm.write_vertex_damage(body, np.zeros(len(pts), np.float32))
                else:
                    mat = dm.create_damage_material(self.stage, f'/World/HarvestEval/Looks/{_safe(fid)}', src)
                    dm.set_override(mat, 0.0)
                dm.bind(body, mat)
                self._fruits[slot_path] = {'id': fid, 'body': body, 'material': mat, 'berry_file': bfile,
                                           'ripe': ripe, 'ripeness': ripeness, 'cutter': cutter}
        if unknown:
            print(f'[harvest_eval] 익음 정답 없는 열매 {unknown}개')

    def _subscribe(self) -> None:
        from omni.physx import get_physx_simulation_interface
        self._sub = get_physx_simulation_interface().subscribe_contact_report_events(self._on_contacts)

    # ---------- 접촉 ----------
    def _on_contacts(self, headers, data) -> None:
        self._events += 1
        self._handle(headers, data)

    def _handle(self, headers, data) -> None:
        started = time.perf_counter()
        from omni.physx.bindings._physx import ContactEventType
        from pxr import PhysicsSchemaTools, Usd, UsdGeom
        fruit_paths = self._fruits.keys()
        xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        local_transforms = {}
        self._perf['contact_batches'] += 1
        self._perf['contact_headers'] += len(headers)
        self._perf['contact_points'] += len(data)
        for h in headers:
            if h.type == ContactEventType.CONTACT_LOST:
                continue
            found = h.type == ContactEventType.CONTACT_FOUND
            a0 = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
            a1 = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            c0 = str(PhysicsSchemaTools.intToSdfPath(h.collider0))
            c1 = str(PhysicsSchemaTools.intToSdfPath(h.collider1))
            pts = [data[i] for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data)]
            if not pts:
                continue
            impulse = sum(math.sqrt(p.impulse[0] ** 2 + p.impulse[1] ** 2 + p.impulse[2] ** 2) for p in pts)
            pos = np.mean([[p.position[0], p.position[1], p.position[2]] for p in pts], axis=0)
            for fruit, partner in ((a0, c1), (a1, c0)):
                if fruit not in self._fruits:
                    continue
                kind = self._partner_kind_cache.get(partner)
                if kind is None:
                    kind = classify_partner(partner, fruit_paths, self.cfg)
                    self._partner_kind_cache[partner] = kind
                if kind == 'gripper':
                    self._grip_touch[fruit] = self._sim_time
                self.acc.add_contact(fruit, kind, self._to_fruit_local(
                    fruit, pos, xform_cache, local_transforms), impulse, self._phys_dt, found)
        elapsed = time.perf_counter() - started
        self._perf['contact_seconds'] += elapsed
        self._perf['contact_max_seconds'] = max(self._perf['contact_max_seconds'], elapsed)

    def _to_fruit_local(self, slot_path: str, pos_world: np.ndarray, xform_cache=None, local_transforms=None) -> np.ndarray:
        from pxr import Gf, Usd, UsdGeom
        if xform_cache is None:
            xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        if local_transforms is None:
            local_transforms = {}
        w2l = local_transforms.get(slot_path)
        if w2l is None:
            prim = self._fruits[slot_path]['body'].GetParent().GetParent()
            w2l = xform_cache.GetLocalToWorldTransform(prim).GetInverse()
            local_transforms[slot_path] = w2l
        return np.array(w2l.Transform(Gf.Vec3d(*map(float, pos_world))), dtype=float)

    def _maybe_poll(self) -> None:
        """콜백이 한 번도 안 오면(포럼 보고 사례) 폴링으로 바꾼다."""
        if self._polling:
            from omni.physx import get_physx_simulation_interface
            headers, data = get_physx_simulation_interface().get_contact_report()
            self._handle(headers, data)
            return
        now = time.monotonic()
        if self._events > 0 or self._play_t0 is None or now - self._play_t0 <= CALLBACK_FALLBACK_S \
                or now - self._last_poll_check < 1.0:
            return
        self._last_poll_check = now          # 그리퍼 거리 계산은 1초에 한 번만
        if self._gripper_near_any():
            self._polling = True
            self._sub = None
            print('[harvest_eval] 접촉 콜백이 오지 않음 → get_contact_report() 폴링으로 전환')

    # ---------- 위치·판정 ----------
    def _world_pos(self, prim) -> np.ndarray:
        from pxr import Usd, UsdGeom
        return np.array(UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(prim).ExtractTranslation())

    def _fruit_prim(self, slot_path: str):
        return self.stage.GetPrimAtPath(slot_path)

    def _gripper_center(self) -> Optional[np.ndarray]:
        ps = [self.stage.GetPrimAtPath(p) for p in self.cfg.gripper_pad_paths]
        if not all(p.IsValid() for p in ps):
            return None
        return 0.5 * (self._world_pos(ps[0]) + self._world_pos(ps[1]))

    def _gripper_near_any(self) -> bool:
        g = self._gripper_center()
        if g is None:
            return False
        return any(np.linalg.norm(self._world_pos(self._fruit_prim(s)) - g) < 0.05 for s in self._fruits)

    def _update_cuts(self) -> None:
        for slot_path, info in self._fruits.items():
            if slot_path not in self._cut and slot_path in info['cutter']._cut_slots:
                self._cut[slot_path] = (float(self._world_pos(self._fruit_prim(slot_path))[2]), self._sim_time)
                print(f'[harvest_eval] 절단 t={self._sim_time:.2f}s {info["id"]} (ripe={info["ripe"]})')

    def records(self) -> list:
        g = self._gripper_center()
        out = []
        for slot_path, info in self._fruits.items():
            p = self._world_pos(self._fruit_prim(slot_path))
            cut = slot_path in self._cut
            cut_z, cut_t = self._cut.get(slot_path, (None, None))
            touching = self._sim_time - self._grip_touch.get(slot_path, -1e9) < 0.2
            dist = None if g is None else float(np.linalg.norm(p - g))
            d = self.acc.damage(slot_path)
            out.append({'id': info['id'], 'prim': slot_path, 'berry_file': info['berry_file'],
                        'ripe': info['ripe'], 'ripeness': info['ripeness'],
                        'state': classify_outcome(cut, cut_z, float(p[2]), dist, touching, self.cfg),
                        'damage': round(d['display'], 4), 'damage_grip': round(d['grip'], 4),
                        'damage_impact': round(d['impact'], 4), 'cut_time': cut_t})
        return out

    # ---------- 화면 ----------
    def _paint(self) -> None:
        started = time.perf_counter()
        dirty = self.acc.pop_dirty()
        self._perf['paint_calls'] += 1
        self._perf['painted_fruits'] += len(dirty)
        for slot_path in dirty:
            info = self._fruits[slot_path]
            if self.paint_mode == 'mdl':
                dm.write_vertex_damage(info['body'], self.acc.vertex_damage(slot_path))
            else:
                dm.set_override(info['material'], self.acc.damage(slot_path)['display'])
        elapsed = time.perf_counter() - started
        self._perf['paint_seconds'] += elapsed
        self._perf['paint_max_seconds'] = max(self._perf['paint_max_seconds'], elapsed)

    def performance_stats(self) -> dict:
        """접촉 콜백과 표면 갱신의 누적 CPU 시간을 반환한다."""
        stats = dict(self._perf)
        batches = stats['contact_batches']
        paints = stats['paint_calls']
        stats['contact_mean_ms'] = 1000.0 * stats['contact_seconds'] / batches if batches else 0.0
        stats['contact_max_ms'] = 1000.0 * stats['contact_max_seconds']
        stats['paint_mean_ms'] = 1000.0 * stats['paint_seconds'] / paints if paints else 0.0
        stats['paint_max_ms'] = 1000.0 * stats['paint_max_seconds']
        return stats

    def _markers(self, records: list) -> None:
        from pxr import Gf, UsdGeom
        for r in records:
            path = f'/World/HarvestEval/Markers/{_safe(r["id"])}'
            color = MARKER_COLORS.get((r['ripe'], r['state'] != 'uncut')) if r['ripe'] is not None else None
            prim = self.stage.GetPrimAtPath(path)
            if color is None or not self.outcome_markers:
                if prim.IsValid():
                    UsdGeom.Imageable(prim).MakeInvisible()
                continue
            if not prim.IsValid():
                sph = UsdGeom.Sphere.Define(self.stage, path)
                sph.CreateRadiusAttr(MARKER_RADIUS_M)
                UsdGeom.Xformable(sph).AddTranslateOp()
                prim = sph.GetPrim()
            sph = UsdGeom.Sphere(prim)
            sph.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            pos = self._world_pos(self._fruit_prim(r['prim'])) + np.array([0.0, 0.0, MARKER_LIFT_M])
            UsdGeom.Xformable(prim).GetOrderedXformOps()[0].Set(Gf.Vec3d(*map(float, pos)))
            UsdGeom.Imageable(prim).MakeVisible()

    # ---------- 루프 ----------
    def step(self, sim_time: float, dt: float) -> None:
        """Play 중 매 프레임 호출."""
        self._sim_time = sim_time
        if self._play_t0 is None:
            self._play_t0 = time.monotonic()
        self._maybe_poll()
        self._update_cuts()
        now = time.monotonic()
        if now - self._last_paint >= 1.0 / self.cfg.update_hz:
            self._last_paint = now
            self._paint()
            recs = self.records()
            self._snapshot = recs
            if self.outcome_markers:
                self._markers(recs)
            if self._pub is not None:
                text = json.dumps({'sim_time': sim_time, 'zones': self.zones, 'fruits': recs}, ensure_ascii=False)
                if text != self._last_pub_text or now - self._last_pub >= PUBLISH_PERIOD_S:
                    self._pub.publish(text)
                    self._last_pub_text, self._last_pub = text, now

    def last_records(self) -> list:
        """Play 중 마지막으로 판정한 레코드. Stop 이벤트 시점에는 물리가 열매 위치를 이미 되돌렸을 수 있어
        records() 를 새로 부르면 낙하가 절단으로 잘못 나온다 → 저장은 이것을 쓴다. 한 번도 판정 안 했으면 records()."""
        return self._snapshot or self.records()

    def reset(self) -> None:
        """Stop 시: 손상·판정·표식 초기화 (cutter.reset 은 실행 스크립트가 부른다)."""
        self._snapshot = []
        self.acc.reset()
        self._paint()
        self._cut.clear()
        self._grip_touch.clear()
        self._play_t0 = None
        self._sim_time = 0.0
        from pxr import UsdGeom
        root = self.stage.GetPrimAtPath('/World/HarvestEval/Markers')
        if root.IsValid():
            for child in root.GetChildren():
                UsdGeom.Imageable(child).MakeInvisible()
        print('[harvest_eval] Stop → 손상·판정 초기화')

    def close(self) -> None:
        self._sub = None
        if self._pub is not None:
            self._pub.close()


def _safe(name: str) -> str:
    out = ''.join(ch if ch.isalnum() or ch == '_' else '_' for ch in name)
    return out if out and not out[0].isdigit() else f'n_{out}'
