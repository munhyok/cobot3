# 딸기 수확 평가지표 + 접촉 멍 표시 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Isaac 정답 기준으로 열매별 수확 결과(미절단/절단/낙하)와 접촉 멍을 재고, 멍을 열매 표면에 갈색으로 보이게 하며, 지표를 ROS와 파일로 낸다.

**Architecture:** 순수 로직(`damage_model.py`, `metrics.py`)은 numpy만 쓰고 pytest로 검증한다. Isaac 안에서 도는 `damage_probe.py`가 PhysX 접촉 보고를 받아 순수 로직에 넘기고, 결과를 `primvars:damage`(정점)와 `/eval/fruit_states`(JSON)로 낸다. `world/materials/berry_damage.mdl`이 primvar를 읽어 갈색을 섞는다. ROS `harvest_eval_node.py`가 지표를 모아 저장한다.

**Tech Stack:** Python 3.11(Isaac) / 3.10(ROS 2 Humble), numpy, PyYAML, pxr, omni.physx, MDL, rclpy, pytest.

**Spec:** `docs/superpowers/specs/2026-12-14-harvest-damage-eval-design.md`

## Global Constraints

- 위치: 코드 `ros_ws/src/Hoteasik/harvest_eval/`, 모델링 산출물 `world/materials/`.
- 수정 금지: `integration/strawberry_zone_harvest_v2/**`, `munhyok/**`, `world/*.usd*`(월드 파일), `strawberry_msgs`.
- 커밋·푸시·PR 금지 (cobot3 규칙). 변경은 작업 트리에 둔다.
- Isaac·ROS 실행, 긴 실행은 사용자가 직접 한다. Claude는 명령을 알려 주고 `logs/`의 tee 로그를 읽는다.
- 범위: 1(수확 결과 판정) + 2(접촉 멍). 꼭지 길이·날 상처·놓친 원인 분류는 하지 않는다.
- primvar는 timeSamples 없이 default 값으로 쓴다.
- 평가 분모는 `--cut-zones`의 절단 물리 대상 열매만.
- 설계에서 바뀐 점 (이 계획의 결정): 지표 계산을 `damage_model.py`에서 떼어 `metrics.py`로 둔다. 재질 prim은 `world/materials/berry_damage.usda` 대신 probe가 실행 시 세션 레이어에 열매 파일(berry_NNN)마다 만든다 (원래 텍스처를 그대로 넘겨야 해서).

## Review Focus

- 절단 구역에 익은 딸기가 0개 → 수확률은 0 나누기 대신 `None`. (Task 2 테스트)
- Stop 후 다시 Play → 손상·primvar·판정이 모두 0으로 돌아가야 한다. (Task 1 `reset` 테스트, Task 5 Isaac 확인)
- 상대 prim 경로가 그리퍼 접두사와 글자만 겹침(`/World/M0609/left_grip_pad2`) → 그리퍼가 아니다. 접두사는 `/` 경계로 비교. (Task 1 테스트)
- 접촉점이 메시에서 멀다(캡슐 충돌체 오프셋) → 가중치가 모두 0에 가까워도 가장 가까운 정점은 칠해진다 (최대 가중치 1로 정규화). (Task 1 테스트)
- `dt <= 0` 또는 충격량 NaN → 무시하고 손상 0. (Task 1 테스트)
- `berries.json`에 없는 열매 → `ripe=None`, 익음 분모·오절단에서 제외하고 경고. (Task 2 테스트)

---

### Task 1: 손상 모델 (`damage_model.py`)

**Files:**
- Create: `ros_ws/src/Hoteasik/harvest_eval/damage_model.py`
- Create: `ros_ws/src/Hoteasik/harvest_eval/config/damage.yaml`
- Test: `ros_ws/src/Hoteasik/harvest_eval/tests/test_damage_model.py`

**Interfaces:**
- Produces:
  - `@dataclass DamageConfig`: `f_grip_n=10.0`, `k_grip=0.1`, `j_impact_ns=0.02`, `k_impact=10.0`, `d_full=1.0`, `sigma_m=0.006`, `update_hz=5.0`, `drop_z_m=0.15`, `held_radius_m=0.05`, `grade_bounds=(0.1, 0.5)`, `gripper_prefixes=('/World/M0609/left_inner_finger', '/World/M0609/right_inner_finger', '/World/M0609/left_grip_pad', '/World/M0609/right_grip_pad')`
  - `load_config(path: str | None) -> DamageConfig` (None이면 기본값, yaml 키는 필드 이름과 같음)
  - `classify_partner(partner_path: str, fruit_paths: set[str], cfg: DamageConfig) -> str` → `'gripper' | 'fruit' | 'other'`
  - `vertex_weights(vertices_local: np.ndarray (N,3), point_local: np.ndarray (3,), sigma: float) -> np.ndarray (N,)` — `exp(-(r/σ)²)`를 최대값 1로 정규화
  - `class DamageAccumulator(cfg)`:
    - `register(fruit_id: str, vertices_local: np.ndarray) -> None`
    - `add_contact(fruit_id: str, kind: str, point_local: np.ndarray, impulse_ns: float, dt: float, found: bool) -> float` (이번 ΔD 반환)
    - `damage(fruit_id) -> dict` `{'total','grip','impact','display'}` (display = min(1, total/d_full))
    - `vertex_damage(fruit_id) -> np.ndarray (N,) float32, 0~1`
    - `pop_dirty() -> set[str]` (마지막 호출 뒤 값이 바뀐 열매)
    - `reset() -> None` (등록은 유지, 값만 0)

- [ ] **Step 1: 실패하는 테스트 작성** — `tests/test_damage_model.py` (domain_gap 테스트처럼 `sys.path`에 상위 폴더 추가, pytest로도 실행 가능)

```python
def test_grip_below_threshold_no_damage():
    acc = _acc(); assert acc.add_contact('f', 'gripper', P, impulse_ns=0.05, dt=0.01, found=False) == 0.0   # F=5N < 10N
def test_grip_accumulates_over_threshold():
    acc = _acc(); d = acc.add_contact('f', 'gripper', P, impulse_ns=0.2, dt=0.01, found=False)          # F=20N
    assert d == pytest.approx((20 - 10) * 0.01 * 0.1)
    assert acc.damage('f')['grip'] == pytest.approx(d)
def test_impact_only_on_found():
    acc = _acc()
    assert acc.add_contact('f', 'other', P, impulse_ns=0.5, dt=0.01, found=False) == 0.0
    assert acc.add_contact('f', 'other', P, impulse_ns=0.5, dt=0.01, found=True) == pytest.approx((0.5 - 0.02) * 10.0)
def test_fruit_contact_counts_as_impact():
    acc = _acc(); assert acc.add_contact('f', 'fruit', P, 0.5, 0.01, True) > 0 and acc.damage('f')['grip'] == 0
def test_bad_dt_or_nan_ignored():
    acc = _acc()
    assert acc.add_contact('f', 'gripper', P, 0.2, 0.0, False) == 0.0
    assert acc.add_contact('f', 'other', P, float('nan'), 0.01, True) == 0.0
def test_display_clipped_to_one():
    acc = _acc(); acc.add_contact('f', 'other', P, 10.0, 0.01, True); assert acc.damage('f')['display'] == 1.0
def test_vertex_paint_local_and_max_one():
    acc = _acc(); acc.add_contact('f', 'other', VERTS[0], 0.2, 0.01, True)
    v = acc.vertex_damage('f'); assert v[0] > v[-1] and v.max() <= 1.0 and v.dtype == np.float32
def test_far_point_still_paints_nearest():
    w = vertex_weights(VERTS, np.array([1.0, 0, 0]), 0.006); assert w.max() == pytest.approx(1.0)
def test_partner_prefix_boundary():
    cfg = DamageConfig()
    assert classify_partner('/World/M0609/left_grip_pad/collisions/mesh_0/box', set(), cfg) == 'gripper'
    assert classify_partner('/World/M0609/left_grip_pad2/box', set(), cfg) == 'other'
    assert classify_partner('/A/Fruit_1/fruit_collider', {'/A/Fruit_1'}, cfg) == 'fruit'
def test_dirty_and_reset():
    acc = _acc(); acc.add_contact('f', 'other', P, 0.5, 0.01, True)
    assert acc.pop_dirty() == {'f'} and acc.pop_dirty() == set()
    acc.reset(); assert acc.damage('f')['total'] == 0 and acc.vertex_damage('f').max() == 0 and acc.pop_dirty() == {'f'}
def test_load_config_overrides(tmp_path):
    p = tmp_path / 'd.yaml'; p.write_text('f_grip_n: 3.0\n'); assert load_config(str(p)).f_grip_n == 3.0
```
`_acc()`는 기본 설정으로 `'f'`를 `VERTS`(정점 5개, x축 0~0.04 m)로 등록한다. `P = VERTS[0]`.

- [ ] **Step 2: 실패 확인** — Run: `cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/harvest_eval && python3 -m pytest tests/test_damage_model.py -v` · Expected: FAIL (`ModuleNotFoundError: damage_model`)

- [ ] **Step 3: 구현** — 위 Interfaces 그대로. `config/damage.yaml`에는 DamageConfig 기본값을 주석(단위·근거: f_grip_n은 "과육 파지 안전 힘 < 10 N" 문헌값, 나머지는 v2 실행으로 보정)과 함께 적는다. 그리퍼 압축: `ΔD = max(0, F − f_grip_n)·dt·k_grip`, F = impulse/dt, found 여부 무관. 충격(`other`,`fruit`): found일 때만 `ΔD = max(0, J − j_impact_ns)·k_impact`. 정점: `v = clip(v + w·ΔD/d_full, 0, 1)`.

- [ ] **Step 4: 통과 확인** — 같은 명령 · Expected: 11 passed

- [ ] **Step 5: 커밋하지 않음** (cobot3 규칙)

---

### Task 2: 결과 판정과 지표 (`metrics.py`)

**Files:**
- Create: `ros_ws/src/Hoteasik/harvest_eval/metrics.py`
- Test: `ros_ws/src/Hoteasik/harvest_eval/tests/test_metrics.py`

**Interfaces:**
- Consumes: `DamageConfig` (Task 1) — `drop_z_m`, `held_radius_m`, `grade_bounds`
- Produces:
  - 열매 레코드 dict (probe·노드·CSV 공통): `{'id','prim','berry_file','ripe'(bool|None),'ripeness'(float|None),'state','damage','damage_grip','damage_impact','cut_time'(float|None)}`
  - `classify_outcome(cut: bool, cut_z: float | None, z_now: float, gripper_dist_m: float | None, gripper_contact: bool, cfg) -> str` → `'uncut' | 'cut_held' | 'cut_dropped' | 'cut'` (우선순위: uncut → cut_dropped → cut_held → cut)
  - `damage_grade(display: float, cfg) -> str` → `'none' | 'light' | 'severe'` (`< b0` none, `< b1` light, 그 외 severe)
  - `summarize(fruits: list[dict], cfg) -> dict` 키: `n_fruits, ripe_total, ripe_cut, ripe_harvest_rate(float|None), unripe_cut, dropped, unknown_ripeness, cut_damage_mean(float|None), cut_damage_max(float|None), grade_counts{'none','light','severe'}(절단된 열매만), neighbor_damaged(미절단인데 damage>0 수)`
  - `write_fruit_csv(path: str, fruits: list[dict]) -> None` (열 순서 = 레코드 키 순서)
  - `write_summary_json(path: str, summary: dict, meta: dict) -> None` (`{'meta':..., 'summary':...}`, UTF-8, ensure_ascii=False)

- [ ] **Step 1: 실패하는 테스트 작성**

```python
def test_outcome_order():
    c = DamageConfig()
    assert classify_outcome(False, None, 1.0, None, False, c) == 'uncut'
    assert classify_outcome(True, 1.0, 0.80, 0.01, True, c) == 'cut_dropped'   # 0.20 m 낙하가 우선
    assert classify_outcome(True, 1.0, 0.95, 0.03, False, c) == 'cut_held'
    assert classify_outcome(True, 1.0, 0.95, None, True, c) == 'cut_held'
    assert classify_outcome(True, 1.0, 0.95, 0.20, False, c) == 'cut'
def test_summary_counts():
    s = summarize([_f(True, 'cut', 0.3), _f(True, 'uncut', 0.0), _f(False, 'cut_dropped', 0.6), _f(False, 'uncut', 0.05)], DamageConfig())
    assert (s['ripe_total'], s['ripe_cut'], s['unripe_cut'], s['dropped']) == (2, 1, 1, 1)
    assert s['ripe_harvest_rate'] == 0.5 and s['neighbor_damaged'] == 1
    assert s['grade_counts'] == {'none': 0, 'light': 1, 'severe': 1}
def test_summary_no_ripe_is_none():
    s = summarize([_f(False, 'uncut', 0)], DamageConfig()); assert s['ripe_harvest_rate'] is None and s['cut_damage_mean'] is None
def test_unknown_ripeness_excluded():
    s = summarize([_f(None, 'cut', 0)], DamageConfig()); assert s['ripe_total'] == 0 and s['unripe_cut'] == 0 and s['unknown_ripeness'] == 1
def test_writers_roundtrip(tmp_path):
    fr = [_f(True, 'cut', 0.3)]; write_fruit_csv(str(tmp_path / 'a.csv'), fr)
    assert list(csv.DictReader(open(tmp_path / 'a.csv')))[0]['state'] == 'cut'
    write_summary_json(str(tmp_path / 'a.json'), summarize(fr, DamageConfig()), {'zones': ['aisle0_z1']})
    assert json.load(open(tmp_path / 'a.json'))['meta']['zones'] == ['aisle0_z1']
```
`_f(ripe, state, damage)`는 레코드 dict를 만든다 (`damage` = display 값).

- [ ] **Step 2: 실패 확인** — Run: `python3 -m pytest tests/test_metrics.py -v` · Expected: FAIL (`ModuleNotFoundError: metrics`)
- [ ] **Step 3: 구현** — 위 Interfaces 그대로.
- [ ] **Step 4: 통과 확인** — Run: `python3 -m pytest tests -v` · Expected: 16 passed
- [ ] **Step 5: 커밋하지 않음**

---

### Task 3: 멍 재질 MDL + 확인 실험 (위험 관문)

**Files:**
- Create: `world/materials/berry_damage.mdl`
- Create: `ros_ws/src/Hoteasik/harvest_eval/tools/spike_damage_mdl.py`

**Interfaces:**
- Produces: MDL 모듈 `berry_damage`, material `BerryDamage(...)`. 매개변수 = 원래 `OmniPBR_ClearCoat`가 열매에서 쓰는 입력 전부(probe가 원래 Shader의 `inputs:*`를 그대로 복사) + `color bruise_color = color(0.30, 0.15, 0.06)`, `float bruise_roughness = 0.85`.
  몸체: `::OmniPBR_ClearCoat::OmniPBR_ClearCoat(...)`를 호출하고 `diffuse_tint`를 `lerp(diffuse_tint, bruise_color·(텍스처 무시 비율), d)`로, `reflection_roughness_constant`를 `lerp(원래, bruise_roughness, d)`로 넘긴다. `d = ::scene::data_lookup_float("damage", 0.0)`.
  (텍스처에 곱해지는 tint만으로 충분히 갈색이 안 되면 `diffuse_texture` 결과와 `bruise_color`를 직접 섞는 방식으로 바꾼다 — spike에서 결정.)
- Produces: `spike_damage_mdl.py --berry world/strawberries/berry_000.usd [--mode mdl|whole]` — 빈 스테이지에 열매 하나를 참조로 놓고, 원래 Shader 입력을 복사한 `BerryDamage` 재질을 바인딩하고, `primvars:damage`(float[], vertex, default 값)에 정점 x<0 쪽 절반만 1.0을 쓴 뒤 창을 띄워 둔다. `--mode whole`은 대체안 C(열매 전체 `diffuse_tint` 갈색)를 같은 화면에 띄운다.

- [ ] **Step 1: MDL과 spike 스크립트 작성** — Isaac 확장의 OmniPBR_ClearCoat 시그니처 확인: `find ~/isaacsim -name OmniPBR_ClearCoat.mdl` 후 매개변수 목록 그대로 사용.
- [ ] **Step 2: 사용자 실행 요청** — Run (사용자): `isaac_python ~/Desktop/cobot3/ros_ws/src/Hoteasik/harvest_eval/tools/spike_damage_mdl.py --berry ~/Desktop/cobot3/world/strawberries/berry_000.usd 2>&1 | tee ~/Desktop/cobot3/logs/spike_damage_mdl.log`
  Expected: 열매 한쪽 절반만 갈색, 경계가 부드럽다. 로그에 MDL 컴파일 오류 없음.
- [ ] **Step 3: 판정 기록** — 결과를 `harvest_eval/README.md`의 "MDL 확인" 절에 적는다. 실패(전체 갈색 / 변화 없음 / 컴파일 오류)면 Task 4의 `paint_mode` 기본값을 `'whole'`로 두고 사용자에게 알린다.
- [ ] **Step 4: 커밋하지 않음**

---

### Task 4: Isaac probe (`damage_probe.py`)

**Files:**
- Create: `ros_ws/src/Hoteasik/harvest_eval/damage_probe.py`
- Create: `ros_ws/src/Hoteasik/harvest_eval/fruit_registry.py`
- Test: `ros_ws/src/Hoteasik/harvest_eval/tests/test_fruit_registry.py`

**Interfaces:**
- Consumes: `DamageAccumulator`, `classify_partner`, `DamageConfig` (Task 1); `classify_outcome`, 레코드 dict (Task 2); `BerryDamage` MDL (Task 3); `PlantVariantCutter._slots` / `._cut_slots` (munhyok, 읽기만)
- Produces:
  - `fruit_registry.py` (pxr 없이 테스트할 수 있는 부분):
    - `ripe_lookup(berries_json: str) -> dict[str, tuple[bool, float]]` (`'berry_014.usd' -> (ripe, ripeness)`)
    - `fruit_id(slot_path: str) -> str` — 경로에서 `Row_xx/.../Plant_xxxxx` 와 `Truss_k/Fruit_j`를 뽑아 `'Row_00/Plant_00000/Truss_0/Fruit_1'`
  - `damage_probe.py`:
    - `class DamageProbe(stage, cutters, cfg: DamageConfig, berries_json: str, paint_mode: str = 'mdl', outcome_markers: bool = True, publish: bool = True)`
    - `step(sim_time: float, dt: float) -> None` — 매 Play 프레임 호출
    - `records() -> list[dict]` — Task 2 레코드
    - `reset() -> None` — Stop에서 호출: 누적 0, primvar 0, 마커·판정 초기화
    - `close() -> None`
- 동작 결정:
  - 시작 시 cutters의 `_slots` 키(Fruit_j 경로)마다: `Fruit_j/Berry`의 참조 파일 이름(`domain_gap/capture_sim_gt.py:berry_file`과 같은 방식)으로 익음 매칭, `Fruit_j/Berry/Body` 정점을 Fruit_j 로컬 좌표로 변환·캐시해 `register`, `PhysxContactReportAPI` 적용(threshold 0), 세션 레이어에 berry 파일별 `BerryDamage` 재질을 만들어 Body에 바인딩(원래 Shader `inputs:*` 복사), `primvars:damage` 0 생성.
  - 접촉: `get_physx_simulation_interface().subscribe_contact_report_events` 콜백에서 헤더 actor0/actor1 중 등록된 Fruit_j 쪽을 열매로, 다른 쪽 collider 경로를 상대로. `PhysicsUtils.decode_sdf_path`로 경로 복원. FOUND = `ContactEventType.CONTACT_FOUND`. 접촉점은 world → Fruit_j 로컬(현재 변환). 콜백이 5초 동안 한 번도 안 오는데 그리퍼가 열매 근처(5 cm)에 있었으면 `get_contact_report()` 폴링으로 바꾸고 로그를 남긴다.
  - 쓰기: `1/update_hz` 간격으로 `pop_dirty()` 열매만 `primvars:damage` 갱신(`paint_mode='whole'`이면 재질 `diffuse_tint`만).
  - 판정: 새로 `_cut_slots`에 들어온 열매는 그 순간의 z와 `sim_time`을 기록. 그리퍼 거리 = 양쪽 grip_pad 중점과 열매 사이 거리. `classify_outcome` 사용.
  - 마커: `/World/HarvestEval/Markers/<id>` 반지름 3 mm 구, 열매 위 1 cm, `displayColor` 초록/빨강/보라, 덜 익음·미절단은 숨김. 충돌 없음.
  - 발행: rclpy가 있으면 `/eval/fruit_states`(String JSON `{'sim_time', 'zones', 'fruits': records()}`, RELIABLE + TRANSIENT_LOCAL, 바뀔 때 + 1초마다). 없으면 경고 한 번.

- [ ] **Step 1: `fruit_registry` 실패하는 테스트 작성**

```python
def test_fruit_id():
    p = '/World/Farm/Row_00/PlantsV2/Plant_00000/Strawberry/Plant/Variant/Truss_0/Fruit_1'
    assert fruit_id(p) == 'Row_00/Plant_00000/Truss_0/Fruit_1'
def test_ripe_lookup():
    m = ripe_lookup(str(REPO / 'world/strawberries/berries.json'))
    assert m['berry_000.usd'] == (True, pytest.approx(0.941)) and m['berry_001.usd'][0] is False
```
- [ ] **Step 2: 실패 확인** — Run: `python3 -m pytest tests/test_fruit_registry.py -v` · Expected: FAIL
- [ ] **Step 3: `fruit_registry.py` 구현, 통과 확인** — Run: `python3 -m pytest tests -v` · Expected: 18 passed
- [ ] **Step 4: `damage_probe.py` 구현** — 위 동작 결정대로. Isaac 의존 import는 모듈 안 함수에서 한다 (테스트 수집이 깨지지 않게).
- [ ] **Step 5: 문법 확인** — Run: `python3 -m py_compile damage_probe.py` · Expected: 출력 없음
- [ ] **Step 6: 커밋하지 않음**

---

### Task 5: Isaac 실행 스크립트 (`run_eval_sim.py`) + Isaac 확인

**Files:**
- Create: `ros_ws/src/Hoteasik/harvest_eval/run_eval_sim.py`

**Interfaces:**
- Consumes: v2 `tools/run_cut_sim.py`의 `parse_args`, `find_cut_plants`, `setup_cutters`, `set_fruit_gravity`, `SimStatePublisher`, `ROBOT_ROOT` (import만, 파일 수정 없음); `DamageProbe` (Task 4); `summarize`, `write_fruit_csv`, `write_summary_json` (Task 2)
- Produces: CLI — `run_cut_sim.py`의 옵션 전부 + `--damage-config PATH`(기본 `config/damage.yaml`), `--paint-mode mdl|whole`(기본 Task 3 결과), `--no-outcome-markers`, `--no-eval`(probe 없이 = 부하 비교용), `--out-dir`(기본 `~/Desktop/cobot3/logs`)
- 동작: `run_cut_sim.main()`의 순서를 그대로 따르고, cutter step 루프 직후 `probe.step(t, dt)`. dt = 이번 프레임 타임라인 시간 차(음수·0이면 건너뜀). Stop 콜백에서 **먼저** `summarize` + `harvest_eval_<YYYYmmdd_HHMMSS>.json/.csv` 저장 후 `probe.reset()`. 종료 시에도 저장. 10초마다 재생 FPS를 로그에 남긴다(부하 비교용).
- `parse_args` 재사용: v2 parser에 옵션을 추가할 수 없으면 `argparse.ArgumentParser(parents=...)` 대신 v2 `parse_args(argv)`에 남은 인자만 넘기는 `parse_known_args` 방식.

- [ ] **Step 1: 구현**
- [ ] **Step 2: 문법 확인** — Run: `python3 -m py_compile run_eval_sim.py`
- [ ] **Step 3: 사용자 Isaac 확인 1 — 정지 상태** — Run (사용자): `isaac_python .../harvest_eval/run_eval_sim.py --cut-zones aisle0_z1 2>&1 | tee ~/Desktop/cobot3/logs/eval_sim_idle.log`, Play 10초 후 Stop.
  Expected: 로그에 `등록 열매 N개`(v2 로그의 "절단 대상 딸기" 수와 같음), Stop 시 저장된 JSON의 `cut_damage_max`가 None, CSV 모든 `damage == 0`. 접촉 콜백 수신 여부 로그.
- [ ] **Step 4: 사용자 Isaac 확인 2 — v2 전체 실행** — Isaac은 위 명령, ROS는 v2 런치 그대로. 구역 완료 후 Stop.
  Expected: 칼로 자른 열매 마커 초록, 쥔 면만 갈색, JSON 생성. 같은 절차 2회 → `ripe_cut`, `dropped` 같음. `--no-eval` 실행과 FPS 차이 10% 이내.
- [ ] **Step 5: 결과로 임계값 보정** — 로그의 그리퍼 F 분포·충격량 분포를 보고 `config/damage.yaml`을 조정, 근거를 README에 적는다 (사용자 확인 후).
- [ ] **Step 6: 커밋하지 않음**

---

### Task 6: ROS 평가 노드 (`harvest_eval_node.py`) + README

**Files:**
- Create: `ros_ws/src/Hoteasik/harvest_eval/harvest_eval_node.py`
- Create: `ros_ws/src/Hoteasik/harvest_eval/README.md`
- Test: `ros_ws/src/Hoteasik/harvest_eval/tests/test_eval_node_logic.py`

**Interfaces:**
- Consumes: `/eval/fruit_states` (Task 4 JSON), `/sim/state`; `summarize`, writers (Task 2); `load_config` (Task 1)
- Produces:
  - `parse_fruit_states(text: str) -> tuple[float, list[str], list[dict]]` (sim_time, zones, fruits; 깨진 JSON이면 `ValueError`)
  - 노드 `harvest_eval`: 받을 때마다 `/eval/summary`(String JSON, latched) 발행, `/sim/state`가 `stopped`로 바뀌거나 노드 종료 시 마지막 상태를 `logs/harvest_eval_ros_<시각>.json/.csv`로 저장. 콘솔에 한 줄 요약: `익은 딸기 수확 3/12 (25.0%) | 오절단 0 | 낙하 1 | 멍 평균 0.12 최대 0.41`.
  - 파라미터: `damage_config`, `out_dir`.

- [ ] **Step 1: 실패하는 테스트 작성**

```python
def test_parse_ok():
    t, z, f = parse_fruit_states(json.dumps({'sim_time': 1.5, 'zones': ['aisle0_z1'], 'fruits': [REC]}))
    assert t == 1.5 and z == ['aisle0_z1'] and f[0]['id'] == REC['id']
def test_parse_bad():
    with pytest.raises(ValueError): parse_fruit_states('{not json')
```
- [ ] **Step 2: 실패 확인** — Run: `python3 -m pytest tests/test_eval_node_logic.py -v` · Expected: FAIL
- [ ] **Step 3: 구현** — `parse_fruit_states`는 rclpy import 없이 모듈 위쪽에, rclpy는 `main()` 안에서 import.
- [ ] **Step 4: 통과 확인** — Run: `python3 -m pytest tests -v` · Expected: 20 passed
- [ ] **Step 5: README 작성** — 실행 명령(설계 6절), 지표 정의(설계 5.4), 손상식(5.2), 화면 표식 색, MDL 확인 결과(Task 3), 보정 근거(Task 5), 한계(놓친 원인 분류 없음, 상대 지수).
- [ ] **Step 6: 사용자 ROS 확인** — Run (사용자): `source /opt/ros/humble/setup.bash && python3 .../harvest_eval/harvest_eval_node.py 2>&1 | tee ~/Desktop/cobot3/logs/harvest_eval.log` 를 Task 5 Step 4와 함께. Expected: 요약 줄이 갱신되고 Stop 시 파일 저장, Isaac 쪽 JSON과 숫자 같음.
- [ ] **Step 7: 커밋하지 않음** — 끝에 `git status`로 바뀐 파일 목록을 사용자에게 보여 준다.
