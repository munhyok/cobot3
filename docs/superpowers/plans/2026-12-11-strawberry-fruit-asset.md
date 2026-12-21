# 딸기 과육 에셋 생성 + 배치 변형 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 씨를 텍스처로 표현한 실사형 딸기 과육 USD N 개를 만들고, `strawberry_plant.usd` 를 참조해 9/10/11 자리 × 흩어짐/뭉침 배치 변형 USD 를 만든다.

**Architecture:** 순수 numpy 모듈(형상·텍스처·배치 계산)과 pxr 를 쓰는 USD 작성 모듈을 분리한다. numpy 모듈은 시스템 python3 + pytest 로, USD 모듈은 Isaac Sim python 으로 도는 확인 스크립트로 검증한다. 원본 USD 는 참조만 하고 수정하지 않는다.

**Tech Stack:** Python 3 (numpy, Pillow), OpenUSD (`pxr`, Isaac Sim 5.1.0 내장), MDL `OmniPBR_ClearCoat.mdl`, pytest 7 (시스템 python3).

**Spec:** `docs/superpowers/specs/2026-12-11-strawberry-fruit-asset-design.md`

## Global Constraints

- **git commit / push / PR 금지** (프로젝트 규칙). 각 Task 끝은 "변경 파일 목록 확인"으로 대신한다.
- 원본 `ros_ws/src/Hoteasik/isaac/world/strawberry_plant.usd`, `strawberry_view_world.usd`, `strawberry_view_world.py` 는 수정하지 않는다.
- 코드 위치: `ros_ws/src/Hoteasik/isaac/strawberry_asset/` (이하 `SA/`). 출력: `ros_ws/src/Hoteasik/isaac/assets/strawberries/`, `ros_ws/src/Hoteasik/isaac/world/variants/`.
- 단위 미터, Z 위. 원본 모종 파일의 메타데이터(`upAxis=Y`, `metersPerUnit=0.01`)는 월드에서 참조될 때 무시되고 실제 값은 미터·Z-up 으로 쓰인다(측정 확인). 새 USD 는 `upAxis=Z`, `metersPerUnit=1.0`.
- 씨는 형상 굴곡 금지 — 텍스처(색·노멀·거칠기)로만.
- 씨: 길이 1.0–1.3 mm, 폭 0.7–0.9 mm, 개수 150–200개(40 mm 딸기 기준), 표면 t ∈ [0.08, 0.96] 에만.
- 기본값: 딸기 20개, 익은 비율 0.7 (ripe 익음값 0.85–1.0, unripe 0.1–0.6), 생성 길이 30–50 mm, 텍스처 1024 px.
- 배치: 딸기 크기는 생성 크기 그대로 (사용자 결정 2026-12-11, 원래 자리도 겹침 검사), 주축 회전 0–360°, 기울기 ±10°, cluster 3–5개, 과육 간격 0–5 mm, 기본 변형 (9,10,11) × (spread, cluster) × 2 = 12개.
- 재질: `OmniPBR_ClearCoat.mdl` (설치 경로 `~/isaacsim/kit/mdl/core/Base/`). 스펙의 "OmniPBR + clearcoat" 를 이 MDL 로 구현한다.
- 텍스처·참조 경로는 모두 **상대경로**.
- D4 프로파일·팀원 코드 출처 표기 유지 (CC-BY-NC-SA, 브랜치 `djshs2017_strawberry-sim` `6f096ed`).
- 실행 환경: numpy 테스트 `cd SA && python3 -m pytest tests -q`. USD 스크립트는 `SA/isaac_py.sh <script>` (Isaac python + `omni.usd.libs` 경로 설정).

## Review Focus

1. 길쭉한(D4 aspect 큰) 딸기 둘이 cluster 에서 구 근사로는 안 겹치는데 실제로는 관통 → 구 반지름을 `max_radius` 로 잡고, 길이 방향은 캡슐 근사로 검사 (Task 6 `test_capsule_gap_long_berries`).
2. u 이음매(u≈0/1)에 걸친 씨가 한쪽에서 잘림 → 스탬프가 u 방향으로 감겨야 함 (Task 3 `test_stamp_wraps_seam`).
3. 출력 폴더를 다른 곳으로 옮기면 텍스처·참조가 깨짐 → 절대경로 금지 (Task 4/8 확인 스크립트에서 경로가 `./` 또는 `../` 로 시작하는지 검사).
4. cluster 자리를 못 찾는 경우(공간 부족) 무한 반복 → 시도 횟수 초과 시 `PlacementError` (Task 6 `test_cluster_gives_up`). CLI 는 해당 변형 seed 를 바꿔 재시도하고 로그를 남긴다.
5. 같은 seed 로 다시 돌리면 결과가 달라짐 → 같은 seed = 같은 `berries.json`/`variants.json` (Task 5/8 재현성 검사).

---

### Task 1: 실행 환경 + D4 프로파일 복사 + 근거 문서

**Files:**
- Create: `SA/isaac_py.sh`, `SA/tests/conftest.py`, `SA/third_party/d4_profiles/profiles.json`, `SA/third_party/d4_profiles/SOURCE.md`, `SA/REFERENCES.md`
- Test: `SA/tests/test_env.py`

**Interfaces:**
- Produces: `isaac_py.sh <script.py> [args]` — `OMNI_USD_LIBS=$(ls -d ~/isaacsim/extscache/omni.usd.libs-*|head -1)`, `PYTHONPATH=$OMNI_USD_LIBS:$SA`, `LD_LIBRARY_PATH=$OMNI_USD_LIBS/bin:$LD_LIBRARY_PATH`, `exec ~/isaacsim/python.sh "$@"`. `conftest.py` 는 `SA/` 를 `sys.path` 앞에 넣는다.

- [ ] **Step 1:** 프로파일·출처 복사: `git -C /home/rokey/cobot3 show origin/djshs2017_strawberry-sim:ws/src/djshs2017/strawberry_sim/third_party/d4_profiles/profiles.json > SA/third_party/d4_profiles/profiles.json` (SOURCE.md 도 같은 방식).
- [ ] **Step 2: 테스트 작성** `test_env.py::test_d4_profiles_present` — JSON `schema_version == 1`, `len(profiles) == 199`, 각 항목 `p, q, aspect > 0`.
- [ ] **Step 3:** `isaac_py.sh`, `conftest.py` 작성, `chmod +x`.
- [ ] **Step 4:** `REFERENCES.md` — 스펙 6장 표를 그대로 옮기고, 각 행에 "이 근거를 쓰는 코드" 열(모듈/함수명)을 추가.
- [ ] **Step 5: 확인** `cd SA && python3 -m pytest tests -q` → PASS. `SA/isaac_py.sh -c "import pxr.Usd; print('ok')"` → 마지막 줄 `ok`.

---

### Task 2: 형상 모듈 `berry_shape.py`

**Files:**
- Create: `SA/berry_shape.py`
- Test: `SA/tests/test_berry_shape.py`

**Interfaces:**
- Consumes: `third_party/d4_profiles/profiles.json`
- Produces:
  - `@dataclass BerryShape: length: float, radius: float, p: float, q: float, profile_id: str, sun_dir: float`
  - `load_d4_profiles() -> tuple[dict, ...]` (lru_cache)
  - `sample_shape(rng: np.random.Generator, length_range=(0.030, 0.050)) -> BerryShape` — 프로파일 균등 선택, `radius = length / (2*aspect)`.
  - `profile_radius(shape, t: np.ndarray) -> np.ndarray` — 팀원 `_profile` 정규화식 × `shape.radius` (m).
  - `meridian_speed(shape, t) -> np.ndarray` — `|dP/dt|` (m), 수치 미분.
  - `surface_area(shape) -> float` — `∫ 2π r(t) |dP/dt| dt` 수치 적분.
  - `ripeness_colors(t, phi, ripeness, sun_dir) -> tuple[np.ndarray, np.ndarray]` — 팀원 함수 그대로 이식 (팔레트 상수 `GREEN, WHITE, LIGHT_RED, DEEP_RED, OVERRIPE, ACHENE_UNRIPE, ACHENE_RIPE` 포함, 출처 주석).
  - `@dataclass BodyMesh: points (N,3) f32, face_vertex_counts (F,) i32, face_vertex_indices i32, normals (N,3) f32, st (N,2) f32, t (N,) f32, phi (N,) f32`
  - `make_body_mesh(shape, n_rings=48, n_seg=64) -> BodyMesh`

- [ ] **Step 1: 테스트 작성**
  - `test_sample_shape_ranges`: seed 0..49 로 뽑은 형상 모두 `0.030 <= length <= 0.050`, `profile_id` 가 프로파일 id 집합 안.
  - `test_body_frame`: `make_body_mesh` 의 `points[:,2].min() >= -1e-6`, `points[:,2].max() ≈ length` (상대오차 2%), XY 최대 반경 ≈ `radius` (5%).
  - `test_body_uv_seam`: `st` 가 `[0,1]²` 안, u=0 열과 u=1 열이 같은 위치(복제 정점)에 있고 그 두 열의 `normals` 가 같다(이음매 음영 없음).
  - `test_body_vertex_budget`: 기본 해상도 정점 수 2000–4000.
  - `test_body_closed_outward`: 면 노멀 평균이 바깥(점 - 축 방향 성분과 내적 > 0)을 향한다.
  - `test_ripeness_colors_ripe_is_red`: `ripeness=1.0` 에서 t>0.2 정점 평균 R > G·3.
- [ ] **Step 2:** `python3 -m pytest tests/test_berry_shape.py -q` → FAIL (모듈 없음).
- [ ] **Step 3: 구현** — 메시 구성: 링 `t = linspace(0,1,n_rings+2)[1:-1]`, 열 `n_seg+1` 개(이음매 복제), `z = +length*t` (원점 = 꽃받침 쪽 끝 중심, +Z = 끝 방향). 극점은 열마다 정점 하나씩(`n_seg+1` 개, 같은 위치, u 는 열 값, v=0/1) — 위 극점 z = `0.06*length` (꽃받침 자리 오목, 팀원 값). `st = (phi/2π, t)`. 노멀은 면적 가중 후 같은 위치(이음매·극점) 정점끼리 평균. 씨 홈 관련 코드는 이식하지 않는다.
- [ ] **Step 4:** 테스트 → PASS.

---

### Task 3: 텍스처 모듈 `berry_texture.py`

**Files:**
- Create: `SA/berry_texture.py`
- Test: `SA/tests/test_berry_texture.py`

**Interfaces:**
- Consumes: `BerryShape, profile_radius, meridian_speed, surface_area, ripeness_colors` (Task 2)
- Produces:
  - 상수: `ACHENE_LEN=(1.0e-3, 1.3e-3)`, `ACHENE_WID=(0.7e-3, 0.9e-3)`, `ACHENE_T_RANGE=(0.08, 0.96)`, `ACHENES_PER_M2` (40 mm·종횡비 1.25 딸기 면적 기준 175개가 되도록 모듈 로드 시 계산), `ACHENE_COUNT_CLIP=(100, 250)`, `PIT_SCALE=1.4` (홈 반경 / 씨 반경), `PIT_DEPTH=0.25e-3`, `SEED_BUMP=0.12e-3`, `ROUGH_FLESH=0.25`, `ROUGH_SEED=0.60`
  - `achene_count(shape) -> int`
  - `achene_uv(shape, n) -> np.ndarray` (n,2) — Vogel: k번째 씨의 t 는 `ACHENE_T_RANGE` 구간 누적 면적 비율 `(k+0.5)/n` 의 역함수, u = `(k * golden_angle / 2π) % 1`.
  - `stamp_ellipses(canvas: np.ndarray, uv: np.ndarray, half_px: np.ndarray, angle: np.ndarray, value_fn) -> None` — u 방향 감김(wrap) 처리.
  - `height_to_normal(height: np.ndarray, m_per_px_u: np.ndarray, m_per_px_v: float|np.ndarray) -> np.ndarray` — Blinn 유한차분, 행(v)마다 u 방향 미터 스케일이 다름(`2π r(t)/W`). 출력 탄젠트 공간 (x=+u, y=+v, z=out), `uint8 = (n*0.5+0.5)*255`.
  - `@dataclass BerryTextures: albedo (H,W,3) u8, normal (H,W,3) u8, roughness (H,W) u8`
  - `make_textures(shape, ripeness: float, rng, size=1024) -> BerryTextures`
  - `save_textures(tex, out_dir: Path, stem: str) -> dict[str, Path]` — `{stem}_albedo.png`, `{stem}_normal.png`, `{stem}_rough.png`

- [ ] **Step 1: 테스트 작성**
  - `test_achene_count_40mm`: 길이 0.040, 종횡비 1.25 형상 → `150 <= achene_count <= 200`.
  - `test_achene_uv_range`: 모든 v ∈ [0.08, 0.96], u ∈ [0,1).
  - `test_achene_uv_uniform_area`: 표면을 t 로 4등분 면적 구간으로 나눴을 때 구간별 씨 수 차이 ≤ 15%.
  - `test_achene_pixel_size`: 1024 px, 40 mm 딸기에서 t=0.5 의 씨 하나를 찍은 마스크의 u 방향 폭(px) × `m_per_px_u` ≈ 씨 폭 0.7–0.9 mm (±0.2 mm).
  - `test_stamp_wraps_seam`: u=0.999 에 찍은 타원이 캔버스 왼쪽 끝 열과 오른쪽 끝 열 모두에 값이 있다.
  - `test_flat_height_gives_flat_normal`: 0 높이맵 → 모든 픽셀 (128,128,255) (±1).
  - `test_roughness_values`: 씨 중심 픽셀 ≈ `ROUGH_SEED*255`, 씨 없는 영역 ≈ `ROUGH_FLESH*255` (±2).
  - `test_textures_deterministic`: 같은 rng seed → 세 배열 동일.
- [ ] **Step 2:** 테스트 → FAIL.
- [ ] **Step 3: 구현** — 순서: (1) 바탕색 `ripeness_colors(T, PHI)` 를 텍스처 격자(행=v=t, 열=u)에서 계산, (2) 씨 위치·크기·방향(장축 = 자오선 방향 ± 15° 무작위) 결정, (3) 높이맵: 홈(반경 `PIT_SCALE`×, 깊이 `-PIT_DEPTH`, 코사인 단면) + 씨(+`SEED_BUMP`), (4) 씨 색 `ACHENE_UNRIPE→ACHENE_RIPE` 를 익음값으로 보간, 씨마다 밝기 ±10%, (5) 거칠기 맵. 색은 sRGB 로 저장 (팔레트는 linear → `x**(1/2.2)`).
- [ ] **Step 4:** 테스트 → PASS.

---

### Task 4: 딸기 USD 작성 `usd_berry.py`

**Files:**
- Create: `SA/usd_berry.py`
- Test: `SA/tests/check_berry_usd.py` (Isaac python 확인 스크립트, assert 기반)

**Interfaces:**
- Consumes: `BodyMesh` (Task 2), `save_textures` 반환 dict (Task 3)
- Produces:
  - 상수 `MATERIAL_DEFAULTS = dict(reflection_roughness_texture_influence=1.0, enable_clearcoat=True, clearcoat_weight=0.5, clearcoat_reflection_roughness=0.08, clearcoat_flatten=0.0, bump_factor=1.0, clearcoat_bump_factor=1.0)` — 시각 보정 대상.
  - `write_berry_usd(path: Path, mesh: BodyMesh, tex: dict[str, Path], material: dict = MATERIAL_DEFAULTS) -> None`
  - USD 구조: `/Berry` (Xform, defaultPrim, `kind=component`) → `Body` (Mesh: points, faceVertexCounts/Indices, normals vertex, `primvars:st` TexCoord2f vertex, subdivisionScheme none, extent) ; `/Berry/Looks/BerryMat` (Material) → `Shader` (`info:implementationSource=sourceAsset`, `info:mdl:sourceAsset=@OmniPBR_ClearCoat.mdl@`, `info:mdl:sourceAsset:subIdentifier=OmniPBR_ClearCoat`), 입력 `diffuse_texture`(sRGB), `normalmap_texture`·`clearcoat_normalmap_texture`·`reflectionroughness_texture`(colorSpace raw) + `MATERIAL_DEFAULTS`. 출력 `outputs:mdl:surface/displacement/volume` → 셰이더 `out`. `Body` 에 material binding. 텍스처 경로는 USD 파일 기준 상대경로.

- [ ] **Step 1: 확인 스크립트 작성** `check_berry_usd.py <out_dir>`: 임시 폴더에 seed 0 딸기 하나를 만들고 다시 열어서 — defaultPrim `/Berry`, `upAxis Z`, `metersPerUnit 1.0`, Body 에 `primvars:st` 존재·정점 수 일치, 바인딩된 셰이더의 `info:mdl:sourceAsset` 가 `OmniPBR_ClearCoat.mdl`, 텍스처 입력 3개의 경로가 `./` 로 시작하고 파일이 존재, `enable_clearcoat == True`.
- [ ] **Step 2:** `SA/isaac_py.sh SA/tests/check_berry_usd.py /tmp/claude-1000/...` → FAIL (모듈 없음).
- [ ] **Step 3:** `write_berry_usd` 구현.
- [ ] **Step 4:** 확인 스크립트 → `OK` 출력.

---

### Task 5: 딸기 생성 CLI `make_berries.py`

**Files:**
- Create: `SA/make_berries.py`, `SA/calibrate_colors.py`, `SA/tests/test_calibrate_colors.py`
- Test: `SA/tests/check_make_berries.py`

**Interfaces:**
- Consumes: Task 2–4
- Produces: CLI `make_berries.py --out DIR --count 20 --ripe-fraction 0.7 --seed 0 --tex-size 1024`. 출력 `DIR/berry_000.usd…`, `DIR/textures/berry_000_{albedo,normal,rough}.png`, `DIR/berries.json`:
  `{"seed":0, "count":20, "berries":[{"name":"berry_000","file":"berry_000.usd","seed":<int>,"ripe":true,"ripeness":0.93,"profile_id":"…","length":0.041,"max_radius":0.016,"n_achenes":171}]}`
  - 딸기 i 의 rng = `np.random.default_rng([seed, i])`. ripe 여부는 개수 기준 `round(count*ripe_fraction)` 개를 ripe 로 정하고 순서를 섞는다.

- [ ] **Step 1: 확인 스크립트 작성** — `--count 4 --tex-size 256` 으로 두 번 실행(같은 seed) → `berries.json` 동일, 파일 4개·텍스처 12개 존재, ripe 3개(0.7×4 반올림), 모든 `length ∈ [0.030,0.050]`.
- [ ] **Step 2:** 실행 → FAIL.
- [ ] **Step 3:** 구현.
- [ ] **Step 4:** 확인 → `OK`.
- [ ] **Step 5: 색 보정 기준값** `SA/calibrate_colors.py` (시스템 python3, numpy+PIL): s2 `train` 라벨(첫 5필드만 사용, 클래스 0=ripe, 1=unripe)의 bbox 가운데 50% 영역 픽셀 평균을 sRGB·linear 로 출력. 테스트 `tests/test_calibrate_colors.py::test_center_crop_mean` — 가운데가 (200,0,0)·바깥이 녹색인 합성 이미지 → 평균 (200,0,0). 출력값을 `berry_shape.py` 팔레트(`DEEP_RED`, `GREEN`, `WHITE`)와 비교해 차이가 크면 사용자에게 보여 주고 조정 여부를 묻는다 (사진 조명이 섞인 값이라 그대로 덮어쓰지 않는다).
- [ ] **Step 6: 실제 생성** `SA/isaac_py.sh SA/make_berries.py --out ros_ws/src/Hoteasik/isaac/assets/strawberries` → 20개 생성 메시지. 사용자에게 Isaac Sim 에서 `berry_000.usd` 를 열어 s1/s2 사진과 비교해 달라고 요청하고, 씨 크기·광택 피드백을 받으면 `berry_texture.py`/`MATERIAL_DEFAULTS` 상수만 조정해 다시 생성한다 (**사용자 확인 전까지 Task 6 이후로 넘어가지 않는다**).

---

### Task 6: 배치 계산 `placement_math.py` + 과경 `pedicel.py` (numpy 전용)

**Files:**
- Create: `SA/placement_math.py`, `SA/pedicel.py`
- Test: `SA/tests/test_placement_math.py`, `SA/tests/test_pedicel.py`

**Interfaces:**
- Produces (`placement_math.py`):
  - `@dataclass Slot: name: str, top: np.ndarray(3), axis: np.ndarray(3) (끝 방향 단위벡터), length: float, calyx_center: np.ndarray(3), truss_end: np.ndarray(3), frame: np.ndarray(4,4)` — 좌표는 `/Strawberry` 기준.
  - `@dataclass BerryMeta: name: str, file: str, length: float, max_radius: float, ripe: bool`
  - `rotation_a_to_b(a, b) -> np.ndarray(3,3)`
  - `slot_frame(top, axis, spin_rad) -> np.ndarray(4,4)` — 원점 top, +Z = axis, Z 축 회전 spin.
  - `random_tilt(axis, max_deg, rng) -> np.ndarray(3)`
  - `capsule_gap(top1, axis1, len1, r1, top2, axis2, len2, r2) -> float` — 축 선분 사이 최단거리 − r1 − r2 (선분 = top+axis·r .. top+axis·(len−r)).
  - `class PlacementError(RuntimeError)`
  - `@dataclass Placed: slot_name: str, berry: str, frame: np.ndarray(4,4), scale: float, new_slot: bool, source_slot: str, pedicel_start: np.ndarray|None`
  - `place_cluster(anchor: Slot, n_members: int, existing: list[tuple], berries: list[BerryMeta], rng, pedicel_range=(0.016, 0.033), gap_range=(0.0, 0.005), max_tries=500) -> list[tuple]` — 반환 원소 `(top, axis, length, radius)`. 후보: `truss_end` 중심, 반지름 = 과경 길이 샘플인 구의 아래 반구(z < truss_end.z) 위 꽃받침점; 축 = normalize(0.5·normalize(calyx−truss_end) + 0.5·(0,0,−1)); top = calyx + axis·`CALYX_TO_TOP` (원본 자리들의 꽃받침 중심→과육 top 거리 평균, Task 7 에서 측정해 넘김). 채택 조건: 모든 기존 과육과 gap ≥ 0, cluster 내 최소 한 개와 gap ≤ 0.005. `max_tries` 초과 시 `PlacementError`.
  - `@dataclass VariantPlan: name: str, n_slots: int, layout: str, seed: int, hidden_slots: list[str], hidden_bodies: list[str], placed: list[Placed]`
  - `plan_variant(slots: list[Slot], berries: list[BerryMeta], n_slots: int, layout: str, seed: int, calyx_to_top: float) -> VariantPlan` — 규칙:
    - 모든 원래 자리는 우선 `hidden_bodies` 에 넣고 새 딸기를 `Placed(new_slot=False)` 로 (frame = `slot_frame(top, random_tilt(axis,10°), U(0,2π))`, scale = slot.length·U(0.9,1.1)/berry.length).
    - spread: 그대로. cluster: anchor 무작위, 3–5 중 m 샘플, anchor 를 뺀 m−1 개 원래 자리를 `hidden_slots` 로 옮기고 `place_cluster` 로 새 자리 m−1 개(`new_slot=True`, `source_slot` = 숨긴 자리, `pedicel_start = anchor.truss_end`).
    - 11: 새 자리 1개 추가 (cluster 면 cluster 안에, spread 면 무작위 anchor 근처 `place_cluster(n_members=2)` 의 1개). `source_slot` = 무작위 원래 자리(꽃받침 모양 복제용).
    - 9: 숨겨지지 않았고 anchor 가 아닌 원래 자리 하나를 `hidden_slots` 에 추가 (과육 Placed 도 제거).
    - 딸기 선택: `berries` 에서 비복원 추출(모자라면 복원), 변형마다 ripe 비율은 berries 전체 비율을 따른다.
- Produces (`pedicel.py`): 팀원 `bezier`, `_frames`, `tube_mesh` 이식(출처 주석) + `pedicel_mesh(start, end, end_dir, radius=0.0013, sag=0.3, n=16, n_side=8) -> (points, counts, indices, normals)` — d = |end−start|; 제어점 p1 = start + (end−start)/3 − (0,0,sag·d/3) (아래로 처짐), p2 = end − end_dir·d/3 (끝에서 꼭지 방향과 접하게, end_dir = 과육 axis).

- [ ] **Step 1: 테스트 작성** (`test_placement_math.py`)
  - `test_slot_frame_maps_z_to_axis`: frame 의 3열(Z) = axis, 4열 = top.
  - `test_capsule_gap_parallel`: 평행한 두 캡슐 중심거리 0.04, r=0.015 → gap ≈ 0.01.
  - `test_capsule_gap_long_berries`: 길이 0.05·반경 0.012 두 딸기가 끝끼리 엇갈려 관통하는 배치에서 gap < 0 (구 근사였다면 ≥ 0 인 배치).
  - `test_cluster_members_touch`: 고정 seed, 빈 장면에서 `place_cluster(n_members=4)` → 모든 쌍 gap ≥ 0, 각 원소가 다른 하나와 gap ≤ 0.005, 꽃받침점이 truss_end 로부터 [0.016, 0.033] 거리, z 가 truss_end 보다 아래.
  - `test_cluster_gives_up`: truss_end 를 큰 기존 구로 둘러싸 공간이 없을 때 `PlacementError`.
  - `test_plan_counts`: 가짜 Slot 10개로 (9,10,11)×(spread,cluster) 각각 — 보이는 과육 수 = n_slots, cluster 는 anchor 주변 새 자리 수 = m−1 (m∈[3,5]), 새 자리는 모두 `pedicel_start` 가 있음.
  - `test_plan_deterministic`: 같은 seed → 같은 plan (frame 배열 동일).
  - `test_pedicel_endpoints` (`test_pedicel.py`): 곡선 첫 점 = start, 끝 점 = end, 중간점 z 가 start–end 직선보다 아래, 면 수 = (n−1)·n_side.
- [ ] **Step 2:** 테스트 → FAIL.
- [ ] **Step 3:** 구현.
- [ ] **Step 4:** 테스트 → PASS.

---

### Task 7: 원본 모종 읽기 `plant_slots.py`

**Files:**
- Create: `SA/plant_slots.py`
- Test: `SA/tests/check_plant_slots.py`

**Interfaces:**
- Consumes: `Slot`, `slot_frame` (Task 6)
- Produces:
  - `read_slots(stage) -> list[Slot]` — `/Strawberry/Plant/Berries/*/Fruit` 마다: Body·Calyx 점을 `/Strawberry` 기준으로 변환(`XformCache`, `inv(M_strawberry) @ M_prim`), Body PCA 주축, 꽃받침 중심에 가까운 끝 = top (부호를 그 끝에서 반대 방향(끝)으로 맞춘 axis), length = 주축 방향 범위, `truss_end` = `/Strawberry/Plant/Stems` 정점 중 꽃받침 중심에 가장 가까운 점.
  - `measure_calyx_to_top(slots) -> float` (평균 |calyx_center − top|)
  - `read_source_parts(stage, slot) -> dict` — 해당 자리의 Calyx(points, counts, indices, displayColor 등 primvar, 바인딩 경로)와 Stub(radius, height, axis, 행렬)을 **그 자리 frame 기준 좌표**로 반환 (새 자리에 복제할 때 frame 만 바꾸면 되도록).
  - `stub_far_end(stage, slot) -> np.ndarray(3)` — Stub 캡슐의 꽃받침 반대쪽 끝 (과경 끝점).
- [ ] **Step 1: 확인 스크립트 작성** — 원본 파일을 열어: 자리 10개, 각 length ∈ [0.025, 0.042] (측정값 0.028–0.039), axis 단위벡터, `|truss_end − calyx_center|` ∈ [0.004, 0.034] (측정값 0.0047–0.0328), Stub radius ≈ 0.0013, height ≈ 0.0124.
- [ ] **Step 2:** 실행 → FAIL. **Step 3:** 구현. **Step 4:** 실행 → `OK` 와 함께 자리별 값 표 출력.

---

### Task 8: 변형 USD 작성 `usd_variant.py` + CLI `place_berries.py`

**Files:**
- Create: `SA/usd_variant.py`, `SA/place_berries.py`
- Test: `SA/tests/check_variants.py`

**Interfaces:**
- Consumes: `VariantPlan`, `plan_variant` (Task 6), `read_slots`, `read_source_parts`, `stub_far_end`, `measure_calyx_to_top` (Task 7), `pedicel_mesh` (Task 6), `berries.json` (Task 5)
- Produces:
  - `write_variant_usd(plan, stage_plant, plant_rel: str, berries_dir_rel: str, out_path: Path) -> None` — 새 stage(`upAxis Z`, `mpu 1.0`), `/Strawberry` (defaultPrim) 에 `plant_rel` 참조. 
    - `hidden_slots` → `/Strawberry/Plant/Berries/<slot>` `visibility=invisible`; `hidden_bodies` → `…/Fruit/Body` `visibility=invisible`.
    - 각 `Placed` → `/Strawberry/Plant/Variant/<slot_name>` Xform, 행렬 = `inv(M_plant_in_strawberry) @ frame` (Plant 아래에 두므로). 자식 `Berry` = 딸기 USD 참조(`berries_dir_rel/<file>`), `scale` 균일 적용.
    - `new_slot=True` → 같은 Xform 아래 `Calyx`(Mesh 복제, 원본 바인딩 경로 `/Strawberry/Looks/Stem` 로 바인딩), `Stub`(Capsule 복제), 그리고 `/Strawberry/Plant/Variant/<slot_name>_Pedicel` Mesh = `pedicel_mesh(pedicel_start, stub_far_end_world, radius=Stub.radius)`, 바인딩 `/Strawberry/Looks/Stem`.
  - `variants.json`: `{"plant": plant_rel, "berries_dir": …, "variants":[{"file":"strawberry_plant_s11_cluster_00.usd","n_slots":11,"layout":"cluster","seed":…,"hidden_slots":[…],"placed":[{"slot":…,"berry":…,"new_slot":…}]}]}`
  - CLI `place_berries.py --plant world/strawberry_plant.usd --berries assets/strawberries --out world/variants --slots 9 10 11 --layouts spread cluster --per-combo 2 --seed 0`. 파일명 `strawberry_plant_s{n}_{layout}_{k:02d}.usd`. 변형 seed = `seed*1000 + 조합번호*10 + k`; `PlacementError` 시 seed+1 로 최대 5회 재시도 후 실패 메시지.

- [ ] **Step 1: 확인 스크립트 작성** `check_variants.py` — 임시 폴더에 딸기 6개(tex 256)와 변형 6개(조합당 1)를 만들고 각 변형을 열어:
  - 보이는 과육 수(원본 Body 중 visible + Variant 아래 Berry) = n_slots.
  - 원본 `strawberry_plant.usd` 의 수정 시각·SHA256 이 실행 전후 동일.
  - 모든 새 자리에 `_Pedicel` 메시 존재, 과경 첫 점이 Stems 정점과 1 mm 이내, 끝점이 Stub 끝과 1 mm 이내.
  - 모든 보이는 과육 쌍의 `capsule_gap` ≥ −0.0005 (계산 오차 허용).
  - 참조·텍스처 경로가 `./` 또는 `../` 로 시작 (절대경로 없음).
  - 같은 인자로 두 번 실행 → `variants.json` 동일.
- [ ] **Step 2:** 실행 → FAIL. **Step 3:** 구현. **Step 4:** 실행 → `OK`.
- [ ] **Step 5: 실제 생성** `SA/isaac_py.sh SA/place_berries.py` (기본 인자) → `world/variants/` 에 12개 + `variants.json`. 사용자에게 `strawberry_plant_s11_cluster_00.usd` 를 Isaac Sim 에서 열어 과경 연결·뭉침 모양 확인 요청.

---

### Task 9: 사용 안내

**Files:**
- Create: `SA/README.md`

- [ ] **Step 1:** README: 목적 한 줄, 생성 명령 2개(Task 5 Step 6, Task 8 Step 5 그대로), 출력 구조, 시각 보정 상수 위치(`berry_texture.py` 상수, `usd_berry.MATERIAL_DEFAULTS`), 변형을 월드에서 쓰는 법(`strawberry_view_world.usd` 의 `/World/Strawberry` 참조 대상을 변형 파일로 바꿔 여는 방법 — 파일 수정은 하지 않고 Isaac Sim 에서 수동으로), 라이선스(CC-BY-NC-SA 상속), `REFERENCES.md` 링크.
- [ ] **Step 2: 확인** README 의 명령을 그대로 복사해 실행해도 되는 상대경로인지 확인 (`cd ros_ws/src/Hoteasik/isaac` 기준으로 통일).
