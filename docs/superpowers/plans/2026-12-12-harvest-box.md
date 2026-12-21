# 딸기 수확상자 (빈 상자 + 채운 상자) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `world/box/` 에 빈 상자 1, 반쯤 찬 상자 3, 가득 찬 상자 3 의 USD 를 만든다 (딸기는 뭉치 인스턴스 재사용).

**Architecture:** numpy 순수 계산(`box_math.py`, `fill_math.py`) 과 USD 작성(`usd_box.py`)을 나누고, `make_box.py` 가 묶는다. 채운 상자는 빈 상자를 참조하고 뭉치 USD 를 `instanceable` 참조로 깐다.

**Tech Stack:** numpy, pxr (Isaac Sim `isaac_py.sh`), pytest.

**Spec:** `docs/superpowers/specs/2026-12-12-harvest-box-design.md`

## Global Constraints

- 파일 형식: USD (`.usd`, crate). 좌표 m, Z 위, 원점 바닥 중심, X = 긴 변.
- 전체 525×330×80 mm, 바닥 455×280 mm, 벽 2.5 mm, 바닥 3.0 mm, 림 높이 8 mm·폭 11 mm, 벽 윗단 492×302 mm (z = 72 mm).
- 딸기 = `world/strawberries/berries.json` 의 ripe=true 14종, 텍스처는 원본 상대경로 참조.
- 같은 seed → 같은 결과. 커밋·푸시 하지 않는다 (사용자 규칙) — 아래 단계에 커밋 단계 없음.
- 코드 위치: `ros_ws/src/Hoteasik/isaac/strawberry_asset/` (이하 `SA/`).

## Review Focus

- 둥근 모서리 칸의 딸기가 벽을 뚫음 → 배치 후 모든 딸기 타원체가 그 높이의 안쪽 벽 안에 있어야 함 (Task 3 `test_fill_inside_walls`).
- 가득 찬 상자가 림(80 mm) 위로 솟음 → 윗면 최대 높이 ≤ 0.079 (Task 3 `test_layer_heights`).
- 윗면 충돌 메시가 딸기와 어긋남 → 충돌 높이 − 보이는 윗면 높이 차가 ≤ 4 mm (Task 3 `test_collision_matches_top`).
- 뭉치를 90° 돌렸을 때 칸 밖으로 나감 → 뭉치는 정사각 칸 안에서 생성 (Task 2 `test_clump_inside_tile`).
- 상대경로 깨짐 (world/box → world/strawberries) → check 스크립트가 모든 asset 경로 존재 확인 (Task 4).

---

### Task 1: 상자 형상 `box_math.py`

**Files:** Create `SA/box_math.py`, Test `SA/tests/test_box_math.py`

**Interfaces — Produces:**
- `@dataclass BoxDims` (기본값 = Global Constraints 수치, `corner_r=0.015`)
- `rounded_rect_ring(hx, hy, r, n_arc=8) -> (pts (N,2), normals (N,2))` — 반지름 r 을 바꿔 오프셋해도 N·순서가 같다.
- `vent_mask(s: ndarray, z: ndarray, wall: str) -> bool ndarray` — wall ∈ {"long","short"}, s = 벽 중심에서의 수평거리[m], z[m]. Y자(줄기 캡슐 z 12–40 mm 폭 5 mm + 잎 타원 2개), U자 띠(긴 변, 각 묶음 1·4번째 Y 위), 긴 변 Y 5개×2묶음(묶음 중심 ±0.13, 간격 0.036), 짧은 변 Y 3개.
- `box_body_mesh(d: BoxDims) -> MeshData` (`points, counts, indices, normals` — normals 는 면 노멀 기반 정점 노멀): 벽(바깥·안쪽·구멍 옆면, 1 mm 격자 마스크를 행 run + 같은 run 세로 병합; 모서리 호 구간은 병합하지 않음), 바닥(두께 3 mm, 둥근 직사각형 팬), 림.
- `floor_hole_discs(d) -> MeshData` (바닥 구멍 7개를 z=3.2 mm 짙은 원판으로 — 구멍 대신 표시만, 내 판단)
- `handle_mesh(d, side: int) -> MeshData` (ㄷ자: 손잡이 막대 Y 길이 0.24·단면 18×13 mm, 팔 2개, 클립 2개; z 0.067–0.080, x 바깥면 = ±0.2625)
- `collision_slabs(d) -> list[(name, center(3), size(3), rot_deg_about_axis(3))]` — Floor + Wall 4개 (벽 기울기 반영)

- [ ] Step 1: 테스트 — `test_ring_offset_consistent`, `test_vent_mask_counts` (긴 변 열린 Y 연결성분 10개 + U 4개, 짧은 변 3개 — `scipy` 없음 → 간단한 flood fill), `test_body_bbox` (x ±0.257, y ±0.162, z 0–0.080, 공차 1 mm), `test_handles_extent` (전체 x 범위 ±0.2625, 높이 ≤ 0.080), `test_mesh_indices_valid`, `test_wall_has_holes` (벽 높이 25 mm 에서 긴 변 중심선 따라 광선 몇 개가 면에 안 맞는지 — 또는 마스크된 칸 수 > 0 이고 병합 면 수 < 5000).
- [ ] Step 2: `cd SA && python3 -m pytest tests/test_box_math.py -q` → FAIL (모듈 없음)
- [ ] Step 3: 구현.
- [ ] Step 4: 같은 명령 → PASS.

### Task 2: 저해상도 딸기 + 뭉치 `fill_math.py` (1부)

**Files:** Create `SA/fill_math.py`, Test `SA/tests/test_fill_math.py`

**Interfaces — Produces:**
- `decimate_ring_mesh(points, normals, st, n_rings=48, n_seg=64, ring_step=2, seg_step=2) -> MeshData(+st)` — `berry_shape.make_body_mesh` 정점 배치(링 격자 → 위 극 n_col → 끝 극 n_col)를 그대로 솎는다. 면 ≈ 800.
- `@dataclass BerrySpec(idx, length, radius)` ; `@dataclass Placed(spec_i, origin(3), rot(3×3))`
- `ellipsoid_bottom_top(c, R, semi, X, Y) -> (zb, zt)` (발자국 밖 NaN)
- `make_clump(specs, rng, tile=0.089, n_berries=7, res=0.002, n_cand=40) -> Clump(placed, top_map, bot_map, res, tile)` — 높이맵 낙하: 후보 40개 중 중심 z 가 가장 낮은 자리 선택, 축은 수평 ±20°, yaw 무작위. 딸기 원점 = 타원체 중심 − R@(0,0,L/2). 타원체 반축 (L/2, r, r), r = max_radius.

- [ ] Step 1: 테스트 — `test_decimate_faces` (원본 make_body_mesh 로 만든 메시 → 면 700–900, 인덱스 유효), `test_ellipsoid_bottom_top` (수평 축 구: zb = c_z − r 중심에서), `test_clump_inside_tile` (모든 타원체 발자국 ⊂ [−tile/2, tile/2]², 90° 회전 후에도), `test_clump_overlap_small` (딸기 쌍의 타원체 표면 샘플 침투 ≤ 2 mm), `test_clump_deterministic`.
- [ ] Step 2: pytest → FAIL. Step 3: 구현. Step 4: PASS.

### Task 3: 상자 채우기 `fill_math.py` (2부)

**Interfaces — Produces:**
- `fill_box(clumps, d: BoxDims, n_layers: int, rng, grid=(5,3)) -> Fill(items=[(clump_i, xy(2), z, yaw_deg)], top_map, res, extent)` — 칸 크기 = 안쪽 바닥 / grid, 뭉치 종류·yaw(0/90/180/270)·흔들림 ±2 mm. 2층 z = 1층 높이맵과 뭉치 bot_map 차의 80 백분위. 안쪽 벽 밖으로 나간 칸은 안으로 밀기(최대 6 mm).
- `inner_halfsize(d, z) -> (hx, hy)` 와 `inside_inner(d, x, y, z) -> bool ndarray` (둥근 모서리 포함)
- `collision_heightmap(fill, d, cell=0.010) -> (xs, ys, Z)` — 정점마다 2 mm 윗면 지도의 6 mm 창 최대값, 빈 곳은 아래층/바닥(0.003).
- `heightmap_mesh(xs, ys, Z) -> MeshData`

- [ ] Step 1: 테스트 — `test_fill_inside_walls` (모든 딸기 타원체 표면 샘플이 `inside_inner` 를 만족; 1·2층, seed 0–2), `test_layer_heights` (1층 윗면 중앙값 0.025–0.050, 2층 0.050–0.075, 최대 ≤ 0.079), `test_collision_matches_top` (딸기가 있는 셀에서 |충돌 − 윗면| ≤ 0.004), `test_fill_deterministic`.
- [ ] Step 2–4: FAIL → 구현 → PASS.

### Task 4: USD 작성 + 실행 + 점검

**Files:** Create `SA/usd_box.py`, `SA/make_box.py`, `SA/tests/check_box.py`; Modify `SA/README.md` (명령·출력 절 추가)

**Interfaces — Produces:**
- `write_empty_box(path, d)` — `/HarvestBox` (kind component, defaultPrim): `Body`, `FloorHoles`, `Handle_Left`, `Handle_Right` (Mesh), `Looks/Plastic` (OmniPBR.mdl, diffuse_color_constant (0.03,0.42,0.08), reflection_roughness_constant 0.35), `Looks/Hole` (짙은 초록), `Collision/*` (Cube, invisible, `UsdPhysics.CollisionAPI`).
- `write_lowpoly_berry(path, mesh, tex)` → `usd_berry.write_berry_usd` 재사용.
- `write_clump(path, clump, berry_files)` — `/Clump`, 자식 `Berry_i` = lowpoly 참조 + `instanceable`.
- `write_filled_box(path, empty_rel, clump_files, fill, coll_mesh)` — `/HarvestBox` 에 `Box`(빈 상자 참조), `Fill/Clump_i`(뭉치 참조 + instanceable + xform), `FillCollision`(Mesh, invisible, CollisionAPI + MeshCollisionAPI approximation "none").
- `make_box.py --out <world/box> --berries <world/strawberries> --n-half 3 --n-full 3 --clumps 6 --seed 0`; `box.json` 기록.

- [ ] Step 1: `check_box.py <out>`: 모든 .usd 열림, defaultPrim, 상대 asset 경로 존재, 빈 상자 bbox ≈ 0.525×0.330×0.080, 채운 상자 Fill 인스턴스 수 = 15×층수, 뭉치 파일 6개만 존재, Collision 프림에 CollisionAPI.
- [ ] Step 2: 구현 후 `./isaac_py.sh make_box.py --out /tmp/claude…/scratchpad/box_test` → `./isaac_py.sh tests/check_box.py <그 폴더>` → `OK`.
- [ ] Step 3: 미리보기 렌더(스크래치 matplotlib)로 사진과 눈 비교, 필요 시 vent 비율 조정.
- [ ] Step 4: 실제 출력 `world/box/` 로 실행, check_box 재실행 → `OK`. 전체 pytest PASS.
