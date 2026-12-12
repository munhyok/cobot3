# 딸기 모종 변형 화방 줄기 생성 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 변형 USD 마다 딸기 수에 맞는 화방 줄기(화방대·분지·과경)를 새로 만들어, 줄기 패턴이 변형마다 다르게 한다.

**Architecture:** numpy 만 쓰는 `truss_math.py` 가 화방 트리·딸기 배치를 계획(`TrussPlan`)하고, `usd_truss.py` 가 원본 모종을 참조한 뒤 원본 Stems·Fruit 를 숨기고 화방 관 메시·딸기를 쓴다. `place_berries.py` 는 이 둘로 32개를 만든다. 기존 `placement_math.py`·`usd_variant.py` 의 공용 함수(`capsule_gap`, `_pick_berries`, `slot_frame`, `random_tilt`, `pedicel_mesh`, `read_source_parts`, `stub_far_end`)를 다시 쓴다.

**Tech Stack:** Python 3, numpy, pxr (Isaac Sim `isaac_py.sh`), pytest, matplotlib(그림 확인용)

**Spec:** `docs/superpowers/specs/2026-12-12-strawberry-truss-variants-design.md`

## Global Constraints

- 원본 `isaac/world/strawberry_plant.usd` 수정 금지 (참조 + over 숨김만). 출력 USD 는 상대경로만.
- 좌표 /Strawberry 기준 m, Z 위. 크라운 `CROWN = (0.03, 0.11, 0.21)` (원본 위쪽 긴 줄기 두 조각의 위 끝 (0.031,0.111,0.213)·(0.024,0.106,0.229) 측정).
- 화방당 딸기 1~7 (1차 1, 2차 2, 3차 4). 화방 수 k: `ceil(n/7) ≤ k ≤ min(n, 3)`.
- 굵기: 화방대 0.0020, 분지 0.0016, 과경 0.0013 m. 과경 길이 `PEDICEL_RANGE = (0.016, 0.033)`. 분지 길이 `BRANCH_RANGE = (0.015, 0.040)`.
- 화방대 끝(1차 분지점) 목표: 크라운에서 수평 0.06~0.12 m, 방향 −y 기준 ±60°, z 0.02~0.08.
- 딸기 크기 배율 1.0, 익음 비율 = 전체 비율. 1차 자리에 가장 긴 익은 딸기 우선.
- 딸기 수 1,2,3,4,5,9,10,11 × 4개 = 32개, 이름 `strawberry_plant_s{n}_t{k}_{i:02d}.usd` (i = 그 딸기 수 안의 순번).
- git commit·push 금지 (사용자 규칙).

## Review Focus

- n=11, k=2 처럼 화방이 꽉 찬(7개) 경우 겹침 없는 배치를 못 찾음 → 재시도로 다른 k·seed 를 써서라도 끝까지 만들어야 함 (Task 1 `test_full_truss_places`).
- n=1: 화방 1개, 분지 없이 화방대 + 1차 과경만 → 딸기 없는 분지 끝이 없어야 함 (Task 1 `test_no_dangling_tips`).
- 같은 seed → 같은 계획 (Task 1 `test_deterministic`).
- 줄기가 다른 화방의 딸기를 관통 (Task 1 `test_stems_clear_berries`).
- 화방대가 잎 위로 솟음: 모든 줄기 점 z ≤ CROWN z (Task 1 `test_below_crown`).

---

### Task 1: 화방 계획 (`truss_math.py`)

**Files:**
- Create: `ros_ws/src/Hoteasik/isaac/strawberry_asset/truss_math.py`
- Test: `ros_ws/src/Hoteasik/isaac/strawberry_asset/tests/test_truss_math.py`

**Interfaces:**
- Consumes: `placement_math.{BerryMeta, PlacementError, capsule_gap, _pick_berries, slot_frame, random_tilt, PEDICEL_RANGE, RESTARTS}`
- Produces:
  - `@dataclass Segment: points: np.ndarray (N,3); radius: float; order: int` (0 화방대, 1·2 분지, 3 과경)
  - `@dataclass Fruit: berry: str; frame: np.ndarray 4×4 (원점=꽃받침 쪽 끝, 3열=축); order: int (1·2·3차); length: float; radius: float; ripe: bool; source_slot: str; stub_end: np.ndarray (3,)` — `stub_end` 는 과경이 닿는 꼭지 먼 끝.
  - `@dataclass Truss: index: int; segments: list[Segment]; fruits: list[Fruit]`
  - `@dataclass TrussPlan: n: int; k: int; seed: int; trusses: list[Truss]`
  - `plan_trusses(berries: list[BerryMeta], n: int, seed: int, slots: list[Slot], calyx_to_top: float, stub_offset: dict[str, np.ndarray]) -> TrussPlan` — `stub_offset[slot]` 는 그 자리 frame 기준 꼭지 먼 끝 좌표 (꽃받침·꼭지 복제 원본). 실패 시 `PlacementError`.
  - `segment_capsules(seg: Segment) -> list[(p, q, r)]` (겹침 검사용 선분)

- [ ] **Step 1: 테스트 작성** — 가짜 자리 10개(`test_placement_math._fake_slots` 와 같은 모양)와 가짜 딸기 20개로:
  - `test_counts[n in 1,2,3,4,5,9,10,11]`: `sum(len(t.fruits)) == n`, `1 <= len(t.fruits) <= 7`, `ceil(n/7) <= plan.k <= min(n,3)`, 화방마다 1차 딸기 정확히 1개.
  - `test_no_dangling_tips`: 과경(order 3) 수 == n, 각 과경 마지막 점과 대응 딸기 `stub_end` 거리 < 1e-6, 분지(order 1·2) 끝점마다 자식 세그먼트 시작점이 있음.
  - `test_stems_clear_berries`: 모든 딸기 쌍 `capsule_gap >= 0`; 각 세그먼트 캡슐과 자기 과경이 아닌 딸기 캡슐 간격 ≥ 0.
  - `test_below_crown`: 모든 세그먼트 점 z ≤ 0.21 + 1e-9, 화방대 첫 점 == CROWN.
  - `test_deterministic`: 같은 seed 두 번 → 딸기 파일·frame 같음.
  - `test_full_truss_places`: n=11 을 seed 0..9 로 모두 성공.
  - `test_patterns_differ`: n=5, seed 0..3 의 화방대 끝점이 서로 다름(> 5 mm).
  - `test_primary_largest_ripe`: 화방에 익은 딸기가 있으면 1차 딸기 = 그 화방 익은 딸기 중 가장 긴 것.

- [ ] **Step 2: 실행해 실패 확인** — `cd strawberry_asset && python3 -m pytest tests/test_truss_math.py -q` → ImportError.

- [ ] **Step 3: 구현** — 순서:
  1. rng = `default_rng(seed)`; k 뽑기; 딸기 n 개를 `_pick_berries` 로 뽑고 화방별 개수(각 ≥1, ≤7)로 무작위 분할.
  2. 화방대: 크라운 → 끝점(Global Constraints 범위), 3차 베지어로 앞쪽으로 휘며 내려옴 (`pedicel.bezier`).
  3. thyrse: 1차 과경은 화방대 끝에서; 2차 분지 2개, 3차 분지 4개 중 필요한 것만 (딸기가 달린 하위가 있는 분지만 만든다). 분지 방향은 부모 방향을 바깥·아래로 30~60° 벌림.
  4. 과경 끝 → 딸기: 딸기 축 = `random_tilt(DOWN, 25°)`, 꽃받침·꼭지 원본 자리 무작위, frame 은 `stub_end` 가 과경 끝에 오도록 원본 자리 frame 기준 `stub_offset` 으로 역산.
  5. 겹침 검사 실패 시 그 화방만 최대 30번 다시 뽑기, 그래도 실패면 처음부터(`RESTARTS`).

- [ ] **Step 4: 통과 확인** — `python3 -m pytest tests -q` 전부 PASS.

### Task 2: USD 쓰기 (`usd_truss.py`) + 생성 CLI

**Files:**
- Create: `ros_ws/src/Hoteasik/isaac/strawberry_asset/usd_truss.py`
- Modify: `ros_ws/src/Hoteasik/isaac/strawberry_asset/place_berries.py` (전체 교체: `--counts 1 2 3 4 5 9 10 11 --per-count 4 --seed 0 --merge`)
- Modify: `ros_ws/src/Hoteasik/isaac/strawberry_asset/tests/check_variants.py`

**Interfaces:**
- Consumes: Task 1 `TrussPlan`, `plan_trusses`; `plant_slots.{read_slots, read_source_parts, stub_far_end, measure_calyx_to_top, _to_root}`; `pedicel.tube_mesh`.
- Produces: `write_truss_usd(plan: TrussPlan, stage_plant, slots_by_name, plant_rel: str, berries_rel: str, out_path: Path) -> None`. prim: `/Strawberry/Plant/Variant/Truss_{t}/Stalk` (세그먼트별 관 메시를 합친 Mesh 1개, 재질 `/Strawberry/Looks/Stem`), `/Strawberry/Plant/Variant/Truss_{t}/Fruit_{j}/{Berry,Calyx,Stub}`. 원본 `/Strawberry/Plant/Stems`·`Berries/*/Fruit` invisible.
- `variants.json`: `{plant, berries_dir, calyx_to_top, variants:[{file, n, k, seed, trusses:[{index, fruits:[{berry, order, source}]}]}]}`

- [ ] **Step 1: `check_variants.py` 갱신** — 임시 폴더에 `--counts 1 5 11 --per-count 1` 로 만들고: 보이는 Berry 수 == n, 원본 Stems·Fruit 모두 invisible, 상대경로만, 각 Fruit_j 의 Stub 먼 끝과 Stalk 메시 정점 최소거리 < 1 mm, 두 번 실행한 variants.json 동일, 원본 모종 해시 불변.
- [ ] **Step 2: 실행해 실패 확인** — `./isaac_py.sh tests/check_variants.py <scratch>/chk_var` → 실패.
- [ ] **Step 3: 구현** — seed = `base*100000 + n*100 + i*10 + attempt` (기존 `variant_seed` 방식). 기존 `usd_variant.py` 는 남기되 쓰지 않는다 (이력 보존).
- [ ] **Step 4: 통과 확인** — check_variants `OK`, pytest 전부 PASS.

### Task 3: 생성·그림 확인·문서

**Files:**
- Create: `<scratchpad>/render_variants.py` (저장소 밖, matplotlib 위·옆 투영 PNG)
- Modify: `world/variants/*` (기존 28개 + json 삭제 → 32개 생성)
- Modify: `docs/isaac/딸기_모종_변형_USD_목록.md`, `ros_ws/src/Hoteasik/isaac/strawberry_asset/README.md`

- [ ] **Step 1:** 기존 `world/variants` 를 scratchpad 에 백업 후 비우고 `isaac_py.sh strawberry_asset/place_berries.py` 실행 → 32개.
- [ ] **Step 2:** 실제 폴더 전체를 check_variants 기준으로 검사 → 32개 OK.
- [ ] **Step 3:** 딸기 1·5·11개 변형 PNG (잎 회색, 줄기 초록, 딸기 빨강/연두) 를 사용자에게 보여 준다.
- [ ] **Step 4:** 문서 두 개를 새 구조(화방 수, 파일 이름, json)로 다시 쓴다.
