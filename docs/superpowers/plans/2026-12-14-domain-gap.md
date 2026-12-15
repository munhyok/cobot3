# 딸기 모델 도메인 차이 검증 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 같은 딸기 모델(`models/best.pt`)을 실사 s2 test와 Isaac 시뮬 세트(카메라만, 정답 자동 생성)로 평가해, 차이 Δ와 모종 단위 부트스트랩 95% CI로 "인식이 다르다/판단 보류/실용상 같다"를 판정한다.

**Architecture:** (1) Isaac headless 스크립트가 모종 변형 33개 × 시점 8장을 찍고 Replicator bbox로 YOLO 정답을 쓴다. (2) ml .venv의 `compare.py`가 `ml/evaluation/evaluate.py`의 매칭 함수를 그대로 써서 이미지별 3×3 혼동 행렬을 만들고, (3) 순수 함수 모듈 `gap_stats.py`가 Δ·CI·순열 p·판정을 계산한다.

**Tech Stack:** Isaac Sim 5.1.0 (`~/isaacsim/python.sh`, Python 3.11, `omni.replicator.core`), Ultralytics YOLO (ml .venv, Python 3.12), numpy, matplotlib.

**Spec:** `docs/superpowers/specs/2026-12-14-domain-gap-design.md`

## Global Constraints

- 폴더: `ros_ws/src/Hoteasik/domain_gap/`. 기존 `isaac/strawberry_plants_world.py`, `ml/evaluation/evaluate.py`는 수정하지 않는다.
- **커밋·푸시·PR 금지** (cobot3 규칙). 각 Task 끝의 커밋 단계는 없다.
- **긴 실행(Isaac 캡처, 전체 평가)은 사용자가 직접 실행**한다. 구현자는 명령을 README에 적고, 로그는 `tee logs/<이름>.log`로 남기게 한다. 구현자가 직접 돌리는 것은 단위 테스트와 `--limit` 짧은 점검뿐.
- 평가 기준은 `evaluate.py`와 동일: conf ≥ 0.5 (`CP3`), IoU ≥ 0.5, conf 높은 순 1:1 클래스 무관 매칭, 클래스 0=ripe, 1=unripe.
- 시점: 변형당 8장. 0번 = 원래 스캔 자세·조명 1.0, 1~7번 = 위치 각 축 ±0.05 m 균등, 회전 임의 축 0~10° 균등, 조명 배율 {0.6, 1.0, 1.4} 중 하나. seed 고정.
- 판정 여유 `MARGIN = 0.10`. 부트스트랩·순열 각 2000회. 시뮬 묶음 = 모종 변형, 실사 묶음 = 이미지.
- 데이터 위치: `$STRAWBERRY_ML_DATA` (기본 `~/strawberry_ml`). 시뮬 세트 `datasets/sim_gap/`, 결과 `metrics/domain_gap/<YYYYMMDD_HHMM>/`.
- 테스트는 ml 방식(pytest 없이 `python tests/test_x.py`, `ml/tests/_helpers.py`의 `run_all`)을 따른다.

## Review Focus

1. **원래 모종의 열매가 보이는 경우** — 변형 USD는 원본 모종을 참조하고 일부 `Fruit`만 숨긴다. 숨겨지지 않은 원본 열매가 화면에 있으면 정답 없는 딸기가 되어 오탐으로 잘못 집계된다 → Task 3에서 보이는 원본 `Fruit/Body` 수를 세서 0이 아니면 캡처를 멈추고 알린다.
2. **딸기가 하나도 안 보이는 시점** (흔들기로 화면 밖) — 정답 0개 이미지. 누락률 분모 0 → `nan`이 아니라 해당 이미지는 분모에 0을 더할 뿐이어야 한다 → Task 1 테스트로 고정.
3. **묶음 안 예측이 전혀 없는 부트스트랩 표본** — `pred_ripe = 0`이면 오수확률 nan. CI는 nan을 뺀 표본으로 계산하고 뺀 수를 summary에 적는다 → Task 1 테스트.
4. **시뮬이 실사보다 나은 경우 (Δ < 0)** — 판정은 "나빠지는 방향"만 본다. CI 상한 < 0.10이면 "실용상 같다". → Task 1 테스트.
5. **`--shard` 로 나눈 실행 결과 합치기** — 샤드가 같은 폴더에 쓰고 파일명이 겹치지 않아야 하며, `sim_gap.yaml`은 마지막에 덮어써도 내용이 같아야 한다 → Task 2 테스트(샤드 분할이 겹침 없이 전체를 덮음).

---

### Task 1: 통계 순수 함수 `gap_stats.py`

**Files:**
- Create: `ros_ws/src/Hoteasik/domain_gap/gap_stats.py`
- Test: `ros_ws/src/Hoteasik/domain_gap/tests/test_gap_stats.py`

**Interfaces:**
- Produces:
  - `MARGIN = 0.10`, `METRICS = ("miss_rate", "false_harvest_rate")`
  - `rates(cm: np.ndarray) -> dict[str, float]` — 3×3 (행 정답 [ripe, unripe, 배경], 열 예측) → `{"miss_rate", "false_harvest_rate"}`. 식은 `evaluate.robot_metrics`와 같다 (miss=(b+c)/(a+b+c), fh=d/(a+d+g)), 분모 0이면 nan.
  - `cluster_of(stem: str) -> str` — `sim_<변형>_v<k>` → `sim_<변형>`; 그 밖(실사)은 stem 그대로.
  - `group(per_image: dict[str, np.ndarray]) -> dict[str, np.ndarray]` — 이미지 stem → 묶음별 합.
  - `bootstrap_delta(sim: dict[str, np.ndarray], real: dict[str, np.ndarray], n_boot: int = 2000, seed: int = 0) -> dict[str, dict]` — 지표별 `{"delta", "lo", "hi", "n_nan"}`. 각 회차에 sim·real 묶음을 각각 복원추출, 합친 행렬로 rates, Δ = sim − real. 백분위 2.5/97.5, nan 회차 제외.
  - `permutation_p(sim, real, metric: str, n_perm: int = 2000, seed: int = 0) -> float` — 묶음 단위로 도메인 라벨 섞기, 양측 |Δ| 기준, `(count+1)/(n_perm+1)`.
  - `verdict(ci: dict[str, dict], ap50_drop: float, margin: float = MARGIN) -> str` — `"different"`(어느 지표 lo > margin 또는 ap50_drop > margin) / `"practically_same"`(모든 지표 hi < margin 이고 ap50_drop ≤ margin) / `"inconclusive"`.

- [ ] **Step 1: 실패하는 테스트 작성** (`tests/test_gap_stats.py`, 맨 위에서 `ml/tests`를 sys.path에 넣고 `_helpers.run_all` 사용)

```python
def test_rates_match_evaluate_formula():
    cm = np.array([[8, 1, 1], [2, 5, 3], [1, 2, 0]])
    r = rates(cm)
    assert abs(r["miss_rate"] - 2 / 10) < 1e-9
    assert abs(r["false_harvest_rate"] - 2 / 11) < 1e-9

def test_rates_empty_is_nan():
    r = rates(np.zeros((3, 3), int))
    assert np.isnan(r["miss_rate"]) and np.isnan(r["false_harvest_rate"])

def test_zero_gt_image_adds_nothing_to_miss_denominator():
    a = {"x": np.array([[4, 0, 1], [0, 0, 0], [0, 0, 0]]), "empty": np.zeros((3, 3), int)}
    assert abs(rates(sum(a.values()))["miss_rate"] - 0.2) < 1e-9

def test_cluster_of():
    assert cluster_of("sim_s10_t3_00_v3") == "sim_s10_t3_00"
    assert cluster_of("imanlab_00006") == "imanlab_00006"

def test_bootstrap_identical_domains_ci_contains_zero():
    rng = np.random.default_rng(1)
    mk = lambda: {f"c{i}": np.array([[rng.integers(5, 10), rng.integers(0, 3), rng.integers(0, 3)],
                                     [rng.integers(0, 2), 5, 1], [rng.integers(0, 2), 1, 0]]) for i in range(30)}
    ci = bootstrap_delta(mk(), mk(), n_boot=500)
    for m in METRICS:
        assert ci[m]["lo"] <= 0 <= ci[m]["hi"]

def test_bootstrap_clear_gap_detected():
    real = {f"r{i}": np.array([[9, 0, 1], [0, 5, 0], [0, 0, 0]]) for i in range(30)}
    sim = {f"s{i}": np.array([[4, 0, 6], [0, 5, 0], [0, 0, 0]]) for i in range(30)}
    ci = bootstrap_delta(sim, real, n_boot=500)
    assert ci["miss_rate"]["lo"] > MARGIN

def test_bootstrap_counts_nan_samples():
    real = {f"r{i}": np.array([[9, 0, 1], [0, 5, 0], [0, 0, 0]]) for i in range(10)}
    sim = {"only_miss": np.array([[0, 0, 3], [0, 0, 0], [0, 0, 0]])}  # 예측 ripe 0 → fh nan
    ci = bootstrap_delta(sim, real, n_boot=200)
    assert ci["false_harvest_rate"]["n_nan"] == 200

def test_permutation_same_distribution_p_large():
    d = {f"c{i}": np.array([[8, 1, 1], [1, 5, 1], [1, 1, 0]]) for i in range(20)}
    assert permutation_p(d, dict(d), "miss_rate", n_perm=300) > 0.5

def test_verdict_rules():
    ci = lambda lo, hi: {m: {"lo": lo, "hi": hi} for m in METRICS}
    assert verdict(ci(0.12, 0.3), 0.0) == "different"
    assert verdict(ci(-0.05, 0.08), 0.0) == "practically_same"
    assert verdict(ci(-0.3, -0.1), 0.0) == "practically_same"   # 시뮬이 더 나음
    assert verdict(ci(0.02, 0.2), 0.0) == "inconclusive"
    assert verdict(ci(-0.05, 0.08), 0.15) == "different"
```

- [ ] **Step 2: 실패 확인**

Run: `cd ros_ws/src/Hoteasik/domain_gap && source ../ml/env.sh && python tests/test_gap_stats.py`
Expected: `ModuleNotFoundError: gap_stats` 또는 FAIL

- [ ] **Step 3: `gap_stats.py` 구현** (위 Interfaces 시그니처 그대로, numpy만 사용, `np.random.default_rng(seed)`)

- [ ] **Step 4: 통과 확인**

Run: `python tests/test_gap_stats.py`
Expected: 모든 테스트 PASS

---

### Task 2: 캡처 순수 함수 `sim_capture_math.py`

Isaac Python(3.11)과 ml .venv 양쪽에서 import 되는 numpy 전용 모듈.

**Files:**
- Create: `ros_ws/src/Hoteasik/domain_gap/sim_capture_math.py`
- Test: `ros_ws/src/Hoteasik/domain_gap/tests/test_sim_capture_math.py`

**Interfaces:**
- Produces:
  - `N_VIEWS = 8`, `POS_JITTER_M = 0.05`, `ANG_JITTER_DEG = 10.0`, `LIGHT_SCALES = (0.6, 1.0, 1.4)`, `MAX_OCCLUSION = 0.7` (가려짐 70% 넘는 열매는 정답에서 뺀다 — 구현자 결정으로 README에 기록), `MIN_BOX_PX = 4`
  - `shard(items: list, spec: str | None) -> list` — `"i/N"`(0 기반), `items[i::N]`; None이면 전체. 잘못된 형식은 `ValueError`.
  - `view_poses(t_world_cam: np.ndarray, seed: int) -> list[tuple[np.ndarray, float]]` — 길이 `N_VIEWS`, `(4×4 자세, 조명 배율)`. 0번은 입력 그대로·1.0. 회전은 카메라 위치를 중심으로 (자세 @ 회전).
  - `ripe_by_berry_file(berries_json: Path) -> dict[str, bool]` — `world/strawberries/berries.json`의 `berries[*].file → ripe`.
  - `yolo_rows(boxes: list[dict], W: int, H: int) -> list[tuple[int, float, float, float, float]]` — 입력 dict 키 `cls, x_min, y_min, x_max, y_max, occlusion`. 가려짐 > `MAX_OCCLUSION` 또는 짧은 변 < `MIN_BOX_PX` 제외, 화면 경계로 자르고 정규화.
  - `image_stem(variant_file: str, view: int) -> str` — `strawberry_plant_s10_t3_00.usd`, 3 → `sim_s10_t3_00_v3` (Task 1의 `cluster_of`와 맞물림).

- [ ] **Step 1: 실패하는 테스트 작성**

```python
def test_shard_covers_all_without_overlap():
    items = list(range(33))
    parts = [shard(items, f"{i}/3") for i in range(3)]
    assert sorted(sum(parts, [])) == items
    assert shard(items, None) == items

def test_shard_bad_spec():
    for bad in ("3/3", "a/2", "1"):
        try:
            shard([1], bad); assert False
        except ValueError:
            pass

def test_view_poses_first_is_original_and_bounded():
    T = np.eye(4); T[:3, 3] = [0.1, 0.0, 0.7]
    poses = view_poses(T, seed=0)
    assert len(poses) == N_VIEWS
    assert np.allclose(poses[0][0], T) and poses[0][1] == 1.0
    for P, light in poses[1:]:
        assert np.all(np.abs(P[:3, 3] - T[:3, 3]) <= POS_JITTER_M + 1e-9)
        ang = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3].T @ P[:3, :3]) - 1) / 2, -1, 1)))
        assert ang <= ANG_JITTER_DEG + 1e-6
        assert light in LIGHT_SCALES

def test_view_poses_deterministic():
    T = np.eye(4)
    a, b = view_poses(T, 5), view_poses(T, 5)
    assert all(np.allclose(x[0], y[0]) for x, y in zip(a, b))

def test_yolo_rows_filters_and_normalizes():
    boxes = [dict(cls=0, x_min=100, y_min=200, x_max=140, y_max=260, occlusion=0.1),
             dict(cls=1, x_min=0, y_min=0, x_max=50, y_max=50, occlusion=0.9),     # 많이 가림 → 제외
             dict(cls=0, x_min=10, y_min=10, x_max=12, y_max=30, occlusion=0.0),   # 2px → 제외
             dict(cls=1, x_min=-20, y_min=600, x_max=30, y_max=700, occlusion=0.0)] # 경계 자르기
    rows = yolo_rows(boxes, 640, 640)
    assert len(rows) == 2
    c, x, y, w, h = rows[0]
    assert c == 0 and abs(x - 120 / 640) < 1e-9 and abs(w - 40 / 640) < 1e-9
    c, x, y, w, h = rows[1]
    assert abs(w - 30 / 640) < 1e-9 and abs(h - 40 / 640) < 1e-9

def test_image_stem():
    assert image_stem("strawberry_plant_s10_t3_00.usd", 3) == "sim_s10_t3_00_v3"

def test_ripe_by_berry_file_real_json():
    m = ripe_by_berry_file(COBOT3 / "world/strawberries/berries.json")
    assert m["berry_000.usd"] is True and len(m) > 0
```

- [ ] **Step 2: 실패 확인** — `python tests/test_sim_capture_math.py` → ImportError/FAIL
- [ ] **Step 3: 구현** (회전: 균등한 임의 단위축 + 각도 `rng.uniform(0, ANG_JITTER_DEG)`, Rodrigues)
- [ ] **Step 4: 통과 확인** — 같은 명령, 모든 테스트 PASS. 추가로 `~/isaacsim/python.sh -c "import sys; sys.path.insert(0,'.'); import sim_capture_math"` 가 오류 없이 끝나는지 (3.11 호환).

---

### Task 3: Isaac 캡처 `capture_sim_gt.py` + `run_capture.sh`

**Files:**
- Create: `ros_ws/src/Hoteasik/domain_gap/capture_sim_gt.py`, `ros_ws/src/Hoteasik/domain_gap/run_capture.sh`

**Interfaces:**
- Consumes: Task 2 전부.
- Produces (디스크): `$STRAWBERRY_ML_DATA/datasets/sim_gap/images/test/<stem>.png`, `labels/test/<stem>.txt`, `sim_gap.yaml` (`path`, `test: images/test`, `val: images/test`, `names: {0: ripe, 1: unripe}`), `capture_meta.csv` (`stem,variant,view,light,x,y,z,qw,qx,qy,qz,n_gt,n_dropped`), `vis/<stem>.png` (정답 박스 그린 이미지, 변형당 0번 시점).
- CLI: `--seed 0 --shard i/N --limit K(변형 수 제한, 점검용) --out <폴더> --rt-subframes 16`

구현 순서 (`strawberry_plants_world.py`의 구조·상수를 따르되 import 하지 않는다 — import 하면 SimulationApp이 뜬다):

- [ ] **Step 1: 장면·카메라 준비**
  - `SimulationApp({"headless": True})`, ROS 브리지 켜지 않음.
  - `strawberry_view_world.usd` 열기 → 같은 상수(`PLANT_X=0.85`, `PLANT_Z=0.6`, `VIEW_DEG=[0,0,90,0,0,90]`, 카메라 prim 경로)로:
    - `t_link6_cam` = USD의 link_6·카메라 월드 행렬로 계산 (원본 `link6_to_camera`와 같은 식)
    - `LulaKinematicsSolver(...).compute_forward_kinematics("link_6", radians(VIEW_DEG))` → `t_world_cam = t_base_link6 @ t_link6_cam` (USD 카메라 축, 베이스 = 월드 원점)
    - 원본 카메라 prim의 `focalLength, horizontalAperture, verticalAperture, clippingRange`를 새 카메라 `/World/GapCamera`에 복사
    - 해상도: 월드의 카메라 ROS 그래프에서 render product 노드의 `inputs:width/height`를 읽는다. 못 찾으면 종료(추측 금지). 시작 시 출력.
  - 그다음 로봇 prim `/World/m0609_rg2_d455`과 원래 모종 `/World/Strawberry`를 `SetActive(False)`.
  - 조명: 스테이지의 모든 `UsdLux` 조명의 `intensity` 원래 값을 저장 (배율 적용용).
- [ ] **Step 2: 변형 루프** (`shard(sorted(variants/v2/strawberry_plant_*.usd), args.shard)[:limit]`)
  - `/World/Plants/Plant_0`에 참조, 위치 `(PLANT_X, 0, PLANT_Z)` (원본 `place_plants`와 같은 translate 처리).
  - **Review Focus 1 점검:** `Plant_0` 아래 원본 열매 `…/Berries/*/Fruit/Body` 중 계산된 가시성(`ComputeVisibility`)이 invisible이 아닌 것의 수를 센다. 0이 아니면 경로를 출력하고 종료.
  - 열매 라벨: `…/Variant/*/Berry` prim마다 참조된 파일명(prim stack의 references → assetPath basename)으로 `ripe_by_berry_file`을 찾아 `add_labels(prim, labels=["ripe"|"unripe"], instance_name="class")` (`isaacsim.core.utils.semantics`). 못 찾는 파일은 종료.
  - Replicator: `rep.create.render_product("/World/GapCamera", (W, H))`, annotator `rgb`, `bounding_box_2d_tight`(`semanticTypes=["class"]`) 를 한 번 만들어 재사용.
  - `view_poses(t_world_cam, seed + 변형 순번)` 의 각 시점: 카메라 자세 설정, 조명 배율 적용 → `rep.orchestrator.step(rt_subframes=args.rt_subframes)` → rgb·bbox 읽기 → `idToLabels`로 cls(ripe=0, unripe=1) 변환 → `yolo_rows` → PNG·txt·meta 쓰기.
  - 변형이 끝나면 `Plant_0` prim 제거.
- [ ] **Step 3: `run_capture.sh`** — `run_plants_world.sh`처럼 `ISAAC_ROOT` 기본 `~/isaacsim`, ROS source 경고, `"$ISAAC_ROOT/python.sh" capture_sim_gt.py "$@"`. 실행 권한.
- [ ] **Step 4: 짧은 점검 (구현자 실행 가능, 수 분 이내)**

Run: `cd ros_ws/src/Hoteasik/domain_gap && ./run_capture.sh --limit 1 --out /tmp/claude-1000/s/084561474027/scratchpad/sim_gap_check 2>&1 | tee ../../../../logs/domain_gap_capture_check.log`
Expected: 해상도 출력, 8개 PNG·txt, `vis/` 1장. `vis` 이미지를 Read로 열어 박스가 딸기에 맞는지 확인하고, 사용자에게도 확인을 요청한다 (spec 실패 조건 1). Review Focus 1 점검에서 멈추면 그 결과를 사용자에게 보고하고 진행하지 않는다.

---

### Task 4: 비교 `compare.py`

**Files:**
- Create: `ros_ws/src/Hoteasik/domain_gap/compare.py`
- Test: `ros_ws/src/Hoteasik/domain_gap/tests/test_compare.py`

**Interfaces:**
- Consumes: Task 1 전부; `evaluate.match, evaluate.size_bin, evaluate.CP3, evaluate.FOCUS_BIN` (`ml/evaluation`을 sys.path에 넣어 import); `strawberry_common.list_images, read_yolo, image_size, DATASETS, METRICS`.
- Produces:
  - `per_image(model, data_yaml: Path, split: str, imgsz: int, device: str, batch: int) -> tuple[dict[str, np.ndarray], dict[str, np.ndarray], list[float]]` — (stem → 전체 크기 3×3, stem → 10~70 px 구간 3×3, 예측 conf 목록 ≥ 0.25). conf 0.5에서 `match` 호출, 구간 행렬 합.
  - `ripe_ap50(model, data_yaml: Path, split: str, imgsz, device, batch) -> float` — `model.val(..., plots=False)`의 `ap50`에서 이름 `ripe` 항목.
  - `write_outputs(out_dir: Path, summary: dict, rows: list[dict], conf_real: list, conf_sim: list) -> None` — `summary.json`, `per_image.csv`(`domain,stem,cluster,a..i 9칸`), `report.md`(지표 표: 실사·시뮬·Δ·95% CI·p, 판정 한 줄, 10~70 px 점추정, nan 회차 수), `conf_hist.png`.
  - CLI: `--weights` (기본 `<Hoteasik>/models/best.pt`), `--real-data $D/datasets/s2.yaml --real-split test`, `--sim-data $D/datasets/sim_gap/sim_gap.yaml --sim-split test`, `--n-boot 2000 --seed 0 --imgsz 640 --batch 16 --device 0 --out` (기본 `$D/metrics/domain_gap/<YYYYMMDD_HHMM>`).
  - summary 키: `real`, `sim` (각 `miss_rate, false_harvest_rate, ripe_ap50, n_images, n_clusters`), `ci` (bootstrap_delta 결과), `p` (지표별), `ap50_drop` (= real − sim), `verdict`, `focus_bin` (10~70 px 각 도메인 rates), `args`.

- [ ] **Step 1: 실패하는 테스트** — 모델 없이 되는 부분만:

```python
def test_write_outputs_makes_files(tmp):
    summary = {"real": {"miss_rate": 0.14, "false_harvest_rate": 0.03, "ripe_ap50": 0.93, "n_images": 10, "n_clusters": 10},
               "sim": {"miss_rate": 0.35, "false_harvest_rate": 0.08, "ripe_ap50": 0.70, "n_images": 16, "n_clusters": 2},
               "ci": {m: {"delta": 0.2, "lo": 0.12, "hi": 0.3, "n_nan": 0} for m in METRICS},
               "p": {m: 0.01 for m in METRICS}, "ap50_drop": 0.23, "verdict": "different",
               "focus_bin": {}, "args": {}}
    rows = [{"domain": "sim", "stem": "sim_a_v0", "cluster": "sim_a", "cm": np.eye(3, dtype=int)}]
    write_outputs(tmp, summary, rows, [0.9, 0.6], [0.4, 0.3])
    for f in ("summary.json", "per_image.csv", "report.md", "conf_hist.png"):
        assert (tmp / f).exists()
    assert "different" in (tmp / "report.md").read_text()
```

- [ ] **Step 2: 실패 확인** — `python tests/test_compare.py` → FAIL
- [ ] **Step 3: 구현** (`main`: 실사·시뮬 각각 `per_image` → `group` → `bootstrap_delta`, `permutation_p`, `ripe_ap50` 두 번 → `verdict` → `write_outputs`; 끝에 report.md 내용을 stdout에 출력)
- [ ] **Step 4: 통과 확인** — `python tests/test_compare.py` PASS
- [ ] **Step 5: 짧은 점검** (Task 3 점검 산출물 사용, GPU 수십 초)

Run: `python compare.py --sim-data /tmp/claude-1000/s/084561474027/scratchpad/sim_gap_check/sim_gap.yaml --real-split val --n-boot 100 --out /tmp/claude-1000/s/084561474027/scratchpad/gap_check 2>&1 | tee ../../../../logs/domain_gap_compare_check.log`
Expected: 오류 없이 report.md 출력. 실사 val 지표가 `results.csv`의 E0_S2_seed0 val 값(miss 0.1423, fh 0.0264) 근처인지 확인 — 다르면 `models/best.pt`가 어떤 학습 결과인지 사용자에게 묻는다.

---

### Task 5: README + 사용자 실행 안내

**Files:**
- Create: `ros_ws/src/Hoteasik/domain_gap/README.md`

- [ ] **Step 1: README 작성** — 목적(가설), 판정 규칙(spec 3장 그대로, H₀는 보조라는 이유 2줄), 구현자 결정값(`MAX_OCCLUSION`, `MIN_BOX_PX`, 조명 배율, 해상도 출처, 그리퍼 가림 제외 이유), 실행 명령 3개:
  1. `./run_capture.sh --seed 0 2>&1 | tee ~/Desktop/cobot3/logs/domain_gap_capture.log` (선택: 터미널 2개에 `--shard 0/2`, `--shard 1/2`)
  2. `source ../ml/env.sh && python compare.py 2>&1 | tee ~/Desktop/cobot3/logs/domain_gap_compare.log`
  3. 테스트: `for f in tests/test_*.py; do python "$f"; done`
- [ ] **Step 2: 전체 단위 테스트 재실행** — 명령 3 → 모두 PASS
- [ ] **Step 3: 사용자에게 명령 1·2 실행을 요청**하고, "끝났어"를 받으면 로그와 `report.md`를 읽고 결과를 해석해 보고한다.
