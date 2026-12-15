# 착색 단계 4클래스 인식 모델 (학습 v2) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 딸기를 착색 단계 4클래스(ripe ≥90 · c80 80~90 · c70 70~80 · unripe <70 %)로 인식하는 v2 모델을 학습할 데이터 · 후보 · 고르기 도구를 만든다. v1 은 그대로 둔다.

**Architecture:**
- 착색 % 정의는 `ripeness_v2/stages.py` 한 곳에 둔다. 실사 · 합성 · 평가가 모두 이 정의를 쓴다.
- 실사: imanlab 주석 윤곽으로 붉은 비율을 재서 s2 라벨의 클래스만 바꿔 `s2_v2` 를 만든다.
- 합성: 단계별로 고르게 뽑은 학습용 딸기 세트를 모종 변형 사본에 연결하고, 기존 `generate_synth.py` 에 v2 라벨 옵션을 더한다.
- 후보 R · B · C1 · C2 를 만들고, 수확 모드(내수 · 수출)별 누락률 · 오절단률로 고른다.

**Tech Stack:** numpy, OpenCV (`~/strawberry_ml/.venv`), Isaac Sim python (`isaac/strawberry_asset/isaac_py.sh`, pxr.Sdf), Ultralytics YOLOv8-pose (기존 `ml/train/train.py`).

**Spec:** `docs/superpowers/specs/2026-12-14-ripeness-stage-v2-design.md`

## Global Constraints

- v1 을 바꾸지 않는다. `datasets/s2`, `sim_synth`, `sim_mix`, `models/best.pt`, `domain_gap/compare.py`, `sim_adapt/build_mix.py`, `sim_adapt/select_model.py`, `scan_grasp/` 는 수정하지 않는다. `generate_synth.py` 는 옵션만 더하고, 기본(`--label-mode v1`) 동작은 그대로다.
- 클래스 id · 이름: `0 ripe`, `1 c80`, `2 c70`, `3 unripe`. 경계 `BOUNDS = (0.70, 0.80, 0.90)`. 착색 = min(1, 붉은 비율 / RED_FULL).
- RED_FULL = `target_real.json` 의 `classes.ripe.red` 중앙값.
- 붉은 픽셀 규칙은 `berry_real/color_profile.pixel_color_feats` 와 같다: 색상 < 20° 또는 > 340°, 채도 > 80, 명도 > 50.
- 수확 모드: `domestic = {0, 1}`, `export = {0, 2}`.
- 이름 규칙: 데이터 `s2_v2`, `sim_synth_v2`, `sim_mix_v2`, 학습 실행 `v2_<후보>_seed0`, 지표 `metrics/train_v2/`, 딸기 `world/strawberries_v2train/`, 변형 `world/variants/v2_ripe4/`, `world/variants/v2_realdist/`.
- `world/` 의 기존 파일은 덮어쓰거나 옮기지 않는다. 새 폴더만 만든다.
- 테스트 형식: sim_adapt 와 같다. `tests/test_*.py` 를 `python tests/test_x.py` 로 돌리고, `ml/tests/_helpers.run_all` 을 쓴다 (venv 에 pytest 없음).
- Isaac 렌더 · 학습 · 긴 명령은 사용자가 실행한다. 로그는 `~/Desktop/cobot3/logs/` 에 tee 한다.
- git commit · push 금지 (cobot3 규칙). 플랜의 커밋 단계는 "변경 파일 목록을 ledger 에 기록" 으로 대신한다.

## Review Focus

1. 주석 수와 s2 라벨 행 수가 다른 이미지 (변환 때 행이 빠졌거나 순서가 다름) → 그 이미지를 빼고 개수를 보고한다. 클래스를 엉뚱한 행에 붙이면 안 된다 (Task 2 테스트).
2. 숙도 → 붉은 비율 곡선이 단조가 아니거나, 0.9 착색에 도달하지 못함 → `stages.py` 가 멈추고 이유를 출력한다 (Task 1 테스트).
3. 학습 · val 목록에 test 이미지 · 운용 시험(`sim_…`)이 들어감 → `build_mix._check` 를 재사용해 ValueError (Task 5 테스트).
4. 예측 클래스가 v1 모델(2클래스)인 경우 → `select_v2` 가 `--v1` 가중치는 클래스 매핑 {0: 두 모드 대상, 1: 비대상} 으로 잰다 (Task 6 테스트).
5. 변형 사본의 딸기 참조를 바꾸는데 원본 `variants/v2` 를 저장해 버림 → 사본 레이어만 Export, 원본 layer 는 Save 하지 않는다 (Task 4 테스트: 원본 파일 mtime · 내용 불변).

---

### Task 1: 착색 단계 정의 (`ripeness_v2/stages.py`)

**Files:**
- Create: `ros_ws/src/Hoteasik/ripeness_v2/stages.py`, `ros_ws/src/Hoteasik/ripeness_v2/tests/test_stages.py`

**Interfaces:**
- Produces:
  - `BOUNDS = (0.70, 0.80, 0.90)`, `CLASS_NAMES = ("ripe", "c80", "c70", "unripe")`, `MODES = {"domestic": (0, 1), "export": (0, 2)}`
  - `coloring(red_frac, red_full) -> np.ndarray` (0~1 로 자름)
  - `stage_of(coloring) -> np.ndarray[int]` (≥0.9 → 0, ≥0.8 → 1, ≥0.7 → 2, 나머지 → 3)
  - `ripeness_bounds(ripeness, red_median, red_full) -> dict` (`{"r70", "r80", "r90"}`)
  - `stage_of_ripeness(r, bounds: dict) -> int`
  - `to_mode(cls, mode) -> np.ndarray[int]` (대상 0, 비대상 1)
  - `names_yaml() -> str` (`"names:\n  0: ripe\n  1: c80\n  2: c70\n  3: unripe\n"`)
  - `load_bounds(path) -> dict`
  - CLI: `python stages.py --render-measurements M.csv --target target_real.json --out stages_v2.json`. 쓰는 열은 `ripeness`, `red`, `light` (light == 1.0 만). 저장은 `{"red_full", "r70", "r80", "r90", "curve": [[숙도, 착색], …]}`.

- [ ] **Step 1: 테스트를 쓴다**

```python
def test_stage_boundaries():
    c = st.coloring(np.array([0.95, 0.9025, 0.855, 0.76, 0.7125, 0.0]), 0.95)
    assert np.allclose(c, [1.0, 0.95, 0.9, 0.8, 0.75, 0.0])
    assert st.stage_of(c).tolist() == [0, 0, 0, 1, 2, 3]

def test_ripeness_bounds_interpolates():
    r = np.array([0.5, 0.6, 0.7, 0.8, 0.9]); red = np.array([0.0, 0.38, 0.665, 0.855, 0.95])
    b = st.ripeness_bounds(r, red, 0.95)          # 착색 0, .4, .7, .9, 1.0
    assert abs(b["r70"] - 0.7) < 1e-9 and abs(b["r90"] - 0.8) < 1e-9 and 0.7 < b["r80"] < 0.8
    assert st.stage_of_ripeness(0.75, b) == 2 and st.stage_of_ripeness(0.95, b) == 0

def test_ripeness_bounds_rejects_non_monotone():
    with raises(ValueError, "단조"):
        st.ripeness_bounds(np.array([0.5, 0.6, 0.7]), np.array([0.2, 0.9, 0.5]), 0.95)

def test_ripeness_bounds_rejects_unreached():
    with raises(ValueError, "0.9"):
        st.ripeness_bounds(np.array([0.5, 1.0]), np.array([0.0, 0.8]), 0.95)

def test_modes():
    cls = np.array([0, 1, 2, 3])
    assert st.to_mode(cls, "domestic").tolist() == [0, 0, 1, 1]
    assert st.to_mode(cls, "export").tolist() == [0, 1, 0, 1]
```

(`raises` 는 테스트 파일 안의 작은 context manager. 메시지에 주어진 문자열이 들어 있는지 확인한다.)

- [ ] **Step 2: 실행해 실패 확인** — `cd ros_ws/src/Hoteasik/ripeness_v2 && ~/strawberry_ml/.venv/bin/python tests/test_stages.py`. Expected: ImportError (stages 없음).
- [ ] **Step 3: 구현**
  - 곡선은 숙도별 붉은 비율 중앙값이다. 숙도로 정렬한 뒤 앞뒤 차가 −0.02 보다 작게 줄면 ValueError("단조 아님 …"). 측정 흔들림 0.02 까지는 허용하고, 보간 전에 `np.maximum.accumulate` 로 단조화한다.
  - 착색 최댓값이 0.9 미만이면 ValueError("착색 0.9 에 도달하지 않음 …").
  - 경계는 착색 → 숙도 `np.interp` 로 구한다.
- [ ] **Step 4: 실행해 통과 확인.** Expected: 5 passed.
- [ ] **Step 5: 변경 파일 기록 (ledger)**

---

### Task 2: 실사 라벨 다시 붙이기 (`ripeness_v2/relabel_real.py`)

**Files:**
- Create: `ros_ws/src/Hoteasik/ripeness_v2/relabel_real.py`, `tests/test_relabel_real.py`

**Interfaces:**
- Consumes: Task 1 `coloring`, `stage_of`, `CLASS_NAMES`, `names_yaml`; `berry_real.color_profile.whole_color_feats(img_bgr, poly)` (반환 첫 값 = 붉은 비율); `berry_real.outline._largest_polygon(seg)`; `strawberry_common.read_yolo(path, with_kpt=True)`, `DATASETS`, `RAW`.
- Produces:
  - `ann_json_for(orig: Path, img_root: Path, ann_root: Path) -> Path`
    - `<img_root>/<sub>/<folder>/<name>_rgb.png` → `<ann_root>/<sub>/<folder>/<name>_keypoint.json`
    - img_root = `RAW/imanlab/strawberry_dataset2022`, ann_root = `RAW/imanlab/repo/annotations/dyson_annotations`
  - `relabel_lines(lines: list[str], classes: list[int]) -> list[str]` (첫 칸만 바꾸고 나머지 문자 그대로. 개수가 다르면 ValueError)
  - `berry_colorings(img_bgr, annotations, red_full) -> list[float | None]` (윤곽 3점 미만이면 None)
  - CLI: `python relabel_real.py [--out $D/datasets/s2_v2] [--target …/target_real.json]`
    - 입력: s2 의 `imanlab_*` 이미지 · 라벨, `datasets/src/imanlab/meta.csv` (id → orig)
    - 출력: `images/<split>/*.png` (심볼릭 링크), `labels/<split>/*.txt`, `s2_v2.yaml` (path, train/val/test, kpt_shape [3, 3], flip_idx [0, 1, 2], names), `colorings.csv` (id, split, row, coloring, old_cls, new_cls), `report.md` (단계 × split 표, 뺀 이미지 수 · 이유, v1 → v2 클래스 이동표), `check/boundary_70.jpg`, `boundary_80.jpg`, `boundary_90.jpg`
    - 경계 사진: 경계 ±0.05 안 딸기 박스 잘라 최대 48개, 4×12 격자, 각 칸에 "0.83" 처럼 착색 표시 (영어 · 숫자만)

- [ ] **Step 1: 테스트**

```python
def test_ann_json_for(tmp):
    orig = Path("/r/imanlab/strawberry_dataset2022/2/011/strawberry_dyson_lincoln_tbd__011_1_rgb.png")
    p = rr.ann_json_for(orig, Path("/r/imanlab/strawberry_dataset2022"), Path("/a"))
    assert p == Path("/a/2/011/strawberry_dyson_lincoln_tbd__011_1_keypoint.json")

def test_relabel_lines_keeps_rest():
    lines = ["1 0.5 0.5 0.1 0.2 0.5 0.4 2 0.5 0.45 2 0.5 0.6 2", "0 0.2 0.2 0.1 0.1 0 0 0 0 0 0 0 0 0"]
    out = rr.relabel_lines(lines, [2, 3])
    assert out[0] == "2" + lines[0][1:] and out[1] == "3" + lines[1][1:]

def test_relabel_lines_count_mismatch():
    with raises(ValueError, "행"):
        rr.relabel_lines(["0 0.5 0.5 0.1 0.1"], [0, 1])

def test_berry_colorings_red_square():
    img = np.zeros((100, 100, 3), np.uint8); img[:, :50] = (0, 0, 200)    # 왼쪽 빨강 (BGR), 오른쪽 검정
    anns = [{"segmentation": [[10, 10, 40, 10, 40, 40, 10, 40]]},          # 전부 빨강 → 붉은 비율 1
            {"segmentation": [[30, 10, 70, 10, 70, 40, 30, 40]]},          # 절반 빨강
            {"segmentation": [[1, 1, 2, 2]]}]                              # 3점 미만 → None
    c = rr.berry_colorings(img, anns, red_full=0.95)
    assert c[0] == 1.0 and abs(c[1] - 0.5 / 0.95) < 0.05 and c[2] is None
```

- [ ] **Step 2: 실행해 실패 확인.** Expected: ImportError.
- [ ] **Step 3: 구현**
  - 이미지 하나에서 주석 수 ≠ 라벨 행 수이거나 None 이 하나라도 있으면 그 이미지는 v2 에서 뺀다. 이유는 보고서에 센다.
  - 클래스 하나라도 train 30개 미만이면 마지막 줄에 `경고: <클래스> train <n>개 (< 30)` 을 출력한다.
- [ ] **Step 4: 통과 확인.** Expected: 4 passed.
- [ ] **Step 5: 기록**

---

### Task 3: 합성 학습용 딸기 숙도 목록 (`ripeness_v2/synth_set.py`)

**Files:**
- Create: `ros_ws/src/Hoteasik/ripeness_v2/synth_set.py`, `tests/test_synth_set.py`

**Interfaces:**
- Consumes: Task 1 `load_bounds`, `stage_of_ripeness`
- Produces: `stratified_ripeness(bounds, n_per=25, seed=0) -> list[float]`
  - ripe [r90, 1.0], c80 [r80, r90), c70 [r70, r80) 각 n_per 개 균등
  - unripe = 노랑 · 백색 [0.30, 0.45] n_per//2 개 + [0.45, r70) 나머지
  - 섞지 않고 단계 순서로, 소수 3자리
  - CLI 는 공백으로 이은 목록을 출력 (`make_berries.py --ripeness-list $(…)` 용)

- [ ] **Step 1: 테스트**

```python
def test_stratified_counts():
    b = {"r70": 0.70, "r80": 0.76, "r90": 0.84}
    r = ss.stratified_ripeness(b, n_per=25, seed=0)
    stages = [st.stage_of_ripeness(x, b) for x in r]
    assert len(r) == 100 and [stages.count(k) for k in range(4)] == [25, 25, 25, 25]
    assert sum(1 for x in r if x <= 0.45) == 12
```

- [ ] **Step 2: 실패 확인.** Expected: ImportError.
- [ ] **Step 3: 구현.** 반올림 뒤 경계에 걸려 단계가 바뀌지 않게, 구간 안쪽 [lo + 0.001, hi − 0.001] 에서 뽑는다.
- [ ] **Step 4: 통과 확인.** Expected: 1 passed.
- [ ] **Step 5: 기록**

---

### Task 4: 모종 변형 사본의 딸기 참조 바꾸기 (`ripeness_v2/retarget_variants.py`)

**Files:**
- Create: `ros_ws/src/Hoteasik/ripeness_v2/retarget_variants.py`, `tests/test_retarget_math.py`

**Interfaces:**
- Produces:
  - `assign_berries(refs: list[str], files: list[str], seed: int) -> dict[str, str]` (pure)
    - 서로 다른 참조마다 `files` 에서 무작위 하나 (중복 허용, seed 고정)
    - `files` 가 참조 수 이상이면 중복 없이 뽑는다
  - `new_ref(old_ref: str, new_file: str, new_dir_rel: str) -> str` (`../../strawberries/berry_007.usd` → `../../strawberries_v2train/berry_042.usd`)
  - CLI (Isaac python, `isaac_py.sh`): `retarget_variants.py --src world/variants/v2 --berries <폴더 (berries.json 있음)> --out world/variants/<이름> --seed 0`
    - `--berries` 가 world 밖(`$B/v2_final`)이면 `world/strawberries_<이름>/` 으로 USD · 텍스처를 복사한 뒤 참조한다. 상대 경로 `../../strawberries_<이름>/…` 유지.
    - 변형 .usd 마다 `Sdf.Layer.OpenAsAnonymous(src)` → `UpdateExternalReference(old, new)` → `Export(out/<같은 이름>)`
    - 원본 layer 는 Save 하지 않는다. `variants.json` 도 복사한다.
    - `mapping.json` 에 old → new 를 기록한다.

- [ ] **Step 1: 테스트 (pure 만)**

```python
def test_assign_unique_when_enough():
    refs = [f"../../strawberries/berry_{i:03d}.usd" for i in range(5)]
    m = rt.assign_berries(refs + refs[:2], [f"berry_{i:03d}.usd" for i in range(100)], seed=0)
    assert set(m) == set(refs) and len(set(m.values())) == 5
    assert m == rt.assign_berries(refs, [f"berry_{i:03d}.usd" for i in range(100)], seed=0)

def test_new_ref():
    assert rt.new_ref("../../strawberries/berry_007.usd", "berry_042.usd", "strawberries_v2train") == \
        "../../strawberries_v2train/berry_042.usd"
```

- [ ] **Step 2: 실패 확인 / Step 3: 구현 / Step 4: 통과 (2 passed)**
- [ ] **Step 5: Isaac 점검 (Claude 가 짧게 실행 가능 — 쓰기는 scratchpad 로)**
  - 명령: `--out /tmp/claude-1000/…/scratchpad/variants_check`, `--berries ~/strawberry_ml/berry_color/v2_final` (없으면 1차 `real_final`)
  - Expected: 33개 Export, 각 사본의 `GetExternalReferences()` 에 `strawberries/` 참조 0개
  - Expected: 원본 `world/variants/v2/*.usd` 의 sha256 가 실행 전후 같음
- [ ] **Step 6: 기록**

---

### Task 5: generate_synth v2 라벨 옵션 + 후보 데이터 (`generate_synth.py` 수정, `ripeness_v2/build_mix_v2.py`)

**Files:**
- Modify: `ros_ws/src/Hoteasik/sim_adapt/generate_synth.py`
- Modify: `ros_ws/src/Hoteasik/sim_adapt/synth_math.py` (pure helper 하나 추가)
- Create: `ros_ws/src/Hoteasik/ripeness_v2/build_mix_v2.py`, `tests/test_build_mix_v2.py`
- Test: `ros_ws/src/Hoteasik/sim_adapt/tests/test_synth_math.py` (테스트 추가)

**Interfaces:**
- Consumes: Task 1 `stage_of_ripeness`, `CLASS_NAMES`, `names_yaml`, `load_bounds`; `build_mix.mix_lists`, `build_mix._check`
- Produces:
  - `synth_math.class_names_by_file(berries: list[dict], bounds: dict | None) -> dict[str, str]`
    - bounds None (v1) → `"ripe"` / `"unripe"` (berries[i]["ripe"])
    - v2 → `CLASS_NAMES[stage_of_ripeness(b["ripeness"], bounds)]`
  - `generate_synth.py` 새 인자: `--label-mode {v1,v2}` (기본 v1), `--stages PATH`, `--berries-json PATH` (기본 `icu.BERRIES_JSON`), `--variants-dir PATH` (기본 `world/variants/v2`)
    - v2 에서는 `add_labels` 에 단계 이름을 쓰고, 클래스 id = `CLASS_NAMES.index(이름)`
    - yaml names 는 `names_yaml()`
    - 기본 out 은 `$D/datasets/sim_synth_v2`
    - test 모드 + `--variants-dir`: `open_stage` 전에 `Sdf.Layer.FindOrOpen(world/1m_test_v2.usd)` 를 잡아 두고, `./variants/v2/X.usd` → `./variants/<이름>/X.usd` 로 `UpdateExternalReference`. 저장하지 않는다. layer 객체는 main 이 끝날 때까지 잡아 둔다.
  - `build_mix_v2.py`
    - `CANDIDATES_V2 = {"R": (1, 0), "B": (0, 1), "C1": (1, 1), "C2": (1, 2)}`
    - `write_candidate_v2(out, name, train, val) -> Path` (names 4개)
    - CLI 기본 경로: real `$D/datasets/s2_v2/images`, synth `$D/datasets/sim_synth_v2/images`, privacy `metrics/sim_adapt/privacy_exclude.txt`
    - 출력: `$D/datasets/sim_mix_v2/`

- [ ] **Step 1: 테스트**

```python
# sim_adapt/tests/test_synth_math.py 에 추가
def test_class_names_by_file_v1_v2():
    berries = [{"file": "a.usd", "ripe": True, "ripeness": 0.95}, {"file": "b.usd", "ripe": False, "ripeness": 0.74}]
    assert sm.class_names_by_file(berries, None) == {"a.usd": "ripe", "b.usd": "unripe"}
    b = {"r70": 0.70, "r80": 0.76, "r90": 0.84}
    assert sm.class_names_by_file(berries, b) == {"a.usd": "ripe", "b.usd": "c70"}

# ripeness_v2/tests/test_build_mix_v2.py
def test_R_is_real_only_and_yaml_has_4_names(tmp):
    train = mix_lists(REAL, SYN, *CANDIDATES_V2["R"], seed=0)
    assert train == sorted(REAL)
    y = write_candidate_v2(tmp, "R", train, ["/v/a.png"]).read_text()
    assert "3: unripe" in y and "1: c80" in y

def test_test_images_rejected():
    with raises(ValueError, "시험"):
        mix_lists(REAL + ["/d/s2_v2/images/test/imanlab_00009.png"], SYN, 1, 1, seed=0)
```

- [ ] **Step 2: 실패 확인 / Step 3: 구현 / Step 4: 통과**
  - sim_adapt 기존 테스트 전부도 함께 돌려 v1 이 그대로인지 확인한다: `for t in sim_adapt/tests/test_*.py; do python $t; done`.
- [ ] **Step 5: 기록**

---

### Task 6: 수확 모드별 고르기 (`ripeness_v2/select_v2.py`)

**Files:**
- Create: `ros_ws/src/Hoteasik/ripeness_v2/select_v2.py`, `tests/test_select_v2.py`

**Interfaces:**
- Consumes: Task 1 `MODES`, `to_mode`, `CLASS_NAMES`; `compare.per_image` (반환 per[stem]: `gt [[cls, x1, y1, x2, y2]]`, `pred [[cls, conf, x1, y1, x2, y2]]` (conf ≥ 0.25)); `evaluate.match`, `evaluate.size_bin`, `evaluate.CP3`; `gap_stats.rates`; `evaluate.pose_eval_data`
- Produces:
  - `mode_rates(per: dict, mode: str, pred_map: dict[int, int] | None = None) -> dict` (`miss_rate`, `false_harvest_rate`)
    - GT 는 `to_mode`. 예측은 `pred_map` 이 있으면 그 매핑(v1: `{0: 0, 1: 1}`), 없으면 `to_mode`. 그 뒤 `match(…, CP3, …)` 3×3 을 구간 합해 `rates`.
  - `stage_confusion(per) -> np.ndarray (5×5)`
    - 행 = GT 0~3 + 배경, 열 = 예측 0~3 + 놓침
    - conf ≥ 0.5, IoU ≥ 0.5, conf 내림차순 탐욕 매칭 (클래스 무관)
  - `rank_v2(results) -> list[dict]`
    - 키 = (nan 여부, 4개 중 최악 누락률, 4개 중 최악 오절단률, −min 포즈 mAP50)
  - CLI: `python select_v2.py --weights R=… B=… C1=… C2=… --v1 ../models/best.pt [--real $D/datasets/s2_v2/s2_v2.yaml --sim $D/datasets/sim_synth_v2/sim_greenhouse_kpt.yaml]`
    - 출력: `metrics/train_v2/select_<시각>/select.md`, `select.json`
    - `--v1` 는 순위에 넣지 않고 "참고" 행으로 적는다 (포즈 mAP 는 v1 2클래스라 생략).

- [ ] **Step 1: 테스트**

```python
def _per(gt, pred):
    return {"a": {"W": 640, "H": 480, "gt": gt, "pred": pred}}
BOX = [100, 100, 160, 180]

def test_mode_rates_domestic_vs_export():
    per = _per([[1, *BOX]], [[1, 0.9, *BOX]])                    # c80 을 c80 으로
    assert sl.mode_rates(per, "domestic")["miss_rate"] == 0.0
    assert math.isnan(sl.mode_rates(per, "export")["miss_rate"])  # 수출 대상 없음
    per = _per([[2, *BOX]], [[1, 0.9, *BOX]])                    # c70 을 c80 으로
    assert sl.mode_rates(per, "export")["miss_rate"] == 1.0
    assert sl.mode_rates(per, "domestic")["false_harvest_rate"] == 1.0

def test_v1_mapping():
    per = _per([[1, *BOX]], [[0, 0.9, *BOX]])                    # v1 ripe 예측, GT c80
    assert sl.mode_rates(per, "domestic", pred_map={0: 0, 1: 1})["miss_rate"] == 0.0
    assert sl.mode_rates(per, "export", pred_map={0: 0, 1: 1})["false_harvest_rate"] == 1.0

def test_stage_confusion():
    per = _per([[0, *BOX], [3, 300, 300, 340, 360]], [[2, 0.9, *BOX]])
    cm = sl.stage_confusion(per)
    assert cm[0, 2] == 1 and cm[3, 4] == 1 and cm.sum() == 2

def test_rank_v2_worst_case():
    mk = lambda m, f: {k: {"miss_rate": m, "false_harvest_rate": f} for k in ("domestic", "export")}
    r = [{"name": "X", "real": mk(0.1, 0.1), "sim": mk(0.5, 0.1), "pose": {"real": 0.8, "sim": 0.8}},
         {"name": "Y", "real": mk(0.3, 0.1), "sim": mk(0.3, 0.1), "pose": {"real": 0.7, "sim": 0.7}}]
    assert [x["name"] for x in sl.rank_v2(r)] == ["Y", "X"]
```

- [ ] **Step 2: 실패 확인 / Step 3: 구현 / Step 4: 통과 (4 passed)**
- [ ] **Step 5: 기록**

---

### Task 7: 실행 순서 문서 (`ripeness_v2/README.md`, sim_adapt README 한 줄)

**Files:**
- Create: `ros_ws/src/Hoteasik/ripeness_v2/README.md`
- Modify: `ros_ws/src/Hoteasik/sim_adapt/README.md` (단계 표에 "3 (v2) 착색 4단계 → `../ripeness_v2`" 한 줄)

내용: 왜 (설계 1장 요약), 클래스 · 모드 표, 그리고 실행 순서 (전부 사용자 실행, 로그 tee). 각 단계에 "끝나면 확인할 것"을 붙인다.
1. 선행: 색 보정 v2 완료 (`$B/v2_rip_render`, `$B/v2_final`, `palette.json`).
2. `stages.py` → `metrics/train_v2/stages_v2.json`.
3. `relabel_real.py` → **사람 확인**: 경계 사진 3장 · report.md 를 보고 승인.
4. 학습용 딸기 100개: `make_berries.py --real-dist … --palette $M/palette.json --ripeness-list $(python synth_set.py …) --out world/strawberries_v2train`
5. `retarget_variants.py` 두 번: `v2_ripe4` ← strawberries_v2train, `v2_realdist` ← `$B/v2_final`.
6. `run_generate.sh --label-mode v2 …` train(3400) · val(400) · test(288, `--variants-dir world/variants/v2_realdist`). vis 확인.
7. `real_stats.py` · `stats_compare.py` (v2 합성 vs s2_v2) → `build_mix_v2.py`.
8. 학습 4개 (`--name v2_<후보>_seed0`, 같은 `--epochs`).
9. `select_v2.py` → select.md.

마지막에 남는 일 (별도 계획): 운용 코드(`scan_grasp`)에 v2 모델과 수확 모드 인자 넣기.

- [ ] **Step 1: 작성 · 명령의 경로와 인자를 Task 1~6 CLI 와 대조**
- [ ] **Step 2: 전체 테스트**
  - `for t in ripeness_v2/tests/test_*.py sim_adapt/tests/test_*.py; do ~/strawberry_ml/.venv/bin/python $t || echo FAIL $t; done`
  - Expected: FAIL 없음
- [ ] **Step 3: 기록**

---

## 실행 뒤 (사용자 단계에서의 확인 기준)

| 단계 | 통과 기준 | 아니면 |
|---|---|---|
| stages_v2.json | r70 < r80 < r90 ≤ 1.0, 곡선 단조 | 색 보정 결과 재확인 |
| relabel 보고서 | 클래스마다 train ≥ 30, 경계 사진이 납득됨 | 경계 · RED_FULL 재검토 (사용자 결정) |
| 합성 vis | 딸기가 줄기에 붙어 보이고, 라벨 색 · 단계가 딸기 색과 맞음 | retarget 매핑 · 숙도 경계 확인 |
| select.md | v2 최선이 v1 참고보다 두 모드 모두 누락률이 낮음 | 경계 구간 합성 비율 · epoch 재검토 |
