# 학습 v2 평가 화면 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 아무 가중치(v1 · v2)나 넣으면 수확 모드별 지표 · 단계 혼동 · 도메인 차이를 계산하고, strawberry_viewer 새 탭과 sim_adapt v2 뷰어에서 본다.

**Architecture:** 계산은 `ripeness_v2/select_v2.py`(후보 비교)와 새 `sim_adapt/compare_v2.py`(시뮬 − 실사 차이) 두 곳. 둘 다 `stages.model_kind`/`target_map` 으로 모델 종류를 자동 판별한다. 화면은 파일만 읽는다: `~/strawberry_ml/evaluation/train_v2_view.py`(뷰어 탭) · `sim_adapt/gap_viewer_v2.py`.

**Tech Stack:** Python 3, numpy, Ultralytics YOLOv8 pose (.venv), PyQt5 5.15 (시스템 python3), PyInstaller.

**Spec:** `docs/superpowers/specs/2026-12-15-v2-eval-views-design.md`

## Global Constraints

- **커밋 · 푸시 · PR · 브랜치 만들기 금지** (cobot3 규칙). 각 Task 의 마지막은 "커밋" 대신 "변경 파일 목록 보고".
- v1 파일 수정 금지: `domain_gap/compare.py`, `domain_gap/gap_viewer.py`, `domain_gap/gap_stats.py`, `sim_adapt/select_model.py`, `ml/evaluation/*`. `~/strawberry_ml/evaluation/viewer.py` 는 **탭 1줄 추가 + import 1줄**만.
- 모델 실제 평가(GPU) · PyInstaller 빌드는 사용자가 실행: 명령을 주고 `2>&1 | tee ~/Desktop/cobot3/logs/<이름>.log`.
- 테스트 실행: ripeness_v2 · sim_adapt 는 `~/strawberry_ml/.venv/bin/python tests/test_x.py` (pytest 없이 `run_all`), Qt 테스트는 `QT_QPA_PLATFORM=offscreen /usr/bin/python3 tests/test_x.py`.
- 색 기준: 누락률 ≤ 0.10, 오절단률 ≤ 0.03 → 초록 `#d8f0d8`, 넘으면 빨강 `#f6d5d5`, nan/None → 회색 `#eeeeee`.
- 클래스 이름 v2 = `("c90","c80","c70","c60","c50","c40","u40")`, v1 = `{0:"ripe",1:"unripe"}`. 모드 `domestic`={0,1}, `export`={0,1,2}.
- `train_v2_view.py` 는 numpy · matplotlib · torch · PIL 을 import 하지 않는다 (PyInstaller 빌드에서 제외됨). 클래스 이름은 파일 안에 상수로.
- 출력 위치: select → `~/strawberry_ml/metrics/train_v2/select_<YYYYMMDD_HHMM>/`, compare_v2 → `~/strawberry_ml/metrics/domain_gap_v2/<이름>_<모드>_<YYYYMMDD_HHMM>/`.

## Review Focus

1. 클래스 이름이 v1 · v2 어느 쪽도 아닌 가중치 (예: 다른 데이터셋 모델) → 그 모델만 건너뛰고 이유 출력, 나머지 계속 (Task 2 `test_unknown_model_skipped`).
2. select.json 에 NaN (분모 0, 예: 실사 test 에 c70 정답 1개뿐) → 뷰어가 죽지 않고 회색 "nan" (Task 4 `test_nan_cells_gray`).
3. 옛 select.json (이번 변경 전 형식: `kind`/`run_dir` 없음, `v1_reference` 단일) → 뷰어가 읽고 없는 칸만 "없음" (Task 4 `test_old_select_json`).
4. v1 모델로 compare_v2 실행 → 단계 혼동 없음, gap_viewer_v2 단계 탭에 "v1 모델 — 단계 없음" (Task 3 `test_v1_no_stage_confusion`, Task 5 `test_stage_tab_v1`).
5. `--runs` 패턴이 아무것도 못 찾거나 `--weights` 와 이름이 겹침 → 찾은 것 0개면 종료 메시지, 이름 겹치면 `--weights` 우선 (Task 2 `test_collect_candidates`).

---

### Task 1: 모델 종류 판별 (`stages.py`)

**Files:**
- Modify: `ripeness_v2/stages.py`
- Test: `ripeness_v2/tests/test_stages.py`

**Interfaces:**
- Produces: `model_kind(names: dict[int, str] | list[str]) -> str` ("v2" | "v1", 아니면 `ValueError("알 수 없는 클래스 이름: …")`), `target_map(kind: str, mode: str) -> dict[int, int]` (클래스 → 0 대상 / 1 비대상).

- [ ] **Step 1: 실패하는 테스트**

```python
def test_model_kind():
    assert st.model_kind({i: n for i, n in enumerate(st.CLASS_NAMES)}) == "v2"
    assert st.model_kind({0: "ripe", 1: "unripe"}) == "v1"
    assert st.model_kind(["ripe", "unripe"]) == "v1"
    with raises(ValueError, "알 수 없는 클래스 이름"):
        st.model_kind({0: "apple"})

def test_target_map():
    assert st.target_map("v2", "domestic") == {0: 0, 1: 0, 2: 1, 3: 1, 4: 1, 5: 1, 6: 1}
    assert st.target_map("v2", "export")[2] == 0
    assert st.target_map("v1", "domestic") == st.target_map("v1", "export") == {0: 0, 1: 1}
```

- [ ] **Step 2:** `.venv/bin/python ripeness_v2/tests/test_stages.py` → FAIL (`model_kind` 없음)
- [ ] **Step 3:** `stages.py` 에 두 함수. `select_v2.V1_MAP` 은 `target_map("v1", m)` 와 같은 값이므로 Task 2 에서 대체.
- [ ] **Step 4:** 같은 명령 → 전부 PASS
- [ ] **Step 5:** 변경 파일 보고 (커밋 없음)

---

### Task 2: `select_v2.py` — 아무 모델이나 후보로

**Files:**
- Modify: `ripeness_v2/select_v2.py`
- Test: `ripeness_v2/tests/test_select_v2.py`

**Interfaces:**
- Consumes: `model_kind`, `target_map` (Task 1).
- Produces (select.json 형식, Task 4 가 읽음):
  ```
  {"ranked": [모델…], "references": [v1 모델…], "skipped": [{"name","weights","reason"}],
   "tests": {"real": yaml, "sim": yaml}, "created": "YYYY-MM-DD HH:MM"}
  모델 = {"name","kind","weights","run_dir"|null,
          "real": {"domestic": {"miss_rate","false_harvest_rate"}, "export": {…}}, "sim": {…},
          "pose": {"real","sim"} (v2 만, v1 은 {}),
          "confusion": {"real": 8×8, "sim": 8×8} (v2 만, v1 은 {}),
          "worst_miss_rate","worst_false_cut_rate" (ranked 만)}
  ```
  `v1_reference` 키는 없앤다 (references 로 대체). NaN 은 json 에 `NaN` 그대로 (파이썬 json 이 읽음).
- Produces: `collect_candidates(weights: list[str], runs: str | None, runs_root: Path) -> list[tuple[str, Path]]`, `run_dir_of(weights: Path) -> Path | None` (`weights/best.pt` 의 `../..` 에 `results.csv` 가 있으면 그 폴더, 아니면 None).

- [ ] **Step 1: 실패하는 테스트**

```python
def test_collect_candidates(tmp):
    for n in ("v2_R_seed0", "v2_B_seed0", "old"):
        (tmp / n / "weights").mkdir(parents=True); (tmp / n / "weights" / "best.pt").write_text("")
    got = sl.collect_candidates(["B=/x/b.pt"], "v2_*", tmp)
    assert [n for n, _ in got] == ["B", "v2_B_seed0", "v2_R_seed0"]   # --weights 먼저, 그다음 이름순
    got = sl.collect_candidates(["v2_R_seed0=/x/r.pt"], "v2_*", tmp)
    assert dict(got)["v2_R_seed0"] == Path("/x/r.pt")                  # 이름 겹치면 --weights 우선
    assert sl.collect_candidates([], "zzz*", tmp) == []

def test_run_dir_of(tmp):
    (tmp / "r" / "weights").mkdir(parents=True); (tmp / "r" / "results.csv").write_text("")
    assert sl.run_dir_of(tmp / "r" / "weights" / "best.pt") == tmp / "r"
    assert sl.run_dir_of(tmp / "x.pt") is None

def test_unknown_model_skipped():
    # 판별 실패는 예외 대신 skipped 항목
    item = sl.classify("X", Path("/x.pt"), {0: "apple"})
    assert item == {"name": "X", "weights": "/x.pt", "reason": "알 수 없는 클래스 이름: ['apple']"}
    assert sl.classify("A", Path("/a.pt"), {0: "ripe", 1: "unripe"}) == "v1"
```

- [ ] **Step 2:** `.venv/bin/python ripeness_v2/tests/test_select_v2.py` → FAIL
- [ ] **Step 3: 구현**
  - `classify(name: str, weights: Path, names: dict) -> str | dict` (종류 또는 skipped 항목).
  - `evaluate_one(weights, tests, a, kind)`: `pred_map = None if kind=="v2" else target_map("v1", m)` 를 모드마다. 기존 `pred_map` 인자 대신 kind.
  - `main`: 후보 = `collect_candidates(a.weights or [], a.runs, RUNS/"train")` + `--v1` 경로가 있으면 `("v1", 경로)` 추가. 각 후보를 `YOLO(w).names` 로 `classify` → v2 는 ranked, v1 은 references, 실패는 skipped(경고 출력). 후보 0개 → `SystemExit("평가할 가중치가 없음")`.
  - 인자: `--weights` 를 `nargs="*"` (필수 아님), `--runs` 추가. `RUNS` 는 `strawberry_common` 에 있으면 그것, 없으면 `~/strawberry_ml/runs`.
  - `report()` 는 references 여러 줄 · skipped 목록을 표시.
- [ ] **Step 4:** 테스트 PASS, 그리고 `.venv/bin/python ripeness_v2/select_v2.py --help` 가 `--runs` 를 보임.
- [ ] **Step 5:** 변경 파일 보고

---

### Task 3: `sim_adapt/compare_v2.py` — 모드별 도메인 차이

**Files:**
- Create: `sim_adapt/compare_v2.py`
- Test: `sim_adapt/tests/test_compare_v2.py`

**Interfaces:**
- Consumes: `select_v2.collect`, `select_v2.stage_confusion`, `select_v2._arrays`; `stages.model_kind/target_map`; `gap_stats.group/bootstrap_delta/permutation_p/rates/cluster_of/verdict/METRICS` (수정 없이 import); `evaluate.match/size_bin/CP3`.
- Produces (출력 폴더, Task 5 가 읽음): compare.py 와 같은 `summary.json`(키 동일 + `"model": {"name","kind","mode","weights"}`), `per_image.csv`(domain, stem, cluster, a..i), `predictions.json`(stem → {domain, image, W, H, gt, pred}, 클래스는 **원래 7단계/2클래스 번호**), `report.md`, `stage_confusion.json` (`{"real": 8×8, "sim": 8×8}` 또는 v1 이면 `{}`).
- Produces: `image_cm(v: dict, tmap_gt: dict, tmap_pred: dict) -> np.ndarray` (이미지 1장 3×3), `summarize(per: dict[str, dict], kind: str, mode: str, n_boot: int, seed: int) -> dict`.

- [ ] **Step 1: 실패하는 테스트**

```python
BOX = [100, 100, 160, 180]
def test_image_cm_modes():
    v = {"W": 640, "H": 480, "gt": [[2, *BOX]], "pred": [[1, 0.9, *BOX]]}   # c70 → c80
    dom, exp = target_map("v2", "domestic"), target_map("v2", "export")
    assert image_cm(v, dom, dom)[1, 0] == 1      # 내수: 비대상을 대상으로 = 오절단
    assert image_cm(v, exp, exp)[0, 0] == 1      # 수출: 둘 다 대상 = 맞음

def test_v1_no_stage_confusion(tmp):
    per = {"real": {"a": {"W":640,"H":480,"image":"a.jpg","gt":[[0,*BOX]],"pred":[[0,0.9,*BOX]]}},
           "sim":  {"sim_x_v0": {"W":640,"H":480,"image":"b.jpg","gt":[[0,*BOX]],"pred":[]}}}
    s = summarize(per, "v1", "domestic", n_boot=20, seed=0)
    assert s["stage_confusion"] == {} and s["sim"]["miss_rate"] == 1.0 and s["real"]["miss_rate"] == 0.0

def test_v2_writes_files(tmp):
    # 7단계 per 로 summarize → write_all(tmp, s, per) → 5개 파일 존재, stage_confusion real 8×8
```

- [ ] **Step 2:** `.venv/bin/python sim_adapt/tests/test_compare_v2.py` → FAIL (모듈 없음)
- [ ] **Step 3: 구현** — compare.py 의 흐름을 따르되 per_image 대신 `select_v2.collect` (이미지 경로 `"image"` 를 넣도록 collect 에 한 키 추가 — Task 2 파일, 테스트 영향 없음). `ripe_ap50` 은 계산하지 않는다(None) → `verdict(ci, 0.0)`, 보고서의 AP50 줄 생략. 인자: `--weights`(필수), `--name`(기본: 가중치 상위 폴더 이름), `--mode domestic|export`(필수), `--real-data`/`--sim-data`(기본 select_v2 와 같은 시험셋), `--n-boot 2000`, `--seed 0`, `--imgsz/--batch/--device`, `--out`.
- [ ] **Step 4:** 테스트 PASS
- [ ] **Step 5:** 변경 파일 보고

---

### Task 4: strawberry_viewer "학습 v2" 탭

**Files:**
- Create: `~/strawberry_ml/evaluation/train_v2_view.py` (Qt 없는 함수 + `TrainV2Tab(QWidget)`)
- Modify: `~/strawberry_ml/evaluation/viewer.py` (import 1줄, `self.tabs.addTab(TrainV2Tab(self.metrics_dir), "학습 v2")` 1줄 — "해석 방법" 앞)
- Test: `~/strawberry_ml/tests/test_train_v2_view.py`

**Interfaces:**
- Consumes: Task 2 의 select.json 형식.
- Produces: `list_selects(metrics_dir: Path) -> list[Path]` (`train_v2/select_*/select.json` 있는 폴더, 최신 먼저), `load_select(path: Path) -> dict` (옛 형식이면 `v1_reference` → `references=[…]`, 없는 키 기본값), `summary_rows(sel: dict) -> list[dict]` (열: 순위("1"… 또는 "참고"), 모델, 종류, 최악 누락, 최악 오절단, 내수 누락 실사/시뮬, 수출 누락 실사/시뮬, 내수 오절단 실사/시뮬, 수출 오절단 실사/시뮬, 포즈 mAP 실사/시뮬 — 값은 float|None), `cell_color(metric: str, v) -> str` (위 색 기준, metric ∈ {"miss","fcut","other"}), `confusion_table(cm: list[list[int]]) -> (rows, recall)` (행 이름 = CLASS 7 + "배경", 열 = 7 + "놓침", recall[i] = cm[i][i]/행합(놓침 포함), 0 이면 None).

- [ ] **Step 1: 실패하는 테스트**

```python
def test_cell_color():
    assert tv.cell_color("miss", 0.10) == "#d8f0d8" and tv.cell_color("miss", 0.11) == "#f6d5d5"
    assert tv.cell_color("fcut", 0.03) == "#d8f0d8" and tv.cell_color("fcut", 0.031) == "#f6d5d5"

def test_nan_cells_gray():
    assert tv.cell_color("miss", float("nan")) == "#eeeeee" and tv.cell_color("miss", None) == "#eeeeee"

def test_list_and_rows(tmp):   # select_A(옛), select_B(새) 두 폴더 → 최신 먼저, 새 형식 행 수 = ranked + references
def test_old_select_json(tmp): # v1_reference 단일 · kind 없음 → references 1개, 종류 "?", run_dir 없음
def test_confusion_table():
    cm = [[0]*8 for _ in range(8)]; cm[0][0] = 3; cm[0][7] = 1
    rows, rec = tv.confusion_table(cm)
    assert rec[0] == 0.75 and rec[3] is None
def test_tab_offscreen(tmp):   # TrainV2Tab(tmp) 생성 · 새로고침 · 모델 콤보 바꾸기가 예외 없이
```

- [ ] **Step 2:** `cd ~/strawberry_ml && QT_QPA_PLATFORM=offscreen /usr/bin/python3 tests/test_train_v2_view.py` → FAIL
- [ ] **Step 3: 구현** — 탭 배치는 설계 5절 스케치. 학습 곡선은 `run_dir/results.png` 를 viewer.py 의 `ImageView` 처럼 표시(순환 import 피하려고 train_v2_view.py 안에 같은 작은 QLabel 클래스). 파일 없으면 "없음: <경로>". select 실행 콤보 · 새로고침 버튼은 탭 안에.
- [ ] **Step 4:** 테스트 PASS + 기존 `tests/test_viewer_app.py` 도 PASS (회귀).
- [ ] **Step 5:** 변경 파일 보고

---

### Task 5: `sim_adapt/gap_viewer_v2.py`

**Files:**
- Create: `sim_adapt/gap_viewer_v2.py` (domain_gap/gap_viewer.py 복사 후 수정)
- Test: `sim_adapt/tests/test_gap_viewer_v2.py`

**Interfaces:**
- Consumes: Task 3 출력 폴더.
- Produces: `DEFAULT_ROOT = DATA_ROOT/"metrics"/"domain_gap_v2"`, `load_run` 이 `stage_confusion.json` 을 `"stages"` 키로 (없으면 `{}`), `stage_tab_text(run: dict) -> str | None` (v1/없음이면 `"v1 모델 — 단계 없음"`).

- [ ] **Step 1: 실패하는 테스트** — `test_load_run_v2` (stage_confusion 읽기), `test_stage_tab_v1` (빈 `{}` → 그 문구), `test_labels` (`ISSUES`/`CLASS_NAME` 에 "ripe" 대신 "대상"), `test_window_offscreen` (창 생성 · 실행 고르기 예외 없음).
- [ ] **Step 2:** `QT_QPA_PLATFORM=offscreen /usr/bin/python3 sim_adapt/tests/test_gap_viewer_v2.py` → FAIL
- [ ] **Step 3: 구현** — 제목 줄에 `model.name · kind · mode`. 이미지 탭 박스 색은 클래스 번호 그대로 7색(generate_synth `VIS_COLOR` 와 같은 색, RGB 로) · 이름은 `CLASS_NAMES` (v1 이면 ripe/unripe). 새 탭 "단계 혼동": 실사/시뮬 콤보 + 8×8 표 + 재현율 열 (Task 4 의 `confusion_table` 과 같은 규칙을 이 파일에 다시 둔다 — 2안: 사본 허용).
- [ ] **Step 4:** 테스트 PASS + 기존 `domain_gap/tests/test_gap_viewer.py` PASS (v1 불변 확인).
- [ ] **Step 5:** 변경 파일 보고

---

### Task 6: 문서 · 실행 명령

**Files:**
- Modify: `ripeness_v2/README.md` (9단계: `--runs`, 여러 v1, 결과 보기), `sim_adapt/README.md` (v2 절: compare_v2 · gap_viewer_v2)

- [ ] **Step 1:** README 두 곳에 명령과 결과 위치 추가.
- [ ] **Step 2:** 모든 테스트 한 번에: ripeness_v2 · sim_adapt · domain_gap(v1 회귀) · ~/strawberry_ml/tests/test_viewer_app.py + test_train_v2_view.py → 모두 exit 0.
- [ ] **Step 3:** 사용자에게 줄 명령 (사용자 실행):

```bash
H=~/Desktop/cobot3/ros_ws/src/Hoteasik; source $H/ml/env.sh
python $H/ripeness_v2/select_v2.py --runs 'v2_*_seed0' --v1 $H/models/best.pt 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_select.log
for m in domestic export; do python $H/sim_adapt/compare_v2.py --weights <고른 best.pt> --mode $m 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_gap_$m.log; done
# 뷰어 빌드 (기존 실행 파일 백업 후)
cd ~/strawberry_ml && cp strawberry_viewer strawberry_viewer.bak_20261215
/tmp/viewer_build/bin/pyinstaller --onefile --windowed --name strawberry_viewer \
  --exclude-module matplotlib --exclude-module numpy --exclude-module torch --exclude-module PIL \
  --distpath . --workpath /tmp/viewer_build/work --specpath /tmp/viewer_build evaluation/viewer.py 2>&1 | tee ~/Desktop/cobot3/logs/viewer_build_v2.log
```
  (`/tmp/viewer_build` 가 없으면 먼저 `python3 -m venv --system-site-packages /tmp/viewer_build && /tmp/viewer_build/bin/pip install pyinstaller`)
- [ ] **Step 4:** 변경 파일 전체 목록 보고 (커밋 없음)
