# 실측 분포 파이프라인 Qt5 뷰어 (1차 + Dataset Inspector) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 실측 분포 파이프라인 ①~⑫ 단계의 기준·수치·근거·결과 그림과 개별 딸기를 한 Qt5 창에서 본다. 뷰어는 계산하지 않고 파이프라인이 만든 파일만 읽는다.

**Architecture:** 파이프라인(`berry_real/build_dist.py`)이 뷰어에 필요한 그림 3장과 딸기별 표(`berries.csv`)를 더 만든다.
뷰어는 Qt 없는 순수 모듈(설정·로더·단계 정의)과 Qt 화면 모듈로 나눈다. 단계 정의는 데이터(경로·필드 이름·보고서 절 번호)로만 적어
다른 물체로 옮길 때 단계 표만 바꾸면 되게 한다.

**Tech Stack:** 시스템 `/usr/bin/python3` (PyQt5 5.15, numpy, cv2, matplotlib 3.6). 그림 생성은 `~/strawberry_ml/.venv/bin/python` (build_dist 와 같음).
테스트는 `~/strawberry_ml/tests/_helpers.run_all` 방식 (`python tests/test_x.py`), Qt 테스트는 `QT_QPA_PLATFORM=offscreen`.

**Spec:** `/home/rokey/Desktop/qt5_viewer_feature_design.md` (6장 1차 범위 1~7 + 3.5 Dataset Inspector). 사용자 결정 (2026-12-14):
범위 = 1차 + Dataset Inspector · 위치 = `~/strawberry_ml/viewer` · 없는 그림은 build_dist 가 만든다 · 계획 승인 후 구현.

## Global Constraints

- 뷰어는 분포·통계를 계산하지 않는다. 수치는 `real_dist.json` 필드, `report.md` 절, `berries.csv`, 렌더 `report/report.md` 표에서 그대로 읽는다 (설계 1장·5.3).
- 파일이 없거나 필드가 없으면 종료하지 않고 해당 칸을 "없음"(회색)으로 표시하고 하단 로그에 경로를 남긴다 (설계 5.3).
- 판정 색: 보고서의 `가깝다` → 초록, `다르다` → 빨강, 판정 없음 → 회색. 임계값을 뷰어가 새로 정하지 않는다 (설계 3.3).
- 경로는 `viewer/viewer_config.json` 에서 읽는다. 딸기 전용 값(클래스 이름, 키포인트 순서)은 단계 표·설정에만 둔다 (설계 1장 재사용 원칙).
- 그림 라벨은 영어 (matplotlib 한글 글꼴 없음, 기존 berry_real 그림과 같음). 화면 글은 한국어.
- 커밋하지 않는다 (사용자 규칙). 긴 실행(build_dist)은 사용자가 돌린다.
- 기존 `evaluation/viewer.py`(모델 평가 뷰어)와 실행 파일 `strawberry_viewer` 는 건드리지 않는다.

## Review Focus

1. 이전 버전 `real_dist.json` (새 필드 `filter_examples` 등 없음)으로 열 때 → 해당 그림만 "없음", 나머지 단계는 정상 표시.
2. `report.md` 절 번호가 바뀌거나 절이 없을 때 → 그 단계 근거 칸만 "없음", 예외 없음.
3. 렌더 폴더에 `report/report.md` 가 없는 실행(측정 전)이 섞여 있을 때 → ⑩ 목록에 "보고서 없음"으로 표시.
4. `berries.csv` 의 key 가 원본 이미지/주석과 매칭 안 될 때 (경로 이동) → Inspector 가 사진 칸에 경로와 함께 "없음".
5. 큰 사진 확대·이동 중 다른 단계 클릭 → 확대 상태 초기화, 이전 그림 잔상 없음.

---

## File Structure

```
~/strawberry_ml/berry_real/build_dist.py   (수정) 그림 3장 + berries.csv 저장, real_dist.json 에 figures 목록
~/strawberry_ml/berry_real/figures.py      (신규) 그림 함수 (filter_examples, width_scale_plot, coupling_plot)
~/strawberry_ml/viewer/
  __init__.py
  config.py        설정 읽기 (기본값 + viewer_config.json)
  loaders.py       real_dist/report 절/렌더 실행 목록/berries.csv/주석 읽기 — 실패는 (None, 오류 문장)
  stages.py        12단계 표 (데이터) + stage_view(stage, ctx) → 화면에 줄 내용 (제목·기준 줄·수치 줄·그림 경로·상태)
  widgets.py       ZoomImage(QGraphicsView), VerdictTable, LogPanel
  inspector.py     Dataset Inspector 탭 (표 + 사진 오버레이 + 상세)
  app.py           MainWindow (상단 대시보드 / 좌 단계 / 가운데 탭 / 우 상세 / 하단 로그), main()
  viewer_config.json
  README.md
~/strawberry_ml/tests/test_viewer_figures.py, test_viewer_loaders.py, test_viewer_stages.py, test_viewer_app.py
```

---

### Task 1: build_dist 가 뷰어용 그림과 딸기별 표를 만든다

**Files:** Create `berry_real/figures.py`; Modify `berry_real/build_dist.py`; Test `tests/test_viewer_figures.py`, `tests/test_berry_real_build.py`

**Interfaces:**
- Produces: `figures.filter_examples(berries, reasons: list[str|None], img_index: dict[key→Path], out: Path, per_reason=4, seed=0) -> Path`
  (사유별 최대 4장, 원본 사진 위 윤곽(초록)·꼭지(파랑)·끝점(빨강)·축(노랑), 사유 제목), 
  `figures.width_scale_plot(img_ratio, caliper_ratio, k: float, out) -> Path` (x=image 2·max hw/L, y=caliper d2/d1, y=k·x 선, 옆에 비 히스토그램),
  `figures.coupling_plot(d1_mm, pc1, rho_s: float, out) -> Path`.
- Produces: `out/berries.csv` 열 `key, idx, cls, reason, pixel_len, pc1, pc2, pc3, d1, d2, d3, width_ratio, red, hue, sat, val`
  (모양 필터 통과 못 하면 pc·색 빈칸, 실측 짝 아니면 d·width_ratio 빈칸; reason 통과 = `kept`).
- Produces: `real_dist.json["figures"] = {"filter_examples": "filter_examples.png", "width_scale": "width_scale.png", "coupling": "coupling.png", "berries_csv": "berries.csv"}` (out 기준 상대 경로). schema_version 은 1 유지 (필드 추가만).

- [ ] **Step 1: 실패 테스트** — `test_viewer_figures.py`: 작은 가짜 데이터로 세 함수가 PNG 를 만들고 (cv2.imread 가 None 아님) 크기 > 0; `filter_examples` 는 사유가 없는 목록이면 "no examples" 그림 하나를 만든다.
  `test_berry_real_build.py::test_build_small` 에 `"figures"` 키, 네 파일 존재, `berries.csv` 줄 수 == 주석 열매 수(17), `reason` 열에 `kp` 와 `kept` 가 있음을 추가.
- [ ] **Step 2: 실행해 실패 확인** — `.venv/bin/python tests/test_viewer_figures.py`, `tests/test_berry_real_build.py` → FAIL
- [ ] **Step 3: 구현** — 그림은 matplotlib Agg. build 안에서 이미 계산한 값(`_paired_mm` 의 S·D·K, 사유, 점수, 색)을 그대로 넘긴다 (다시 계산하지 않음). report.md 2·4장에 새 그림 링크 추가.
- [ ] **Step 4: 통과 확인** — 위 두 파일 + 나머지 `tests/test_berry_real_*.py` 전부 FAIL 0.

### Task 2: 설정과 로더 (Qt 없음)

**Files:** Create `viewer/__init__.py`, `viewer/config.py`, `viewer/loaders.py`, `viewer/viewer_config.json`; Test `tests/test_viewer_loaders.py`

**Interfaces:**
- `config.load_config(path: Path|None) -> dict` 키: `real_dist_dir`(기본 `~/strawberry_ml/metrics/berry_real`), `render_root`(`~/strawberry_ml/berry_color`),
  `validation_dir`(`~/strawberry_ml/metrics/berry_real/validation`), `synth_dir`(`~/strawberry_ml/datasets/sim_synth`), `log_dir`(`~/Desktop/cobot3/logs`), `project`("strawberry real-dist"). 파일 값이 기본값을 덮는다, `~` 펼침.
- `loaders.Result = tuple[value|None, str|None]` (값, 오류 문장).
- `load_json(path) -> Result`, `report_sections(md_path) -> Result[dict[int, str]]` (`## N.` 머리로 자름, 본문 그대로),
  `md_table(text) -> list[dict]` (첫 마크다운 표 → 머리 이름 키), `render_runs(root) -> list[dict]` (`meta.json` 있는 하위 폴더: name, path, n_images, report(Path|None), zoom/aim/specular 등 meta 값, 수정 시각 내림차순),
  `load_berries_csv(path) -> Result[list[dict]]` (빈칸 → None, 숫자 열 float), `annotation(ann_root, key, idx) -> Result[dict(poly, kps, cls)]`, `log_tail(path, n=200) -> Result[str]`.

- [ ] **Step 1: 실패 테스트** — 임시 폴더에 가짜 파일로: 없는 파일 → `(None, "없음: <경로>")`; 깨진 JSON → 오류 문장; 보고서 절 1·2·4 → `{1,2,4}` 키 (Review Focus 2);
  `md_table` 가 `| 클래스 | 특징 | ... | 판단 |` 표를 읽음; `render_runs` 가 report 없는 실행도 목록에 넣고 `report is None` (Focus 3); csv 빈칸 → None.
- [ ] **Step 2: FAIL 확인** — `/usr/bin/python3 tests/test_viewer_loaders.py`
- [ ] **Step 3: 구현** (예외는 로더 안에서 잡아 Result 로)
- [ ] **Step 4: PASS 확인**

### Task 3: 12단계 표와 단계 화면 내용 (Qt 없음)

**Files:** Create `viewer/stages.py`; Test `tests/test_viewer_stages.py`

**Interfaces:**
- `STAGES: list[dict]` — 각 항목 `id`(1~12), `title`, `report_sections`(list[int]), `fields`(list[(라벨, real_dist 키 경로 문자열 예 "source.reasons", "width_scale")]),
  `figures`(list[(라벨, 경로 규칙: "dist:pc_modes.png" | "fig:width_scale" | "render" | "validation" | "synth")]), `criteria`(근거 문장 목록 — 기준 설명, 숫자 없음), `logs`(glob 목록).
  단계-자료 대응은 설계 7장 표 그대로 (⑥ coupling·coupling_rho, ⑦ width_scale·width_scale_iqr·width_scale.png, ⑧ jitter·jitter_sensitivity·count_power·recommended_count 등).
- `stage_view(stage: dict, ctx: dict) -> dict` — ctx = `{"cfg", "dist", "report", "runs"}` (로더 결과). 반환 `title, status ("ok"|"partial"|"missing"), criteria, values: list[(라벨, 값 문자열|None)], evidence: str|None (보고서 절 본문 이어붙임), images: list[(라벨, Path, exists)], logs: list[Path], missing: list[str]`.
  값은 키 경로로 꺼내 `json` 문자열/숫자 그대로 (반올림만, 계산 없음).
- `stage_status` 규칙: 필드·그림 전부 있음 → ok, 일부 → partial, 전부 없음 → missing.

- [ ] **Step 1: 실패 테스트** — 12개, id 1~12 순서; 실제 형태의 작은 dist(dict) 로 ⑦ values 에 width_scale 0.954 문자열, images 에 width_scale.png;
  `figures` 키 없는 옛 dist → ⑦ status partial, missing 에 그림 이름 (Focus 1); ⑩ 은 runs 목록에서 report 있는 실행만 images 로; ⑪ validation 폴더 없음 → missing.
- [ ] **Step 2: FAIL 확인**
- [ ] **Step 3: 구현**
- [ ] **Step 4: PASS 확인**

### Task 4: 화면 부품 — 확대 이미지, 판정 표, 로그

**Files:** Create `viewer/widgets.py`; Test `tests/test_viewer_app.py` (부품 부분)

**Interfaces:**
- `ZoomImage(QGraphicsView)`: `show_path(path|None, note="")` (없으면 회색 글 "없음: 경로"), 휠 확대/축소, 드래그 이동, `fit()` (원래 크기로), `overlay(polys: list[(pts, QColor)], points: list[(xy, QColor)])`; `show_path` 는 확대 상태를 초기화 (Focus 5).
- `VerdictTable(QTableWidget)`: `set_rows(rows: list[dict], verdict_key="판단")` — `가깝다` 초록, `다르다` 빨강, 그 외 회색.
- `LogPanel(QPlainTextEdit)`: `info/warn/error(msg)` 시각 붙여 추가, `show_tail(text)`.

- [ ] **Step 1: 실패 테스트** (offscreen) — `show_path(None)` 예외 없음·글에 "없음"; 실제 PNG 표시 후 `scale` 바꾼 뒤 `show_path` 다른 그림 → transform 이 단위 행렬 (Focus 5); VerdictTable 색 3종.
- [ ] **Step 2: FAIL 확인** — `QT_QPA_PLATFORM=offscreen /usr/bin/python3 tests/test_viewer_app.py`
- [ ] **Step 3: 구현**
- [ ] **Step 4: PASS 확인**

### Task 5: 메인 창 (대시보드·단계·그림·통계·상세·로그)

**Files:** Create `viewer/app.py`; Test `tests/test_viewer_app.py`

**Interfaces:**
- `MainWindow(cfg: dict)`: 상단 대시보드 줄 (프로젝트, 데이터셋 `source.split`, 단계 상태 개수 ok/partial/missing, ⑪ 판정 요약 또는 "미실행"),
  좌 단계 목록 (상태 색 점 + "① 원본 정리" …), 가운데 탭 `단계 그림`(ZoomImage + 그림 고르기 콤보) · `통계`(그림 모음: pc_scores, sizes, coupling, width_scale, color_position + ⑩ 렌더 실행 콤보와 VerdictTable) · `Dataset Inspector`(Task 6),
  우 상세 (QTextBrowser: 기준 → 수치 표 → 보고서 근거 `setMarkdown`), 하단 LogPanel (단계 선택 시 그 단계 `logs` 의 최근 로그 꼬리) + `새로고침` 버튼 (파일 다시 읽기, 설계 8장 기본값 = 수동).
- `main(argv)`: `--config`, `--select N` (시작 단계). 실행: `/usr/bin/python3 -m viewer.app` (cwd `~/strawberry_ml`).

- [ ] **Step 1: 실패 테스트** (offscreen, 임시 폴더 가짜 결과물) — 창 생성, 12단계 목록, 단계 7 선택 시 상세에 "width_scale" 와 0.954, 가운데 그림 경로 = width_scale.png;
  real_dist 없는 설정으로도 창이 뜨고 로그에 "없음" (Global: 종료하지 않음); `새로고침` 후 같은 상태.
- [ ] **Step 2: FAIL 확인**
- [ ] **Step 3: 구현**
- [ ] **Step 4: PASS 확인**

### Task 6: Dataset Inspector

**Files:** Create `viewer/inspector.py`; Modify `viewer/app.py` (탭 연결); Test `tests/test_viewer_app.py`

**Interfaces:**
- `Inspector(QWidget)`: `load(csv_rows, source: dict)` (source = real_dist `source` — annotations/images 경로).
  위 거르개: 클래스 콤보(전체/ripe/unripe), 사유 콤보(전체/kept/kp/axis/small/solid/cross); 표 (key, cls, reason, pixel_len, pc1~3, d1~d3, width_ratio, red~val);
  행 선택 → ZoomImage 에 `<images>/<key>_rgb.png` + 윤곽(통과 초록/제외 빨강)·꼭지·끝점·축 오버레이 (`loaders.annotation`), 오른쪽 상세 (모든 열 + 사유 설명 문장 — stages 의 사유 정의 재사용).
  사진·주석 없으면 "없음: 경로" (Focus 4).

- [ ] **Step 1: 실패 테스트** — 가짜 csv 5줄·가짜 주석/사진으로: 사유 `kp` 거르면 표 줄 수 = kp 개수; 행 선택 시 상세에 key·사유 설명; 사진 없는 key 선택 → 예외 없음·"없음".
- [ ] **Step 2: FAIL 확인**
- [ ] **Step 3: 구현**
- [ ] **Step 4: PASS 확인**

### Task 7: README, 실제 결과물로 확인

**Files:** Create `viewer/README.md`, `viewer/viewer_config.json`; Modify `~/strawberry_ml/berry_real/README.md` (뷰어 한 줄), `/home/rokey/Desktop/나중에 할일.md` (할 일 A 의 1차 항목 체크)

- [ ] **Step 1:** README — 실행 명령, 화면 설명, 단계-파일 대응 표 (stages.STAGES 와 같음), 다른 물체로 옮길 때 바꿀 곳 (STAGES, 설정, 사유 정의).
- [ ] **Step 2:** 사용자에게 build_dist 재실행 요청 (그림·berries.csv 생성):
  `cd ~/strawberry_ml && .venv/bin/python -m berry_real.build_dist --out metrics/berry_real 2>&1 | tee ~/Desktop/cobot3/logs/berry_real_build_v4.log`
- [ ] **Step 3:** 실제 결과물로 offscreen 스크린샷 (단계 2·4·7·10, Inspector) 을 스크래치에 저장해 직접 확인. 수치가 report.md 와 같은지 대조.
- [ ] **Step 4:** 전체 테스트 — `tests/test_viewer_*.py` (시스템 python3), `tests/test_berry_real_*.py` (.venv) FAIL 0.
