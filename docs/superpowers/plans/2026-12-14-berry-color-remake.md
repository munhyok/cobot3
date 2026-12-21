# 딸기 에셋 색 다시 만들기 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 운용 월드(고설 베드)에서 렌더한 딸기 색이 imanlab 분포를 따르도록 팔레트·숙도 분포를 렌더 측정으로 보정하고, 새 딸기 60개로 교체한다.

**Architecture:** 팔레트·숙도 분포를 설정 파일(`palette.json`, `ripeness.json`)로 뺀다. 후보 딸기를 운용 월드에 매달아 운용 시점에서 렌더한다(Isaac).
색 측정은 class_check 와 같은 함수(ml .venv)로 한다. 보정은 두 단계다. (1) 채널별 렌더 이득을 구해 팔레트를 역산하고, (2) 숙도 혼합 분포를 격자 탐색한다.
마지막으로 최종 60개를 같은 방식으로 검증한 뒤 의존물을 다시 만든다.

**Tech Stack:** numpy, Pillow, OpenCV(측정), Isaac Sim 5.1 Replicator(렌더), pxr.

**Spec:** `docs/superpowers/specs/2026-12-14-berry-color-remake-design.md`

## Global Constraints

- 폴더: `ros_ws/src/Hoteasik/isaac/strawberry_asset/` (팔레트·생성), `…/strawberry_asset/color_calib/` (보정). 커밋 금지.
- 목표 분포: `~/strawberry_ml/metrics/class_check/boxes.csv` 중 `dataset == imanlab` 만 쓴다.
- ripe 기준 (imanlab): 숙도 ≥ `ripe_min`(ripeness.json, 기본 0.9) 이면 ripe. 착색 중인 딸기는 unripe 다.
- 색 특징은 `ml/data/stats.color_feats` 그대로 쓴다: (붉은 비율, 색상 원형 평균 °, 채도 중앙값, 명도 중앙값). 색상은 비교 전에 (−180, 180] 로 바꾼다 (빨강이 0/360 경계에 걸리므로).
- 합격 척도: W/IQR (Wasserstein / 실사 IQR) < 0.25.
- `palette.json` 이 없으면 기존 팔레트 값으로 동작한다 (기존 결과가 바뀌지 않음).
- 같은 seed 면 같은 결과.
- 긴 실행(후보 렌더, 최종 생성, 변형 재생성, 시험셋 재촬영)은 사용자가 한다. Claude 는 짧은 점검만 한다. 로그는 `logs/`.

## Review Focus

1. imanlab ripe 색상 357° 와 3° 가 같은 쪽(−3°, 3°)으로 다뤄지는지 — 원형 색상 처리.
2. 렌더에서 후보 딸기가 안 보이거나(가림 > 30 %) 측정 0개인 후보 → 보정에서 빠지고 경고, 죽지 않음.
3. 역산한 팔레트가 [0, 1] 밖 → 잘라내고 잘렸다고 보고.
4. 후보 교체 때 같은 경로를 재사용하면 렌더러 위치가 갱신되지 않음 (sim_adapt 에서 확인된 문제) → 매 라운드 새 prim 이름.
5. 기존 딸기 이동 후 `world/variants`·`world/box` 가 깨진 참조를 갖지 않는지 — 다시 만든 뒤 깨진 참조 0 확인.

---

### Task 1: 팔레트를 설정으로

**Files:** Modify `berry_shape.py`, `berry_texture.py`. Create `palette_default.json`. Test `tests/test_berry_shape.py`.

**Interfaces — Produces:** `load_palette(path: Path | None) -> dict[str, np.ndarray]`. 키는 green, white, light_red, deep_red, overripe, achene_unripe, achene_ripe (linear RGB). None 또는 파일이 없으면 기본값(현재 상수)을 돌려준다.
`ripeness_colors(t, phi, ripeness, sun_dir, palette=None)`, `make_textures(shape, ripeness, rng, size=1024, palette=None)`.

- [ ] 테스트를 쓴다. `test_default_palette_matches_constants`, `test_ripeness_colors_default_unchanged` (palette=None 결과 == 기존 상수 결과), `test_palette_override_changes_white` (white 를 노랑으로 바꾸면 ripeness 0.4 의 색이 그 값).
- [ ] 실패를 확인한다. `cd strawberry_asset && python3 -m pytest tests/test_berry_shape.py -q`
- [ ] 구현한다. 상수는 기본값으로 남겨 `calibrate_colors.py` 가 깨지지 않게 한다.
- [ ] 통과를 확인한다. 같은 명령에 `tests/test_berry_texture.py` 까지 함께 돌린다.

### Task 2: 숙도 분포 + make_berries 옵션

**Files:** Modify `make_berries.py`. Create `ripeness_default.json`. Test `tests/test_make_berries_dist.py`.

**Interfaces — Produces:**
- `ripeness.json` 형식: `{"ripe_min": 0.9, "ripe": [lo, hi], "unripe_pale": [lo, hi], "unripe_turning": [lo, hi], "turning_fraction": f}`.
  기본값은 현재 동작(ripe [0.85,1.0], unripe [0.1,0.6], turning_fraction 0)과 같은 결과다.
- `sample_ripeness(rng, ripe: bool, cfg: dict) -> float`
- CLI: `--palette PATH`, `--ripeness PATH`, `--ripeness-list r1 r2 …` (후보 모드: 이 숙도들로 하나씩 만들고 ripe = r ≥ ripe_min). berries.json 에 `palette`, `ripeness_cfg` 경로를 기록한다.
- 기본값(옵션 없음)일 때 berries.json 의 딸기 목록은 지금 make_berries 와 같아야 한다.

- [ ] 테스트를 쓴다.
  - `test_sample_in_ranges`
  - `test_turning_fraction` (1000번 중 착색 비율 ≈ f ± 0.05)
  - `test_ripe_flag_from_list` (`--ripeness-list 0.5 0.95` → [False, True])
  - `test_default_cfg_reproduces_old_sampling` (기본 cfg 에서 같은 rng 로 뽑으면 uniform(UNRIPE_RANGE) 와 같은 값)
- [ ] 실패를 확인한다. 구현한다. 통과를 확인한다. 이어서 `./isaac_py.sh tests/check_make_berries.py <scratch>` 도 통과해야 한다 (기존 동작 유지).

### Task 3: 목표 분포와 보정 계산 (numpy)

**Files:** Create `color_calib/__init__.py`, `color_calib/calib_math.py`, `color_calib/target_stats.py`. Test `tests/test_calib_math.py`.

**Interfaces — Produces (`calib_math`):**
- `signed_hue(h_deg) -> ndarray`: 원형 색상을 (−180, 180] 로.
- `srgb_to_linear(x)`, `linear_to_srgb(x)` (0~1).
- `w_over_iqr(real, synth) -> float`: 실사 IQR 이 0 이면 표준편차로, 그것도 0 이면 1로 나눈다.
- `fit_gain(rendered_lin: (N,3), albedo_lin: (N,3)) -> (3,)`: 채널별 중앙값 비율.
- `solve_albedo(target_lin, gain) -> (albedo (3,), clipped: bool)`
- `hsv_median_to_linear(h_deg, s, v) -> (3,)` (OpenCV S·V 0~255 기준).
- `fit_mixture(cand_r, cand_feats: dict[str, ndarray], target: dict[str, ndarray], grid: dict) -> dict`: 후보 숙도별 렌더 특징을 숙도로 보간하고, 격자의 (구간, 비율)마다 1000개를 뽑아 특징별 W/IQR 합이 가장 작은 설정과 그 W/IQR 표를 돌려준다. seed 0 으로 고정한다.

**`target_stats`:** `load_target(csv_path, dataset="imanlab") -> {"ripe": {red, hue, sat, val}, "unripe": {...}, "unripe_pale": {...}, "unripe_turning": {...}}`. hue 는 signed 다. pale = 붉은 비율 < 0.1, turning = ≥ 0.1. CLI 로 `target.json` 을 쓰고 요약을 출력한다.

- [ ] 테스트를 쓴다.
  - `test_signed_hue` (357 → −3, 3 → 3)
  - `test_srgb_roundtrip`
  - `test_w_over_iqr_same_zero`
  - `test_fit_gain_and_solve` (gain (0.5, 0.4, 0.3), target → albedo = target/gain, 1 초과면 clipped True)
  - `test_hsv_to_linear_red` (h 0, s 255, v 255 → (1, 0, 0))
  - `test_load_target_imanlab_only` (임시 csv: imanlab 2행, luke 1행)
  - `test_fit_mixture_recovers_fraction` (특징 = 숙도의 선형 함수, 목표 = 착색 30 % 혼합 → 찾은 turning_fraction 0.3 ± 0.1)
- [ ] 실패를 확인한다. 구현한다. 통과를 확인한다. `python3 -m pytest tests/test_calib_math.py -q` (numpy 만 씀, 시스템 python).

### Task 4: 고설 베드 렌더 (Isaac) + 색 측정 (ml .venv)

**Files:** Create `color_calib/render_berry_colors.py`, `color_calib/run_render.sh`, `color_calib/measure_colors.py`. Test `tests/test_measure_colors.py`.

**Interfaces:**
- `render_berry_colors.py --berries DIR --out DIR [--rounds 3] [--lights 1.0 0.6 1.4] [--limit N] [--rt-subframes 16]`
  - 월드는 `world/1m_test_v2_zones.usda` 다. 로봇·차량·그래프를 끄고, 운용 시점은 `sim_adapt.greenhouse_views.build_views()` 를 쓴다.
  - 라운드 r 마다 v2 딸기 prim(`…/Variant/…/Berry`)을 끄고, 형제 `Berry_r{r}` 를 같은 로컬 변환으로 만든다. 참조는 후보 `(i + r·step) mod K` 이고, 이전 라운드 prim 은 지운다.
  - 라벨은 `add_labels(prim, ["cand_{k:03d}"], instance_name="class")` 로 붙인다.
  - 시작 전 렌더 3회. 이미지 `images/<stem>.png`, 박스 `boxes/<stem>.json` ([cand, x1, y1, x2, y2, occlusion])
  - `meta.json`: 후보 목록(file, ripeness, ripe), 각 후보 텍스처의 중앙 albedo linear (텍스처 png 중앙값)
- `measure_colors.py --render DIR --out CSV` (ml .venv): 가림 ≤ 0.3, 변 ≥ 8 px 인 박스마다 `stats.color_feats` 와 가운데 50 % 의 중앙 linear RGB 를 잰다.
  - `measurements.csv` 열: cand, ripeness, ripe, red, hue_signed, sat, val, lin_r, lin_g, lin_b, light, stem
  - 측정 0개인 후보는 경고로 출력한다.
- 순수 함수 `box_rows(boxes, W, H, max_occ, min_px) -> list` 와 `center_linear_median(img_bgr, xyxy) -> (3,)` 는 테스트로 확인한다.

- [ ] 테스트를 쓴다. `test_box_rows_filters` (가림 0.5 제외, 6 px 제외), `test_center_linear_median_uniform` (단색 sRGB 128 → linear ≈ 0.2158).
- [ ] 실패를 확인한다. 구현한다. 통과를 확인한다.
- [ ] 점검 (Claude, 짧게):
  1. 기존 딸기 2개로 후보 폴더를 만든다 (`make_berries.py --ripeness-list 0.4 0.95 --tex-size 256 --out <scratch>/cand`).
  2. `run_render.sh --berries <scratch>/cand --out <scratch>/render --limit 6 --rounds 1` → `logs/berry_color_render_check.log` 를 남긴다.
  3. 시점당 후보 박스가 10개 이상이고, 오류(Traceback)가 없어야 한다.
  4. measure 가 두 후보 모두 측정한다. 숙도 0.95 의 붉은 비율이 숙도 0.4 보다 크다.

### Task 5: 보정 스크립트

**Files:** Create `color_calib/fit_palette.py`, `color_calib/fit_ripeness.py`. Test는 Task 3 함수로 이미 다룬다. 여기서는 CLI 점검만 한다.

**Interfaces:**
- `fit_palette.py --measurements CSV --meta render/meta.json --target target.json --base palette.json(없으면 기본) --out palette.json`
  - 숙도 ≥ 0.97 후보는 deep_red 이득을 구하는 데 쓰고, 목표는 imanlab ripe 의 (hue, sat, val) 중앙값이다.
  - 숙도가 [0.30, 0.45] 인 후보(바탕 = white)는 white 이득을 구하는 데 쓰고, 목표는 imanlab unripe_pale 중앙값이다.
  - light_red 는 deep_red 와 같은 비율로 옮긴다. green·overripe 는 그대로 둔다. 씨 색은 바탕 이득만큼 같이 옮긴다.
  - 이득은 조명 1.0 측정만으로 구한다. 잘린(clipped) 색은 경고로 출력한다.
  - `palette.json` 에 근거(이득, 목표, 측정 수)를 같이 적는다.
- `fit_ripeness.py --measurements CSV --target target.json --out ripeness.json`
  - 격자: ripe 하한 {0.88, 0.9, 0.92, 0.95} × 상한 {0.98, 1.0}; pale {[0.30, 0.40], [0.35, 0.45], [0.38, 0.45]}; turning {[0.45, 0.70], [0.50, 0.85], [0.55, 0.89]}; turning_fraction {0.2, 0.25, 0.3, 0.35, 0.4}
  - 특징: red, hue_signed, sat, val. W/IQR 표를 출력하고 json 에 함께 적는다.
- [ ] Task 4 점검 결과로 두 CLI 를 실행한다. json 이 만들어지고 값이 [0, 1] 안이어야 한다 (후보 2개라 의미 없는 값이어도 된다).

### Task 6: 결과 보고 + 시트

**Files:** Create `color_calib/report.py`. Test `tests/test_report.py`.

**Interfaces:**
- `report.py --measurements CSV --target target.json --out DIR`
  - `report.md`: 클래스(ripe, unripe) × 특징별 실사·렌더 중앙값, W/IQR, 판단(< 0.25 가깝다). unripe 의 착색 비율(붉은 비율 > 0.5)이 실사 30 % 와 비교해 얼마인지도 적는다.
  - `spread_render_<class>.jpg`: 렌더 딸기 crop 을 붉은 비율 순으로 고르게 60칸 나열한다 (class_check 시트와 같은 모양, 실사 시트와 나란히 볼 수 있게).
  - 순수 함수 `table_rows(meas, target) -> list[dict]` 는 테스트로 확인한다.
- [ ] 테스트를 쓴다. `test_table_rows_flags_far` (렌더 hue 를 크게 옮긴 가짜 측정 → 판단 "다르다"). 실패를 확인한다. 구현한다. 통과를 확인한다. 점검 측정으로 실행해 본다.

### Task 7: 실행 안내 (README) — 사용자가 돌릴 순서

**Files:** Modify `strawberry_asset/README.md` (새 절 "색 보정 (imanlab 기준)"). Create `color_calib/README.md`.

순서 (모두 사용자 실행, 각 로그는 `logs/berry_color_*.log`):
1. `python3 color_calib/target_stats.py` → `~/strawberry_ml/metrics/berry_color/target.json`
2. 1차 후보 (현재 팔레트) — 숙도 0.0~1.0, 0.05 간격 21개 × seed 2 = 42개, 텍스처 512.
   `make_berries.py --ripeness-list … --out ~/strawberry_ml/berry_color/cand1`
3. 렌더 → 측정 → `fit_palette.py` → `palette.json`
4. 2차 후보 (새 팔레트) — 숙도 0.25~1.0, 0.025 간격으로 렌더 → 측정 → `fit_ripeness.py` → `ripeness.json`
5. 최종: `make_berries.py --palette … --ripeness … --count 60 --ripe-fraction 0.74 --out ~/strawberry_ml/berry_color/final` → 렌더 → 측정 → `report.py`
6. 보고서를 Claude 에게 보여 주고 함께 판단한다 → Task 8.

- [ ] README 를 쓰고, 명령 경로가 실제 파일과 맞는지 `ls` 로 확인한다. 전체 테스트를 돌린다 (`python3 -m pytest tests -q`, ml .venv 의 measure 테스트).

### Task 8: 교체와 의존물 (최종 딸기가 승인된 뒤)

**Files:** 이동 `world/strawberries` → `world/strawberries_v1/`. 복사 `…/berry_color/final` → `world/strawberries/`. 생성물 `world/variants/v1`, `v2`, `world/box`.

- [ ] 이동 전에 대상 목록을 확인하고 사용자에게 보인다 (`ls world/strawberries`, `world/strawberries_v1` 이 아직 없는지).
- [ ] 이동하고 복사한다. `berries.json` 의 필드가 기존과 같은지 확인한다 (name, file, seed, ripe, ripeness, shape_class, length, mean_radius, max_radius, n_achenes).
- [ ] 사용자가 변형과 상자를 다시 만든다.
  - `place_berries.py` (v1)
  - `place_berries.py --style v2`
  - `make_box.py`
  - 기존 `variants.json` 의 counts 와 seed 를 그대로 쓴다.
- [ ] 깨진 참조 검사: `world/variants/*/*.usd`, `world/box/*.usd`, `world/1m_test_v2_zones.usda` 의 `GetExternalReferences` 가 모두 존재해야 한다 (pxr 스크립트, 결과 0개).
  `./isaac_py.sh tests/check_variants.py /tmp/chk_var ~/Desktop/cobot3/world/variants/v2` 통과.
- [ ] `berries.json` 을 읽는 코드의 테스트를 돌린다: domain_gap `test_sim_capture_math.py`, harvest_eval 테스트, sim_adapt 테스트.
  `munhyok/harvest_test/run_harvest_unit_test.py` 는 읽기만 하고, 고칠 것이 있으면 사용자에게 보고한다.
- [ ] 운용 시험셋 다시 찍기 명령을 사용자에게 안내한다 (`sim_adapt/run_capture.sh`, `run_generate.sh --mode test`).
