# 실측 분포 기반 딸기 + 시뮬·실사 겸용 모델 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** imanlab 실측 분포(모양 PCA 3개 + 실측 크기 + 위치별 색)로 딸기를 새로 만들고, 렌더로 검증해 운용 월드에 넣은 뒤 sim_adapt 2단계(겸용 모델 선택)까지 진행한다.

**Architecture:** `~/strawberry_ml/berry_real/` 이 실측 분포를 뽑아 `real_dist.json` 과 근거 보고서를 만든다. cobot3 `strawberry_asset` 이 그 파일을 읽어 딸기를 만든다(`--real-dist`).
렌더 측정은 기존 `color_calib` 고리를 확장해 인스턴스 분할을 같이 저장하고, `berry_real` 이 렌더 모양·색을 실측과 검정한다. 승인 뒤 교체하고 sim_adapt 2단계를 기존 코드로 진행한다.

**Tech Stack:** numpy, scipy 1.11(시스템 python3) / 1.18(ml .venv), OpenCV(.venv), Isaac Sim 5.1 Replicator, pxr.

**Spec:** `docs/superpowers/specs/2026-12-14-real-dist-berry-design.md`

## Global Constraints

- 목표 분포는 imanlab 만. 원본: `~/strawberry_ml/raw/imanlab/repo/annotations/dyson_annotations/*/*/*_keypoint.json` (윤곽·키포인트), `~/strawberry_ml/raw/imanlab/strawberry_dataset2022/*/*/*_label.npy` (실측). 이미지는 basename 으로 `strawberry_dataset2022/*/*/<name>_rgb.png` 와 1:1 대응 (1588/1588 확인).
- category_id 0 = ripe, 1 = unripe (`data/convert.py` 176행). 키포인트 순서: 따는 점, 꼭지, 끝점, 왼 어깨, 오른 어깨.
- 누설 방지(제 판단): 분포는 **s2 train 에 속한 이미지만** 쓴다 (`~/strawberry_ml/datasets/splits.csv` + `datasets/src/imanlab/meta.csv` 의 orig 경로로 대응). 실측 크기(label.npy)도 같은 규칙.
- 실사 픽셀은 에셋에 들어가지 않는다 (통계만).
- 모양 = 꼭지→끝 축 30곳(t = 0.03…0.97 등간격)의 평균 반폭/길이 → 클래스별 PCA 3개. 크기 = 실측 (d1, d2, d3) 묶음 재표집. 모양·크기 독립.
- 판정: 연속값 W/IQR < 0.25 (KS·AD 는 참고), 범주 카이제곱, 묶음 에너지 거리 순열 검정.
- 같은 seed → 같은 결과. 모든 상수는 보고서 어느 표에서 왔는지 적는다.
- 기존 동작 유지: `--real-dist` 를 안 주면 make_berries 결과는 지금과 같다.
- 긴 실행은 사용자가 한다 (분포 본실행 포함, 로그 `~/Desktop/cobot3/logs/`). Claude 는 단위 테스트와 짧은 점검만.
- 커밋·푸시하지 않는다 (각 Task 의 커밋 단계 없음).
- 테스트 실행: `~/strawberry_ml` 은 `python tests/test_x.py` (pytest 없이 `_helpers.run_all`), cobot3 `strawberry_asset` 은 `python3 -m pytest tests -q`.

## Review Focus

1. 꼭지·끝점 키포인트가 윤곽 밖이거나 축이 거꾸로(끝점이 꼭지보다 위) → 폭 변화가 0/NaN 이 되지 않고 제외 사유 `axis` 로 기록 (Task 1 테스트).
2. 축 위 높이에서 윤곽과 교점이 홀수·0개(오목 윤곽, 잘린 윤곽) → 그 높이 폭 0 이 아니라 가장 바깥 교점 사용, 교점 없으면 그 열매 제외 (Task 1 테스트).
3. PC 점수 + 흔들림으로 되돌린 폭 변화가 음수/0 → 다시 뽑고, 100번 실패하면 흔들림 없이 원래 점수 (Task 6 테스트).
4. 렌더에서 딸기가 화면 가장자리에 잘림(분할 마스크가 이미지 경계에 닿음) → 모양 측정에서 제외, 색은 유지 (Task 8 테스트).
5. `berries.json` 새 필드 추가 후 기존 소비 코드(domain_gap, harvest_eval, sim_adapt, 팀원 harvest_test)가 깨지지 않음 → 기존 필드 이름·형식 그대로 (Task 6, Task 12).

---

## 파트 ① 실측 분포 (`~/strawberry_ml/berry_real/`)

### Task 1: 윤곽 읽기·정리·폭 변화

**Files:** Create `~/strawberry_ml/berry_real/__init__.py`, `berry_real/outline.py`. Test `~/strawberry_ml/tests/test_berry_real_outline.py`. Modify `tests/_helpers.py` (sys.path 에 `ROOT / "berry_real"` 추가).

**Interfaces — Produces:**
- `T_GRID: np.ndarray` = `np.linspace(0.03, 0.97, 30)`
- `@dataclass Berry: key: str (이미지 basename), idx: int, cls: str ("ripe"|"unripe"), poly: np.ndarray (N,2) px, kps: np.ndarray (5,3)`
- `load_berries(ann_root: Path, allowed: set[str] | None) -> list[Berry]` — allowed = 쓸 이미지 basename (None 이면 전부)
- `train_basenames(splits_csv: Path, meta_csv: Path) -> set[str]`
- `reject_reason(b: Berry, min_len_px=30, min_solidity=0.93) -> str | None` — `"kp"`(꼭지·끝점·어깨 중 보임 2 아님), `"axis"`(끝점이 꼭지보다 이미지 위, 즉 tip_y < calyx_y), `"small"`, `"solid"`, `"cross"`(어느 높이에서 교점 없음)
- `width_profile(poly, calyx, tip, t=T_GRID) -> np.ndarray` (len(t),) = (왼쪽 최대 + 오른쪽 최대 반폭)/2/축길이. 높이마다 축 기준 가장 바깥 교점 사용.
- `pixel_length(b) -> float` (꼭지–끝점 px)

- [ ] 테스트를 쓴다:
  - `test_width_profile_ellipse` — 축 길이 100, 반폭 30 인 타원 다각형(꼭지 (0,0), 끝점 (0,100)) → t=0.5 에서 0.30 ± 0.01, t=0.03·0.97 에서 0.3·sqrt(1-0.94²) ± 0.02
  - `test_width_profile_rotated` — 같은 타원을 37° 돌려도 결과 같음 (±0.01)
  - `test_concave_uses_outermost` — 한쪽에 오목 홈 있는 다각형 → 홈 높이에서도 바깥 교점 폭
  - `test_reject_reasons` — 꼭지 보임 1 → "kp", tip_y < calyx_y → "axis", 축 20 px → "small", 볼록도 0.8 → "solid", 정상 → None
  - `test_load_berries_filters_allowed` — tmp 에 json 2개(이미지 a, b), allowed={"a"} → a 의 열매만, cls 매핑 0→ripe 1→unripe
- [ ] 실패 확인: `cd ~/strawberry_ml && python3 tests/test_berry_real_outline.py` → FAIL (모듈 없음)
- [ ] 구현한다 (numpy, scipy.spatial.ConvexHull).
- [ ] 통과 확인: 같은 명령 → 모두 PASS

### Task 2: 모양 PCA · 실측 크기 · unripe 크기 비

**Files:** Create `berry_real/shape_size.py`. Test `tests/test_berry_real_shape_size.py`.

**Interfaces:**
- Consumes: Task 1 `Berry`, `width_profile`, `pixel_length`
- Produces:
  - `fit_pca(P: np.ndarray (N,30), k=3) -> dict(mean (30,), components (k,30), explained (k,), scores (N,k))` — SVD, components 부호는 첫 성분 합이 양수가 되게 고정 (재현성)
  - `reconstruct(pca: dict, scores: np.ndarray (M,k)) -> np.ndarray (M,30)`
  - `load_sizes(label_root: Path, allowed: set[str] | None) -> np.ndarray (N,4)` [무게 g, d1, d2, d3 mm] — 7열 행만, (폴더 경로, id) 로 중복 제거
  - `iqr_keep(X: np.ndarray, k=3.0) -> np.ndarray[bool]` — 각 열이 [Q1 − k·IQR, Q3 + k·IQR] 안
  - `unripe_length_ratio(berries: list[Berry]) -> np.ndarray` — ripe·unripe 가 함께 있는 이미지마다 unripe 픽셀 길이 / 그 이미지 ripe 픽셀 길이 중앙값
  - `spearman_table(scores, lengths) -> dict` (PC 별 ρ, p)

- [ ] 테스트를 쓴다:
  - `test_pca_recovers_rank2` — 2개 기저의 무작위 조합 + 작은 잡음 200개 → explained[:2] 합 > 0.98, reconstruct 오차 < 1e-2
  - `test_pca_sign_fixed` — 입력 순서를 섞어도 components 같음
  - `test_load_sizes_dedup` — tmp 에 같은 폴더 _1, _2 label.npy (같은 id) → 1행; 3열 label 은 무시
  - `test_iqr_keep` — 정상 100개 + 이상치 1개(d1=332) → 이상치만 False
  - `test_unripe_ratio` — 이미지 1장: ripe 길이 100, 120, unripe 55 → [0.5]; ripe 만 있는 이미지는 무시
- [ ] 실패 확인 → 구현 → 통과 확인 (`python3 tests/test_berry_real_shape_size.py`)

### Task 3: 위치별 색 (ml .venv)

**Files:** Create `berry_real/color_profile.py`. Test `tests/test_berry_real_color.py`.

**Interfaces:**
- Consumes: Task 1 `Berry`
- Produces:
  - `pixel_color_feats(hsv: np.ndarray (N,3) uint8) -> tuple[float,float,float,float] | None` — `data/stats.color_feats` 와 같은 정의(붉은 = (H<20 or >340) & S>80 & V>50, 원형 평균 색상, 채도·명도 중앙값). 색상은 `(−180,180]` 로 돌려준다. 빈 배열 → None
  - `position_color_feats(img_bgr, poly, calyx, tip, n_bins=10, min_px=20) -> np.ndarray (n_bins,4)` — 윤곽 마스크 픽셀을 축 위치 t∈[0,1] 로 나눠 구간별 특징, 픽셀 < min_px 인 구간은 NaN
  - `whole_color_feats(img_bgr, poly) -> tuple | None` — 윤곽 전체

- [ ] 테스트를 쓴다:
  - `test_matches_stats_color_feats` — 무작위 HSV 박스에서 `stats.color_feats` 결과(색상은 signed 로 바꿔)와 같음
  - `test_position_bins_gradient` — 위쪽 절반 노랑, 아래 절반 빨강인 합성 딸기 → 앞 구간 red≈0, 뒤 구간 red≈1
  - `test_rotated_axis` — 같은 그림을 90° 돌리고 꼭지·끝점도 돌리면 결과 같음
  - `test_small_bin_nan`
- [ ] 실패 확인 → 구현 → 통과 확인 (`source ../Desktop/cobot3/ros_ws/src/Hoteasik/ml/env.sh` 없이 `~/strawberry_ml/.venv/bin/python tests/test_berry_real_color.py`)

### Task 4: 분포 파일 + 근거 보고서

**Files:** Create `berry_real/build_dist.py`, `berry_real/README.md`. Test `tests/test_berry_real_build.py`.

**Interfaces:**
- Consumes: Task 1–3
- Produces `~/strawberry_ml/metrics/berry_real/real_dist.json`:
  ```
  {schema_version: 1, source: {...경로, 개수, 제외 사유별 개수, split: "s2 train"}, seed,
   t_grid: [30], class_counts: {ripe, unripe},
   shape: {ripe|unripe: {mean, components, explained, scores, score_std}},
   size_mm: [[d1,d2,d3], ...]   # ripe 실측, iqr_keep 통과
   unripe_length_ratio: [...],
   color_position: {ripe|unripe: {median: [10][4], q1, q3}},
   color_whole: {ripe|unripe: {red:[], hue:[], sat:[], val:[]}}}
  ```
  CLI: `.venv/bin/python berry_real/build_dist.py --out metrics/berry_real [--seed 0]`
- 보고서 `metrics/berry_real/report.md` + 그림: 제외 표, PCA 설명 비율·PC 별 평균 ±2σ 윤곽(`pc_modes.png`), 클래스별 점수 히스토그램, 크기 히스토그램·상관, unripe 비 분포, 위치별 색 곡선, **흔들림 민감도**(PC 표준편차의 5/10/20 % 로 1000개 재표집했을 때 실측 대비 PC 별 W/IQR — 0.25 미만 중 가장 큰 값을 `jitter` 로 json 에 기록), 모양–크기 Spearman (|ρ| ≥ 0.3 이면 보고서에 "결합 표집 필요" 경고).
  **개수 검정력 표**: N ∈ {60, 100, 150, 200} 마다 실측 크기·PC 점수에서 N 개를 1000번 재표집해 W/IQR < 0.25 인 비율(특징별 최솟값) → 95 % 이상인 가장 작은 N(최소 100)을 `recommended_count` 로 json 에 기록.
- 순수 함수 `jitter_sensitivity(scores, fractions, rng) -> dict[frac, list[W/IQR]]` 와 `choose_jitter(sens, limit=0.25) -> float` 를 테스트한다.

- [ ] 테스트를 쓴다: `test_choose_jitter` (5 %: 0.05, 10 %: 0.12, 20 %: 0.3 → 0.10), `test_build_small` (Task 1·2 테스트용 tmp 데이터로 json 생성, 필수 키 존재, 같은 seed 두 번 → 같은 json)
- [ ] 실패 확인 → 구현 → 통과 확인
- [ ] README 에 실행 명령(로그 `~/Desktop/cobot3/logs/berry_real_build.log`)을 적고, 사용자에게 본실행을 요청한다. 보고서를 함께 읽고 **승인 지점 ①** (사용자 확인) 을 받는다.

## 파트 ② 생성기 확장 (cobot3 `ros_ws/src/Hoteasik/isaac/strawberry_asset/`)

### Task 5: 개체 폭 변화와 타원 단면

**Files:** Modify `berry_shape.py`. Test `tests/test_berry_shape.py`.

**Interfaces — Produces:**
- `BerryShape` 에 필드 `profile_t: tuple = ()`, `profile_r: tuple = ()` 추가 (비어 있으면 지금 동작).
- `profile_radius(shape, t)`: profile 이 있으면 `shape.radius * np.interp(t, profile_t, profile_r)` (profile_r 최댓값 1, warp 무시).
- `real_profile_table(half_w_over_len: np.ndarray (30,), t_grid: np.ndarray (30,)) -> tuple[np.ndarray, np.ndarray]` — 101점 t, 최대 1 로 정규화한 r. t < t_grid[0] 은 1/4 타원 `r0·sqrt(1−((t0−t)/t0)²)` (fit_shape_classes 와 같은 가정), t > t_grid[-1] 은 r(1)=0 까지 직선.
- `ellipse_xs(d2: float, d3: float) -> tuple[tuple, tuple]` — xs_a = (e,), xs_b = (0.0,), e = (d2−d3)/(d2+d3) (k=2 성분).
- 반경: `radius = (d2 + d3) / 4` (평균 반경, 단면 배율이 폭·두께로 나눔). 길이 = d1.

- [ ] 테스트를 쓴다:
  - `test_default_unchanged` — profile 없는 기존 shape 의 profile_radius 결과가 변경 전과 같음 (현재 값 고정)
  - `test_real_profile_table_ends` — r(0)=0, r(1)=0, max=1, 단조 구간 없이 NaN 없음
  - `test_ellipse_xs_widths` — d2=33, d3=30 → cross_section 최대·최소 비 33/30 ± 1 %
  - `test_mesh_dims` — d1=42, d2=32.5, d3=30.5 mm 로 만든 mesh 의 z 길이 42 ± 0.5 mm, x 폭 32.5 ± 0.7, y 폭 30.5 ± 0.7
- [ ] 실패 확인 (`python3 -m pytest tests/test_berry_shape.py -q`) → 구현 → 통과 확인 (전체 `tests` 도 통과)

### Task 6: 실측 분포 표집 + `make_berries --real-dist`

**Files:** Create `real_dist.py`. Modify `make_berries.py`. Test `tests/test_real_dist.py`.

**Interfaces:**
- Consumes: Task 4 `real_dist.json` 형식, Task 5 함수
- Produces:
  - `load_real_dist(path: Path) -> dict` (schema_version 1 아니면 ValueError)
  - `sample_real_shape(rng, dist: dict, ripe: bool, jitter: float | None = None) -> tuple[BerryShape, dict]` — 점수 한 줄 + N(0, jitter·score_std) (jitter 기본 = dist["jitter"]), 되돌린 폭 변화 min ≤ 0 이면 다시(최대 100번, 넘으면 흔들림 0). 크기 한 줄 (unripe 는 unripe_length_ratio 한 값을 d1·d2·d3 에 곱함). sun_dir uniform. 두 번째 값 = 기록용 {pc_scores, d_mm, size_row, score_row}.
  - `make_berries.py --real-dist PATH`: ripe 비율 기본 = class_counts 비 (`--ripe-fraction` 주면 그것), 모양은 `sample_real_shape`. `shape_class = "real"`. berries.json 각 딸기에 `pc_scores`, `d_mm` 추가, 메타에 `real_dist` 경로·jitter.
- 숙도·색은 기존 `--palette`, `--ripeness` 그대로.

- [ ] 테스트를 쓴다:
  - `test_sample_deterministic` — 같은 seed → 같은 shape
  - `test_sizes_from_rows` — jitter 0, 크기 표가 1행 [40,30,28] → length 0.040, radius (30+28)/4/1000
  - `test_unripe_scaled` — unripe_length_ratio [0.5] → 길이 0.020
  - `test_negative_profile_retries` — 흔들림이 크면 음수 → 결과 프로파일 min > 0
  - `test_berries_json_fields` — make_berries 의 딸기 한 줄 기록을 순수 함수 `berry_record(name: str, seed: list, ripe: bool, ripeness: float, shape: BerryShape, mesh, extra: dict | None) -> dict` 로 빼고, extra 있으면 기존 필드 10개 + `pc_scores`·`d_mm`, 없으면 기존 10개만
- [ ] 실패 확인 → 구현 → 통과 확인 (`python3 -m pytest tests -q`)
- [ ] 점검: `./isaac_py.sh make_berries.py --real-dist ~/strawberry_ml/metrics/berry_real/real_dist.json --count 6 --tex-size 256 --out <scratch>/real6` (사용자 본실행 뒤) 와 `./isaac_py.sh tests/check_make_berries.py <scratch>` (기존 동작) 통과.

## 파트 ③ 렌더 보정·검증

### Task 7: 렌더에 인스턴스 분할·축 키포인트 저장 + 반사 옵션

**Files:** Modify `color_calib/render_berry_colors.py`, `make_berries.py`, `usd_berry.py`(재질 키 `specular_level` 허용), `color_calib/README.md`.

**Interfaces:**
- `render_berry_colors.py --save-seg`: 시점마다 `seg/<stem>.png` (uint16 인스턴스 id, Replicator `instance_id_segmentation`) 과 `seg/<stem>.json` = `{inst_id: {cand, calyx_uv, tip_uv, occlusion, touches_border}}`. calyx·tip 은 딸기 로컬 (0,0,0)·(0,0,−length) (berries.json length) 를 `sim_adapt/synth_math.project` 로 투영.
- `make_berries.py --specular X` → 재질 `specular_level` (OmniPBR 입력 이름은 `~/isaacsim/kit/mdl/core/Base/OmniPBR_ClearCoat.mdl` 에서 확인해 적는다). 기본 없음 = 지금 동작.
- [ ] `tests/test_berry_shape.py` 또는 새 테스트로 `material_overrides(base, clearcoat, roughness, specular)` 확인 (None 이면 키 없음).
- [ ] 점검(Claude, 짧게): Task 6 의 6개로 `color_calib/run_render.sh --berries <scratch>/real6 --out <scratch>/r6 --rounds 1 --limit 6 --save-seg 2>&1 | tee ~/Desktop/cobot3/logs/berry_real_render_check.log` → Traceback 없음, seg 와 json 생성, 투영 꼭지·끝점이 해당 인스턴스 마스크 박스 안(±4 px) 비율 ≥ 90 %.

### Task 8: 렌더 모양·색 측정 (`berry_real`)

**Files:** Create `~/strawberry_ml/berry_real/render_measure.py`. Test `tests/test_berry_real_render.py`.

**Interfaces:**
- Consumes: Task 1 `width_profile`, Task 3 `position_color_feats`·`whole_color_feats`, Task 7 seg 형식
- Produces `render_measure.py --render DIR` → `DIR/render_measurements.csv` 열: stem, light, cand, ripe, occlusion, shape_ok, w_00…w_29, red, hue, sat, val, pos_{0..9}_{red,hue,sat,val}
  - 마스크 → 가장 큰 외곽선 다각형(cv2.findContours) → 실측과 같은 `reject_reason` 규칙(키포인트 대신 투영점) 적용.
  - `touches_border` 또는 occlusion > 0.3 → shape_ok False (색 열은 occlusion ≤ 0.3 이면 채움).
- [ ] 테스트를 쓴다: `test_mask_to_profile_ellipse` (타원 마스크 → Task 1 결과와 ±0.02), `test_border_excluded`, `test_occluded_color_only`.
- [ ] 실패 확인 → 구현 → 통과 확인 (.venv python).

### Task 9: 검정과 검증 보고서

**Files:** Create `berry_real/validate.py`. Test `tests/test_berry_real_validate.py`.

**Interfaces:**
- Produces:
  - `w_over_iqr(real, synth) -> float` (IQR 0 이면 표준편차, 그것도 0 이면 1 로 나눔 — `color_calib/calib_math.w_over_iqr` 와 같은 정의)
  - `ks_ad(real, synth) -> dict(ks_p, ad_p)` (`scipy.stats.ks_2samp`, `anderson_ksamp`)
  - `chi2_counts(real_counts: dict, synth_counts: dict) -> dict(chi2, p)` (`scipy.stats.chi2_contingency`)
  - `energy_test(X, Y, n_perm=1000, seed=0) -> dict(stat, p)` (표준화 후 에너지 거리, 순열)
  - CLI `validate.py --dist real_dist.json --berries <berries.json> --render <DIR> --out <DIR>` → `report.md`: 설계 5.4 표 그대로 (범주: ripe:unripe, unripe 착색 비율 / 연속: d1·d2·d3·PC1~3(생성 파라미터와 렌더 윤곽 둘 다)·색 4특징·위치별 색 / 묶음: (d1,d2,d3), (PC1,PC2,PC3)). 렌더 PC 는 렌더 폭 변화를 실측 PCA 에 사영. 각 행에 판정(< 0.25 가깝다).
- [ ] 테스트를 쓴다: `test_w_over_iqr_same_zero`, `test_energy_same_vs_shift` (같은 분포 p > 0.05, 평균 1σ 이동 p < 0.01, seed 고정), `test_chi2_equal`, `test_report_rows_flag` (가짜 측정에서 PC1 을 2σ 옮기면 "다르다").
- [ ] 실패 확인 → 구현 → 통과 확인.

### Task 10: 렌더 보정 고리를 실측 목표로

**Files:** Modify `color_calib/target_stats.py` (`--real-dist` 로 `color_whole` 을 목표로 읽기, 기존 boxes.csv 경로 유지), `color_calib/report.py` (위치별 색 행 추가: render_measurements.csv 가 있으면), `color_calib/README.md`, `strawberry_asset/README.md`. Test `tests/test_report.py` 확장.

- 목표 출처를 바꾼 근거(박스 가운데 50 % → 윤곽 전체)를 README 에 적는다. fit_palette·fit_ripeness 의 입력 형식은 그대로.
- 반사 단계: `--specular` 0.5(기본 상당)/0.3/0.15/0 를 광택 단계처럼 렌더해 ripe 채도·명도가 가장 가까운 값을 고른다 (README 명령).
- [ ] 테스트: `test_target_from_real_dist` (tmp real_dist → load 결과 키·중앙값), `test_report_position_rows`.
- [ ] 실패 확인 → 구현 → 통과 확인.
- [ ] README 에 사용자 실행 순서를 적는다 (각 로그 `logs/berry_real_*.log`):
  1. 반사 단계 렌더 → 고르기
  2. 팔레트 반복 (기존 1단계, `--real-dist` 딸기로)
  3. 숙도 분포 (기존 2단계)
  4. 최종 `make_berries --real-dist … --palette … --ripeness … --specular … --count N` (N = real_dist.json 의 `recommended_count`) → 렌더 `--save-seg` → `render_measure.py` → `validate.py`
- [ ] 검증 보고서를 사용자와 읽고 **승인 지점 ③**.

## 파트 ④ 교체

### Task 11: 기존 딸기 이동·새 딸기·의존물

**Files:** 이동 `world/strawberries` → `world/strawberries_v1/`. 복사 최종 폴더 → `world/strawberries/`. 생성물 `world/variants/v1`, `v2`, `world/box`.

- [ ] **승인 지점 ④**: `ls world/strawberries`, `world/strawberries_v1` 이 없는지, 복사할 폴더 목록을 사용자에게 보이고 확인받는다.
- [ ] 이동·복사. berries.json 기존 10개 필드(name, file, seed, ripe, ripeness, shape_class, length, mean_radius, max_radius, n_achenes) 존재 확인.
- [ ] 사용자가 `place_berries.py`, `place_berries.py --style v2`, `make_box.py` 실행 (기존 `variants.json` counts·seed 그대로). 크기가 커졌으므로 make_box 출력의 상자 채움 결과를 보고서에 한 줄.
- [ ] 깨진 참조 0: `world/variants/*/*.usd`, `world/box/*.usd`, `world/1m_test_v2_zones.usda` 의 외부 참조 전부 존재 (pxr 스크립트). `./isaac_py.sh tests/check_variants.py <scratch> ~/Desktop/cobot3/world/variants/v2` 통과.
- [ ] 소비 코드 테스트: domain_gap `tests/test_sim_capture_math.py`, harvest_eval 테스트, sim_adapt `tests/test_*.py`. 팀원 `munhyok/harvest_test/run_harvest_unit_test.py`(berry_000.usd 직접 사용)는 읽기만 하고 영향(숙도·크기 변화)을 보고.

## 파트 ⑤ sim_adapt 2단계

### Task 12: 합성 틴트 재조정 + 실행 안내

**Files:** Modify `ros_ws/src/Hoteasik/sim_adapt/synth_math.py` (`berry_tint`), `sim_adapt/tests/` 해당 테스트, `sim_adapt/README.md`.

- 새 딸기는 이미 실측 색에 맞춰져 있으므로 틴트는 **1 을 중심으로 한 흔들림**으로 바꾼다: ripe·unripe 모두 채널별 uniform(1 − a, 1 + a), clearcoat uniform(0, c). a, c 는 최종 딸기 렌더 측정에서 클래스별 색 특징 IQR 이 실측 IQR 을 넘지 않는 가장 큰 값 (보고서에 근거). 초기값 a = 0.1, c = 0.3, `UNRIPE_TINTS` 제거.
- [ ] 테스트: `test_tint_centered` (10,000번 평균 1 ± 0.01, 범위 [1−a, 1+a]), 같은 seed 재현.
- [ ] 실패 확인 → 구현 → 통과 확인 (`for t in tests/test_*.py; do python $t; done`, ml .venv).
- [ ] README 단계 표에 "1.5 실측 분포 딸기로 교체" 행을 넣고, 실행 순서를 사용자 몫으로 적는다:
  1. `./run_capture.sh` (운용 288장 재촬영) → `../domain_gap/compare.py` (새 기준 누락률) — 로그 `sim_adapt_capture_v2.log`, `sim_adapt_compare_v2.log`
  2. `real_stats.py`, `privacy_check.py`
  3. `run_generate.sh` train 170×20 / val 20×20 / test
  4. `real_stats.py --data sim_synth` → `stats_compare.py` → `build_mix.py`
  5. B·C1·C2 학습 (README 기존 명령, 세 후보 같은 epoch)
  6. `select_model.py` A·B·C1·C2 → 고른 모델을 `detect_objects.py` `model_path` 로
- [ ] 각 단계 로그를 사용자가 알려 주면 Claude 가 읽고 해석한다 (계획 밖 수정이 필요하면 먼저 말한다).
