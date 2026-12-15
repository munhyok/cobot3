# 학습 v2: 착색 7단계 인식 모델

설계: `docs/superpowers/specs/2026-12-14-ripeness-stage-v2-design.md`
계획: `docs/superpowers/plans/2026-12-14-ripeness-stage-v2.md`

## 왜

딸기 수확 기준은 착색 % 다.

| 출하 | 착색 | 이유 |
|---|---|---|
| 내수 · 직거래 | 80~90 % | 꼭지 부근까지 붉어질 때. 맛과 유통 기한을 함께 확보 |
| 수출 · 장거리 | 70~80 % | 경도가 남아 있을 때. 수송 중 후숙 · 짓무름 방지 |

학습 v1 (`models/best.pt`, ripe/unripe) 은 imanlab 기준 "거의 다 빨개야 ripe" 다. 그래서 70~90 % 딸기를 unripe 로 배워, 어느 기준으로도 고를 수 없다.
v1 은 그대로 두고 (데이터 `s2` · `sim_synth` · `sim_mix`, 평가 `domain_gap`, 운용 `scan_grasp`), v2 는 이 폴더와 `*_v2` 데이터로 따로 만든다.

## 클래스 · 수확 모드 (`stages.py`)

착색 % 는 **사진 기준**이다: 끝에서 꼭지 쪽으로 붉어진 길이 비율 (40 · 50 · … · 100 % 대표 딸기 그림). 구간은 아래로 (70 = 70~80 %).

| id | 이름 | 착색 |
|---|---|---|
| 0 | c90 | ≥ 90 % |
| 1 | c80 | 80~90 % |
| 2 | c70 | 70~80 % |
| 3 | c60 | 60~70 % |
| 4 | c50 | 50~60 % |
| 5 | c40 | 40~50 % |
| 6 | u40 | < 40 % (초록 · 흰 딸기) |

- 수확 모드 (기준 이상 전부): 내수 = 80 % 이상 {c90, c80}, 수출 = 70 % 이상 {c90, c80, c70}.
- **합성**: 생성기(`berry_shape.ripeness_colors`)는 숙도 0.45 → 0.90 에서 끝부터 꼭지까지 붉어진다. 착색 = (숙도 − 0.45) / 0.45.
  경계 숙도 r40 … r90 = 0.630 · 0.675 · 0.720 · 0.765 · 0.810 · 0.855 (`stages_v2.json`).
- **실사**: 윤곽 안 픽셀 중 흰색 · 복숭아빛 · 노랑 · 연두 · 초록만 "안 붉음", 어두운 빨강 · 주황빛 빨강 · 분홍은 "착색", 반사광 · 아주 어두운 픽셀은 뺀다.
  꼭지 · 끝 키포인트가 보이면 꼭지→끝 10칸 칸별 착색 비율의 평균, 아니면 윤곽 전체 비율 (약 절반).
- **실사는 80 % 와 90 % 를 못 가른다** (흐림 · 어둠 · 반사광으로 다 익은 딸기가 80 %대로 내려옴) → 실사 c80 은 c90 으로 합친다.
  80 · 90 구분은 합성으로만 배운다. 실사 c40 · c50 은 train 30개 미만이다.

> 2026-12-14 의 4단계 정의(붉은 픽셀 규칙: 색상 < 20° · 채도 > 80 · 명도 > 50, RED_FULL 정규화)는 실사 70 % 경계 사진이
> 거의 다 익은 딸기여서 버렸다 (2026-12-15).

## 실행 순서 (전부 직접 실행, 로그는 `~/Desktop/cobot3/logs/`)

```bash
H=~/Desktop/cobot3/ros_ws/src/Hoteasik; V=$H/ripeness_v2; PY=~/strawberry_ml/.venv/bin/python
B=~/strawberry_ml/berry_color; M=~/strawberry_ml/metrics/berry_real; T=~/strawberry_ml/metrics/train_v2; D=~/strawberry_ml/datasets
```

**0. 선행**: 색 보정 v2 가 끝나 있어야 한다 (`$B/v2_final`, `$M/palette.json`, `$M/ripeness.json`).

**1. 착색 경계** (초 단위)

```bash
$PY $V/stages.py --out $T/stages_v2.json 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_stages.log
```

확인: `r40 0.630 · r50 0.675 · r60 0.720 · r70 0.765 · r80 0.810 · r90 0.855`.

**2. 실사 라벨 v2** (10초)

```bash
$PY $V/relabel_real.py 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_relabel.log
```

**3. 사람 확인 (멈춤 지점)**
- `$D/s2_v2/check/class_<이름>.jpg` (클래스별 train 무작위 24개, 숫자 뒤 `a` = 면적 계산) 와 `report.md` 를 본다.
- 칸의 숫자(착색)와 딸기가 맞아 보이면 다음으로 간다. c80 은 실사에 0개다 (c90 으로 합침).
- `check/boundary_*.jpg` 는 4단계 정의 때 사진이라 보지 않는다.

**4. 학습용 딸기 105개** (7단계 × 15, world 에 새 폴더)

- 모양은 모두 ripe 주성분 3개 (실측 582개), 크기만 숙도로 줄인다 (`--size-curve`: 숙도 ≤ 0.45 ×0.70 → ≥ 0.90 ×1.0 선형).
  0.70 = 실사 u40 / 같은 사진 c90 길이 비 중앙값 (85개). 중간 단계는 실사 표본이 1~14개라 선형은 가정이다.
- 팔레트 `$T/palette_v2train.json` = `palette.json` 에서 white 만 실사 흰 부분 색으로 맞춤 (c40~c70 의 안 붉은 픽셀 sRGB (148, 131, 91)
  ÷ 렌더 이득 → linear (0.340, 0.238, 0.141)). 원래 white 는 imanlab unripe 전체 중앙값이라 올리브 · 갈색이었다.
- `--size-curve` 없이 만든 `strawberries_v2train` 은 숙도 < 0.9 를 unripe 주성분 · 길이 ×0.785 로 만들어 쓰지 않는다.

```bash
cd $H/isaac/strawberry_asset
./isaac_py.sh make_berries.py --real-dist $M/real_dist.json --clearcoat 0 --specular 0.15 --palette $T/palette_v2train.json \
  --ripeness-list $($PY $V/synth_set.py --stages $T/stages_v2.json) --size-curve 0.45 0.70 0.90 1.0 \
  --out ~/Desktop/cobot3/world/strawberries_v2train_c \
  2>&1 | tee ~/Desktop/cobot3/logs/train_v2_berries.log
# 시험용 (운용 분포): v2_final 100개의 숙도를 그대로 쓰고 같은 팔레트 · 모양 · 크기 규칙으로 다시 만든다
./isaac_py.sh make_berries.py --real-dist $M/real_dist.json --clearcoat 0 --specular 0.15 --palette $T/palette_v2train.json \
  --ripeness-list $($PY -c "import json; print(' '.join(str(b['ripeness']) for b in json.load(open('$B/v2_final/berries.json'))['berries']))") \
  --size-curve 0.45 0.70 0.90 1.0 --out ~/Desktop/cobot3/world/strawberries_realdist_c \
  2>&1 | tee ~/Desktop/cobot3/logs/train_v2_berries_realdist.log
```

**5. 모종 변형 사본 두 개** (원본 `variants/v2` 는 그대로)

```bash
./isaac_py.sh $V/retarget_variants.py --berries ~/Desktop/cobot3/world/strawberries_v2train_c \
  --out ~/Desktop/cobot3/world/variants/v2_ripe4_c --seed 0 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_variants_ripe4.log
./isaac_py.sh $V/retarget_variants.py --berries ~/Desktop/cobot3/world/strawberries_realdist_c \
  --out ~/Desktop/cobot3/world/variants/v2_realdist_c --seed 0 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_variants_realdist.log
```

학습 · 시험 딸기 모두 같은 생성 규칙 (팔레트 `palette_v2train.json`, ripe 주성분 모양, `--size-curve`). 숙도 분포만 다르다
(학습 = 7단계 × 15, 시험 = 색 보정 `v2_final` 의 실측 분포 100개).

**6. 합성 데이터 v2** (ROS 를 source 하지 않은 새 터미널. 약 0.3 초/장)

```bash
cd $H/sim_adapt
W=~/Desktop/cobot3/world
./run_generate.sh --mode train --scenes 170 --views 20 --label-mode v2 --view-mode aim --stages $T/stages_v2.json \
  --berries-json $W/strawberries_v2train_c/berries.json --variants-dir $W/variants/v2_ripe4_c 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_gen_train.log
./run_generate.sh --mode val --scenes 20 --views 20 --label-mode v2 --view-mode aim --stages $T/stages_v2.json \
  --berries-json $W/strawberries_v2train_c/berries.json --variants-dir $W/variants/v2_ripe4_c 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_gen_val.log
./run_generate.sh --mode test --label-mode v2 --stages $T/stages_v2.json \
  --berries-json $W/strawberries_realdist_c/berries.json --variants-dir $W/variants/v2_realdist_c 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_gen_test.log
```

- 출력은 `$D/sim_synth_v2/` 이다.
- train · val 은 `--view-mode aim`: 운용 위치에서 보이는 딸기 하나를 겨눠 확대 (딸기 축 70~180 px, 색 보정 렌더 `$B/v2_final_render` 와 같은 구도).
  test 는 운용 시점 그대로 (시점 옵션 없음).
- `vis/` 사진에서 박스 색을 확인한다: 빨강 c90 · 주황 c80 · 노랑 c70 · 분홍 c60 · 보라 c50 · 하늘 c40 · 초록 u40. 딸기 색이 그 단계와 맞아 보여야 한다.

**7. 분포 확인 + 후보 데이터**

```bash
$PY real_stats.py --data $D/s2_v2/s2_v2.yaml --split train --out $T/real_stats.json
$PY real_stats.py --data $D/sim_synth_v2/sim_synth.yaml --split train --out $T/synth_stats.json
$PY stats_compare.py --real $T/real_stats.json --synth $T/synth_stats.json
$PY $V/build_mix_v2.py 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_mix.log      # → $D/sim_mix_v2/{R,B,C1,C2}.yaml
```

`real_stats` 는 클래스 0 = c90, 나머지 = 안 익음 으로 센다 (v1 특징). 박스 크기 · 이미지당 개수 비교용이다.

**8. 학습** (후보마다 수 시간, `best.pt` 에서 시작. 7클래스 머리는 새로 초기화)

```bash
source $H/ml/env.sh   # cobot3 판 ml/strawberry_common 을 먼저 쓰게 (없으면 ~/strawberry_ml 판을 읽어 ImportError: WEIGHTS)
cd $H/ml
for c in R B C1 C2; do
  $PY train/train.py --exp E0 --stage S2 --weights ../models/best.pt --data $D/sim_mix_v2/$c.yaml \
    --name v2_${c}_seed0 --epochs 60 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_$c.log
done
```

네 후보는 같은 `--epochs` 로 학습한다.

**9. 고르기**

```bash
$PY $V/select_v2.py --runs 'v2_*_seed0' --v1 $H/models/best.pt 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_select.log
# 직접 고르기: --weights R=$R/v2_R_seed0/weights/best.pt A=$H/models/best.pt …  (v1 · v2 섞어도 됨)
```

- 후보는 코드에 적혀 있지 않다. `--runs '패턴'` 은 `~/strawberry_ml/runs/train/<패턴>/weights/best.pt` 를 모두 후보로 잡는다 (이름 = 폴더 이름).
  새 모델을 학습한 뒤 같은 명령을 다시 돌리면 함께 잰다.
- 모델 종류는 가중치의 클래스 이름으로 자동으로 가린다: 7단계면 순위표, ripe/unripe(v1)면 "참고" 행(ripe → 두 모드 대상, 순위 밖),
  그 밖은 건너뛰고 이유를 적는다.
- 결과: `~/strawberry_ml/metrics/train_v2/select_<시각>/select.md`, `select.json`.
- 고른 모델은 `~/strawberry_ml/models/v2/best.pt` 로 복사해 둔다 (`compare_v2.py` 기본 가중치):
  `mkdir -p ~/strawberry_ml/models/v2 && cp ~/strawberry_ml/runs/train/<1위 이름>/weights/best.pt ~/strawberry_ml/models/v2/best.pt`
- 순위는 (내수 · 수출) × (실사 · 시뮬) 4개 중 최악 누락률 → 최악 오절단률 → 포즈 mAP50.
- 보기: `strawberry_viewer` 의 **학습 v2** 탭 (순위표 · 단계 혼동 · 학습 곡선). 소스 실행은 `cd ~/strawberry_ml && /usr/bin/python3 evaluation/viewer.py`.
- 도메인 차이(시뮬 − 실사)는 `../sim_adapt/compare_v2.py` + `gap_viewer_v2.py` (sim_adapt README "학습 v2" 절).

## 1차 결과 (2026-12-15)

후보 4개, v1 `best.pt` 에서 파인튜닝 (`select_20261215_1326`, conf 0.5 · IoU 0.5)

| 순위 | 모델 | 내수 누락 실사 / 시뮬 | 수출 누락 실사 / 시뮬 | 내수 오절단 실사 / 시뮬 | 수출 오절단 실사 / 시뮬 |
|---|---|---|---|---|---|
| 1 | v2_B_seed0 | 0.050 / 0.479 | 0.047 / 0.437 | 0.000 / 0.302 | 0.000 / 0.180 |
| 2 | v2_C1_seed0 | 0.030 / 0.507 | 0.027 / 0.469 | 0.003 / 0.302 | 0.007 / 0.183 |
| 3 | v2_C2_seed0 | 0.027 / 0.523 | 0.020 / 0.482 | 0.000 / 0.314 | 0.003 / 0.188 |
| 4 | v2_R_seed0 | 0.030 / 0.810 | 0.023 / 0.780 | 0.003 / 0.314 | 0.010 / 0.132 |
| 참고 | v1 | 0.077 / 0.956 | 0.080 / 0.950 | 0.000 / 0.344 | 0.000 / 0.176 |

- 실사에서는 모든 후보가 목표(누락 ≤ 10 %, 오절단 ≤ 3 %) 안에 든다. 운용 시뮬에서는 모든 후보가 목표 밖이다.
- B 를 `~/strawberry_ml/models/v2/best.pt` 로 복사했다.
  - `compare_v2` 결과: 내수 · 수출 모두 "인식이 다르다". 내수 누락 Δ CI [0.373, 0.481].
- B 의 시뮬 단계 혼동에서 보이는 것
  - c90 3,603개 중 1,535개(43 %)를 놓친다.
  - u40 476개를 c90 으로 본다 (오절단의 주된 원인).
  - c70 381개 중 343개를 c90 으로 본다.

## 다음 학습 (할 일)

1. 학습 사진과 시험 사진의 딸기 크기 차이를 줄인다.
   - 학습은 aim 확대(축 70 ~ 180 px)로, 시험은 운용 넓은 화면으로 찍었다.
   - 학습 데이터에 approach(넓은) 화면을 섞거나 `--aim-px` 하한을 낮춘다. 바꾸기 전에 놓친 c90 의 박스 크기를 먼저 확인한다.
2. 운용 렌더의 u40 이 하얗게 보이는 이유를 확인한다 (시험 딸기 `strawberries_realdist_c` 의 팔레트 · 조명).
3. 시험셋에 c60 · c40 이 없다. 단계별 평가는 학습과 다른 딸기로 만든 합성 셋에서 따로 한다.
4. 새로 학습한 모델은 `--name v2_<무엇>_seed0` 으로 저장한다. 그러면 9단계 명령(`--runs 'v2_*'`)을 그대로 다시 돌려 함께 비교할 수 있다.

남은 일 (별도 계획): 운용 코드 `scan_grasp` 에 v2 모델과 수확 모드 인자 넣기, 월드 딸기 교체.

## 파일

| 파일 | 역할 |
|---|---|
| `stages.py` | 착색 정의 (실사 픽셀 규칙 · 합성 coverage) · 클래스 · 모드 · 숙도 경계 (numpy) |
| `relabel_real.py` | s2 imanlab → s2_v2 (윤곽 착색으로 클래스만 바꿈, c80 → c90), 클래스별 확인 사진 |
| `synth_set.py` | 학습용 딸기 숙도 105개 (7단계 × 15) |
| `retarget_variants.py` | 모종 변형 사본의 딸기 참조 바꾸기 (Isaac python, 원본 불변) |
| `build_mix_v2.py` | 후보 R · B · C1 · C2 yaml (sim_adapt/build_mix 재사용) |
| `select_v2.py` | 수확 모드별 누락률 · 오절단률, 단계 혼동 행렬, 순위 |
| `tests/` | `for t in tests/test_*.py; do $PY $t; done` |

`sim_adapt/generate_synth.py` 의 `--label-mode v2 --stages --berries-json --variants-dir` 도 v2 용이다 (옵션이 없으면 v1).
