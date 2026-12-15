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

```bash
cd $H/isaac/strawberry_asset
./isaac_py.sh make_berries.py --real-dist $M/real_dist.json --clearcoat 0 --specular 0.15 --palette $M/palette.json \
  --ripeness-list $($PY $V/synth_set.py --stages $T/stages_v2.json) --out ~/Desktop/cobot3/world/strawberries_v2train \
  2>&1 | tee ~/Desktop/cobot3/logs/train_v2_berries.log
```

**5. 모종 변형 사본 두 개** (원본 `variants/v2` 는 그대로)

```bash
./isaac_py.sh $V/retarget_variants.py --berries ~/Desktop/cobot3/world/strawberries_v2train \
  --out ~/Desktop/cobot3/world/variants/v2_ripe4 --seed 0 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_variants_ripe4.log
./isaac_py.sh $V/retarget_variants.py --berries $B/v2_final --name realdist \
  --out ~/Desktop/cobot3/world/variants/v2_realdist --seed 0 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_variants_realdist.log
```

두 번째는 `$B/v2_final` 을 `world/strawberries_realdist/` 로 복사한 뒤 참조한다.

**6. 합성 데이터 v2** (ROS 를 source 하지 않은 새 터미널. 약 0.3 초/장)

```bash
cd $H/sim_adapt
W=~/Desktop/cobot3/world
./run_generate.sh --mode train --scenes 170 --views 20 --label-mode v2 --stages $T/stages_v2.json \
  --berries-json $W/strawberries_v2train/berries.json --variants-dir $W/variants/v2_ripe4 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_gen_train.log
./run_generate.sh --mode val --scenes 20 --views 20 --label-mode v2 --stages $T/stages_v2.json \
  --berries-json $W/strawberries_v2train/berries.json --variants-dir $W/variants/v2_ripe4 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_gen_val.log
./run_generate.sh --mode test --label-mode v2 --stages $T/stages_v2.json \
  --berries-json $W/strawberries_realdist/berries.json --variants-dir $W/variants/v2_realdist 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_gen_test.log
```

- 출력은 `$D/sim_synth_v2/` 이다.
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
cd $H/ml
for c in R B C1 C2; do
  $PY train/train.py --exp E0 --stage S2 --weights ../models/best.pt --data $D/sim_mix_v2/$c.yaml \
    --name v2_${c}_seed0 --epochs 60 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_$c.log
done
```

네 후보는 같은 `--epochs` 로 학습한다.

**9. 고르기**

```bash
R=~/strawberry_ml/runs/train
$PY $V/select_v2.py --weights R=$R/v2_R_seed0/weights/best.pt B=$R/v2_B_seed0/weights/best.pt \
  C1=$R/v2_C1_seed0/weights/best.pt C2=$R/v2_C2_seed0/weights/best.pt --v1 $H/models/best.pt \
  2>&1 | tee ~/Desktop/cobot3/logs/train_v2_select.log
```

- 결과: `~/strawberry_ml/metrics/train_v2/select_<시각>/select.md`.
- 순위는 (내수 · 수출) × (실사 · 시뮬) 4개 중 최악 누락률로 매긴다.
- v1 은 참고 행이다 (ripe → 두 모드 대상).

남은 일 (별도 계획): 운용 코드 `scan_grasp` 에 v2 모델과 수확 모드 인자 넣기.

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
