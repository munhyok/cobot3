# 시뮬레이션 적응 (sim_adapt)

`domain_gap` 검증(검은 스튜디오 월드)에서 시뮬 누락률이 0.70으로 나왔다. 실제 수확은 온실 월드에서 하므로,
**운용 때 모델이 실제로 보는 화면**에서 다시 재서 "모델을 시뮬용으로 다시 만들어야 하는가"를 정한다.

| 단계 | 내용 | 상태 |
|---|---|---|
| 1 | 온실 운용 화면에서 도메인 차이 재측정 | 완료: 누락률 0.11 → 0.93, "인식이 다르다" |
| 1.5 | 딸기를 imanlab 실측 분포(모양 PCA·실측 크기·윤곽 색)로 다시 만들어 운용 월드에 교체 | `~/strawberry_ml/berry_real`, `isaac/strawberry_asset` (`--real-dist`) |
| 2 | 시뮬·실사 겸용 모델: 무작위화 합성 데이터 + 혼합 학습 (아래) | 이 폴더 |
| 3 (학습 v2) | 착색 4단계(ripe · c80 · c70 · unripe) 모델 — 내수 80~90 % · 수출 70~80 % 수확 기준 | `../ripeness_v2` (v1 은 그대로) |

설계: `docs/superpowers/specs/2026-12-14-greenhouse-gap-design.md` (1단계), `2026-12-14-sim-real-mixed-model-design.md` (2단계),
`2026-12-14-real-dist-berry-design.md` (1.5단계와 그 뒤 진행 순서)

> **1.5단계 뒤 진행 순서 (2026-12-14)** — 딸기를 교체한 뒤에는 아래를 이 순서로 다시 돌린다 (모두 사용자 실행).
> 1. 1단계 캡처·비교를 다시 (`sim_adapt_capture_v2.log`, `sim_adapt_compare_v2.log`) → 새 딸기만으로 운용 누락률이 얼마인지 기준을 잡는다.
> 2. 2단계 1~5 그대로 (실사 통계 → 합성 생성 → 분포 확인·후보 데이터 → B·C1·C2 학습 → A·B·C1·C2 고르기).
> 합성 딸기 틴트는 이제 1 을 중심으로 ±`TINT_SPREAD`(0.10) 만 흔든다 (`synth_math.py`). 새 딸기 색이 이미 실측에 맞춰져 있어서다.
> 2단계 3의 `stats_compare.py` 에서 합성 색 IQR 이 실측 IQR 보다 크면 `TINT_SPREAD` 를 줄인다 (근거를 로그에 남긴다).

## 1단계: 온실 운용 화면 캡처

- **월드**: `world/1m_test_v2_zones.usda` (= `1m_test_v2.usd` + 베드 +0.3 m + 그리퍼 교체, 실제 수확에 쓰는 것). 로봇·차량·ROS 그래프는 끄고 카메라만 둔다.
- **시점**: 운용 코드(`strawberry_zone_harvest_v2.zone_config`)로 `zones_v2.yaml`을 그대로 읽는다 — 정지 위치·방향 16개 × 관측 자세 6개 × 조명 3단계(×1.0 / 0.6 / 1.4) = **288장**.
  카메라 = m0609_base(정지 위치, 높이 0.5543 m, yaw) · FK(관측 자세) · 장착 변환(월드 USD). 해상도는 월드의 RGB 그래프에서 읽음 (640×480).
- **정답**: 온실 전체 v2 열매에 `berries.json` ripe 라벨 → Replicator 박스 (보이는 픽셀만, 70 % 넘게 가려지거나 4 px 미만은 제외).
- **묶음**: 이름 `sim_<구역>_<방향>_v<n>` → 정지 위치·방향 16개 단위로 부트스트랩.
- 로봇은 화면에서 뺐다 (운용 자세는 카메라가 그리퍼보다 위라 가림이 작다). 구역 표시판(ZoneViz)은 운용 화면에도 있으므로 그대로 둔다.

## 실행

```bash
cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/sim_adapt
```

**1. 캡처** (ROS 를 source 하지 않은 새 터미널, 수 분)

```bash
./run_capture.sh 2>&1 | tee ~/Desktop/cobot3/logs/sim_adapt_capture.log
```

끝나면(`완료 |` 줄) `~/strawberry_ml/datasets/sim_greenhouse/vis/`를 몇 장 열어 박스가 딸기에 맞는지 본다.

**2. 비교** (캡처가 **끝난 뒤에**, ml .venv)

```bash
source ../ml/env.sh
python ../domain_gap/compare.py \
  --sim-data ~/strawberry_ml/datasets/sim_greenhouse/sim_greenhouse.yaml \
  --out ~/strawberry_ml/metrics/domain_gap/greenhouse_$(date +%Y%m%d_%H%M) \
  2>&1 | tee ~/Desktop/cobot3/logs/sim_adapt_compare.log
```

**3. 결과 보기** (시스템 python)

```bash
/usr/bin/python3 ../domain_gap/gap_viewer.py      # 결과 목록에서 greenhouse_… 선택
```

**테스트**

```bash
source ../ml/env.sh && python tests/test_greenhouse_views.py
```

## 2단계: 시뮬·실사 겸용 모델

후보 A(지금 모델, 실사만) · B(합성만 미세조정) · C1(실사+합성 1:1) · C2(실사+합성 1:2)를 `best.pt` 에서 미세조정해
**실사 s2 test** 와 **운용 시뮬 288장** 두 시험에서 재고, **두 시험 중 나쁜 쪽 누락률**이 가장 낮은 모델을 고른다.

### 합성 데이터 설계

- **실사 통계 따르기** — `real_stats.py` 가 실사 s2 train 에서 박스 크기, 이미지당 딸기 수, ripe 비율, 열매 축 각도, ripe/unripe 색(HSV)을 잰다.
  무작위 범위(`synth_math.py` 상수)는 이 값을 덮도록 정했고, `stats_compare.py` 가 KS 검정 + Wasserstein/IQR 로 확인한다.
  여기서는 H₀("분포가 같다") 검정이 맞는 도구지만, 표본이 많아 p 는 늘 작으므로 판단은 W/IQR 크기로 한다 (0.25 미만 가깝다, 1 초과 크게 다르다).
- **무작위로 바꾸는 것** (장면마다) — 모종 배치(v2 변형 32개를 40자리에 다시 뽑음), 조명(해 방향·고도·세기, 하늘·LED 세기, 색온도 4000~7000 K),
  딸기 색 틴트·광택, 거터·흙·바닥 밝기. (시점마다) 통로·방향·정지 x 연속, 운용 관측 자세 6개 + 위치 ±5 cm·각도 ±10°,
  70 % 는 보이는 딸기 하나로 0.07~0.6 m 까지 다가가 찍기 (실사 근접 사진의 박스 크기를 덮기 위해).
- **자동 라벨** — 박스·클래스는 Replicator, 키포인트 [줄기 점, 꼭지, 끝점] 은 딸기 USD 형상을 카메라로 투영하고 보임 여부(0/1/2)는 깊이 영상으로 판단.
- **개인 식별 정보** — 합성 이미지에는 실사 픽셀이 없다 (실사에서는 집계 통계만, 딸기 텍스처는 절차 생성). 혼합 학습에 들어가는 실사 이미지는
  `privacy_check.py` 가 GPS 메타데이터와 사람(COCO person) 검출로 걸러 `privacy_exclude.txt` 에서 뺀다.
- **누설 방지** — 운용 시험셋(원래 모종 배치·운용 시점, 이름 `sim_…`)은 학습·val 에 들어가지 않는다 (`build_mix.py` 가 막음).
  합성은 항상 모종 배치를 다시 섞고 이름이 `syn_…` 이다.

점검에서 확인·조치한 것
- 같은 경로에서 모종 참조만 바꾸면 렌더러가 딸기 위치를 갱신하지 않아 키포인트가 화면과 어긋났다 → 장면마다 새 경로(`Strawberry_s####`)에 모종을 만든다. 고친 뒤 보이는 꼭지·끝점이 박스를 4 px 넘게 벗어난 경우 0/472.
- 다가간 카메라가 거터 안쪽에 들어가 화면이 검게 나오는 경우 → 화면의 30 % 넘게 검으면 운용 시점으로 다시 찍는다.
- 1차 색 비교에서 합성 딸기가 덜 붉고 밝았고 덜 익은 딸기가 너무 옅었다 → 틴트·조명 범위를 실사 쪽으로 조정.
  (2026-12-14 실측 분포 딸기로 바꾸면서 색을 옮기는 틴트는 없앴다. 위 1.5단계 참고)
- 남는 차이: 박스 크기 중앙값(실사 79 px, 합성 21 px)과 이미지당 딸기 수(2 vs 22). 운용 시점 한 장에 작은 딸기가 20 개 넘게 찍히는 구조적 차이다.
  실사 근접 사진은 혼합 학습의 실사 쪽이 맡는다.

### 실행 (전부 직접 실행, 로그는 logs/)

```bash
cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/sim_adapt
```

**1. 실사 통계 + 개인정보 점검** (ml .venv, 수 분)

```bash
source ../ml/env.sh
python real_stats.py 2>&1 | tee ~/Desktop/cobot3/logs/sim_adapt_real_stats.log
python privacy_check.py 2>&1 | tee ~/Desktop/cobot3/logs/sim_adapt_privacy.log
```

**2. 합성 데이터 생성** (ROS 를 source 하지 않은 새 터미널. 약 0.3 초/장 + 시작 1 분)

```bash
./run_generate.sh --mode train --scenes 170 --views 20 2>&1 | tee ~/Desktop/cobot3/logs/sim_adapt_gen_train.log   # 3400장 (C2 용)
./run_generate.sh --mode val   --scenes 20  --views 20 2>&1 | tee ~/Desktop/cobot3/logs/sim_adapt_gen_val.log     # 400장
./run_generate.sh --mode test 2>&1 | tee ~/Desktop/cobot3/logs/sim_adapt_gen_test.log                                # 운용 288장 + 키포인트
```

`~/strawberry_ml/datasets/sim_synth/vis/train/` 를 몇 장 열어 박스·키포인트(하늘 줄기 점, 보라 꼭지, 노랑 끝점; 속 빈 점 = 가려짐)를 본다.

**3. 분포 확인 + 후보 데이터** (ml .venv)

```bash
python real_stats.py --data ~/strawberry_ml/datasets/sim_synth/sim_synth.yaml --split train \
  --out ~/strawberry_ml/metrics/sim_adapt/synth_stats.json
python stats_compare.py --real ~/strawberry_ml/metrics/sim_adapt/real_stats.json \
  --synth ~/strawberry_ml/metrics/sim_adapt/synth_stats.json
python build_mix.py          # → ~/strawberry_ml/datasets/sim_mix/{B,C1,C2}.yaml
```

**4. 학습** (ml .venv, 후보마다 수 시간 — 기존 train.py 그대로, best.pt 에서 시작)

```bash
cd ../ml
for c in B C1 C2; do
  python train/train.py --exp E0 --stage S2 --weights ../models/best.pt \
    --data ~/strawberry_ml/datasets/sim_mix/$c.yaml --name sim_${c}_seed0 \
    2>&1 | tee ~/Desktop/cobot3/logs/sim_adapt_train_$c.log
done
```

S2 기본값(150 epoch, lr0 0.002)을 쓴다. 미세조정이라 더 짧게 하려면 `--epochs 60` 처럼 준다 (세 후보 같게).

**5. 고르기** (ml .venv)

```bash
cd ../sim_adapt
R=~/strawberry_ml/runs/train
python select_model.py --weights A=../models/best.pt B=$R/sim_B_seed0/weights/best.pt \
  C1=$R/sim_C1_seed0/weights/best.pt C2=$R/sim_C2_seed0/weights/best.pt \
  2>&1 | tee ~/Desktop/cobot3/logs/sim_adapt_select.log
```

결과는 `~/strawberry_ml/metrics/sim_adapt/select_<시각>/select.md`. 고른 모델은 `detect_objects.py` 의 `model_path` 파라미터로 바꿔 쓴다.
`../domain_gap/compare.py --weights <고른 best.pt>` 로 다시 재서 `gap_viewer.py` 로 볼 수도 있다.

### 학습 v2 (착색 7단계) 도메인 차이

v1 도구(`compare.py`, `gap_viewer.py`, `select_model.py`)는 그대로 두고 v2 사본을 쓴다. 모델 순위는 `../ripeness_v2/select_v2.py`.

```bash
source ../ml/env.sh
# 고른 모델(select_v2 1위 등)을 정해진 곳에 복사 — compare_v2 의 기본 가중치
mkdir -p ~/strawberry_ml/models/v2 && cp ~/strawberry_ml/runs/train/v2_B_seed0/weights/best.pt ~/strawberry_ml/models/v2/best.pt
for m in domestic export; do
  python compare_v2.py --mode $m 2>&1 | tee ~/Desktop/cobot3/logs/train_v2_gap_$m.log
done
# 다른 모델: --weights ~/strawberry_ml/runs/train/v2_C1_seed0/weights/best.pt (결과 이름 = 폴더 이름)
/usr/bin/python3 gap_viewer_v2.py          # 기본 ~/strawberry_ml/metrics/domain_gap_v2
```

- 아무 가중치나 받는다: 7단계면 그대로, ripe/unripe(v1)면 ripe → 대상으로 잰다 (클래스 이름으로 자동 판별).
- `--mode`: 내수 = {c90, c80}, 수출 = {c90, c80, c70} 을 대상으로 보고 대상/비대상 3×3 으로 compare.py 와 같은 매칭 ·
  묶음 부트스트랩 CI · 판정. 오절단률 = 대상으로 잡은 것 중 비대상 딸기. ripe AP50 은 재지 않는다.
- 고른 v2 모델 위치: `~/strawberry_ml/models/v2/best.pt` (복사본, 결과 이름 `v2`). 어느 학습에서 왔는지는 복사한 명령(로그)으로 남긴다.
- 결과: `~/strawberry_ml/metrics/domain_gap_v2/<이름>_<모드>_<시각>/` (+ `stage_confusion.json` 7단계 혼동).
- `gap_viewer_v2.py`: 요약 · conf 분포 · 이미지(정답 7단계 색) · 모종별 · 단계 혼동 탭.

**테스트** (ml .venv)

```bash
for t in tests/test_*.py; do python $t; done   # test_gap_viewer_v2.py 는 PyQt5: QT_QPA_PLATFORM=offscreen /usr/bin/python3 tests/test_gap_viewer_v2.py
```

## 파일

| 파일 | 역할 |
|---|---|
| `greenhouse_views.py` | 운용 시점 목록 (zone_config 사용, numpy) |
| `capture_greenhouse.py`, `run_capture.sh` | 1단계 Isaac 캡처 (공용 함수는 `../domain_gap/isaac_capture_utils.py`) |
| `real_stats.py` | 라벨·이미지 → 분포 특징 (실사·합성 공용) |
| `synth_math.py` | 투영·키포인트 보임·pose 라벨 행·무작위 범위 (numpy) |
| `generate_synth.py`, `run_generate.sh` | 2단계 Isaac 합성 데이터 생성 (train/val 무작위화, test 운용 288장) |
| `privacy_check.py` | 실사 이미지 GPS·사람 점검 → 제외 목록 |
| `stats_compare.py` | 합성 vs 실사 분포 KS·Wasserstein |
| `build_mix.py` | 후보 B/C1/C2 데이터 yaml |
| `select_model.py` | 후보를 두 시험에서 재고 순위 |
| `compare_v2.py` | 학습 v2: 수확 모드별 실사 vs 시뮬 차이 (v1 · v2 아무 가중치) |
| `gap_viewer_v2.py` | compare_v2 결과 뷰어 (시스템 python PyQt5) |
| `tests/` | 단위 테스트 |
