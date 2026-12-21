# 도메인 차이 검증 (실사 vs Isaac Sim)

**가설**: 실사 이미지로 학습한 딸기 모델(`../models/best.pt`, YOLOv8s-pose)은 Isaac Sim 화면을 실사와 다르게 인식한다.

같은 모델·같은 평가 기준으로 실사 s2 **test**와 Isaac 시뮬 세트를 평가해, 차이가 **로봇 수확 판단에 영향을 줄 만큼 큰지** 판정한다.
설계: `docs/superpowers/specs/2026-12-14-domain-gap-design.md`, 계획: `docs/superpowers/plans/2026-12-14-domain-gap.md`.

## 판정 방법 — 왜 H₀ 검정이 주 판정이 아닌가

- 두 도메인이 "완전히 같다"는 H₀는 사실상 항상 거짓이라, 샘플이 많으면 의미 없는 차이도 유의하게 나온다. 알고 싶은 건 "수확에 문제될 만큼 다른가"이다.
- 같은 모종을 여러 시점에서 찍은 이미지는 독립이 아니어서 일반 검정의 p-value가 지나치게 작아진다.

그래서 **효과 크기 Δ(시뮬 − 실사) + 묶음 부트스트랩 95% CI + 미리 정한 여유 0.10**으로 판정하고, 묶음 순열검정 p는 보조로만 적는다.
묶음: 시뮬 = 모종 변형(33개), 실사 = 이미지.

| 판정 | 조건 |
|---|---|
| **인식이 다르다** (`different`) | 누락률 또는 오수확률의 Δ CI 하한 > 0.10, 또는 ripe AP50이 시뮬에서 0.10 넘게 낮음 |
| **실용상 같다** (`practically_same`) | 두 지표 모두 CI 상한 < 0.10 이고 AP50 하락 ≤ 0.10 (시뮬이 더 나은 경우 포함) |
| **판단 보류** (`inconclusive`) | 그 밖 (CI가 0.10을 걸침 → 샘플 부족) |

평가 기준은 `ml/evaluation/evaluate.py`와 같다 (conf ≥ 0.5, IoU ≥ 0.5, conf 높은 순 1:1 클래스 무관 매칭, 그 파일의 `match` 함수를 그대로 씀).
ripe AP50은 시뮬 정답에 키포인트가 없어 Ultralytics pose val을 쓸 수 없으므로 두 도메인 모두 `gap_stats.ap50`으로 잰다 (`results.csv` 값과 0.01 정도 다를 수 있음).

## 시뮬 세트 만드는 방식 (`capture_sim_gt.py`)

- **카메라만**: 로봇·ROS 브리지 없이 headless. 카메라 자세는 로봇 `VIEW_DEG` 자세에서 D455 컬러 카메라가 있던 자리 (FK로 계산), 렌즈 속성은 원래 카메라 prim에서 복사, 해상도는 월드의 카메라 ROS 그래프에서 읽음 (640×640).
- **그리퍼 가림 제외**: 학습 실사 사진에도 그리퍼가 없으므로 순수한 실사↔시뮬 차이만 잰다. 그리퍼 가림 영향은 이 검증 범위 밖.
- **모종**: `world/variants/v2`의 변형 33개를 하나씩 (0.85, 0, 0.6) m에 세움.
- **시점**: 변형당 8장. 0번 = 원래 스캔 자세·조명 1.0, 1~7번 = 위치 각 축 ±5 cm, 회전 임의 축 0~10°, 조명 배율 {0.6, 1.0, 1.4} 중 하나 (seed 고정).
- **정답**: 열매 prim(`.../Variant/Truss_k/Fruit_j/Berry`)이 참조하는 파일로 `world/strawberries/berries.json`의 `ripe`를 찾아 라벨 → Replicator `bounding_box_2d_tight` (보이는 픽셀만 감싸는 박스).
  - **구현 결정값**: 70 % 넘게 가려진 열매(`MAX_OCCLUSION = 0.7`)와 짧은 변이 4 px 미만인 박스(`MIN_BOX_PX = 4`)는 정답에서 뺀다 (`sim_capture_math.py`).
  - 원래 모종의 열매가 하나라도 보이면 정답 없는 딸기가 되므로 캡처를 멈춘다.
- 출력 (`$STRAWBERRY_ML_DATA/datasets/sim_gap/`): `images/test/sim_<변형>_v<k>.png`, `labels/test/*.txt`, `sim_gap.yaml`, `capture_meta*.csv`, `vis/` (정답 박스를 그린 0번 시점 — 박스가 딸기에 맞는지 눈으로 확인).

## 실행

```bash
cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/domain_gap
```

**1. 시뮬 세트 캡처** (Isaac, 새 터미널 — `/opt/ros/jazzy`를 source 하지 않은 터미널, 수 분)

```bash
./run_capture.sh --seed 0 2>&1 | tee ~/Desktop/cobot3/logs/domain_gap_capture.log
# 나눠 돌리기 (선택, VRAM 16 GB라 2개까지): 터미널 2개에서
#   ./run_capture.sh --seed 0 --shard 0/2   /   ./run_capture.sh --seed 0 --shard 1/2
```

끝나면 `~/strawberry_ml/datasets/sim_gap/vis/`를 몇 장 열어 박스가 딸기에 맞는지 본다.

**2. 비교** (ml .venv, GPU, 수 분)

```bash
source ../ml/env.sh
python compare.py 2>&1 | tee ~/Desktop/cobot3/logs/domain_gap_compare.log
```

결과 (`$STRAWBERRY_ML_DATA/metrics/domain_gap/<YYYYMMDD_HHMM>/`): `report.md` (표 + 판정), `summary.json`, `per_image.csv` (이미지별 3×3), `predictions.json` (이미지별 정답·예측 박스, conf ≥ 0.25), `conf_hist.png` (실사·시뮬 conf 분포).

> 캡처(1)가 **끝난 뒤에** 비교(2)를 실행한다. 캡처 중에 돌리면 그때까지 찍힌 이미지만 비교된다.

**결과 보기 (Qt5)** — 시스템 python 의 PyQt5 (ml .venv 아님), 모델은 돌리지 않음

```bash
/usr/bin/python3 gap_viewer.py                 # 기본: $STRAWBERRY_ML_DATA/metrics/domain_gap 의 결과 폴더들
```

- 요약: 판정, 지표 표(기준을 넘은 칸 빨강), Δ·95% CI 그림(0 선, +0.10 선), 10~70 px 표
- conf 분포: 실사·시뮬 예측 conf 히스토그램
- 이미지: 도메인(sim/real) · 보기(전체 / 누락 / 오수확 / 배경→ripe 오탐) · 예측 conf 하한을 골라, 정답(실선)·예측(점선) 박스를 겹쳐 봄. 빨강 ripe, 초록 unripe
- 모종별: 시뮬 모종 변형마다 누락률 (높은 순). 두 번 누르면 그 모종 이미지로 이동

**3. 단위 테스트**

```bash
source ../ml/env.sh
for f in tests/test_gap_stats.py tests/test_sim_capture_math.py tests/test_compare.py; do python "$f"; done
QT_QPA_PLATFORM=offscreen /usr/bin/python3 tests/test_gap_viewer.py      # 뷰어는 시스템 python
```

## 파일

| 파일 | 역할 |
|---|---|
| `capture_sim_gt.py`, `run_capture.sh` | Isaac 캡처 (Isaac Python 3.11) |
| `sim_capture_math.py` | 캡처용 순수 함수: 샤드, 시점, ripe 표, YOLO 변환, 이미지 이름 |
| `compare.py` | 실사·시뮬 평가 → Δ, CI, p, 판정, 결과 파일 (ml .venv) |
| `gap_viewer.py` | 결과 뷰어 (PyQt5, 시스템 python) |
| `gap_stats.py` | 혼동 행렬 지표, 묶음 부트스트랩, 순열검정, AP50, 판정 (numpy만) |
| `tests/` | 단위 테스트 (pytest 없이 `python tests/test_x.py`) |
