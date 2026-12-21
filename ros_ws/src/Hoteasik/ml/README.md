# 딸기 상세 탐지 ML (cobot3 판)

`~/strawberry_ml`의 코드를 cobot3 저장소에서 바로 쓸 수 있게 옮긴 폴더다. 딸기를 탐지해 ripe/unripe로 나누고 키포인트 3개(줄기 점, 꼭지, 끝점)를 찾는다. 모델은 YOLOv8s-pose이고, LSNet·HWD 실험 모델도 들어 있다.

- **코드**: 이 폴더(`ros_ws/src/Hoteasik/ml`). 모든 코드는 자기 파일 위치를 기준으로 하는 상대 경로를 쓴다.
- **데이터·결과**: 저장소 밖 `STRAWBERRY_ML_DATA`(기본 `~/strawberry_ml`). 용량이 커서 저장소에 넣지 않는다.

| `STRAWBERRY_ML_DATA` 아래 | 내용 |
|---|---|
| `raw/` | 원본 공개 데이터 (약 28 GB) |
| `datasets/` | 변환·분할된 학습 데이터 (`s1`, `s2`, `*.yaml`) |
| `runs/` | 학습 결과 (`runs/train/<exp>_<stage>_seed<seed>/weights/best.pt`) |
| `metrics/` | 평가 결과 (`results.csv`, `eval/`, `vis/`) |
| `logs/` | 실행 로그 |
| `models/yolov8s.pt` | E0 사전학습 가중치 |
| `.venv/` | Python 가상환경 |

> `datasets/*.yaml`에는 데이터를 만들 때의 절대 경로가 들어 있다. 데이터를 다른 위치로 옮기면 `python data/build_splits.py`로 다시 만든다.

## 폴더 구조

```
ml/
├── env.sh                 # 터미널 환경 설정 (source)
├── requirements.txt
├── strawberry_common.py   # 경로, 클래스, YOLO 라벨 입출력
├── data/                  # convert.py → build_splits.py, stats.py, class_check.py
├── train/                 # train.py, balance.py, hyp.yaml, balance.yaml
├── evaluation/            # evaluate.py, viewer.py(PyQt5), visualize.py, export.py, check.py, kpt_metrics.py
├── inference/grasp.py     # 파지점 계산 (perception/grasp.py 의 원본)
├── models/                # 모델 yaml, strawberry_modules.py, ultralytics 패치
├── third_party/           # LSNet, HWD 소스 (LICENSES.md)
├── tests/                 # 단위 테스트
└── docs/                  # 학습 기법 근거, 학습 전 검증 문서
```

`COLCON_IGNORE`가 있어서 `colcon build`는 이 폴더를 건너뛴다.

## 환경 설정

**새 터미널마다** cobot3 루트에서 한 번 실행한다. 설정은 그 터미널에만 적용되고, `~/.bashrc`는 건드리지 않는다.

```bash
cd ~/Desktop/cobot3
source ros_ws/src/Hoteasik/ml/env.sh
```

`env.sh`가 하는 일은 다음과 같다.
1. `STRAWBERRY_ML`(이 폴더)과 `STRAWBERRY_ML_DATA`(기본 `~/strawberry_ml`)를 지정한다.
2. `PYTHONPATH` 맨 앞에 이 폴더와 `models/`를 넣는다. `.venv`의 `strawberry_ml.pth`가 `~/strawberry_ml`을 경로에 넣기 때문에, 이렇게 해야 cobot3의 코드가 먼저 쓰인다.
3. `$STRAWBERRY_ML_DATA/.venv`를 활성화한다.

데이터가 다른 곳에 있으면 먼저 지정한다: `export STRAWBERRY_ML_DATA=/경로/strawberry_ml`.

### 가상환경을 새로 만들 때 (선택)

기존 `~/strawberry_ml/.venv`가 있으면 이 단계는 필요 없다.

```bash
python3.12 -m venv "$STRAWBERRY_ML_DATA/.venv"
source "$STRAWBERRY_ML_DATA/.venv/bin/activate"
pip install -r ros_ws/src/Hoteasik/ml/requirements.txt

# ultralytics 패치: LSNet·HWD 모듈 등록 (E1·E2 모델에 필요, E0만 쓰면 생략 가능)
SITE=$(python -c "import site; print(site.getsitepackages()[0])")
patch -d "$SITE" -p1 < ros_ws/src/Hoteasik/ml/models/ultralytics_tasks_8.4.233.diff
```

## 명령어

아래 명령은 모두 **이 폴더에서** 실행한다.

```bash
cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/ml
D=$STRAWBERRY_ML_DATA
```

**파이프라인 점검**

```bash
python evaluation/check.py 2>&1 | tee $D/logs/check.log
```

**학습** (결과: `$D/runs/train/<exp>_<stage>_seed<seed>/`)

```bash
python train/train.py --exp E0 --stage S1 --seed 0 2>&1 | tee $D/logs/E0_S1.log            # S1: 1클래스 탐지
python train/train.py --exp E0 --stage S2 --seed 0 2>&1 | tee $D/logs/E0_S2.log            # S2: ripe/unripe + 키포인트
python train/train.py --exp E0 --stage S2 --seed 0 --balance 2>&1 | tee $D/logs/E0_S2_bal.log  # 균형 설정 → E0_S2_seed0_bal
```

**테스트 ① 코드 단위 테스트** (`PASS`/`FAIL` 출력)

```bash
for f in tests/test_*.py; do python "$f"; done
```

**테스트 ② 평가** (튜닝·비교는 `--split val`, 마지막 판정은 `--split test`)

```bash
python evaluation/evaluate.py --weights $D/runs/train/E0_S2_seed0/weights/best.pt --split val
python evaluation/evaluate.py --weights $D/runs/train/E0_S2_seed0_bal/weights/best.pt --split val
```

결과는 `$D/metrics/results.csv`에 1줄 추가되고, 상세 결과는 `$D/metrics/eval/<이름>__s2_<split>/`에 생긴다.

**Qt로 결과 확인** (시스템 Python의 PyQt5 사용, 모델은 돌리지 않음)

```bash
/usr/bin/python3 evaluation/viewer.py                         # 기본: $STRAWBERRY_ML_DATA/metrics
/usr/bin/python3 evaluation/viewer.py --metrics-dir $D/metrics
```

**시각화** (결과: `$D/metrics/vis/`)

```bash
python evaluation/visualize.py --weights $D/runs/train/E0_S2_seed0/weights/best.pt \
  --data $D/datasets/s2_kpt.yaml --split val --gt --max 50
```

**ONNX 내보내기**

```bash
python evaluation/export.py --weights $D/runs/train/E0_S2_seed0/weights/best.pt
```

## Isaac Sim · ROS 2 연결

파지점 서비스와 Isaac 월드 명령은 `docs/report/딸기_Isaac_파지점_작업히스토리_자료/딸기_Isaac_파지점_작업히스토리_2026-12-11.md`의 "0. 명령어"를 따른다. 탐지 노드(`perception/grasp_point_detector.py`)도 같은 `.venv`의 Python으로 실행한다.

## 주의

- `inference/grasp.py`와 `../perception/grasp.py`는 내용이 같은 복사본이다. 한쪽을 고치면 다른 쪽도 함께 고친다.
- `~/strawberry_ml`의 원본 코드는 그대로 남아 있다. 이 폴더와 따로 수정하면 내용이 서로 달라진다.
- ultralytics는 8.4.233으로 고정한다. `models/ultralytics_tasks_8.4.233.diff` 패치가 이 버전 기준이다.
