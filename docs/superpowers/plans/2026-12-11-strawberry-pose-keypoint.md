# 딸기 포즈 모델(ripe/unripe + 꼭지·끝점 키포인트) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** E0·E1·E2 S2 단계를 탐지 모델에서 포즈 모델(박스 + ripe/unripe + 키포인트 3개)로 바꾸고, 키포인트 통용 지표(Pose mAP, PCK@0.1, NME)로 평가할 수 있게 한다.

**Architecture:** 라벨 파일에 키포인트 9칸(`x y v` × 3)을 붙여 S2·교차 데이터셋에만 쓰고, S1은 지금의 1클래스 탐지 그대로 둔다. 모델 yaml 3개는 마지막 층만 `Pose [nc, kpt_shape]`로 바꾸고, S2는 포즈 yaml에 S1 가중치를 불러와 시작한다. 키포인트 지표는 순수 함수 모듈로 분리해 `evaluate.py`가 쓴다.

**Tech Stack:** Python 3.12, Ultralytics 8.4.233 (고정), PyTorch 2.11 cu128, NumPy, OpenCV, ONNX Runtime

**Spec:** `docs/superpowers/specs/2026-12-11-strawberry-pose-keypoint-design.md`

## Global Constraints

- 코드 위치는 `~/strawberry_ml/` (git 저장소 아님). **cobot3에서는 git commit·push·PR을 하지 않는다** (문서만 수정). 그래서 각 Task에 커밋 단계가 없다.
- 패키지를 새로 설치하지 않는다 (pytest 없음). 테스트는 `~/strawberry_ml/tests/test_*.py` 순수 Python 스크립트로 쓰고 `cd ~/strawberry_ml && .venv/bin/python tests/test_<이름>.py`로 돌린다. 각 파일 끝에 `test_`로 시작하는 함수를 모두 실행하고 `PASS <이름>`을 출력하는 `if __name__ == "__main__":` 블록을 둔다. 실패는 `AssertionError`로 끝난다.
- 테스트 파일은 맨 위에서 `sys.path`에 `~/strawberry_ml`, `~/strawberry_ml/data`, `~/strawberry_ml/evaluation`, `~/strawberry_ml/train`을 넣는다.
- **변환·분할·학습 같은 긴 명령은 사용자가 실행한다.** 구현자는 단위 테스트와 `evaluation/check.py`만 돌린다. 데이터셋 폴더(`datasets/`)에 쓰는 실행은 하지 않는다(테스트는 임시 폴더).
- Ultralytics 8.4.233 고정. `.venv/.../ultralytics`를 더 고치지 않는다.
- 키포인트 순서 `[줄기 점, 꼭지, 끝점]` = imanlab `keypoints` 인덱스 `[0, 1, 2]`. `kpt_shape: [3, 3]`, `flip_idx: [0, 1, 2]`.
- 보임 값: imanlab 2 → 2, 1 → 1, 그 밖(-1, 키포인트 없음, 이미지 밖) → 0이고 좌표도 0.
- S1(1클래스 탐지, 라벨 5칸)은 바꾸지 않는다. Luke·Yurdakul의 S2·교차 라벨 키포인트는 모두 `0 0 0`.
- 키포인트 신뢰도는 쓰지 않는다. 좌표만 쓴다.
- 지표 정의: 열매 길이 `L` = 정답 꼭지↔끝점 거리(px). PCK@0.1 = 오차 ≤ 0.1·L 비율. NME = 오차/L 평균. 2D 파지점 = `꼭지 + 0.3 × (꼭지 − 끝점)`. 목표(기록·판정용): 꼭지 PCK@0.1 ≥ 90 %, 꼭지 NME ≤ 0.08, 축 각도 오차 중앙값 ≤ 5°.
- 키포인트 지표는 정답 보임 > 0인 점만, 정답 `L`이 0인 딸기는 뺀다.
- 학습 데이터를 바꾸는 증강·재표본은 넣지 않는다(최후의 수단).

## Review Focus

1. **Luke·Yurdakul처럼 키포인트가 없는 라벨이 S2에 섞일 때** — 모든 행이 14칸이어야 Ultralytics가 읽는다. → Task 3 `test_s2_pads_missing_kpts`
2. **좌우 반전 증강** — `flip_idx`가 yaml에 없으면 Ultralytics가 `fliplr`을 조용히 0으로 끈다. → Task 3 `test_pose_yaml_has_kpt_shape_and_flip_idx`
3. **imanlab 키포인트가 -1이거나 이미지 밖일 때** — 좌표 0, 보임 0이어야 한다(음수 좌표를 쓰면 안 됨). → Task 2 `test_kpts_invisible_and_outside`
4. **평가 대상에 정답 키포인트가 전혀 없는 딸기(Luke)만 있을 때** — 키포인트 지표가 0이 아니라 `nan`이어야 하고, 실행이 깨지지 않아야 한다. → Task 6 `test_summary_all_invisible_is_nan`
5. **예측 꼭지와 끝점이 같은 점(길이 0)일 때** — 축 각도는 `nan`, 정규화는 정답 길이로 하므로 0으로 나누지 않는다. → Task 6 `test_degenerate_pred_axis`

---

## 파일 구조

| 파일 | 책임 | Task |
|---|---|---|
| `strawberry_common.py` (수정) | 라벨 입출력에 키포인트 칸, 키포인트 상수 | 1 |
| `data/convert.py` (수정) | imanlab 키포인트 저장 | 2 |
| `data/build_splits.py` (수정) | S1 5칸 / S2·교차 14칸, yaml에 `kpt_shape`·`flip_idx` | 3 |
| `models/yolov8s_pose_strawberry.yaml`, `models/lsnet_pose_yolov8s.yaml`, `models/lsnet_hwd_pose_yolov8s.yaml` (생성) | E0·E1·E2 포즈 구조 | 4 |
| `train/train.py` (수정) | S2를 포즈 yaml + S1 가중치로 시작 | 5 |
| `evaluation/kpt_metrics.py` (생성) | 키포인트 지표 순수 함수 | 6 |
| `evaluation/evaluate.py` (수정) | 키포인트 지표 연결, `results.csv` 열 추가 | 6 |
| `evaluation/export.py`, `evaluation/check.py` (수정) | pose 작업 기준 내보내기·점검 | 7 |
| `tests/test_*.py` (생성) | 단위 테스트 | 1~6 |
| 계획 문서, 진행 상황 문서 (수정) | 설계 반영 | 8 |

---

### Task 1: 라벨 입출력에 키포인트 칸 추가

**Files:**
- Modify: `strawberry_common.py:30-46` (`read_yolo`, `write_yolo`), 상수 추가
- Test: `tests/test_labels.py`

**Interfaces:**
- Produces:
  - `NKPT = 3`, `KPT_NAMES = ("stem", "calyx", "tip")`, `KPT_SHAPE = [3, 3]`, `FLIP_IDX = [0, 1, 2]`
  - `read_yolo(path: Path, with_kpt: bool = False) -> list[tuple]` — `with_kpt=False`면 지금처럼 `(c, cx, cy, w, h)` 5개(뒤 칸은 버림). `True`면 길이 `5 + 3*NKPT`=14 튜플, 키포인트 칸이 없는 행은 0으로 채운다.
  - `write_yolo(path: Path, rows) -> None` — 행 길이와 상관없이 쓴다. 첫 값은 정수, 나머지는 소수 6자리. 단 보임 칸(키포인트 3번째 값)은 정수로 쓴다.

- [ ] **Step 1: 테스트 작성** — `tests/test_labels.py`

```python
def test_read_default_truncates_to_5(tmp):
    p = tmp / "a.txt"; p.write_text("1 0.5 0.5 0.2 0.3 0.4 0.1 2 0.5 0.2 1 0.5 0.8 2\n")
    assert read_yolo(p) == [(1, 0.5, 0.5, 0.2, 0.3)]

def test_read_with_kpt_pads_zeros(tmp):
    p = tmp / "b.txt"; p.write_text("0 0.5 0.5 0.2 0.3\n")
    assert read_yolo(p, with_kpt=True) == [(0, 0.5, 0.5, 0.2, 0.3) + (0.0,) * 9]

def test_roundtrip_with_kpt(tmp):
    row = (0, 0.5, 0.5, 0.2, 0.3, 0.4, 0.1, 2, 0.5, 0.2, 1, 0.0, 0.0, 0)
    write_yolo(tmp / "c.txt", [row])
    assert (tmp / "c.txt").read_text().split()[7] == "2"          # 보임은 정수
    assert read_yolo(tmp / "c.txt", with_kpt=True)[0] == pytest_approx(row)
```
(`tmp`는 `tempfile.mkdtemp()`로 만든 `Path`를 넘기는 작은 실행기, `pytest_approx`는 각 값 차이 < 1e-6을 확인하는 도우미로 같은 파일에 둔다.)

- [ ] **Step 2: 실행해 실패 확인** — `.venv/bin/python tests/test_labels.py` → `TypeError: read_yolo() got an unexpected keyword argument 'with_kpt'`
- [ ] **Step 3: 구현** — 위 Interfaces대로 `strawberry_common.py` 수정.
- [ ] **Step 4: 통과 확인** — 같은 명령 → `PASS` 3줄. 그리고 `stats.py`, `class_check.py`, `evaluate.py`가 기본값으로 5칸을 받는지 `grep -n "read_yolo(" data/*.py evaluation/*.py`로 확인(인자 없이 호출 = 그대로 동작).

---

### Task 2: imanlab 변환에 키포인트 저장

**Files:**
- Modify: `data/convert.py` (`convert_imanlab`, 새 함수 `_imanlab_kpts`)
- Test: `tests/test_convert_kpts.py`

**Interfaces:**
- Consumes: Task 1 `write_yolo`, `NKPT`
- Produces: `_imanlab_kpts(obj: dict, W: int, H: int) -> list[float]` — 길이 9 `[x0,y0,v0, x1,y1,v1, x2,y2,v2]`(0~1 정규화). imanlab `obj["keypoints"]`의 인덱스 0,1,2를 쓴다. 키가 없거나 점이 3개 미만이면 0 9개. 보임이 1·2가 아니거나 좌표가 이미지 밖이면 그 점은 `0, 0, 0`. `datasets/src/imanlab/labels/*.txt`가 14칸이 된다. Luke·StrawDI 변환은 그대로(5칸).

- [ ] **Step 1: 테스트 작성**

```python
def test_kpts_normalized():
    o = {"keypoints": [[312, 109, 2], [305, 158, 1], [320, 271, 2], [266, 196, 2], [347, 183, 2]]}
    k = _imanlab_kpts(o, 640, 480)
    assert approx(k, [312/640, 109/480, 2, 305/640, 158/480, 1, 320/640, 271/480, 2])

def test_kpts_invisible_and_outside():
    o = {"keypoints": [[-5, 10, 2], [100, 100, -1], [700, 100, 2]]}
    assert _imanlab_kpts(o, 640, 480) == [0.0] * 9

def test_kpts_missing_key():
    assert _imanlab_kpts({"bbox": [0, 0, 1, 1]}, 640, 480) == [0.0] * 9

def test_real_sample_pairs_kpts_with_box():
    # raw/imanlab/.../1/239/..._239_1_keypoint.json 의 첫 딸기: 박스 [262.5,147.5,348.5,277.5], 꼭지 (305,158)
    rows = convert_one_imanlab(JSON_1_239_1, IMG_1_239_1)   # 아래 Step 3의 도우미
    assert len(rows[0]) == 14 and abs(rows[0][8] - 305/640) < 1e-6
```

- [ ] **Step 2: 실행해 실패 확인** — `.venv/bin/python tests/test_convert_kpts.py` → `ImportError: cannot import name '_imanlab_kpts'`
- [ ] **Step 3: 구현** — `_imanlab_kpts`를 만들고, `convert_imanlab`의 박스 반복을 `convert_one_imanlab(jp: Path, img: Path) -> list[tuple]`(행 14칸 목록)로 빼서 쓴다. 박스와 키포인트는 같은 `annotations` 원소에서 함께 읽는다(`_boxes_from_json`은 박스용으로 그대로 두되 imanlab 경로에서는 쓰지 않는다). 폴더 기준 짝짓기·그룹 규칙은 바꾸지 않는다.
- [ ] **Step 4: 통과 확인** — 같은 명령 → `PASS` 4줄.

---

### Task 3: 분할 — S1 5칸, S2·교차 14칸, yaml에 키포인트 정보

**Files:**
- Modify: `data/build_splits.py` (`build`, `main`)
- Test: `tests/test_build_splits_kpt.py`

**Interfaces:**
- Consumes: Task 1 `read_yolo(with_kpt=True)`, `write_yolo`, `KPT_SHAPE`, `FLIP_IDX`
- Produces: `build(name: str, rows: list[dict], names: dict[int, str], to_single: bool, kpt: bool) -> None`. `kpt=True`면 라벨을 14칸으로 쓰고 yaml에 `kpt_shape: [3, 3]`, `flip_idx: [0, 1, 2]` 두 줄을 넣는다. 호출: `s1` → `kpt=False`, `s2`·`test_cross` → `kpt=True`. SHA256 목록(`write_manifest`)은 그대로.

- [ ] **Step 1: 테스트 작성** — 임시 폴더에 `SRC/<ds>/images/<id>.jpg`(빈 jpg)·`labels/<id>.txt`를 만들고 `build_splits.SRC`, `build_splits.DATASETS`를 임시 경로로 바꿔 호출한다.

```python
def test_s1_stays_5_columns():      # imanlab 14칸 라벨이 S1에서는 5칸, 클래스 0
    build("s1", rows, NAMES_1CLS, to_single=True, kpt=False)
    assert line_of("s1") == "0 0.500000 0.500000 0.200000 0.300000"

def test_s2_pads_missing_kpts():    # luke 5칸 라벨 → S2에서 14칸, 키포인트 0
    build("s2", rows_luke, NAMES_2CLS, to_single=False, kpt=True)
    assert len(line_of("s2").split()) == 14 and line_of("s2").split()[5:] == ["0.000000", "0.000000", "0"] * 3

def test_pose_yaml_has_kpt_shape_and_flip_idx():
    y = yaml.safe_load((DATASETS / "s2.yaml").read_text())
    assert y["kpt_shape"] == [3, 3] and y["flip_idx"] == [0, 1, 2]
    assert "kpt_shape" not in yaml.safe_load((DATASETS / "s1.yaml").read_text())
```

- [ ] **Step 2: 실행해 실패 확인** — `TypeError: build() got an unexpected keyword argument 'kpt'`
- [ ] **Step 3: 구현** — Interfaces대로.
- [ ] **Step 4: 통과 확인** — `PASS` 3줄.

---

### Task 4: 포즈 모델 yaml 3개

**Files:**
- Create: `models/yolov8s_pose_strawberry.yaml` (E0), `models/lsnet_pose_yolov8s.yaml` (E1), `models/lsnet_hwd_pose_yolov8s.yaml` (E2)
- Test: `tests/test_pose_models.py`

**Interfaces:**
- Produces: 세 파일 모두 `nc: 2`, `kpt_shape: [3, 3]`, 마지막 층 `[[P3, P4, P5], 1, Pose, [nc, kpt_shape]]`.
  - E0: Ultralytics `cfg/models/v8/yolov8-pose.yaml`을 복사해 `nc`, `kpt_shape`만 바꾼다. **파일 이름에 `yolov8s`가 있어야** 크기 s로 만들어진다(Ultralytics는 이름의 `yolo…v8s`에서 크기를 읽음, 트러블슈팅 11번).
  - E1·E2: 기존 `lsnet_yolov8s.yaml`, `lsnet_hwd_yolov8s.yaml`을 복사해 `kpt_shape` 줄을 넣고 `Detect, [nc]` 줄만 `Pose, [nc, kpt_shape]`로 바꾼다. 백본·넥은 그대로.

- [ ] **Step 1: 테스트 작성** — LSNet은 `check.py`의 `no_pretrained_yaml`처럼 `lsnet_t, True]]`를 `False]]`로 바꾼 임시 사본으로 만든다(인터넷 불필요).

```python
def test_pose_models_build_and_forward():
    for f, n_param_max in (("yolov8s_pose_strawberry.yaml", 15e6), ("lsnet_pose_yolov8s.yaml", 15e6),
                           ("lsnet_hwd_pose_yolov8s.yaml", 15e6)):
        m = YOLO(str(no_pretrained(MODELS / f)))
        assert m.task == "pose"
        out = m.model.eval()(torch.zeros(1, 3, 640, 640))
        out = out[0] if isinstance(out, (list, tuple)) else out
        assert out.shape[1] == 4 + 2 + 9, (f, out.shape)
        assert sum(p.numel() for p in m.model.parameters()) < n_param_max   # s 크기인지 (l이면 훨씬 큼)
```

- [ ] **Step 2: 실행해 실패 확인** — `FileNotFoundError` (yaml 없음)
- [ ] **Step 3: yaml 3개 작성**
- [ ] **Step 4: 통과 확인** — `PASS` 1줄. 경고 `Assuming scale='l'`이 출력에 없어야 한다.

---

### Task 5: S2를 포즈 모델로 학습

**Files:**
- Modify: `train/train.py` (`EXPS`, `STAGES`, `main`, 새 함수 `build_s2_model`)
- Test: `tests/test_train_s2.py`

**Interfaces:**
- Consumes: Task 4 yaml 3개
- Produces:
  - `EXPS_POSE = {"E0": MODELS/"yolov8s_pose_strawberry.yaml", "E1": MODELS/"lsnet_pose_yolov8s.yaml", "E2": MODELS/"lsnet_hwd_pose_yolov8s.yaml"}`
  - `build_s2_model(exp: str, start: Path) -> YOLO` — `start`가 `.yaml`이면 `YOLO(start)` 그대로(점검용). `.pt`면 `YOLO(EXPS_POSE[exp]).load(start)`로 S1 가중치를 옮긴다. 옮긴 항목 수를 `[<exp> S2] S1에서 옮긴 가중치 a/b`로 출력한다.
  - S1 경로(`YOLO(start)`), 기본 시작점(S2는 같은 exp·seed의 S1 `best.pt`), 결과 폴더 규칙은 그대로.

- [ ] **Step 1: 테스트 작성**

```python
def test_s2_model_is_pose_and_keeps_backbone():
    s1 = YOLO(str(MODELS / "yolov8s.pt"))                     # E0 S1의 시작점과 같은 탐지 가중치
    m = build_s2_model("E0", MODELS / "yolov8s.pt")
    assert m.task == "pose"
    assert torch.equal(m.model.model[0].conv.weight, s1.model.model[0].conv.weight)

def test_s2_model_from_yaml_is_unloaded():
    m = build_s2_model("E0", MODELS / "yolov8s_pose_strawberry.yaml")
    assert m.task == "pose"
```

- [ ] **Step 2: 실행해 실패 확인** — `ImportError: cannot import name 'build_s2_model'`
- [ ] **Step 3: 구현** — `main`에서 S2일 때 `model = build_s2_model(a.exp, start)`를 쓴다.
- [ ] **Step 4: 통과 확인** — `PASS` 2줄.

---

### Task 6: 키포인트 지표와 평가 연결

**Files:**
- Create: `evaluation/kpt_metrics.py`
- Modify: `evaluation/evaluate.py` (`match`가 매칭 쌍도 돌려줌, `main`에 키포인트 지표, `results.csv` 열)
- Test: `tests/test_kpt_metrics.py`

**Interfaces:**
- Consumes: Task 1 `read_yolo(with_kpt=True)`, `KPT_NAMES`
- Produces (`kpt_metrics.py`, 좌표는 원본 픽셀, 키포인트 배열 모양 `(3, 3)` = `[x, y, v]` × [줄기, 꼭지, 끝점]):
  - `CALYX, TIP = 1, 2`, `GRASP_K = 0.3`, `PCK_ALPHA = 0.1`
  - `fruit_len(k: np.ndarray) -> float` — 꼭지↔끝점 거리, 둘 중 하나라도 보임 0이면 `nan`
  - `grasp2d(k: np.ndarray) -> np.ndarray` — `k[CALYX,:2] + GRASP_K * (k[CALYX,:2] - k[TIP,:2])`
  - `axis_angle_deg(gt: np.ndarray, pr: np.ndarray) -> float` — (끝점→꼭지) 두 방향 사이 각도, 어느 한쪽 길이 0이면 `nan`
  - `pair_errors(gt, pr, box_center: np.ndarray) -> dict` — 키 `calyx`, `tip`(오차/L), `axis_deg`, `grasp`(예측 grasp2d와 정답 grasp2d 거리/L), `grasp_boxcenter`(예측 박스 중심과 정답 grasp2d 거리/L). 정답 점 보임 0이면 그 키는 `nan`, L이 `nan`이면 전부 `nan`
  - `summarize(errs: list[dict]) -> dict` — `pck01_calyx`, `pck01_tip`(≤ PCK_ALPHA 비율), `nme_calyx`, `nme_tip`(평균), `axis_err_deg`(중앙값), `grasp2d_nerr`, `grasp2d_boxcenter_nerr`(중앙값), `n_kpt`(`calyx`가 `nan`이 아닌 쌍 수). `nan`은 빼고 계산, 유효 값이 없으면 `nan`
- `evaluate.match(...)`의 반환을 구간별 `(cm, errs, pairs)`로 바꾼다. `pairs = [(gt_i, pr_j), ...]`. 기존 호출부만 따라 고친다.
- `evaluate.main`: 데이터 yaml에 `kpt_shape`가 있고 `model.task == "pose"`이면, conf 0.5(CP3)의 `all` 구간 매칭 쌍으로 `pair_errors`를 모아 `summarize`. 정답은 `read_yolo(lab, with_kpt=True)`를 픽셀로, 예측은 `r.keypoints.data`(x, y, conf)에서 좌표만 쓴다. 표준 지표에 `m.pose.map50`, `m.pose.map`을 더한다.
- `results.csv`에 열 추가: `pose_mAP50, pose_mAP50_95, pck01_calyx, pck01_tip, nme_calyx, nme_tip, axis_err_deg, grasp2d_nerr, grasp2d_boxcenter_nerr, n_kpt`. 탐지 모델이면 이 열은 `nan`. 기존 열 순서는 유지하고 뒤에 붙인다(헤더 불일치면 멈추는 기존 동작 유지).

- [ ] **Step 1: 테스트 작성**

```python
GT = np.array([[100, 60, 2], [100, 100, 2], [100, 140, 2]], float)   # L = 40

def test_grasp2d():
    assert np.allclose(grasp2d(GT), [100, 88])

def test_pair_errors_values():
    pr = GT.copy(); pr[1, 0] = 103                                       # 꼭지 3 px 오른쪽
    e = pair_errors(GT, pr, box_center=np.array([100, 120.]))
    assert abs(e["calyx"] - 0.075) < 1e-9 and e["tip"] == 0
    assert abs(e["axis_deg"] - np.degrees(np.arctan(3 / 40))) < 1e-6
    assert abs(e["grasp_boxcenter"] - 32 / 40) < 1e-9

def test_summary_pck_and_nme():
    s = summarize([{"calyx": 0.05, "tip": 0.2, "axis_deg": 2, "grasp": 0.1, "grasp_boxcenter": 0.8},
                   {"calyx": 0.15, "tip": 0.0, "axis_deg": 4, "grasp": 0.3, "grasp_boxcenter": 0.6}])
    assert s["pck01_calyx"] == 0.5 and abs(s["nme_calyx"] - 0.1) < 1e-9 and s["axis_err_deg"] == 3 and s["n_kpt"] == 2

def test_summary_all_invisible_is_nan():
    gt = GT.copy(); gt[:, 2] = 0                                         # Luke처럼 정답 키포인트 없음
    s = summarize([pair_errors(gt, GT, np.array([100, 120.]))])
    assert np.isnan(s["pck01_calyx"]) and s["n_kpt"] == 0

def test_degenerate_pred_axis():
    pr = GT.copy(); pr[2, :2] = pr[1, :2]                                # 예측 꼭지 = 끝점
    e = pair_errors(GT, pr, np.array([100, 120.]))
    assert np.isnan(e["axis_deg"]) and abs(e["tip"] - 1.0) < 1e-9
```

- [ ] **Step 2: 실행해 실패 확인** — `ModuleNotFoundError: No module named 'kpt_metrics'`
- [ ] **Step 3: `kpt_metrics.py` 구현**
- [ ] **Step 4: 통과 확인** — `PASS` 5줄
- [ ] **Step 5: `evaluate.py` 연결** — Interfaces대로. 확인은 Task 7의 `check.py` 7단계(가짜 포즈 데이터로 평가 실행, `results.csv`에 `pck01_calyx` 열 존재)로 한다.

---

### Task 7: 내보내기·점검을 포즈 기준으로

**Files:**
- Modify: `evaluation/export.py`, `evaluation/check.py` (5·6·7단계, `make_fake_dataset`)

**Interfaces:**
- Consumes: Task 4 yaml, Task 5 `train.py --stage S2 --weights <yaml>`, Task 6 `results.csv` 열
- Produces:
  - `export.py`: ONNX 모델을 `YOLO(onnx_path, task=model.task)`로 연다. pose면 PyTorch↔ONNX의 `box.map`과 `pose.map` 차이를 둘 다 출력한다.
  - `check.py` 5단계: E1·E2 **포즈** yaml로 만들고 출력 채널 `4 + 2 + 9` 확인. 6단계: E2 포즈 yaml로 ONNX. 7단계: 포즈 yaml로 `train.py --stage S2` → `evaluate.py` → `export.py`, 그리고 `results.csv`에 `pck01_calyx` 열이 있는지 확인.
  - `make_fake_dataset`: 타원마다 키포인트 3개(줄기 = 타원 위 끝에서 위로 `0.5·ry`, 꼭지 = 위 끝, 끝점 = 아래 끝, 보임 2)를 14칸으로 쓰고, yaml에 `kpt_shape: [3, 3]`, `flip_idx: [0, 1, 2]`를 넣는다.

- [ ] **Step 1: 수정**
- [ ] **Step 2: 점검 실행** — `cd ~/strawberry_ml && source .venv/bin/activate && python evaluation/check.py 2>&1 | tee logs/check_pose.log` (수 분)
- [ ] **Step 3: 확인** — 요약에 `PASS` 7줄. 5단계 메시지에 E1·E2 파라미터 수, 6단계 최대 차이 < 1e-2 × 출력 최댓값.
- [ ] **Step 4: 모든 단위 테스트 다시 실행** — `for t in tests/test_*.py; do .venv/bin/python $t || break; done` → 모든 파일 `PASS`

---

### Task 8: 문서 반영

**Files:**
- Modify: `docs/perception/2026-12-11-lsnet-hwd-dataset-training-plan.md` (1.2 비목표에서 키포인트 제외 문구, 4.1, 4.2 D4 행, 5.1·5.2 S2 포즈, 6.2 키포인트 지표, 6.8 열, 9장 상태), `~/Desktop/strawberry_ml_진행상황_2026-12-11.md`
- 흐름도 파일은 수정하지 않는다(D13 변경은 문혁 합의 후 사용자가 한다). 계획 문서에 "흐름도 D13과 다름, 합의 필요"를 남긴다.

- [ ] **Step 1: 수정** — 설계 문서의 [결정]·[제안]을 그대로 옮긴다.
- [ ] **Step 2: 확인** — `grep -n "kpt_shape\|PCK\|꼭지" <계획 문서>`로 4.2, 5.1, 6.2에 들어갔는지 확인.

---

## 구현 뒤 사용자가 실행할 순서 (참고, Task 아님)

```bash
source ~/strawberry_ml/.venv/bin/activate && cd ~/strawberry_ml
mv runs/train/E0_S1_seed0 runs/train/_bad_E0_S1_seed0_imanlab_pairing   # 아직이면
python data/convert.py imanlab --images raw/imanlab/strawberry_dataset2022 \
  --ann raw/imanlab/repo/annotations/dyson_annotations 2>&1 | tee logs/convert_imanlab.log
python data/build_splits.py 2>&1 | tee logs/build_splits.log
python data/stats.py 2>&1 | tee logs/stats.log
python data/class_check.py 2>&1 | tee logs/class_check.log
python train/train.py --exp E0 --stage S1 --seed 0 2>&1 | tee logs/train_E0_S1_seed0.log
python train/train.py --exp E0 --stage S2 --seed 0 2>&1 | tee logs/train_E0_S2_seed0.log
python evaluation/evaluate.py --weights runs/train/E0_S2_seed0/weights/best.pt 2>&1 | tee logs/eval_E0_S2_seed0.log
```
`metrics/results.csv`가 이미 있으면 열이 달라 평가가 멈춘다 → 옮기고 실행.
