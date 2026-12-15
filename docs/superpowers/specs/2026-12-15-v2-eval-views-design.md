# 학습 v2 평가 화면 설계 (2026-12-15)

## 의도

학습 v2(착색 7단계: c90 · c80 · c70 · c60 · c50 · c40 · u40) 모델을 수확 모드(내수 = 80 % 이상 {c90, c80}, 수출 = 70 % 이상 {c90, c80, c70})
기준으로 비교해 운용에 쓸 모델을 고른다. 결과는 두 곳에서 본다.

1. `~/strawberry_ml/strawberry_viewer` (PyInstaller 단일 실행 파일, 소스 `~/strawberry_ml/evaluation/viewer.py`) 에 **"학습 v2" 탭**.
2. `sim_adapt` 의 운용 온실 평가 · 도메인 차이(시뮬 − 실사) 화면의 **v2 사본**.

**어떤 모델이 들어와도 지표를 낼 수 있어야 한다** (사용자 요구, 2026-12-15): 후보 이름 · 개수를 코드에 박지 않고,
가중치 파일의 클래스 이름으로 v1 (ripe/unripe) · v2 (7단계) 를 자동으로 가린다.

## 목표 · 비목표 · 반목표

- 목표: 임의의 가중치 N 개를 같은 시험셋 · 같은 기준으로 재고, 순위 · 모드별 누락률/오절단률 · 단계 혼동 · 학습 곡선 · 도메인 차이를 화면에서 본다.
- 비목표: 학습 · 시험셋 생성 · 운용 코드(scan_grasp) 연결. 뷰어에서 모델 실행(뷰어는 파일만 읽는다).
- 반목표: v1 동작이 바뀌는 것 (`domain_gap/compare.py`, `gap_viewer.py`, `sim_adapt/select_model.py`, 뷰어의 기존 7개 탭). 이들은 수정하지 않는다.

## 제약

- cobot3 에서 git commit · push 금지. 긴 실행(평가 · 빌드)은 사용자가 하고 로그는 `~/Desktop/cobot3/logs/`.
- 뷰어는 시스템 python3 + PyQt5 (torch 없음). 평가는 `~/strawberry_ml/.venv` (`source ml/env.sh`).
- 시험셋: 실사 `~/strawberry_ml/datasets/s2_v2/s2_v2.yaml` (test), 운용 시뮬 `~/strawberry_ml/datasets/sim_synth_v2/sim_greenhouse_kpt.yaml` (test 288장).
  실사 정답에는 c80 이 없다 (c90 으로 합침). 시험셋 c60 · c40 은 거의 없다 (단계 평가는 합성 val 로 따로 — 범위 밖).

## 접근

| 안 | 내용 | 득실 |
|---|---|---|
| 1 | 계산 한 곳 + v1 도구에 `--mode` 옵션 | 중복 최소, 대신 v1 파일 수정 |
| **2 (선택)** | v2 전용 사본: `compare_v2.py` · `gap_viewer_v2.py`, `select_v2.py` 확장, 뷰어 새 탭 | v1 파일 불변, 대신 코드 두 벌 |

사용자가 2안을 골랐다 (v1 을 건드리지 않기 위해).

## 설계

### 1. 모델 종류 자동 판별 (`ripeness_v2/stages.py` 에 순수 함수)

`model_kind(names: dict[int,str]) -> "v2" | "v1"`: 클래스 이름이 `CLASS_NAMES` 7개와 같으면 v2, `{ripe, unripe}` 면 v1, 아니면 ValueError(이름 표시).
`target_map(kind, mode) -> dict[int, int]` (클래스 → 대상 0 / 비대상 1): v2 = `MODES[mode]`, v1 = ripe → 대상 (두 모드 같음).

### 2. `ripeness_v2/select_v2.py` (확장)

- `--weights 이름=경로 …` 에 v1 · v2 섞어 넣을 수 있다. 종류는 1 로 판별. v1 은 순위 밖 "참고" 행, 7×7 혼동 없음.
- `--v1 경로` 는 하위 호환으로 남긴다 (= `--weights v1=경로` 와 같음).
- `--runs '패턴'` (선택): `~/strawberry_ml/runs/train/<패턴>/weights/best.pt` 를 모두 후보로 (이름 = 실행 폴더 이름). 새 모델을 넣을 때 목록을 안 고쳐도 된다.
- select.json 에 모델마다 `kind`, `weights`, `run_dir` (가중치의 `../..`, 학습 곡선 `results.png` · `results.csv` 위치) 를 더 적는다.

### 3. `sim_adapt/compare_v2.py` (domain_gap/compare.py 사본)

- 입력: `--weights 경로` (v1 · v2 아무거나), `--mode domestic|export`, 실사 · 시뮬 yaml (기본 위 시험셋).
- 이미지별로 정답 · 예측 클래스를 `target_map` 으로 대상/비대상 바꾼 뒤 compare.py 와 같은 3×3 매칭 · 부트스트랩 CI · 판정 (gap_stats 재사용, 수정 없음).
- 추가로 v2 모델이면 도메인별 7×7 단계 혼동 (+배경 · 놓침).
- 출력: `~/strawberry_ml/metrics/domain_gap_v2/<모델 이름>_<모드>_<시각>/` — compare.py 와 같은 파일 구성(summary.json, per_image.csv 등) + `stage_confusion.json`, `meta.json`(weights, kind, mode).

### 4. `sim_adapt/gap_viewer_v2.py` (domain_gap/gap_viewer.py 사본)

- `metrics/domain_gap_v2` 의 실행 목록. 제목 · 요약에 모델 · 모드 · 종류.
- 기존 화면(요약 · 이미지별 · 묶음별)의 "ripe/unripe" 글자를 "대상/비대상" 으로.
- 새 탭 "단계 혼동": stage_confusion.json 의 실사 · 시뮬 7×7 + 단계별 재현율 (v1 모델이면 "v1 모델 — 단계 없음").

### 5. 뷰어 "학습 v2" 탭 (`~/strawberry_ml/evaluation/viewer.py`, 8번째 탭)

```
[select 실행 ▼ select_20261215_1830]                                  [새로고침]
순위 | 모델 | 종류 | 최악 누락 | 최악 오절단 | 내수 누락 실사/시뮬 | 수출 누락 | 내수 오절단 | 수출 오절단 | 포즈 mAP
[모델 ▼] [시험 ▼ 실사|시뮬]
 7×7 단계 혼동 + 재현율                     |  학습 곡선 (run_dir/results.png, 확대 가능)
```

- `~/strawberry_ml/metrics/train_v2/select_*/select.json` 을 읽기만 한다. 모델 · 실행 개수는 파일에서 정해진다.
- 칸 색: 누락률 ≤ 0.10 · 오절단률 ≤ 0.03 초록, 넘으면 빨강, nan 회색 (v1 뷰어 SEL_MISS · SEL_FHR 와 같은 기준).
- 파일 · 필드가 없으면 그 칸만 "없음".
- 판정 로직(색 · 표 만들기)은 PyQt 없는 함수로 분리해 테스트한다.

### 6. 빌드

- 기존 실행 파일을 `strawberry_viewer.bak_20261215` 로 백업, 트러블슈팅 문서와 같은 PyInstaller 명령으로 다시 빌드 (사용자 실행).

## 빌더에게 맡기는 것

- 위젯 배치 세부, 표 열 너비, 그림 확대 방식(기존 뷰어 위젯 재사용 권장).
- compare_v2 의 출력 파일 이름은 gap_viewer 사본이 읽는 이름과 맞추기만 하면 된다.

## 내 결정 (사용자 확인 전 기본값)

- 판별 실패(알 수 없는 클래스 이름)는 그 모델만 건너뛰고 경고, 나머지는 계속.
- `--runs` 패턴 기본값 없음 (명시할 때만).
- 색 기준은 v1 뷰어 기준 재사용 (누락 ≤ 10 %, 오절단 ≤ 3 %).
