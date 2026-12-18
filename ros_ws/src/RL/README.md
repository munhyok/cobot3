# 딸기 수확 HRL (Option-Critic · Isaac Lab · 2PC)

이 문서 하나에 RL 폴더의 문서를 모두 합쳤다 (2026-12-18).
합친 원본: `README.md`, `README_UNIFIED.md`, `README_SHARED_WORKFLOW.md`, `REWARD_README.md`, `PC2_TRAINING_SPEC.md`, `RL_integration/README_V4.md`.

- 설계: `docs/superpowers/specs/2026-12-15-strawberry-hrl-option-critic-design.md`
- 플로우차트: `docs/flowchart/RL/strawberry_hrl_flowchart.md`
- ROS 통합 설계: `docs/flowchart/RL/20261217_integration_RL_설계_플로우차트.md`
- `.npz` 형식: `RL_integration/V4_NPZ_FORMAT.md`, v4 작업 요약: `RL_integration/RL_V4_WORK_SUMMARY.md`

아래 명령은 모두 **사용자가 직접 실행**한다. 출력은 `tee` 로 로그 파일에 남긴다.

## 목차

0. 공통 규칙
1. 설치
2. 테스트
3. 씬 준비
4. 경량 환경 2PC 학습 (`train_option.py` · `train_oc.py`)
5. 시간 제한 중단·재개 유틸리티
6. 보상 정책 · 상태 전이 (경량 `HarvestEnv`)
7. PC2 초기 구현 명세 (`envs/m0609_pc2_env.py`)
8. v4 온실 HRL (환경·학습·평가·`.npz` 내보내기)
9. Isaac Sim 켜고 ROS 런치 실행 (`integration_rl`)

---

## 0. 공통 규칙

| | PC 1 | PC 2 (`IsaacSim11`) |
|---|---|---|
| 저장소 | `~/Desktop/cobot3/ros_ws/src/RL` | `~/cobot3-taewon/ros_ws/src/RL` |
| 로그 폴더 | `~/Desktop/cobot3/logs` | `~/cobot3-taewon/logs` |
| 맡는 학습 | `observe` → `approach` 사전학습 → 상위 `named` OC (`--mode named --pc 1`) | `push` → `retract` 사전학습 → 상위 `pure` OC 비교 (`--mode pure --num_options 2, 4 --pc 2`) |

- **공유 코드 위치**: `~/shared/strawberry_hrl/RL` / **체크포인트 공유 폴더 (`RL_SHARED_DIR`)**: `~/shared/strawberry_hrl`
1. **학습 셸에서는 ROS 를 source 하지 않는다.** (`source /opt/ros/...`, `source install/setup.bash` 금지)
   `RL/deps/` 의 복사본(`strawberry_harvest` 등)이 ROS 워크스페이스의 같은 이름 패키지와 겹친다.
   ROS 를 source 한 터미널이면 새 터미널을 연다.
2. **공유폴더 직접 실행 금지**: `envs/scene_cfg.py` 가 저장소 상위의 `isaac_ws/.../M0609/robot/*.usd` 를 참조하므로,
   `~/shared/strawberry_hrl/RL` 은 코드 공유 창고로만 쓰고 **각자 저장소(위 표)로 동기화한 뒤 실행**한다 (4-2절).
3. **체크포인트 덮어쓰기 금지**: 체크포인트 이름은 `pc{1|2}_{option}_seed{n}`. `RL_SHARED_DIR` 에 같은 이름의 `.pt` 가 있으면
   완료 시 `FileExistsError` 가 난다. 새로 시작할 때는 기존 `.pt` 를 `backup_old/` 로 옮겨 두거나 `--seed` 를 바꾼다.
4. 코드는 `RL/` 과 `RL/deps/` 를 `sys.path` 앞에 둔다 (`conftest.py`, 각 스크립트).
5. 두 PC 는 같은 git 커밋, 같은 USD 를 쓴다.
6. 명령은 `TERM=xterm` 을 붙여 실행하는 것을 권장한다.

---

## 1. 설치 (PC1·PC2 공통)

전제: Isaac Sim 5.1.0 이 `~/isaacsim` 에 설치되어 있다 (바이너리 설치).

### 1-1. Isaac Lab 2.3 계열 clone

Isaac Sim 5.1.0 과 호환되는 Isaac Lab 태그를 **설치 전에 직접 확인**한다
(Isaac Lab 릴리스 노트 / `docs/source/setup/installation` 의 호환 표). 아래 `v2.3.0` 은 예시다.

```bash
cd ~
git clone https://github.com/isaac-sim/IsaacLab.git
cd ~/IsaacLab
git tag -l 'v2.3*'          # 사용할 태그 확인
git checkout v2.3.0         # ← 확인한 태그로 바꾼다
ln -s ~/isaacsim _isaac_sim # Isaac Lab 이 바이너리 Isaac Sim 을 찾는 링크
```

### 1-2. Isaac Lab + RSL-RL 설치

PC1:

```bash
cd ~/IsaacLab && ./isaaclab.sh --install rsl_rl 2>&1 | tee ~/Desktop/cobot3/logs/rl_isaaclab_install_pc1.log
```

PC2:

```bash
cd ~/IsaacLab && ./isaaclab.sh --install rsl_rl 2>&1 | tee ~/cobot3-taewon/logs/rl_isaaclab_install_pc2.log
```

설치 확인 (짧음):

```bash
cd ~/IsaacLab && ./isaaclab.sh -p -c "import isaaclab, rsl_rl; print('isaaclab', isaaclab.__file__)"
```

### 1-3. pytest (Isaac Sim 파이썬, 1회)

```bash
~/isaacsim/python.sh -m pip install pytest 2>&1 | tee ~/Desktop/cobot3/logs/rl_pip_pytest.log
```

### 1-4. 공유 폴더 `RL_SHARED_DIR`

두 PC 가 옵션 체크포인트(`.pt`)를 주고받는 폴더. 학습 셸마다 설정한다 (셸 시작 파일은 고치지 않는다).
`checkpoints/` 와 같은 경로를 지정하면 학습 종료 시 `export_checkpoint()` 에서 `FileExistsError` 가 발생하므로, 반드시 **별도 경로**(`~/shared/strawberry_hrl`)를 지정한다.

```bash
mkdir -p ~/shared/strawberry_hrl
export RL_SHARED_DIR=~/shared/strawberry_hrl
```

---

## 2. 테스트 (Part A, Isaac Lab 불필요)

시간 제한·재개 유틸리티(`hrl_harvest/train_utils.py`) 테스트(`tests/test_train_utils.py`)를 포함한 단위 테스트.
테스트 수는 원본 문서마다 다르게 적혀 있었다 (94개, 97개, v4 기준 130 통과 · 2 실패 — 8-4절).

```bash
cd ~/Desktop/cobot3/ros_ws/src/RL && ~/isaacsim/python.sh -m pytest tests/ -q      # PC 1
cd ~/cobot3-taewon/ros_ws/src/RL && ~/isaacsim/python.sh -m pytest tests/ -q       # PC 2
```

---

## 3. 씬 준비: 에셋 추출 + 줄기 측정 + 합성 탄성 체인 생성 (각 PC 에서 1회)

1. `envs/extract_final_test_assets.py` 로 `world/integration/final_test.usd` 에서 `MiR250 + 4개 아웃리거 + 페데스탈`(`mir250_pedestal.usd`)을 추출하고, `final_test_c70.usd`·`c80.usd`·`c90.usd` 에서 실제 딸기(`real_berry_c70/c80/c90.usd`, 꼭지 `+Z` 정렬)를 추출한다.
2. `envs/berry_chain.py` 로 `final_test_c70.usd` 에서 줄기 길이·기울기 p5/p95 를 재서 `configs/berry_stats.yaml` 의 `stem:` 에 쓰고, 그 범위로 체인 변형 32개를 `assets/berry_chain_000~031.usd` 에 만든다.
3. `envs/scene_cfg.py` 는 실제 `1.30 m` 통로 작업 간격(`BED_FRONT_X = 0.65 m`, `BED_TOP_Z = 0.45 m`)에 맞춰 정적 충돌 벽(`CuboidCfg`)을 배치한다.

에셋은 각 PC 의 저장소 경로(`~/Desktop/cobot3/world/...` 또는 `~/cobot3-taewon/world/...`) 기준으로 만든다.

```bash
# PC 1
cd ~/Desktop/cobot3/ros_ws/src/RL
~/isaacsim/python.sh envs/extract_final_test_assets.py
~/isaacsim/python.sh envs/berry_chain.py --measure ~/Desktop/cobot3/world/integration/final_test_c70.usd --build 32 2>&1 | tee ~/Desktop/cobot3/logs/rl_berry_chain.log

# PC 2
cd ~/cobot3-taewon/ros_ws/src/RL
~/isaacsim/python.sh envs/extract_final_test_assets.py
~/isaacsim/python.sh envs/berry_chain.py --measure ~/cobot3-taewon/world/integration/final_test_c70.usd --build 32 2>&1 | tee ~/cobot3-taewon/logs/rl_berry_chain.log
```

확인: 로그의 `측정: 딸기 N개, 사용 M개`, `configs/berry_stats.yaml` 의 `stem: {length, tilt_deg}`, `ls assets/` 에 32개.

측정값 점검: 로그의 `stem = {'length': (p5, p95), 'tilt_deg': (p5, p95)}` 를 본다. 측정은 꽃받침 위 원뿔(반각 35°)·0.12 m 안의
가장 먼 Stalk 정점까지라는 근사라서, 화방 공유 화방대를 따라가면 길이 p95 가 상한 0.12 m 에 가까워질 수 있다.
p95 가 0.12 m 근처이거나 기울기가 비정상적이면 체인을 만들기 전에 알린다 (`assets/` 는 다시 만들 수 있다).

---

## 4. 경량 환경 2PC 학습 (`scripts/train_option.py`, `scripts/train_oc.py`)

### 4-0. 환경 스모크

```bash
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option push --pc 2 --seed 0 --num_envs 16 --max_iterations 1 --headless
# --option observe|push|approach|retract, --pc 1|2 로 바꿔 반복
```

### 4-1. 구버전 체크포인트 · 로그 정리 (PC 2 에서 1회)

이전 환경에서 생성된 구버전 `.pt` 와 `resume`/로그를 정리해 덮어쓰기 오류와 TensorBoard 그래프 혼선을 방지한다.

```bash
# [PC 2] 공유폴더 구버전 .pt 백업
mkdir -p ~/shared/strawberry_hrl/backup_old
mv ~/shared/strawberry_hrl/*.pt ~/shared/strawberry_hrl/backup_old/ 2>/dev/null || true

# [PC 2] 로컬 구버전 resume 파일 및 TensorBoard 로그 정리
rm -f ~/cobot3-taewon/ros_ws/src/RL/checkpoints/pc2_*_resume.pt
rm -rf ~/cobot3-taewon/ros_ws/src/RL/logs/pc2_*
```

### 4-2. PC 1 코드 동기화 및 에셋 경로 맞춤 (PC 1 에서 1회)

공유폴더(`~/shared/strawberry_hrl/RL`)의 최신 코드를 PC 1 저장소로 복사하고, PC 1 경로(`~/Desktop/cobot3/world/...`) 기준으로 USD 에셋과 32종 탄성 줄기 체인을 1회 재생성한다.

```bash
# [PC 1] 최신 코드 동기화 (checkpoints, logs, assets 제외)
rsync -av --exclude='checkpoints' --exclude='logs' --exclude='assets' --exclude='__pycache__' \
  ~/shared/strawberry_hrl/RL/ ~/Desktop/cobot3/ros_ws/src/RL/

# [PC 1] 구버전 resume/로그 정리
rm -f ~/Desktop/cobot3/ros_ws/src/RL/checkpoints/pc1_*_resume.pt
rm -rf ~/Desktop/cobot3/ros_ws/src/RL/logs/pc1_*

# [PC 1] PC 1 경로 기준 USD 에셋 & 32종 줄기 체인 1회 생성
cd ~/Desktop/cobot3/ros_ws/src/RL
~/isaacsim/python.sh envs/extract_final_test_assets.py
~/isaacsim/python.sh envs/berry_chain.py --measure ~/Desktop/cobot3/world/integration/final_test_c70.usd --build 32

# [PC 1] 단위 테스트 확인
~/isaacsim/python.sh -m pytest tests/ -q
```

### 4-3. 1단계 — 하위 옵션 사전학습 (PC 1 · PC 2 동시 진행)

#### ▶ PC 1 (`observe` → `approach`)

```bash
cd ~/Desktop/cobot3/ros_ws/src/RL
export RL_SHARED_DIR="$HOME/shared/strawberry_hrl"

mountpoint -q "$RL_SHARED_DIR" || {
  echo "공유 폴더가 마운트되지 않았습니다: $RL_SHARED_DIR"
  exit 1
}

mkdir -p ~/Desktop/cobot3/logs
set -o pipefail

for option in observe approach; do
  TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py \
    --option "$option" --pc 1 --seed 0 --num_envs 256 --headless \
    2>&1 | tee "$HOME/Desktop/cobot3/logs/rl_train_pc1_${option}_seed0.log" || exit 1
done
```

- 완료 시 자동 저장: `$RL_SHARED_DIR/pc1_observe_seed0.pt`, `$RL_SHARED_DIR/pc1_approach_seed0.pt`

#### ▶ PC 2 (`push` → `retract`)

공유폴더에 기존 `pc2_push_seed0.pt` / `pc2_retract_seed0.pt` 가 있으면 덮어쓰기 방지로 오류가 나므로, 새로 돌릴 때는 미리 비우거나(4-1절) `--seed 1` 로 바꾼다.

```bash
cd ~/cobot3-taewon/ros_ws/src/RL
export RL_SHARED_DIR="$HOME/shared/strawberry_hrl"

mkdir -p "$RL_SHARED_DIR" ~/cobot3-taewon/logs
set -o pipefail

for option in push retract; do
  TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py \
    --option "$option" --pc 2 --seed 0 --num_envs 256 --headless \
    2>&1 | tee "$HOME/cobot3-taewon/logs/rl_train_pc2_${option}_seed0.log" || exit 1
done
```

- 완료 시 자동 저장: `$RL_SHARED_DIR/pc2_push_seed0.pt`, `$RL_SHARED_DIR/pc2_retract_seed0.pt`
- 최고 보상 모델은 `checkpoints/{run_name}.pt`, 중단 재개용 상태는 `checkpoints/{run_name}_resume.pt`(10 iteration 마다 및 종료 시)에 저장된다.

### 4-4. 2단계 — 상위 Option-Critic 학습 (PC 1 · PC 2 동시 진행)

#### ▶ PC 1 (`--mode named`, 기본안: 옵션 고정 + VG · 최종 모델용)

> **선행 조건**: 4-3절이 모두 끝나 `$RL_SHARED_DIR` 에 4개 옵션 체크포인트(`pc1_observe`, `pc1_approach`, `pc2_push`, `pc2_retract`)가 모두 모여 있어야 한다.

```bash
cd ~/Desktop/cobot3/ros_ws/src/RL
export RL_SHARED_DIR="$HOME/shared/strawberry_hrl"

# 4개 옵션 체크포인트 존재 확인
for f in pc1_observe_seed0.pt pc1_approach_seed0.pt pc2_push_seed0.pt pc2_retract_seed0.pt; do
  test -f "$RL_SHARED_DIR/$f" || { echo "누락된 체크포인트: $RL_SHARED_DIR/$f"; exit 1; }
done

TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc.py \
  --mode named --pc 1 --seed 0 --headless \
  2>&1 | tee "$HOME/Desktop/cobot3/logs/rl_train_pc1_oc_named_seed0.log"
```

- 완료 시 자동 저장: `$RL_SHARED_DIR/pc1_oc_named_seed0.pt`

#### ▶ PC 2 (`--mode pure`, 비교 대조군: 2옵션 · 4옵션)

> PC 1 완료를 기다리지 않고 4-3절 종료 직후 바로 실행할 수 있다.

```bash
cd ~/cobot3-taewon/ros_ws/src/RL
export RL_SHARED_DIR="$HOME/shared/strawberry_hrl"

for n_opt in 2 4; do
  TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc.py \
    --mode pure --num_options "$n_opt" --pc 2 --seed 0 --headless \
    2>&1 | tee "$HOME/cobot3-taewon/logs/rl_train_pc2_oc_pure${n_opt}_seed0.log" || exit 1
done
```

- 완료 시 자동 저장: `$RL_SHARED_DIR/pc2_oc_pure2_seed0.pt`, `$RL_SHARED_DIR/pc2_oc_pure4_seed0.pt`

### 4-5. 중단 시 재개 (`--resume`) 및 TensorBoard 모니터링

`train_option.py` 와 `train_oc.py` 모두 **10 iteration 마다 및 종료 시** `checkpoints/{run_name}_resume.pt` 를 자동 저장한다. 중단된 경우 기존 명령 뒤에 `--resume` 만 붙이면 멈춘 다음 iteration 부터 이어서 실행된다.

```bash
# [PC 1] 중단된 옵션 또는 named OC 재개
cd ~/Desktop/cobot3/ros_ws/src/RL
export RL_SHARED_DIR="$HOME/shared/strawberry_hrl"
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option observe --pc 1 --seed 0 --num_envs 256 --headless --resume
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option approach --pc 1 --seed 0 --num_envs 256 --headless --resume
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc.py --mode named --pc 1 --seed 0 --headless --resume

# [PC 2] 중단된 옵션 또는 pure OC 재개
cd ~/cobot3-taewon/ros_ws/src/RL
export RL_SHARED_DIR="$HOME/shared/strawberry_hrl"
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option push --pc 2 --seed 0 --num_envs 256 --headless --resume
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option retract --pc 2 --seed 0 --num_envs 256 --headless --resume
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc.py --mode pure --num_options 2 --pc 2 --seed 0 --headless --resume
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc.py --mode pure --num_options 4 --pc 2 --seed 0 --headless --resume
```

TensorBoard (별도 터미널):

```bash
# [PC 1] 로컬 + PC 2 브라우저 원격 접속 허용 (http://<PC1_IP>:6007)
~/isaacsim/python.sh -m tensorboard.main --logdir ~/Desktop/cobot3/ros_ws/src/RL/logs --bind_all --port 6007

# [PC 2] 로컬 확인 (http://localhost:6006)
~/isaacsim/python.sh -m tensorboard.main --logdir ~/cobot3-taewon/ros_ws/src/RL/logs --port 6006
```

### 4-6. 평가 (추후 구현 예정: Task 11)

```bash
~/isaacsim/python.sh scripts/extract_layouts.py
~/IsaacLab/isaaclab.sh -p scripts/evaluate.py --policy v2 --maps c40 c50 c60 c70 c80 c90 --seeds 1000-1099 --headless
~/IsaacLab/isaaclab.sh -p scripts/evaluate.py --policy <체크포인트.pt> --maps c40 c50 c60 c70 c80 c90 --seeds 1000-1099 --headless
```

`extract_layouts.py` · `evaluate.py` 는 아직 미구현 상태이며 Task 11 구현 시 반영한다.
(v4 온실 환경의 평가는 8절 `eval_v4.py` 를 쓴다.)

### 4-7. 학습 완료 후 다음 단계 (평가 · ROS 2 연동 · E2E 검증)

1. **정량 평가 및 최종 모델 선발 (Task 11)**:
   - `scripts/extract_layouts.py`, `scripts/evaluate.py` 구현 후 동일 고정 시드(`seed=1000~1099`, `c40 ~ c90`)에서 `v2 규칙 기반` vs `pc1_oc_named_seed0.pt` vs `pc2_oc_pure2/4_seed0.pt` 비교 평가 → 최종 `.pt` 1종 선발
2. **ROS 2 수확 파이프라인 연동**:
   - 두 PC 간 `ROS_DOMAIN_ID` 통일 후, ROS 2 수확 노드에 최종 정책 연결 (`RL` 추론 + 잡기/절단 휴리스틱 + `Rule-based IK` 상자 적재) → 실제 연동은 9절 (`integration_rl`, v4 `.npz`)
3. **전체 E2E 통합 테스트 (`final_test_c70/c80/c90.usd`)**:
   - `MiR250 주행 → 아웃리거 전개 → D455 인식 → HRL 수확 → 상자 적재` 전 구간 시뮬레이션 검증 및 발표 자료 정리

---

## 5. 시간 제한 중단·재개 유틸리티 (`hrl_harvest/train_utils.py`)

RSL-RL `runner` 를 지정 시간(`time_limit_hours`)까지만 학습하고 체크포인트를 저장한 뒤, 나중에 같은 체크포인트에서 이어서(`resume=True`) 학습할 때 `train_with_time_limit()` 를 사용한다.

```python
from hrl_harvest.train_utils import train_with_time_limit

# 1) 최초 실행: 최대 2시간 학습 후 checkpoint_path 에 저장
completed = train_with_time_limit(
    runner,
    max_iterations=300,
    checkpoint_path="checkpoints/run.pt",
    time_limit_hours=2.0,
    resume=False,
)

# 2) 이어서 학습: 같은 checkpoint_path 를 불러와 계속 학습
completed = train_with_time_limit(
    runner,
    max_iterations=300,
    checkpoint_path="checkpoints/run.pt",
    time_limit_hours=2.0,
    resume=True,
)
```

- `time_limit_hours=None` 이면 시간 제한 없이 `max_iterations` 만큼 실행 후 저장한다.
- 시간 만료, 정상 종료, 예외(`KeyboardInterrupt` 등) 모두 `finally:` 에서 `checkpoint_path` 에 저장된다.
- 단위 테스트: `tests/test_train_utils.py` (`~/isaacsim/python.sh -m pytest tests/test_train_utils.py -q`)

---

## 6. 보상 정책 · 상태 전이 플로우차트 (경량 `HarvestEnv`)

> 기준 코드: `envs/harvest_env.py`, `hrl_harvest/rewards.py`, `hrl_harvest/env_logic.py`, `configs/hrl.yaml`, `scripts/train_oc.py`

---

### 6-1. 전체 구조 요약 (공통 제약 & 환경 기준)

- **카메라·그리퍼 정렬**: `HARVEST_ROLL_DEG = 0.0`, `TCP_OFFSET = 0.244 m`, `CAM_OFFSET = (-0.0115, 0.0450, 0.0526) m`
  - 리셋 기준 카메라 높이 여유 `cam_above = z_cam - z_tcp ≈ +0.0450 m`
- **작업 거리 · 줄기 고정점**: `BED_FRONT_X = 0.65 m`, `CHAIN_ANCHOR = (0.56, 0.0, 0.45) m` (최대 기울기 `35°` 줄기도 충돌 벽과 겹치지 않도록 벽 앞 `9 cm` 고정)
- **전 구간 하드 제약 (`camera_below_penalty`)**:
  - 모든 모드에서 `cam_above < min_camera_above (0.02 m)`이면 **`-5.0` 벌점**과 함께 **즉시 종료(`terminated = True`)**

---

### 6-1-1. 보상 점수 책정표 및 관계 · 구조

| 구분 | 스텝 유도 보상 (매 스텝) | 접촉 · 호출 · 실패 벌점 | 성공 보상 (종료 시) |
| :--- | :--- | :--- | :--- |
| **전 모드 공통** | — | 카메라-위 위반(`cam_above < 0.02 m`): **`-5.0`** + 즉시 종료 | — |
| **`observe` (`O0`)** | 미촬영 대기: **`-0.01`** | 위반 촬영(`viol != 0`): **`-3.0`** (종료) | 유효 촬영(`viol == 0`): **`+3.0 - obstacle_err`** |
| **`push` (`O1`)** | `0.7*(0.5*r_dist - 0.5*occ) + 0.3*r_pose` (`[-1.0, 0.0]`) | 목표 접촉(`dist < 2 cm`): **`-0.5 / step`** | 통로 확보(`occ <= 0`): **`+5.0`** |
| **`approach` (`O2`)** | `0.7*r_dist + 0.3*r_pose` (`[-1.0, 0.0]`) | 장애물 접촉(`gap < 2 cm`): **`-0.5 / step`** | `dist<=1 cm` & `yaw<=10°`: **`+5.0`** |
| **`retract` (`O3`)** | `-0.2 - 0.8*clamp(dist_to_safe/0.15)` (`[-1.0, -0.2]`) | 장애물 접촉 **`-0.5 / step`**, 낙하 **`-1.0`** | 안전구역(`x <= 0.50 m`): **`+5.0`** |
| **`oc` (상위)** | 시간 비용 **`-0.005`** | 옵션 전환: `observe` **`-0.05`**, `push` **`-0.05`**, `approach` **`0.0`**<br/>실패 종료(시간초과/위반): **`-1.0`** | 최종 수확 완료(`safe`): **`+5.0`** |

```text
[매 스텝]  연속 거리/진행 유도 [-1.0 ~ 0.0]   ──▶  방향 가이드 (가까워질수록 감점 감소)
                │
                ├─ (-) 접촉/낙하/전환 벌점     ──▶  목표·장애물 충돌 및 불필요한 옵션 호출 억제
                ├─ (-) 카메라-위 위반 (-5.0)   ──▶  전 구간 최우선 하드 제약 (모든 성공 보상 상쇄 + 종료)
                ▼
[종료 스텝] (+) 성공 보너스 (+3.0 또는 +5.0) ──▶  시간 끌기·조기 자살 역설 방지 (빠른 성공이 최대 이득)
```

- **보상 역설(Reward Hacking) 차단 관계**:
  - **`observe`**: 위반 촬영(`-3.0`) < 180스텝 대기(`-1.80`) < 유효 촬영(`+3.0`) 순서라 "1스텝 오촬영 자살"보다 정직하게 거리를 맞춰 찍는 쪽이 항상 유리합니다.
  - **`push` / `approach` / `retract`**: 실패·시간 끌기는 매 스텝 음수가 누적되고, 성공 시 **`+5.0`**을 받아야만 에피소드 총점이 양수로 전환됩니다.
  - **`oc` (상위 선택)**: `approach` 호출 비용(`0.0`) < `observe`/`push` 호출 비용(`-0.05`)이므로, **안 가려진 딸기는 바로 `approach`**하고 **정말 가려졌을 때만 `push`·`observe`를 쓰도록** 계층적 우선순위가 형성됩니다.

---

### 6-2. 모드별 보상 점수 정책 상세

#### 6-2.1 `observe` (`O0` 인식 — PC 1)
목표: 유효 촬영 조건(`violations == 0`)을 만족하는 위치·자세·속도로 이동한 뒤 촬영 트리거(`act[4] > 0`)를 눌러 장애물 스냅샷 오차를 최소화

- **유효 촬영 조건 (`violations == 0`)**:
  1. 카메라-목표 거리 `0.25 m (d_min) <= dist <= 1.0 m (d_max)`
  2. 목표가 시야각 내 (`angle <= 0.30 rad`)
  3. 카메라 시선(LoS) 비가림 (`los_blocked == False`)
  4. `cam_above >= 0.02 m`
  5. 관절 한계 여유 (`soft_joint_pos_limits` 내 `0.02 rad` 이상)
  6. 정지 촬영 (`ee_speed <= 0.02 m/s`)
- **보상 수식 (`reward_observe`)**:
  - 미촬영 스텝: **`-0.01 / step`** (`observe_step_cost`)
  - 유효 촬영 (`captured & violations == 0`): **`+3.0 - obstacle_err`** (즉시 성공 종료)
  - 위반 촬영 (`captured & violations != 0`): **`-3.0`** (즉시 종료)
  - 카메라-위 위반: 추가 **`-5.0`** (즉시 종료)
- **설계 의도**: 180스텝 대기(`-1.80`)보다 오촬영(`-3.0`)이 더 불리하므로, 1스텝 만에 아무 데서나 찍고 끝내는 Reward Hacking을 방지하고 유효 거리·속도 정렬을 유도합니다.

---

#### 6-2.2 `push` (`O1` 밀어내기 — PC 1 · PC 2)
목표: 목표 딸기(`tgt`)를 건드리지 않고 접근 통로(`pre -> tgt`) 안의 방해 딸기·줄기를 통로 밖(`occupancy <= 0.0`)으로 밀어내기

- **보상 수식 (`reward_push`)**:
  - 거리 유도 `r_dist = -clamp((0.04 - d_obs_to_tgt) / 0.04, 0.0, 1.0)` (`4.0 cm` 이상 밀어내도 추가 감점 없음)
  - 통로 점유 반영 `r_p = 0.5 * r_dist - 0.5 * occupancy` (`occupancy ∈ [0, 1]`)
  - 자세 페널티 `r_pose`: `|yaw_err| <= 10°`이면 `0.0`, 초과 시 `-clamp(|yaw_err| / 90°, 0.0, 1.0)`
  - 기본 스텝 보상: **`0.7 * r_p + 0.3 * r_pose`** (`[-1.0, 0.0]`)
  - 목표 딸기 접촉 벌점: `dist(tcp, tgt) < 0.02 m`일 때 **`-0.5 / step`**
  - **성공 보너스**: `occupancy <= 0.0` 달성 시 **`+5.0`** (성공 종료)
  - 카메라-위 위반: 추가 **`-5.0`** (즉시 종료)

---

#### 6-2.3 `approach` (`O2` 접근 — PC 1)
목표: 주변 장애물과 부딪히지 않고 목표 파지점까지 위치 오차 `<= 1 cm`, 자세 오차 `<= 10°`로 접근

- **보상 수식 (`reward_approach`)**:
  - 거리 유도 `r_dist`: `dist <= 0.01 m`이면 `0.0`, 아니면 `-clamp(dist / 0.15, 0.0, 1.0)`
  - 자세 페널티 `r_pose`: `|yaw_err| <= 10°`이면 `0.0`, 초과 시 `-clamp(|yaw_err| / 90°, 0.0, 1.0)`
  - 기본 스텝 보상: **`0.7 * r_dist + 0.3 * r_pose`** (`[-1.0, 0.0]`)
  - 주변 장애물 접촉 벌점: `min_dist(tcp, obst) < 0.02 m`일 때 **`-0.5 / step`**
  - **성공 보너스**: `dist <= 0.01 m` & `|yaw_err| <= 10°` 동시 달성 시 **`+5.0`** (성공 종료)
  - 카메라-위 위반: 추가 **`-5.0`** (즉시 종료)

---

#### 6-2.4 `retract` (`O3` 회수 — PC 1 · PC 2)
목표: 절단 후 파지한 딸기를 떨어뜨리지 않고 주변 줄기·장애물을 피해 베드 앞 안전구역(`x <= 0.65 - 0.15 = 0.50 m`)까지 안전 탈출

- **보상 수식 (`reward_retract`)**:
  - 진행 유도 `prog = -0.2 - 0.8 * clamp(dist_to_safe / 0.15, 0.0, 1.0)` (`dist_to_safe = max(tgt_x - 0.50, 0.0)`)
  - 주변 줄기·장애물 접촉 벌점: `min_dist(tcp, obst) < 0.02 m`일 때 **`-0.5 / step`**
  - 파지 낙하 벌점 (`dropped == True`): **`-1.0`**
  - **성공 보너스**: 안전구역 진입(`in_safe_zone == True`) 시 **`+5.0`** (성공 종료)
  - 카메라-위 위반: 추가 **`-5.0`** (즉시 종료)

---

#### 6-2.5 `oc` (상위 Option-Critic — `named` · `pure`)
목표: 상황(가림 등급 `grade0`, 스냅샷 신선도)에 맞춰 최소 비용으로 옵션을 전환·선택해 최종 수확(`in_safe_zone`) 완료

- **매 스텝 보상**:
  - 기본 시간 비용: **`-0.005 / step`** (아무것도 안 하고 버티는 시간 끌기 방지)
  - 옵션 전환 호출 비용 (`OPTION_CALL_COST`, `OC_HIGH`에서 옵션 변경 시 1회 차감):
    - `observe`: **`-0.05`**
    - `push`: **`-0.05`**
    - `approach`: **`0.0`**
  - 카메라-위 위반: 추가 **`-5.0`** (즉시 종료)
- **종료 보상 (`reward_high`)**:
  - 수확 성공(`safe == True`): **`+5.0`** (호출·카메라 비용 차감 후)
  - 실패 종료(시간 초과 또는 카메라 위반): **`-1.0`** (호출·카메라 비용 차감 후)
- **VG (Vision-Guided) 스케줄 (`named` 모드)**:
  - 초기에는 규칙 판정(`rule_option`: 기구학 불가 `SKIP` → 관측 오래됨 `OBSERVE` → 가림 중/강 `PUSH` → 그 외 `APPROACH`) 비율을 높게 두고, 학습 성공률(`ema_sr ∈ [0, 1]`)과 iteration에 따라 `vg_ratio`를 점진적으로 낮춰 학습된 상위 정책으로 이양

---

### 6-3. 전체 보상 · 상태 전이 플로우차트

```mermaid
flowchart TD
    START(["에피소드 리셋<br/>목표·장애물(tilt_quat 보존) 스폰<br/>cam_above = +0.045 m"]) --> CHECK_CAM{"전 구간 하드 제약<br/>cam_above < 0.02 m?"}

    CHECK_CAM -- "예 (위반)" --> PEN_CAM["-5.0 벌점 + 즉시 종료<br/>(terminated = True)"]
    CHECK_CAM -- "아니오 (정상)" --> MODE{"실행 모드 선택"}

    MODE -- "하위 옵션 사전학습<br/>(train_option.py)" --> SUB_OPT{"옵션 종류"}
    SUB_OPT -- "observe (O0)" --> OBS_STEP["미촬영: -0.01/step<br/>위반 촬영: -3.0 (종료)<br/>유효 촬영: +3.0 - err (성공)"]
    SUB_OPT -- "push (O1)" --> PUSH_STEP["통로 점유·거리 연속 보상 [-1, 0]<br/>목표 접촉 -0.5/step<br/>occ <= 0 달성 시 +5.0 (성공)"]
    SUB_OPT -- "approach (O2)" --> APPR_STEP["거리·자세 연속 보상 [-1, 0]<br/>장애물 접촉 -0.5/step<br/>dist<=1cm & yaw<=10deg 시 +5.0 (성공)"]
    SUB_OPT -- "retract (O3)" --> RET_STEP["안전구역 거리 연속 보상 [-1, -0.2]<br/>장애물 접촉 -0.5/step<br/>x <= 0.50m 진입 시 +5.0 (성공)"]

    MODE -- "상위 Option-Critic<br/>(train_oc.py)" --> OC_HIGH["OC_HIGH: 상위 정책 옵션 선택<br/>스텝 -0.005 + 전환비용(obs/push -0.05)"]
    OC_HIGH --> OC_VG{"named 모드 &<br/>VG 비율 해당?"}
    OC_VG -- "예" --> RULE["규칙 옵션(rule_option) 강제"]
    OC_VG -- "아니오" --> POLICY["학습된 상위 정책(π_Ω) 선택"]

    RULE --> EXEC["선택 옵션 실행<br/>(observe / push / approach)"]
    POLICY --> EXEC
    EXEC --> APPR_OK{"접근 성공?<br/>(approach_ok)"}
    APPR_OK -- "아니오" --> OC_HIGH
    APPR_OK -- "예" --> OC_CUT["OC_CUT: 잡기·절단 시퀀스<br/>1.06 rad(0.2s) -> 1.165 rad"]
    OC_CUT --> CUT_RES{"절단 판정<br/>finger >= 1.130 rad?"}
    CUT_RES -- "실패" --> OC_HIGH
    CUT_RES -- "성공 (held=True)" --> OC_RET["OC_RETRACT: 회수 실행<br/>(named=고정 retract actor / pure=상위 계속)"]
    OC_RET --> SAFE_CHK{"안전구역 진입?<br/>(x <= 0.50 m)"}
    SAFE_CHK -- "도달 (성공)" --> OC_WIN["종료 보상 +5.0<br/>ema_sr 갱신"]
    SAFE_CHK -- "시간 초과" --> OC_FAIL["종료 보상 -1.0<br/>ema_sr 갱신"]
```

---

## 7. PC2 초기 구현 명세 (`O1 밀어내기` · `O3 회수` · `PPOC`)

> 이 명세를 구현한 코드: `envs/m0609_pc2_env.py`. 상태 36차원·행동 4차원은 이 초기 명세 기준이며, v4(8절)는 관측 40차원·행동 5차원이다.

> **상위 설계서**: `docs/superpowers/specs/2026-12-15-strawberry-hrl-option-critic-design.md`  
> **플로우차트**: `docs/flowchart/RL/strawberry_hrl_flowchart.md`  
> **담당**: PC 2 (`O1 밀어내기` 사전학습 → `O3 회수` 사전학습 → `.pt` 공유 → 상위 PPOC 변형 & 순수 OC 비교)

---

### 7-1. 플랫폼 · 환경 · 도구 설정
* **플랫폼**: Isaac Lab `v2.3.2` (Isaac Sim `5.1.0`), `DirectRLEnv` GPU 텐서 병렬 (`num_envs = 256 ~ 512`, `env_spacing = 2.5 m`)
* **로봇**: 고정 베이스 `M0609` (`z = 0.5543 m`) + 커스텀 그리퍼 (`m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd`)
* **IK 컨트롤러**: Isaac Lab `DifferentialIKController` (GPU 일괄 Jacobian IK, Pitch·Roll 수평 고정 + `Δyaw`)
* **물리 씬 (합성 탄성 체인)**:
  * 베드 프레임 AABB + 목표 딸기 1개 + 장애물 딸기·줄기 `0 ~ 3개` (탄성 조인트 + 질량/강성/감쇠 적용)
  * `O1`: 목표 앞 ROI(반경 `0.05 m`) 가림(약/중/강) 랜덤 배치
  * `O3`: 절단 직후 상태(딸기 파지 유지, `finger_joint = 1.15 rad`)에서 시작해 베드 밖 안전 구역 탈출

---

### 7-2. 상태 공간 (State Space — `36차원` GPU Tensor, `m0609_base` 기준)
| 인덱스 | 항목 | 차원 | 정규화 / 설명 |
| :---: | :--- | :---: | :--- |
| `0 ~ 5` | 관절 각도 `q` | 6 | `q_rad / π` (`[-1, 1]`) |
| `6 ~ 11` | 관절 속도 `dq` | 6 | `clip(dq_rad_s / 3.0, -1, 1)` |
| `12 ~ 14` | 목표 상대 위치 `rel_goal` | 3 | `O1`: `target_pos - tcp_pos` / `O3`: `safe_retract_pos - tcp_pos` (m) |
| `15 ~ 16` | Yaw 오차 `yaw_err` | 2 | `[sin(ψ_err), cos(ψ_err)]` |
| `17 ~ 28` | 최근접 장애물 3개 | 12 | 가까운 3개 × `(rel_x, rel_y, rel_z, d_surf)` (m) |
| `29 ~ 32` | 직전 행동 `prev_action` | 4 | `(Δx, Δy, Δz, Δyaw)` (`[-1, 1]`) |
| `33` | 파지 여부 `is_holding` | 1 | `0.0` (`O1`) / `1.0` (`O3`) |
| `34` | 카메라 높이 여유 `cam_z_clear` | 1 | `clip((z_cam - z_gripper) / 0.10, -1, 1)` (전 구간 `>= 0.02 m` 감시) |
| `35` | ROI 가림 / 안전구역 플래그 | 1 | `O1`: ROI 내 가림 비율 `[0, 1]` / `O3`: `in_safe_zone` (`0/1`) |

---

### 7-3. 행동 공간 · 제약
* **행동 (`4차원`, `[-1, 1]`)**: `(Δx, Δy, Δz)` 최대 `5 mm/step`, `Δyaw` 최대 `2 deg/step`
* **에피소드 최대 스텝**: `120 steps`
* **전 구간 하드 제약**:
  1. `z_cam - z_gripper >= 0.02 m` (`min_camera_above_m`): 위반 시 큰 벌점(`-10.0`) + 즉시 종료
  2. 작업공간 클리핑: `z ∈ [0.05, 0.55] m`, `r_xy ∈ [0.32, 0.78] m`, 베드 내부 침투 차단

---

### 7-4. 보상 점수 (Sparse + Shaping)

#### 7-4.1 `O1` 밀어내기 (Obstacle Separation)
* **목표**: 목표 딸기를 치지 않고 방해 딸기·줄기를 목표 기준 **`4.0 ~ 4.5 cm` 이상** 밖으로 밀어내어 ROI를 비우며 자세 `±10°` 유지
* **보상 구성**:
  * 장애물 이격 거리 증가 Shaping: `+10.0 * clip(Δd_obs_to_target, -0.02, 0.02)`
  * 자세 정렬: `-0.05 * min(|ψ_err| / 90°, 1.0)`
  * **성공 보상 (`+10.0`)**: ROI 내 장애물 이격 `>= 0.042 m` & 자세 `|ψ_err| <= 10°` 달성 시 종료
  * **벌점**: 목표 딸기 접촉/밀림(`-1.0/step`), 과도한 속도/충격(`r_gentle`), 카메라-위 위반(`-10.0`, 종료), IK 실패(`-5.0`, 종료), 시간(`-0.02/step`)

#### 7-4.2 `O3` 회수 (Safe Retract)
* **목표**: 절단 후 파지한 딸기를 유지한 채 주변 줄기·장애물·베드와 충돌 없이 베드 밖 안전 구역(`y <= bed_min_y - 0.15 m`, `z >= 0.20 m`)까지 탈출
* **보상 구성**:
  * 안전 구역 탈출 Shaping: `+20.0 * clip(y_prev - y_curr, -0.02, 0.02)`
  * **성공 보상 (`+10.0`)**: 안전 구역 도달 & 파지 유지 시 종료
  * **벌점**: 파지 딸기/그리퍼의 주변 줄기·장애물 접촉(`-1.5/step`), 베드 충돌(`-10.0`, 종료), 카메라-위 위반(`-10.0`, 종료), IK 실패(`-5.0`, 종료), 시간(`-0.02/step`)

---

### 7-5. 정책 · 가치 함수 (GPU PPO)
* **네트워크**: Shared or Split Actor-Critic MLP `[256, 256, 128]`, `ELU`, 정규화 통계(`obs_mean`, `obs_var`)를 `.pt` 체크포인트에 함께 저장
* **학습 하이퍼파라미터**: `γ = 0.99`, `GAE λ = 0.95`, `clip_range = 0.2`, `n_steps = 64`, `n_epochs = 5`, `minibatch_size = 2048`, `lr = 3e-4`, `entropy_coef = 0.005`
* **로그/체크포인트 규칙**: `ros_ws/src/RL/logs/pc2_{task}_s{seed}/`, 최종 `.pt` 저장 후 PC 1과 교환

---

## 8. v4 온실 HRL — 환경·물리·학습 종합 가이드

> 이 절 안에서 "N절"·"N.M절" 은 8-N 절을 뜻한다 (원본 `RL_integration/README_V4.md` 의 번호).

> **핵심 목표**: 실제 3D 9대 온실 월드(`final_test_v3.usd`)에서 가림 처리(`observe` 재관측 + `push` 물리 밀기 + `approach` 접근 + `retract` 회수)를 모두 수행하는 **완성형 Option-Critic(`oc` named) HRL 모델**을 학습·평가하고, ROS 전달용 `.npz`로 내보낸다.

---

### 8-1. 모델 진화 계보 (`v2` → `v3` → `v4`)

| 버전 | 환경 | 정책 구조 | 가림 처리 (`observe`/`push`) | 한계 및 해결 |
|---|---|---|---|---|
| **v2 (경량 OC)** | `HarvestEnv` (단일 베드, `z≈0.35 m`) | Option-Critic (`pi_head`, `beta_head`, `q_head` + 하위 3옵션) | 있음 (경량 환경) | 온실 높이와 11 cm 차이, `train_oc.py`의 `vg` 미적용 버그 |
| **v3 (`v3_isaac`)** | `final_test_v3.usd` 9대 온실 (`z≈0.24 m`) | `approach` 단일 MLP (상위 정책·`push` 제거) | 없음 | `z` 하한 클램프 의존 → `v4` 기준선 seed3 `0.0%` (4절) |
| **v4 (온실 HRL)** | `HarvestV4Env` (9대 온실 + 동적 물리 체인) | **Option-Critic (`oc` named) 전체 복원** | **있음 (실제 물리 밀기 + 재관측)** | `vg` (`extras["rule_option"]`) 정상 적용, 높이·회전·매크로 통합 |

---

### 8-2. 환경 및 물리 설계 (`envs/harvest_v4_env.py`, `V4_CONTRACT.md`)

#### 8-2.1 온실 씬 구성 (`HarvestV4SceneCfg`)
- **온실 배경**: `world/integration/final_test_v3.usd` (`/World/Greenhouse`), 9대 공유 정적 `AssetBase` (`replicate_physics=False`)
- **9대 로봇 배치 (`num_envs=9`)**: 3통로(`Y = -1.92, -0.02, 1.91`) × 3구역(`X = 0.50, 2.50, 4.50`), `side = ±1` (±90° 회전), `FLOOR_TO_M0609_Z = 0.5543 m`
- **동적 물리 체인 (환경당 5개)**:
  - `TargetChain` 1개 + `Obstacle_0..3` 4개 (`berry_chain_*.usd`, `MultiUsdFileCfg(..., random_choice=True)`)
  - 상단 고정점(`fix_root_link=True`)에 매달린 다관절 줄기 + 과실 바디로, USD 내 스프링 강성·감쇠·충돌체가 살아 있어 **그리퍼로 밀면 휘어지고 놓으면 탄성으로 복원**된다.

#### 8-2.2 왜 845개 전체가 아니라 5개만 물리 체인으로 바꾸는가?
1. **온실 정적 딸기 충돌체 = `0개`**: Phase 1 확인 시험 결과 `mapping.json`에 있는 845개 정적 딸기(`완숙 634 + 미숙 211`)는 모양만 있고 `CollisionAPI`가 없어 물리 방해가 없다. (온실 전체의 `CollisionAPI`는 227개이며, 이름에 berry/stem 이 들어간 7개는 모두 `YStation` 설비다. 잎·줄기 덤불에 충돌체가 없는지는 따로 확인하지 않았다.)
2. **연산량 및 안정성**: 845개 전체를 다관절 물리 체인으로 바꾸면 수천 개의 관절이 매 스텝(`120 Hz`) 계산되어 FPS 폭락·VRAM 초과가 발생한다.
3. **하이브리드 시각화**: 로봇 1대가 작업 반경(`~0.72 m`) 내에서 실제로 만지는 5개 위치만 물리 체인으로 대체하고, 그 5개와 **자리가 겹치는 정적 딸기만 `MakeInvisible()`로 숨겨** 화면 이중 겹침을 방지한다. (단, 온실 배경의 정적 잎·줄기 덤불 충돌은 시뮬레이션하지 않음)
   - 숨김은 화면에만 적용된다 (Phase 1 의 숨김 전 [2]·숨김 후 [3] 체인 처짐 수치가 같음). 한 번 숨긴 딸기는 다시 보이지 않으므로, 학습이 길어지면 목표·주변 딸기가 화면에서 점점 사라진다.

#### 8-2.3 좌표계·관측·행동·안전 매크로
- **좌표 변환**: `_state()`에서 월드 좌표를 로봇 베이스 기준 로컬 프레임(`lx = side·rel_y`, `ly = -side·rel_x`, `lz = rel_z - 0.5543`)으로 변환하고, `_pre_physics_step()`에서 다시 월드로 역변환해 `DifferentialIK`에 전달한다.
- **관측 (`OBS_DIM=40`) / 행동 (`ACT_DIM=5`)**: 기존 `OptionActor(40 → 256³ → 5, ELU)`와 100% 호환(`Δx, Δy, Δz, Δyaw, trigger`).
- **안전·매크로 보강**:
  - `observe_macro = True`: `d_cam < d_min + 0.03` 회피 + `cam_z → tgt_z` 높이 정렬 + `cam → tgt` 조준 `yaw`로 스텝당 부드럽게 수평 자세(`retract_link6_target`) 회전 → `yaw_diff <= 0.15` & `speed <= 0.02 m/s` 만족 시 촬영 (12:30~12:38 `fix2~fix4`)
  - `straight_retract_macro = True`: 절단 후 직선 후퇴 (행동 `[-1, 0, +0.5, 0, 0]` = 1스텝 x −1 cm · z +0.5 cm). 12:16~12:18 수정: 후퇴 중 손목 자세 목표를 **현재 툴 yaw 의 수평 자세**(툴 +Z 수평, 툴 +Y 위)로 고정하고, link_6 위치도 그 수평 자세 기준으로 계산한다 (`horizontal_tool_quat`, `retract_link6_target`, 테스트 `tests/test_v4_retract.py`). 이전에는 현재 자세를 그대로 유지해, 숙여진 손목이 계속 숙여진 채 당겨졌다 (5절 "STEP A · A-2 결과와 진단").
  - **상대 안전 구역**: `grasp_cmd[:, 0] - safe_zone_margin_m(0.15 m)` 기준으로 온실 타겟 범위(`0.42~0.70 m`) 전 구간에서 정상 회수 판정

---

### 8-3. 가림 배치 및 물리 밀기(`push`) 구현 (`v4_data/target_table.json`)

- **도달 가능 온실 완숙 딸기**: 총 **37개** (`정차 0..8별: 2, 3, 1, 2, 3, 3, 6, 10, 7개`)
- **로컬 Z 분포**: `0.189 ~ 0.289 m` (평균 `0.240 m`) — 경량 `HarvestEnv`(`0.294 ~ 0.416 m`)보다 약 10~12 cm 낮다.
- **실제 온실의 가림 등급 분포 = 사실상 전부 `grade 0`**:
  - `v4_occlusion_stats.py` (미숙 최근접 4개 기준): 37개 모두 `grade 0`
  - 주변 완숙 딸기까지 장애물로 넣어 다시 계산 (최근접 딸기 8개, PC1 확인): `grade 0` 36개 · `grade 1` 1개, 최대 통로 점유율 `0.226` (`grade 2` 기준 `0.3` 미만)
  - 목표와 가장 가까운 딸기 거리: 최소 5.6 cm · 중앙값 7.8 cm (니퍼 통로 반경 2.5 cm)
  - → 9개 정차 위치에서는 `push`·`observe`가 필요한 실제 상황이 없다. `grade 1~3`은 아래의 **인공 배치로만** 학습되며, 통합 시연 월드에서는 상위 정책이 거의 항상 `approach`를 고르게 된다. 가림 처리를 시연하려면 시연용 딸기 배치를 따로 만들어야 한다.
  - 학습 목표가 37개 위치뿐이다 (정차 2번은 1개) → 위치를 외울 위험이 있다.
- **하이브리드 가림 커리큘럼**:
  - `grade 0`일 때: `Obstacle_0..3` 모두 실제 온실 최근접 미숙 딸기 좌표 사용
  - `grade 1~3`일 때: `Obstacle_0` 동적 체인을 접근 통로(`pre → target`, 반경 `2.5 cm`) 안에 배치(`L.obstacle_layout()`)하여 **그리퍼로 물리적으로 밀어 통로를 비워야(`occ <= 0.0`)** 수확할 수 있도록 구성

---

### 8-4. 사전 검증 및 학습 전 기준선 결과

- **Phase 1~2 (`v4_spike_static_berries.py`, `v4_occlusion_stats.py`)**: 정적 딸기 충돌체 `0개`, 체인 폭발 없음, `target_table.json` 37개 생성
- **Phase 3~4 단위 테스트 (`pytest tests/test_v4_*.py -q`)**: **33개 전부 통과** (12:18 기준, 회수 목표 4개·평가 진단 6개 추가)
  - 전체 `pytest tests/ -q`: 130 통과 · 2 실패. 실패 2개는 v4 이전부터 있던 것이다 (`test_berry_stats.py::test_fruit_stats_from_real_file` = `~/world/...` 경로 없음, `test_env_logic.py::test_approach_success_and_safe_zone` = 기대값 불일치).
- **ROS 전달용 `.npz` (Phase 6)**: `pc1_oc_named_seed0.pt`, `pc1_v3_isaac_seed4.pt` 로 내보내 torch 원본과 비교, 최대 오차 1.2e-5
- **실기동 스모크 (`train_option_v4.py`, `train_oc_v4.py`, `eval_v4.py`)**: 에러·NaN 없음, **`fps ≈ 110~120`**

#### 학습 전 기준선 (`eval_v4.py`, 100 에피소드, `--seed 777`)
| 모델 | 전체 수확률 | `cam_below` | `timeout` | 비고 |
|---|---:|---:|---:|---|
| `pc2_v3_isaac_seed3.pt` (`single`) | **0.0%** | 85.0% | 15.0% | 시작 행동 `dz = -1.00` (아래로 최대) → v4 에서 바로 손목이 꺾여 `cam_below` |
| `pc1_v3_isaac_seed4.pt` (`single`) | **11.0%** | 36.0% | 53.0% | 등급0 6.2% (n=16) · 시작 행동 `dz = +0.75` |
| `pc1_approach_seed0.pt` (`single`) | **11.0%** | 35.0% | 54.0% | 등급0 11.1% (n=18) · 시작 행동 `dz = -0.09` |
| `pc1_oc_named_seed0.pt` (`oc`) | **11.0%** | 35.0% | 54.0% | 상위 정책이 `approach` 100% 선택 (`observe`·`push` 0%) → 그 approach actor(`pc1_approach_seed0`)와 결과가 같음 |

- 시작 행동 = 실제 목표 31곳에서 같은 시작 상태(사전 접근점, 목표와 같은 높이)를 만들어 넣은 첫 행동 평균 (PC1 확인).
- **`pc2_v3_isaac_seed3` 실패 원인**: v3 환경은 그리퍼 목표 높이를 `딸기 높이 + 1 cm` 아래로 못 내려가게 막았다 (`harvest_v3_isaac_env.py` 의 `tgt_local[:, 2] = max(..., tgt_z + 0.010)`). seed3 은 이 제한에 기대어 아래로 누르는 행동을 배웠고, 제한이 없는 v4 에서는 그대로 내려가 손목이 꺾인다. (v3 에서 `yaw` 출력이 학습되지 않은 것도 사실이지만, `|dyaw|>0.5` 비율은 세 모델 모두 68~77% 로 비슷해 차이의 원인은 아니다.)
- 등급0 차이(6.2% vs 11.1%)는 1건 대 2건이라 의미 없다.

→ 따라서 `approach` 초기 가중치는 **`pc1_approach_seed0.pt`** 로 정했다. v4 의 부모 클래스(`HarvestEnv`)에서 학습해 `yaw` 사용·높이 제한 없음·성공 판정이 v4 와 같기 때문이다. `pc1_v3_isaac_seed4` 는 seed3 과 같은 v3 규칙(높이 제한, yaw 무시)으로 학습되어 지금 성적이 우연일 수 있다.
- 주의: 경량 환경 93.9% 였던 `pc1_approach_seed0` 도 v4 에서는 11% 다 (딸기 높이 10~12 cm 차이, 시작 자세의 카메라 여유 평균 2.7 cm). STEP A 후에도 등급0 성공률이 크게 오르지 않으면 환경 쪽을 먼저 의심한다.

---

### 8-5. Phase 5 본 학습 실행 순서 (PC1 · PC2 병렬 분담)

> **주의**: 학습 셸에서는 ROS를 `source` 하지 말 것 (`RL/deps/` 충돌 방지).  
> **이름 규약**: `pc1_v4_*_seed{n}` / `pc2_v4_*_seed{n}`로 자동 분리되어 공유 폴더에서 충돌하지 않는다.
>
> **실행 위치**: 원문대로 `~/shared/strawberry_hrl/RL` 에서 실행한다. 0절 "공유폴더 직접 실행 금지" 규칙과 다르다. v4 스크립트(`scripts/*_v4.py`, `envs/harvest_v4_env.py`, `tools/export_policy_npz.py`)는 이 저장소 `RL/` 에 아직 없다 (2026-12-18 확인). 각자 저장소에서 실행하려면 먼저 4-2절처럼 동기화한다.

```bash
cd ~/shared/strawberry_hrl/RL
export RL_SHARED_DIR="${RL_SHARED_DIR:-$HOME/shared/strawberry_hrl}"
```

#### STEP A — 하위 옵션 병렬 미세조정 (PC1 · PC2 동시 실행, 약 35분)

- **[PC 2] `push` 옵션 미세조정 (`grade 2~3` → `pc2_v4_push_seed0.pt`)**
  ```bash
  TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option_v4.py \
    --option push --pc 2 --seed 0 --n_steps 128 --max_iterations 200 --headless \
    --init-ckpt "$RL_SHARED_DIR/pc2_push_seed0.pt" \
    2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_pc2_push_seed0.log"
  ```

- **[PC 1] `approach` 옵션 미세조정 (`grade 0~1` → `pc1_v4_approach_seed0.pt`)**
  ```bash
  TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option_v4.py \
    --option approach --pc 1 --seed 0 --n_steps 128 --max_iterations 200 --headless \
    --init-ckpt "$RL_SHARED_DIR/pc1_approach_seed0.pt" \
    2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_pc1_approach_seed0.log"
  ```

#### STEP A-2 — 하위 옵션 확인 (STEP B 전, 각 약 5분)
STEP A 결과를 4절 기준선과 같은 조건(`--seed 777 --episodes 100`)으로 평가한다. `single` 은 항상 approach 옵션으로 둔다.
```bash
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/eval_v4.py \
  --policy single --ckpt "$RL_SHARED_DIR/pc1_v4_approach_seed0.pt" --episodes 100 --seed 777 --headless \
  2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_eval_pc1_v4_approach_seed0.log"

# push 는 규칙 선택(rule)으로: 가림 등급 ≥2 이면 push, 아니면 approach
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/eval_v4.py \
  --policy rule --push "$RL_SHARED_DIR/pc2_v4_push_seed0.pt" --approach "$RL_SHARED_DIR/pc1_v4_approach_seed0.pt" \
  --episodes 100 --seed 777 --headless \
  2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_eval_rule_v4_seed0.log"
```
- approach 의 등급0 성공률이 기준선(11.1%)보다 크게 오르지 않으면 STEP B 로 가지 말고 환경·보상부터 확인한다 (STEP B 는 하위 옵션을 고정하고 상위만 학습하므로, 하위 성능이 상한이 된다).
- 결과 모아 보기: `logs/eval_v4/*.json`
- `eval_v4.py` 결과 JSON 의 진단 항목 (12:08·12:18 추가, 환경 파일은 건드리지 않고 평가 스크립트 안에서 `env._get_dones` 를 감싸 리셋 전 값을 읽음):
  - `sources`: 실제로 불러온 가중치 경로 (rule 모드의 기본 파일 대체도 표시)
  - `termination.cam_below_by_phase` / `timeout_by_phase` / `success_by_phase`: 끝난 순간의 단계 (`approach`·`push`·`observe`·`high_none`·`cut`·`retract`)
  - `termination.cam_above_end_on_cam_below_m`, `episode_min_cam_above_m`: 카메라 z − TCP z [m] (NaN/inf 제외)
  - `termination.nonfinite_cam_episodes`: 카메라 높이가 NaN/inf 였던 에피소드 수 (시뮬레이션 불안정 신호)
  - `termination.observe_timeout`: observe 중 시간 초과 에피소드 수, 그중 촬영 시도 0회 수, 끝난 순간 위반 사유
  - `termination.capture_attempts`: 촬영 시도·성공 수와 실패 사유별 수 (`too_close`·`too_far`·`out_of_fov`·`los_blocked`·`camera_below`·`kin_invalid`·`speed`)
  - `termination.retract.cam_below_kinematics` (12:47 추가): 후퇴 중 `cam_below` 종료 순간의 `tcp_x_m`, `tcp_z_m`, `link6_x_m` (`0.12 m` 클램프 도달 수), `joint_limit_margin_rad` (관절 한계 여유), `closest_joint_idx`

#### STEP A · A-2 결과와 진단 (2026-12-17)

**STEP A 학습 로그**

| 옵션 | 시작 가중치 | 학습 중 하위목표 성공률 | 결과 |
|---|---|---|---|
| push (PC2) | `pc2_push_seed0` | it=1 부터 90~100% 유지 | `pc2_v4_push_seed0.pt` (best_rew −0.140) |
| approach (PC1) | `pc1_approach_seed0` | 초반 33% 까지 떨어졌다가 it=80 이후 87~100% | `pc1_v4_approach_seed0.pt` (it=120 저장, best_rew −0.104) |

- 저장 파일은 마지막 it 가 아니라 스텝 평균 보상이 가장 높았던 it 의 가중치다 (마지막 it 은 `RL/checkpoints/*_resume.pt`).
- 학습 중 성공률은 옵션 단독 목표(approach = 2.5 cm 이내 + yaw) 기준이고 확률적 행동이다. 아래 평가의 "수확" 은 절단·후퇴까지 포함한 결정론적 결과라 직접 비교할 수 없다.

**STEP A-2 평가 (`--seed 777`, 100 에피소드, 회수 수정 전)**

| | 수확 | cam_below | 시간초과 | 등급0 | 등급1 | 등급2 | 등급3 | 옵션 스텝 비율 |
|---|---|---|---|---|---|---|---|---|
| 기준선 `pc1_approach_seed0` (single) | 11% | 35% | 54% | 11.1% (n18) | 7.4% | 13.8% | 11.5% | approach 100% |
| `pc1_v4_approach_seed0` (single) | **21%** | **71%** | 8% | 23.8% (n21) | 18.8% | 19.2% | 23.8% | approach 100% |
| rule (v4 push + v4 approach, observe 기본) | 21% | 42% | 38% | 31.8% (n22) | 41.4% | 4.3% | 3.8% | observe 58%, push 15%, approach 27% |

**종료 단계 진단 (같은 두 평가)**

| | v4 approach (single) | rule |
|---|---|---|
| 성공 (모두 후퇴 끝) | 21 | 21 |
| **cam_below – 후퇴 중** | **66** | **33** |
| cam_below – 접근·push·절단 중 | 5 | 9 (접근 5, push 2, 절단 2) |
| **시간초과 – observe 중** | 0 | **32** |
| 시간초과 – 그 외 | 8 | 6 |
| cam_below 순간 카메라−TCP | 평균 1.5 cm, 최저 −17.8 cm | 평균 1.7 cm, 최저 −3.1 cm |

- approach 단독은 88% 가 접근·절단을 통과해 후퇴 단계에 들어갔지만, 그중 75% 가 **후퇴 중 손목이 꺾여** cam_below 로 끝났다 → 병목은 approach 정책이 아니라 후퇴 고정 동작. `cam_below` 기준 완화가 아니라 후퇴 동작을 고치기로 했다 (2.3절 수정). 후퇴 중 cam_below 가 모두 성공으로 바뀐다는 가정의 상한: single 87%, rule 54%.
- rule 의 두 번째 병목은 **observe 가 끝나지 않는 것** (32 에피소드). push 뒤에는 규칙상 재촬영이 필요한데 촬영이 유효해지지 않는다. 원인은 `capture_attempts` / `observe_timeout` 진단(12:18 추가)으로 확인 예정.
- rule 결과는 12:01·12:03 rule 평가(25%)와 다르다. 그 두 결과에는 사용 가중치가 기록되지 않아 같은 입력이었는지 확인할 수 없다.
- 진단을 넣은 뒤 single 결과가 진단 전과 같았다 (21% / 71% / 8%) → 진단은 결과를 바꾸지 않는다.

**회수·관측 수정 후 재평가 결과 (`--seed 777`, 100 에피소드)**

| 평가 시점 · 로그 | 모드 | 수확 | `cam_below` | 시간초과 | 핵심 개선 내용 |
|---|---|---:|---:|---:|---|
| `fix1` (`rl_v4_eval_fix1_pc1_v4_approach_seed0.log`) | `single` | **59%** | 29% | 12% | 수평 후퇴 적용 (`21% → 59%`) |
| `fix1` (`rl_v4_eval_fix1_rule_v4_seed0.log`) | `rule` | **37%** | 24% | 39% | `out_of_fov=6,198` (`valid=3`), `observe_timeout=25` |
| `fix4` (`rl_v4_eval_fix4_rule_v4_seed0.log`) | `rule` | **41.0%** | 26.0% | 35.0% | **`out_of_fov = 0`**, `valid = 31`, `observe_timeout = 14`, `grade 2=36.0%` · `grade 3=28.6%` (`retract >10스텝` `cam_below=18`) |

- 다음 확인: `eval_v4.py --policy single`로 `retract.cam_below_kinematics`를 확인해 `retract >10스텝` 원인이 `pos_min[0]=0.12` 클램프인지 관절 한계인지 확정 후 STEP B 진행.

#### STEP B — `oc` 상위 Option-Critic 학습 (B안: `unripe_cut_penalty=5.0` 적용, PC1 · PC2 동시 실행, 약 65분)
`seed 2/3`에서 `unripe_cut_penalty=2.0`일 때 `it=50` 부근 `opt_frac=[0.0, 0.0, 1.0]` (`approach` 쏠림 + `unripe_cut≈21%`)이 확인되어, `--unripe_cut_penalty 5.0`으로 상향하고 두 PC 환경 버전을 통일해 새 시드(`--seed 4` vs `--seed 5`)로 학습한다.

- **[PC 2] `oc` 본 학습 (`--seed 4` → `pc2_v4_oc_seed4.pt`)**
  ```bash
  md5sum envs/harvest_v4_env.py scripts/train_oc_v4.py
  TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc_v4.py \
    --pc 2 --seed 4 --n_steps 256 --max_iterations 200 --headless \
    --unripe_cut_penalty 5.0 \
    --push "$RL_SHARED_DIR/pc2_v4_push_seed0.pt" \
    --approach "$RL_SHARED_DIR/pc1_v4_approach_seed0.pt" \
    2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_pc2_oc_seed4.log"
  ```

- **[PC 1] `oc` 시드 분산 학습 (`--seed 5` → `pc1_v4_oc_seed5.pt`)**
  ```bash
  md5sum envs/harvest_v4_env.py scripts/train_oc_v4.py
  TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc_v4.py \
    --pc 1 --seed 5 --n_steps 256 --max_iterations 200 --headless \
    --unripe_cut_penalty 5.0 \
    --push "$RL_SHARED_DIR/pc2_v4_push_seed0.pt" \
    --approach "$RL_SHARED_DIR/pc1_v4_approach_seed0.pt" \
    2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_pc1_oc_seed5.log"
  ```

#### STEP C — 결정론적 평가 및 기준선 비교 (`eval_v4.py`, 약 5분)
```bash
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/eval_v4.py \
  --policy oc --ckpt "$RL_SHARED_DIR/pc2_v4_oc_seed4.pt" --episodes 100 --headless \
  2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_eval_pc2_oc_seed4.log"

TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/eval_v4.py \
  --policy oc --ckpt "$RL_SHARED_DIR/pc1_v4_oc_seed5.pt" --episodes 100 --headless \
  2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_eval_pc1_oc_seed5.log"
```

#### STEP D — GUI 시연 (`play_v4.py`, 선택)
```bash
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/play_v4.py \
  --policy oc --ckpt "$RL_SHARED_DIR/pc2_v4_oc_seed7.pt" --episodes 20 --seed 777
```

#### STEP E — ROS 전달용 `.npz` 내보내기 (`tools/export_policy_npz.py`, Phase 6)
```bash
~/isaacsim/python.sh tools/export_policy_npz.py \
  --ckpt "$RL_SHARED_DIR/pc2_v4_oc_seed7.pt" \
  --out "$RL_SHARED_DIR/pc2_v4_oc_seed7.npz"
```
자세한 `.npz` 형식과 ROS 관측/행동 매핑은 [RL_integration/V4_NPZ_FORMAT.md](RL_integration/V4_NPZ_FORMAT.md)를 참고한다.

---

#### 최종 학습 및 평가 결과 (2026-12-17, `env md5: fb3753e3`)

1. **환경 핵심 수정 완료 (`envs/harvest_v4_env.py`)**
   - `_attach_fruit` 절단 후 충돌 잠금 해제: `TargetChain`을 로봇 위 공중(`+3.0 m`)에 주차하고 논리 목표 위치 `s["tgt"]`는 `grip`(TCP)을 추적하도록 수정.
   - `joint_3`(팔꿈치 `150°`) 한계 회피: 후퇴 중 `_retract_anchor.z`를 스텝당 `+0.006 m`씩 `0.42 m` 상한까지 상승.
   - 결과: `retract` 성공률 **98.7%** (`152/154`, `retract cam_below = 0건`, `tcp_dx_m mean = -0.151 m`).
2. **Phase B/C 옵션 미세조정 및 게이트 (`200ep`, `--seed 777`)**
   - `pc1_v4_approach_seed1.pt` (`--start_spread 0.15`): 단독(`single`) 수확률 **`76.0%`** (`g0 88.9% / g1 82.4% / g2 69.1% / g3 65.3%`).
   - `rule --skip_observe` (`pc2_v4_push_seed1.pt` + `pc1_v4_approach_seed1.pt`): **`64.5%`** (종료 거리 편차 `dist_to_pre mean 13.8 cm` 및 스프링 복원으로 `approach timeout` 4배 증가).
3. **Phase D 최종 OC (`--step_cost 0.02 --unripe_cut_penalty 5.0 --skip_observe_vg`, `hold_options=True`, `200ep`, `--seed 777`)**
   - `pc2_v4_oc_seed7.pt` (PC2) · `pc1_v4_oc_seed8.pt` (PC1) 모두 **동일 최고치 `76.0%` (`152/200`)** 수렴 (`approach` 100%, `cam_below 10.0%`, `timeout 3.5%`, `unripe_cut 21건`, `nonfinite 0건`).
   - 최종 ROS 배포용 내보내기 완료: `$RL_SHARED_DIR/pc2_v4_oc_seed7.npz` (`kind=oc`, `obs=40`, `act=5`).

---

### 8-6. 알려진 문제 (2026-12-17 12:20 기준, 학습을 막지는 않음)

| 항목 | 내용 | 영향 |
|---|---|---|
| `Episode/success` 로그 | `HarvestV4Env._get_dones` 가 부모 `_get_dones` 를 먼저 부르므로, 부모의 옛 안전구역(`BED_FRONT_X=0.65`) 기준 성공도 `ep_success` 에 쌓인다 | `extras["log"]` 의 값만 부풀 수 있음. 러너·평가는 `harvest_success`(새 기준)를 써서 영향 없음 |
| 주차 체인 위치 | 안 쓰는 장애물 체인은 로봇 뒤 1.5 m 에 주차되는데, 로봇 1·3·4·5·6·8 은 그 위치가 다른 로봇 베이스(MiR250)에서 0.43~0.46 m 다 | 관측·보상에서는 빠짐. MiR250 과 물리 접촉 여부는 미확인 (GUI 로 확인 필요) |
| `retract` 모드 보상 | 부모 `_get_rewards` 의 retract 거리 보상은 아직 `BED_FRONT_X` 기준 | v4 러너는 retract 학습을 제공하지 않으므로 현재 영향 없음 |
| `Physics scenes stepping is not the same` 로그 | 모든 v4 로그에 나옴 | v3 학습 로그에도 똑같이 있어 v4 에서 생긴 문제는 아님 |
| `train_oc.py` (기존) VG 미적용 | `env.get_rule_options()` 를 찾지만 `HarvestEnv` 에 없어 규칙 가이드가 한 번도 적용되지 않았다 | `train_oc_v4.py` 는 `extras["rule_option"]` 을 써서 적용됨 (`--no_vg` 로 예전 동작) |
| 시뮬레이션 NaN | rule 평가(12:13)에서 실패 에피소드 하나의 카메라 높이가 NaN 이었다 (이전 집계 코드는 그 NaN 때문에 `fail_mean: NaN` 을 냈고, 12:18 에 NaN 을 빼고 `nonfinite_cam_episodes` 로 세도록 고침) | 원인 미확인. 재평가 결과의 `nonfinite_cam_episodes` 로 빈도 확인 |
| 이전 rule 평가 재현 불가 | 12:01·12:03 rule 평가 JSON 에는 사용 가중치가 없다 | 12:08 이후 평가부터 `sources` 로 기록됨 |
| 스모크 잔여 파일 | `checkpoints/pc2_v4_*_seed99_resume.pt`, `logs/eval_v4/oc_pc2_v4_oc_seed99_*.json` | 지워도 됨 |

---

## 9. Isaac Sim 켜고 ROS 런치 실행 (`integration_rl`)

8절에서 내보낸 v4 모델(`.npz`)을 ROS 수확 파이프라인에 붙인 패키지가 `ros_ws/src/integration/RL` (패키지 이름 `integration_rl`)이다.
수확 모션의 "사전 접근점 → 딸기" 접근 구간만 RL 정책이고, 나머지(주행·탐지·절단·후퇴·적재·교환)는 `integration_v3` 규칙 기반 그대로다.
기본 모델은 패키지 안의 `models/pc2_v4_oc_seed7.npz` 다. 동작 상세는 `ros_ws/src/integration/RL/README.md` 를 본다.

**터미널 2개를 쓴다.** Isaac Sim 터미널은 ROS 를 source 하지 않고, ROS 런치 터미널만 source 한다.

### 9-1. 빌드 (ROS 터미널, 처음 1회·코드 바꾼 뒤)

```bash
cd ~/Desktop/cobot3/ros_ws
colcon build --packages-select integration_rl
source install/setup.bash
```

### 9-2. 터미널 1 — Isaac Sim 켜기 (ROS 를 source 하지 않은 새 터미널)

```bash
isaac_ros
isaac_python ~/Desktop/cobot3/ros_ws/src/integration/RL/tools/run_full_cycle_sim.py
```

- `isaac_ros` 를 **먼저** 해야 Isaac 내장 rclpy 가 로드되어 `/joint_states`·`/tf` 가 나온다.
  빠뜨리면 "ROS 브리지 비활성 (rclpy 없음)" → 코디네이터가 "`/joint_states` 대기" 에서 멈춘다.
  (`isaac_ros` 는 `~/.bashrc` 의 함수로, `~/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib` 를 `LD_LIBRARY_PATH` 에 더한다.
  `isaac_python` 은 `~/isaacsim/python.sh` 별칭이다.)
- 기본 월드는 `world/integration/final_test_v3.usd` (`--usd` 로 변경). `integration_v3` 와 같은 월드다.
- 자주 쓰는 옵션: `--cut-zones <구역…>` (기본 `aisle1_z1 aisle1_z2`), `--headless`, `--no-play`, `--stem-flexibility medium|soft`
- Isaac 이 다 뜬 뒤 9-3 을 실행한다.

### 9-3. 터미널 2 — ROS 런치

```bash
cd ~/Desktop/cobot3/ros_ws
source install/setup.bash

# RL 접근 (기본)
ros2 launch integration_rl full_cycle_mir250.launch.py

# 비교용 — 같은 패키지에서 원본 규칙 접근
ros2 launch integration_rl full_cycle_mir250.launch.py rl_enabled:=false

# B 모델(허용치 축소 재학습)로 바꿀 때 — 최종 직선 진입 끄기
ros2 launch integration_rl full_cycle_mir250.launch.py rl_model_path:=<B 모델 .npz> rl_final_mode:=none rl_approach_tol_m:=0.012
```

### 9-4. 런치 인자 (`full_cycle_mir250.launch.py`)

| 인자 | 기본값 | 설명 |
|---|---|---|
| `rl_enabled` | `true` | `false` = 원본 규칙 기반 접근 (비교용) |
| `rl_model_path` | (빈 값) | 비면 `share/integration_rl/models/pc2_v4_oc_seed7.npz` |
| `rl_final_mode` | `rule_line` | `rule_line`: RL 이 허용치 안에 들어오면 남은 거리를 규칙 직선으로 진입 후 절단 (지금 모델) / `none`: RL 이 멈춘 곳에서 바로 절단 (B 모델) |
| `rl_approach_tol_m` | `0.025` | RL 접근 완료 허용치 (B 모델은 학습 허용치, 예 `0.012`) |
| `min_ripeness` | `0.7` | 수확 숙도 기준. `rl_unripe_threshold` 로도 전달 |
| `use_sim_time` | `false` | 이 월드는 `/clock` 을 내지 않으므로 `false` 그대로 둔다 |
| `enable_place_and_exchange` | `true` | 상자 적재·Y-스테이션 교환 |
| `map`, `nav2_params_file`, `zones_file` | 패키지 기본 | 지도·Nav2·구역 설정 |
| `launch_detector`, `detector_python`, `detector_model` | `true`, venv python, `Hoteasik/models/best.pt` | 딸기 탐지기 |
| `enable_db_logger`, `backend_url` | `true`, `http://localhost:8000/api/v1` | DB 기록 |

`rl_motion_node` 의 RL 파라미터 기본값 (`rl_control_hz` 30, `rl_max_steps` 300, `rl_max_attempts` 3, `rl_max_joint_speed_deg_s` 15 등)은
`ros_ws/src/integration/RL/README.md` 를 본다.

### 9-5. 주의

- `integration_rl` 과 `integration_v3` 는 노드 이름이 같으므로 **두 런치를 동시에 띄우지 않는다.**
- `use_sim_time:=true` 로 띄우면 ROS 시계가 0 에 멈춰 팔이 움직이지 않고 순회가 시작되지 않는다.
  확인: `ros2 topic echo --once /clock` 이 "not published" 이면 `false`(기본값)로 실행한다.
- Isaac 의 Play/Pause/Stop 을 RL 접근이 따라간다 (`/sim/state`). Pause 면 대기, Stop 이면 접근 중단(`RL_SIM_STOPPED`).
- 아직 확인 안 함 (2026-12-17 기준): Isaac 통합 시뮬레이션에서 실제 수확, 비전 미숙 딸기 위치 오차, m0609_base 높이가 학습 로컬 프레임(바닥 + 0.5543 m)과 같은지.
