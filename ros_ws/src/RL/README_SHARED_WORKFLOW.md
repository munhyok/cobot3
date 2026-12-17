# 딸기 수확 HRL 2PC 공유폴더 학습 가이드 (`PC 1` · `PC 2`)

> **공유 코드 위치**: `~/shared/strawberry_hrl/RL`
> **체크포인트 공유 폴더 (`RL_SHARED_DIR`)**: `~/shared/strawberry_hrl`
> **보상 정책 · 플로우차트 상세**: `REWARD_README.md`

---

## 0. 공통 규칙

1. **ROS `source` 금지**: 학습 셸에서는 `source /opt/ros/...`, `source install/setup.bash`를 하지 않은 새 터미널을 사용한다 (`RL/deps/` 충돌 방지).
2. **공유폴더 직접 실행 금지**: `envs/scene_cfg.py`가 저장소 상위의 `isaac_ws/.../M0609/robot/*.usd`를 참조하므로, `~/shared/strawberry_hrl/RL`은 코드 공유 창고로만 쓰고 **각자 저장소(`PC 1: ~/Desktop/cobot3/ros_ws/src/RL`, `PC 2: ~/cobot3-taewon/ros_ws/src/RL`)로 동기화한 뒤 실행**한다.
3. **체크포인트 덮어쓰기 금지**: `RL_SHARED_DIR`에 같은 이름의 `.pt`가 이미 있으면 완료 시 `FileExistsError`가 발생하므로, 새로 시작할 때는 기존 `.pt`를 `backup_old/`로 옮겨 둔다.
4. **역할 분담 (중복 방지)**:
   - **PC 1 (`~/Desktop/cobot3/ros_ws/src/RL`)**: `observe` → `approach` 사전학습 → 상위 `named` OC (`--mode named --pc 1`)
   - **PC 2 (`~/cobot3-taewon/ros_ws/src/RL`)**: `push` → `retract` 사전학습 → 상위 `pure` OC 비교 실험 (`--mode pure --num_options 2, 4 --pc 2`)

---

## STEP 1. 구버전 체크포인트 · 로그 정리 (PC 2에서 1회 실행)

이전 환경에서 생성된 구버전 `.pt`와 `resume`/로그를 정리해 덮어쓰기 오류와 TensorBoard 그래프 혼선을 방지한다.

```bash
# [PC 2] 공유폴더 구버전 .pt 백업
mkdir -p ~/shared/strawberry_hrl/backup_old
mv ~/shared/strawberry_hrl/*.pt ~/shared/strawberry_hrl/backup_old/ 2>/dev/null || true

# [PC 2] 로컬 구버전 resume 파일 및 TensorBoard 로그 정리
rm -f ~/cobot3-taewon/ros_ws/src/RL/checkpoints/pc2_*_resume.pt
rm -rf ~/cobot3-taewon/ros_ws/src/RL/logs/pc2_*
```

---

## STEP 2. PC 1 코드 동기화 및 에셋 경로 맞춤 (PC 1에서 1회 실행)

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

# [PC 1] 단위 테스트 확인 (94 passed)
~/isaacsim/python.sh -m pytest tests/ -q
```

---

## STEP 3. 1단계 — 하위 옵션 사전학습 (PC 1 · PC 2 동시 진행)

### ▶ PC 1 (`observe` → `approach`)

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

### ▶ PC 2 (`push` → `retract`)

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

---

## STEP 4. 2단계 — 상위 Option-Critic 학습 (PC 1 · PC 2 동시 진행)

### ▶ PC 1 (`--mode named`, 기본안 · 최종 모델용)

> **선행 조건**: STEP 3이 모두 끝나 `$RL_SHARED_DIR`에 4개 옵션 체크포인트(`pc1_observe`, `pc1_approach`, `pc2_push`, `pc2_retract`)가 모두 모여 있어야 한다.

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

### ▶ PC 2 (`--mode pure`, 비교 대조군: 2옵션 · 4옵션)

> PC 1 완료를 기다리지 않고 STEP 3 종료 직후 바로 실행할 수 있다.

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

---

## STEP 5. 중단 시 재개 (`--resume`) 및 TensorBoard 모니터링

### 중단 후 이어서 학습 (`--resume`)
`train_option.py`와 `train_oc.py` 모두 **10 iteration마다 및 종료 시** `checkpoints/{run_name}_resume.pt`를 자동 저장한다. 중단된 경우 기존 명령 뒤에 `--resume`만 붙이면 멈춘 다음 iteration부터 이어서 실행된다.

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

### TensorBoard 모니터링 (별도 터미널)

```bash
# [PC 1] 로컬 + PC 2 브라우저 원격 접속 허용 (http://<PC1_IP>:6007)
~/isaacsim/python.sh -m tensorboard.main --logdir ~/Desktop/cobot3/ros_ws/src/RL/logs --bind_all --port 6007

# [PC 2] 로컬 확인 (http://localhost:6006)
~/isaacsim/python.sh -m tensorboard.main --logdir ~/cobot3-taewon/ros_ws/src/RL/logs --port 6006
```

---

## STEP 6. 학습 완료 후 다음 단계 (평가 · ROS 2 연동 · E2E 검증)

1. **정량 평가 및 최종 모델 선발 (Task 11)**:
   - `scripts/extract_layouts.py`, `scripts/evaluate.py` 구현 후 동일 고정 시드(`seed=1000~1099`, `c40 ~ c90`)에서 `v2 규칙 기반` vs `pc1_oc_named_seed0.pt` vs `pc2_oc_pure2/4_seed0.pt` 비교 평가 → 최종 `.pt` 1종 선발
2. **ROS 2 수확 파이프라인 연동**:
   - 두 PC 간 `ROS_DOMAIN_ID` 통일 후, ROS 2 수확 노드에 최종 `.pt` 정책 연결 (`RL` 추론 + 잡기/절단 휴리스틱 + `Rule-based IK` 상자 적재)
3. **전체 E2E 통합 테스트 (`final_test_c70/c80/c90.usd`)**:
   - `MiR250 주행 → 아웃리거 전개 → D455 인식 → HRL 수확 → 상자 적재` 전 구간 시뮬레이션 검증 및 발표 자료 정리
