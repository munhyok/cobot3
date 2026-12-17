# 딸기 수확 HRL (Option-Critic · Isaac Lab · 2PC)

설계: `docs/superpowers/specs/2026-12-15-strawberry-hrl-option-critic-design.md`
플로우차트: `docs/flowchart/RL/strawberry_hrl_flowchart.md`

아래 명령은 모두 **사용자가 직접 실행**한다. 출력은 `~/Desktop/cobot3/logs/` 에 `tee` 로 남긴다.

## 0. 공통 규칙

- **학습 셸에서는 ROS 를 source 하지 않는다.** (`source /opt/ros/...`, `source install/setup.bash` 금지)
  `RL/deps/` 의 복사본(`strawberry_harvest` 등)이 ROS 워크스페이스의 같은 이름 패키지와 겹친다.
  ROS 를 source 한 터미널이면 새 터미널을 연다.
- 코드는 `RL/` 과 `RL/deps/` 를 `sys.path` 앞에 둔다 (`conftest.py`, 각 스크립트).
- 두 PC 는 같은 git 커밋, 같은 USD 를 쓴다.
- 체크포인트 이름은 `pc{1|2}_{option}_seed{n}`. 공유 폴더에 같은 이름이 있으면 덮어쓰지 않고 오류.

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
cd ~/IsaacLab && ./isaaclab.sh --install rsl_rl 2>&1 | tee ~/Desktop/cobot3/logs/rl_isaaclab_install_pc2.log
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
`checkpoints/`와 같은 경로를 지정하면 학습 종료 시 `export_checkpoint()`에서 `FileExistsError`가 발생하므로, 반드시 **별도 경로**(`~/shared/strawberry_hrl`)를 지정한다.

```bash
mkdir -p ~/shared/strawberry_hrl
export RL_SHARED_DIR=~/shared/strawberry_hrl
```

## 2. 테스트 (Part A, Isaac Lab 불필요)

시간 제한·재개 유틸리티(`hrl_harvest/train_utils.py`) 테스트(`tests/test_train_utils.py`)를 포함해 총 **97개** 단위 테스트가 포함되어 있다.

```bash
cd ~/cobot3-taewon/ros_ws/src/RL && ~/isaacsim/python.sh -m pytest tests/ -q
```

## 3. 씬 준비: 에셋 추출 + 줄기 측정 + 합성 탄성 체인 생성 (1회, 한 PC 에서 하고 결과를 다른 PC 와 맞춘다)

1. `envs/extract_final_test_assets.py`로 `world/integration/final_test.usd`에서 `MiR250 + 4개 아웃리거 + 페데스탈`(`mir250_pedestal.usd`)을 추출하고, `final_test_c70.usd`·`c80.usd`·`c90.usd`에서 실제 딸기(`real_berry_c70/c80/c90.usd`, 꼭지 `+Z` 정렬)를 추출한다.
2. `envs/berry_chain.py`로 `final_test_c70.usd`에서 줄기 길이·기울기 p5/p95 를 재서 `configs/berry_stats.yaml` 의 `stem:` 에 쓰고, 그 범위로 체인 변형 32개를 `assets/berry_chain_000~031.usd` 에 만든다.
3. `envs/scene_cfg.py`는 실제 `1.30 m` 통로 작업 간격(`BED_FRONT_X = 0.65 m`, `BED_TOP_Z = 0.45 m`)에 맞춰 정적 충돌 벽(`CuboidCfg`)을 배치한다.

```bash
cd ~/cobot3-taewon/ros_ws/src/RL
~/isaacsim/python.sh envs/extract_final_test_assets.py
~/isaacsim/python.sh envs/berry_chain.py --measure ~/cobot3-taewon/world/integration/final_test_c70.usd --build 32 2>&1 | tee ~/cobot3-taewon/logs/rl_berry_chain.log
```

확인: 로그의 `측정: 딸기 N개, 사용 M개`, `configs/berry_stats.yaml` 의 `stem: {length, tilt_deg}`, `ls assets/` 에 32개.

측정값 점검: 로그의 `stem = {'length': (p5, p95), 'tilt_deg': (p5, p95)}` 를 본다. 측정은 꽃받침 위 원뿔(반각 35°)·0.12 m 안의
가장 먼 Stalk 정점까지라는 근사라서, 화방 공유 화방대를 따라가면 길이 p95 가 상한 0.12 m 에 가까워질 수 있다.
p95 가 0.12 m 근처이거나 기울기가 비정상적이면 체인을 만들기 전에 알린다 (`assets/` 는 다시 만들 수 있다).

## 4. 실행 (`scripts/train_option.py`, `scripts/train_oc.py` 구현 완료)

<<<<<<< Updated upstream
모든 명령은 `cd ~/cobot3-taewon/ros_ws/src/RL` 에서 `RL_SHARED_DIR` 을 설정한 셸에서 실행한다 (`TERM=xterm` 권장).

=======
### Pc1 
### Pc2

모든 명령은 `cd ~/cobot3-taewon/ros_ws/src/RL` 에서 `RL_SHARED_DIR` 을 설정한 셸에서 실행한다 (`TERM=xterm` 권장).

>>>>>>> Stashed changes
### 4-1. 환경 스모크

```bash
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option push --pc 2 --seed 0 --num_envs 16 --max_iterations 1 --headless
# --option observe|push|approach|retract 로 반복
```

### 4-2. 옵션 사전학습 (어느 PC·어느 옵션이든 가능)

```bash
# 예: PC2 밀어내기 → 회수 순차 실행
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option push --pc 2 --seed 0 --num_envs 256 --headless
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option retract --pc 2 --seed 0 --num_envs 256 --headless

# 예: PC1 접근 (시드 다르게 2회 이상)
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option approach --pc 1 --seed 0 --num_envs 256 --headless
```

- 최고 보상 모델은 `checkpoints/{run_name}.pt`, 중단 재개용 상태는 `checkpoints/{run_name}_resume.pt`(10 iteration마다 및 종료 시)에 저장된다.
- 중단 후 이어서 학습할 때는 기존 명령 뒤에 `--resume` 을 붙인다.
- 학습이 정상 완료되면 `$RL_SHARED_DIR/pc{n}_{option}_seed{s}.pt` 로 내보낸다 (같은 이름이 있으면 `FileExistsError`).
- TensorBoard 확인: `~/isaacsim/python.sh -m tensorboard.main --logdir ~/cobot3-taewon/ros_ws/src/RL/logs`

### 4-3. 상위 Option-Critic 학습

```bash
# (a) 기본안: 옵션 고정 + VG
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc.py --mode named --pc 1 --seed 0 --headless
# (b) 비교: 순수 OC, 옵션 수 2 · 4
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc.py --mode pure --num_options 2 --pc 2 --seed 0 --headless
```

### 4-4. 평가 (추후 구현 예정: Task 11)

```bash
~/isaacsim/python.sh scripts/extract_layouts.py
~/IsaacLab/isaaclab.sh -p scripts/evaluate.py --policy v2 --maps c40 c50 c60 c70 c80 c90 --seeds 1000-1099 --headless
~/IsaacLab/isaaclab.sh -p scripts/evaluate.py --policy <체크포인트.pt> --maps c40 c50 c60 c70 c80 c90 --seeds 1000-1099 --headless
```

(4-4절의 `extract_layouts.py` · `evaluate.py` 는 아직 미구현 상태이며 Task 11 구현 시 반영한다.)

---

## 5. PC1 · PC2 역할별 학습 절차 요약

두 PC 모두 **ROS를 `source`하지 않은 새 터미널**에서 `RL_SHARED_DIR`을 설정한 뒤 실행한다.

### PC 1 (`observe` · `approach` · 상위 `named` OC)

```bash
mkdir -p ~/shared/strawberry_hrl
export RL_SHARED_DIR=~/shared/strawberry_hrl
cd ~/cobot3-taewon/ros_ws/src/RL   # PC1 저장소 경로에 맞게 조정

# 1) O0 인식(observe) + O2 접근(approach) 순차 학습
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option observe --pc 1 --seed 0 --num_envs 256 --headless && \
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option approach --pc 1 --seed 0 --num_envs 256 --headless

# 2) PC2와 $RL_SHARED_DIR 내 .pt 파일 교환 후 상위 Option-Critic(기본안: named + VG) 학습
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc.py --mode named --pc 1 --seed 0 --headless
```

### PC 2 (`push` · `retract` · 상위 `pure` OC)

```bash
mkdir -p ~/shared/strawberry_hrl
export RL_SHARED_DIR=~/shared/strawberry_hrl
cd ~/cobot3-taewon/ros_ws/src/RL

# 1) O1 밀어내기(push) + O3 회수(retract) 순차 학습
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option push --pc 2 --seed 0 --num_envs 256 --headless && \
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option retract --pc 2 --seed 0 --num_envs 256 --headless

# 2) PC1과 $RL_SHARED_DIR 내 .pt 파일 교환 후 상위 Option-Critic(비교: pure OC) 학습
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc.py --mode pure --num_options 2 --pc 2 --seed 0 --headless
```

- **모니터링 (공통)**: `~/isaacsim/python.sh -m tensorboard.main --logdir ~/cobot3-taewon/ros_ws/src/RL/logs`
- **중단 후 재개**: `train_option.py` 및 `train_oc.py` 명령 끝에 `--resume` 추가 (`checkpoints/{run_name}_resume.pt`에서 재개)

---

## 6. 시간 제한 중단·재개 유틸리티 (`hrl_harvest/train_utils.py`)

RSL-RL `runner`를 지정 시간(`time_limit_hours`)까지만 학습하고 체크포인트를 저장한 뒤, 나중에 같은 체크포인트에서 이어서(`resume=True`) 학습할 때 `train_with_time_limit()`를 사용한다.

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
<<<<<<< Updated upstream
=======

----
두 PC 모두 **ROS를 `source`하지 않은 새 터미널**에서 `/home/rokey/shared/strawberry_hrl/RL`로 이동하고 `RL_SHARED_DIR`을 설정한 뒤 실행합니다(`TERM=xterm` 권장).

## PC 1 실행 가이드 (`observe` · `approach` · 상위 `named` OC)

### 1. 환경 준비 및 스모크 테스트

Bash

```shell
mkdir -p ~/shared/strawberry_hrl
export RL_SHARED_DIR=~/shared/strawberry_hrl
cd /home/rokey/shared/strawberry_hrl/RL

# 스모크 테스트 (--option observe|push|approach|retract 로 반복 가능)
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option observe --pc 1 --seed 0 --num_envs 16 --max_iterations 1 --headless
```

### 2. 하위 옵션 사전학습 (`O0 observe`, `O2 approach`)

Bash

```shell
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option observe --pc 1 --seed 0 --num_envs 256 --headless && \
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option approach --pc 1 --seed 0 --num_envs 256 --headless
```

### 3. 체크포인트 공유 및 상위 Option-Critic (`named` + VG) 학습

1. 학습이 정상 완료되면 `$RL_SHARED_DIR/pc1_{option}_seed{s}.pt`로 내보내집니다(동일 파일명이 있으면 `FileExistsError`).
    
2. **PC 2와 `$RL_SHARED_DIR` 내 `.pt` 파일을 교환**한 뒤 상위 Option-Critic을 실행합니다.
    

Bash

```shell
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc.py --mode named --pc 1 --seed 0 --headless
```

### 4. PC 1 모니터링·재개·테스트

- **체크포인트:** 최고 보상 모델 `checkpoints/{run_name}.pt`, 중단 재개용 `checkpoints/{run_name}_resume.pt`(10 iteration마다 및 종료 시 저장). 중단 후 재개 시 명령 끝에 `--resume` 추가.
    
- **TensorBoard:**
    
    Bash
    
    ```shell
    ~/isaacsim/python.sh -m tensorboard.main --logdir /home/rokey/shared/strawberry_hrl/RL/logs
    ```
    
- **유틸리티 단위 테스트:**
    
    Bash
    
    ```shell
    ~/isaacsim/python.sh -m pytest tests/test_train_utils.py -q
    ```
    
- **평가(4-4절, 추후 구현 예정 — Task 11):** `scripts/extract_layouts.py` 및 `scripts/evaluate.py` 미구현 상태(Task 11 반영 예정).
    

## PC 2 실행 가이드 (`push` · `retract` · 상위 `pure` OC)

### 1. 환경 준비 및 스모크 테스트

Bash

```shell
mkdir -p ~/shared/strawberry_hrl
export RL_SHARED_DIR=~/shared/strawberry_hrl
cd /home/rokey/shared/strawberry_hrl/RL

# 스모크 테스트 (--option observe|push|approach|retract 로 반복 가능)
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option push --pc 2 --seed 0 --num_envs 16 --max_iterations 1 --headless
```

### 2. 하위 옵션 사전학습 (`O1 push`, `O3 retract`)

Bash

```shell
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option push --pc 2 --seed 0 --num_envs 256 --headless && \
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option retract --pc 2 --seed 0 --num_envs 256 --headless
```

### 3. 체크포인트 공유 및 상위 Option-Critic (`pure` OC 비교안) 학습

1. 학습이 정상 완료되면 `$RL_SHARED_DIR/pc2_{option}_seed{s}.pt`로 내보내집니다(동일 파일명이 있으면 `FileExistsError`).
    
2. **PC 1과 `$RL_SHARED_DIR` 내 `.pt` 파일을 교환**한 뒤 상위 Option-Critic을 실행합니다.
    

Bash

```shell
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc.py --mode pure --num_options 2 --pc 2 --seed 0 --headless
```

### 4. PC 2 모니터링·재개·테스트

- **체크포인트:** 최고 보상 모델 `checkpoints/{run_name}.pt`, 중단 재개용 `checkpoints/{run_name}_resume.pt`(10 iteration마다 및 종료 시 저장). 중단 후 재개 시 명령 끝에 `--resume` 추가.
    
- **TensorBoard:**
    
    Bash
    
    ```shell
    ~/isaacsim/python.sh -m tensorboard.main --logdir /home/rokey/shared/strawberry_hrl/RL/logs
    ```
    
- **유틸리티 단위 테스트:**
    
    Bash
    
    ```shell
    ~/isaacsim/python.sh -m pytest tests/test_train_utils.py -q
    ```
    
- **평가(4-4절, 추후 구현 예정 — Task 11):** `scripts/extract_layouts.py` 및 `scripts/evaluate.py` 미구현 상태(Task 11 반영 예정).
>>>>>>> Stashed changes
