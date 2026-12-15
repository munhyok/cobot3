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

```bash
export RL_SHARED_DIR=/path/to/shared/strawberry_hrl   # ← 두 PC 가 함께 보는 실제 경로로 바꾼다
```

## 2. 테스트 (Part A, Isaac Lab 불필요)

```bash
cd ~/Desktop/cobot3/ros_ws/src/RL && ~/isaacsim/python.sh -c "import sys,pytest; sys.exit(pytest.main(['-q','tests']))"
```

## 3. 씬 준비: 줄기 측정 + 합성 탄성 체인 생성 (1회, 한 PC 에서 하고 결과를 다른 PC 와 맞춘다)

`world/integration/final_test.usd` 의 `Truss_*/Fruit_*` 와 `Truss_*/Stalk` 에서 줄기 길이·기울기 p5/p95 를 재서
`configs/berry_stats.yaml` 의 `stem:` 에 쓰고, 그 범위로 체인 변형 32개를 `assets/berry_chain_000~031.usd` 에 만든다
(`assets/` 는 생성물. 시드 기본 0 이라 같은 `berry_stats.yaml` 이면 두 PC 결과가 같다).

```bash
cd ~/Desktop/cobot3/ros_ws/src/RL && ~/isaacsim/python.sh envs/berry_chain.py --measure ~/Desktop/cobot3/world/integration/final_test.usd --build 32 2>&1 | tee ~/Desktop/cobot3/logs/rl_berry_chain.log
```

확인: 로그의 `측정: 딸기 N개, 사용 M개`, `configs/berry_stats.yaml` 의 `stem: {length, tilt_deg}`, `ls assets/` 에 32개.

측정값 점검: 로그의 `stem = {'length': (p5, p95), 'tilt_deg': (p5, p95)}` 를 본다. 측정은 꽃받침 위 원뿔(반각 35°)·0.12 m 안의
가장 먼 Stalk 정점까지라는 근사라서, 화방 공유 화방대를 따라가면 길이 p95 가 상한 0.12 m 에 가까워질 수 있다.
p95 가 0.12 m 근처이거나 기울기가 비정상적이면 체인을 만들기 전에 알린다 (`assets/` 는 다시 만들 수 있다).

## 4. 실행 (Task 9~11 구현 후 사용)

모든 명령은 `cd ~/Desktop/cobot3/ros_ws/src/RL` 에서, `RL_SHARED_DIR` 를 설정한 셸에서 실행한다.

### 4-1. 환경 스모크 (Task 9)

```bash
~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option approach --pc 1 --seed 0 --num_envs 16 --max_iterations 1 --headless 2>&1 | tee ~/Desktop/cobot3/logs/rl_smoke_env.log
# --option observe|push|retract 로 반복 (로그 rl_smoke_env_{option}.log)
```

### 4-2. 옵션 사전학습 (Task 10, 어느 PC·어느 옵션이든 가능)

```bash
# 예: PC2 밀어내기
~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option push --pc 2 --seed 0 --num_envs 256 --headless 2>&1 | tee ~/Desktop/cobot3/logs/rl_train_pc2_push_seed0.log
# 예: PC1 접근 (시드 다르게 2회 이상)
~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option approach --pc 1 --seed 0 --num_envs 256 --headless 2>&1 | tee ~/Desktop/cobot3/logs/rl_train_pc1_approach_seed0.log
```

끝나면 `$RL_SHARED_DIR/pc{n}_{option}_seed{s}.pt` 로 내보낸다 (같은 이름이 있으면 `FileExistsError`).

### 4-3. 상위 Option-Critic 학습 (Task 10)

```bash
# (a) 기본안: 옵션 고정 + VG
~/IsaacLab/isaaclab.sh -p scripts/train_oc.py --mode named --pc 1 --seed 0 --headless 2>&1 | tee ~/Desktop/cobot3/logs/rl_train_pc1_oc_named_seed0.log
# (b) 비교: 순수 OC, 옵션 수 2 · 4
~/IsaacLab/isaaclab.sh -p scripts/train_oc.py --mode pure --num_options 2 --pc 2 --seed 0 --headless 2>&1 | tee ~/Desktop/cobot3/logs/rl_train_pc2_oc_pure2_seed0.log
```

### 4-4. 평가 (가) (Task 11)

```bash
~/isaacsim/python.sh scripts/extract_layouts.py 2>&1 | tee ~/Desktop/cobot3/logs/rl_extract_layouts.log
~/IsaacLab/isaaclab.sh -p scripts/evaluate.py --policy v2 --maps c40 c50 c60 c70 c80 c90 --seeds 1000-1099 --headless 2>&1 | tee ~/Desktop/cobot3/logs/rl_eval_v2.log
~/IsaacLab/isaaclab.sh -p scripts/evaluate.py --policy <체크포인트.pt> --maps c40 c50 c60 c70 c80 c90 --seeds 1000-1099 --headless 2>&1 | tee ~/Desktop/cobot3/logs/rl_eval_policy.log
```

(4절의 인자 이름은 계획 기준이며, Task 9~11 구현 때 실제 인자에 맞춰 이 README 를 고친다.)
