# M0609 계층적 강화학습(HRL) 구성안 — Option-Critic · Isaac Lab · 방식 D

> **기반 문서**:
> - [hrl_algorithms_and_components.md](file:///home/rokey/Downloads/hrl_algorithms_and_components.md) (Option-Critic 아키텍처)
> - [hrl_2pc_parallel_guide.md](file:///home/rokey/Downloads/hrl_2pc_parallel_guide.md) (방식 D: 2PC 독립 병렬 실행)
> - [hrl_state_ppo_design.md](file:///home/rokey/cobot3-taewon/ros_ws/src/taewon/taewon_nav_vision/docs/enhancement/hrl_state_ppo_design.md) (결합 로봇 · 줄기/잎 밀어내기 · `harvest_eval` 멍 지표)
> - [final_test.usd](file:///home/rokey/cobot3-taewon/world/integration/final_test.usd) / [damage.yaml](file:///home/rokey/cobot3-taewon/ros_ws/src/Hoteasik/harvest_eval/config/damage.yaml)
> **작성일**: 2026-12-15

---

## 1. 개요 및 기존 방식 대비 전환 이유

기존 SB3 `VecEnv` 방식은 Python CPU 루프(`LulaKinematicsSolver` + USD 조회) 병목으로 PC 1대당 `8~16대(~240 fps)`가 한계였다.  
본 구성안은 **Isaac Lab (`DirectRLEnv`)**의 GPU 텐서 완전 병렬화를 도입하여 **PC 1대당 512~1,024대 동시 학습**을 구현하고, 알고리즘은 중간 목표(Subgoal) 수동 설계 없이 **종단간(End-to-End)으로 스킬 전환 시점까지 함께 학습하는 Option-Critic**을 채택한다.

| 구분 | 기존 SB3 `VecEnv` + 수동 HRL | **신규 Isaac Lab + Option-Critic + 방식 D** |
| :--- | :--- | :--- |
| **시뮬레이션 엔진** | Isaac Sim + Python CPU 루프 (`8~16 envs`) | **Isaac Lab `DirectRLEnv` GPU 텐서 직결 (`512~1,024 envs`)** |
| **IK 연산** | CPU 순차 `LulaKinematicsSolver` | **GPU 일괄 `DifferentialIKController` (Batched Jacobian IK)** |
| **기대 속도 (1PC)** | `~200 ~ 250 FPS` | **`~15,000 ~ 40,000+ FPS` (약 60~150배 가속)** |
| **HRL 알고리즘** | 수동 전환 규칙 + 별도 하위/상위 학습 | **Option-Critic**: 상위 옵션 선택(`π_Ω`) + 내부 스킬(`π_ω`) + **종료 확률(`β_ω`) End-to-End 동시 학습** |
| **2PC 협업 (방식 D)** | 2대 분업 (`~40~55분`) | **2대 독립 병렬 (`512~1,024 envs × 2`, 통신 지연 0, `~15~25분` 내 복수 후보 완성)** |

---

## 2. Isaac Lab GPU 병렬 환경 설계 (`DirectRLEnv`)

### 2.1 결합 로봇 및 작업 씬 (`Cloned Environments`)
* **`env_spacing = 2.5 m`**, GPU 클로닝으로 `num_envs = 512 ~ 1024`개 환경 생성 (RTX 5080 16GB VRAM 기준)
* **결합 로봇 (`ArticulationCfg`)**: `MiR250` (아웃리거 4개 전개 상태 고정) + `MountPedestal` + `M0609` (`base_link z=0.554 m`) + 커스텀 그리퍼 (`finger_joint`, 스펀지 패드, 니퍼 날)
* **물리 줄기·잎·딸기 풀 (`RigidObject` + `D6Joint` + `ContactSensorCfg`)**:
  * 각 환경마다 목표 1개 + 방해 딸기·줄기·잎 `0~3개`를 탄성 조인트로 배치 (`reset_idx()` 시 GPU 텐서 연산으로 위치·기울기·반경 일괄 리셋)
  * `ContactSensorCfg`로 줄기·잎·이웃 열매에 가해지는 접촉 힘(`N`) 및 충격량(`N·s`)을 매 스텝 GPU 텐서로 수집

### 2.2 상태공간 관측 (`41차원` GPU Tensor)
* `q_norm` (6) + `dq_norm` (6) + `rel_target` (3) + `[sin(ψ_err), cos(ψ_err)]` (2)
* 최근접 장애물 3개 `(rel_xyz, d_surf)` (12) + `prev_action` (4)
* 현재 활성 옵션 원-핫 `option_onehot` (4) + `[finger_norm, is_holding, occlusion_score, in_safe_zone]` (4)

### 2.3 행동 공간 및 GPU Diff-IK
* **원시 행동 (`4차원`, `[-1, 1]`)**: `(Δx, Δy, Δz)` 최대 `5 mm/step`, `Δyaw` 최대 `2 deg/step`
* **GPU 일괄 제어**: `DifferentialIKController`로 512~1,024대 로봇의 6축 관절 목표(`q_des`)를 단일 행렬 연산으로 계산 (Pitch·Roll 수평 고정)

---

## 3. Option-Critic 기반 계층적 학습 구조

`hrl_algorithms_and_components.md`의 **Option-Critic** 프레임워크를 연속 제어(PPO/Actor-Critic 기반 Option-Critic)에 맞게 구성한다.

### 3.1 Option(스킬) 정의 (`Ω = {0, 1, 2, 3}`) 및 행동 전환 규칙
상위 정책 `π_Ω`와 종료 함수 `β_ω(s)`는 **"바로 접근할지 vs 밀어낼지, 그리고 밀어내기를 언제 멈추고 잡고-절단할지"**를 아래 4개 옵션으로 학습한다.

| Option ID | 스킬 이름 | 내부 정책 `π_ω(a\|s)` 역할 | 선택 및 종료(`β_ω`) 기준 |
| :---: | :--- | :--- | :--- |
| **`ω = 0`** | **Direct Approach** *(바로 접근)* | 가림이 없을 때 목표 파지점으로 직진·정렬 | **1. 바로 접근 가능할 때** 선택 / 정렬(`dist < 15 mm`, `\|yaw_err\| < 20°`) 완료 시 `β_0 → 1` |
| **`ω = 1`** | **Push-Aside** *(밀어내기)* | 줄기·잎이 길을 막을 때 부드럽게 옆으로 밀어 제쳐 파지 공간 확보 | **2. 목표 도달이 어려울 때** 선택 / **3. 잡고-절단할 수 있는 공간이 확보되면 즉시 `β_1 → 1`로 밀어내기 중단** |
| **`ω = 2`** | **Grasp & Cut** *(잡고 절단)* | TCP 정렬 유지/동결 + `finger_joint >= 1.130 rad`로 스펀지 파지 및 `CutJoint` 절단 | **3. 잡고-절단 가능 상태**면 밀어내기 대신 선택 / 절단 완료(`is_holding=1`) 시 `β_2 → 1` |
| **`ω = 3`** | **Safe Retract** *(무충돌 회수)* | 파지 딸기 보호 구를 포함해 이웃 열매·베드·MiR250 차체와 충돌 없이 안전 구역 탈출 | 절단 완료 후 선택 / `y <= bed_min_y - 0.15 m` 도달 시 `β_3 → 1` → **Rule-based IK 적재 이관** |

*(핵심: 목표 지점을 잡고-절단할 수 있는 상태(`dist < 15 mm` & ROI 경로 확보)가 되면 `β_1(s)`가 활성화되어 **밀어내기를 즉시 멈추고** `ω = 2 (Grasp & Cut)`로 전환하므로 불필요한 밀어내기를 하지 않는다.)*

*(이후 적재 구간은 기존 확정안과 동일하게 **Rule-based IK**가 상공 선회 `z >= 0.30 m` → 적재로봇 `Robot_Harvest/MiR250` 위 상자 `empty_harvest_0` (`r_xy <= 0.75 m`) 투하 처리)*

### 3.2 Option-Critic 3대 학습 컴포넌트 (End-to-End 동시 업데이트)
1. **상위 정책 (`π_Ω(ω|s)`) & Option-Value Critic (`Q_Ω(s, ω)`)**:
   * 현재 상태 `s`에서 각 옵션의 기대 가치 `Q_Ω(s, ω)`를 추정하고, 옵션이 종료될 때마다(또는 초기 강제 스텝 경과 후) 새로운 옵션 `ω`를 선택한다.
2. **옵션별 내부 정책 (`π_ω(a|s)`, Actor Heads)**:
   * 선택된 옵션 `ω`에 해당하는 연속 행동 분포 `N(μ_ω(s), σ_ω)`에서 `(Δx, Δy, Δz, Δyaw)`를 샘플링한다.
   * **PPO Clipped Surrogate Loss**를 옵션별로 적용해 Isaac Lab 대규모 배치(`512~1,024 envs`)에서 안정적으로 업데이트한다.
3. **종료 함수 (`β_ω(s) ∈ (0, 1)`, Termination Heads)**:
   * 각 스텝 종료 시 `Bernoulli(β_ω(s))`로 현재 옵션 유지/종료를 결정한다.
   * **Termination Gradient**: `∇_θ β_ω(s') · (Q_Ω(s', ω) - V_Ω(s') + η)`
   * **종료 정규화 항 (`η > 0`)**: 옵션이 매 스텝 무의미하게 바뀌는 현상(Option Thrashing)을 막기 위해 작은 페널티 `η` (예: `0.01 ~ 0.03`)를 부여한다.

### 3.3 단일 통합 보상 함수 (내재적 보상 설계 불필요)
Option-Critic의 장점대로 별도의 복잡한 내재적 보상 없이 **작업 전체 보상 `R(s, a)` 하나만으로** `π_Ω`, `π_ω`, `β_ω`를 동시에 학습한다:
* **접근 & 밀어내기**:
  * **바로 접근 (`ω=0`)**: 목표 거리 감소(`r_prog`) + 정렬(`r_yaw`), 불필요하게 우회하지 않고 직행할수록 보상
  * **밀어내기 (`ω=1`)**: 줄기·잎 부드러운 접촉(`j_impact < 0.02 N·s`, `f < 10 N`) 허용, 전방 ROI 공간 확보 시 `+2.0` 보너스. 단, **이미 잡고-절단할 수 있는 상태(`dist < 15 mm`, 경로 확보)에서도 계속 밀어내면 `-0.2/step` 페널티**로 즉시 `ω=2` 전환 유도
  * 파지점 정렬 완료 `+5.0`
* **절단 & 회수**: 절단 성공 `+10.0`, 안전 구역 회수 완료 `+20.0`
* **멍/안전 페널티 (`harvest_eval` 기준)**: 이웃 열매 과도한 충격(`j_impact >= 0.02 N·s` or `f >= 10 N`) `-5.0`, 근접 과속 `r_gentle`, 파지 낙하 `-15.0`, 베드/차체 강한 충돌 `-15.0`, 시간 `-0.02`

---

## 4. 방식 D (2-PC 독립 병렬 실행) 운영 계획

[hrl_2pc_parallel_guide.md](file:///home/rokey/Downloads/hrl_2pc_parallel_guide.md)의 **방식 D (통신 지연 0, 독립 병렬)**를 Isaac Lab + Hydra 설정 구조에 적용한다.

| 구분 | **PC 1 (태원)** | **PC 2 (태호)** |
| :--- | :--- | :--- |
| **병렬 환경 수** | `512 ~ 1,024 envs` (GPU 100% 가동) | `512 ~ 1,024 envs` (GPU 100% 가동) |
| **실행 인자 (Hydra)** | `--headless --seed 42 --run_name pc1_oc_s42` | `--headless --seed 100 --run_name pc2_oc_s100` |
| **탐색 파라미터** | 기본값 (`eta=0.01`, `lr=3e-4`, `r_gentle=-0.05`) | 변형값 (`eta=0.03`, `lr=5e-4`, `r_gentle=-0.10`) |
| **로그 분리** | `logs/option_critic/pc1_oc_s42/` | `logs/option_critic/pc2_oc_s100/` |

* **예상 소요 시간**: GPU 텐서 병렬화(`15,000 ~ 40,000 FPS`) 기준 **1,000만 ~ 2,000만 스텝 수렴까지 PC 2대 동시 약 `15 ~ 25분`** 내 2개의 독립 후보 모델 완성.
* **최종 선발**: 동일 100 고정 시드(`seed=1000~1099`)에서 전 주기 성공률, 충돌률, `harvest_eval` 멍 지표(`cut_damage_mean`, `neighbor_damaged`)를 비교해 최적 모델 1종 채택.

---

## 5. 사전 준비 및 구현 순서
1. **Isaac Lab 설치 (PC 1 & PC 2 공통)**: 기존 Isaac Sim 5.1 환경 위에 Isaac Lab 설치 및 `isaaclab.sh` 동작 확인
2. **Isaac Lab `DirectRLEnv` 환경 작성**: `M0609OptionCriticEnvCfg` + `DifferentialIKController` + 물리 줄기/잎/딸기 풀 구현
3. **Option-Critic PPO 학습기 작성**: Actor(`π_Ω`, `π_ω`), Critic(`Q_Ω`), Termination(`β_ω`) 네트워크 및 Hydra 실행 스크립트 작성
4. **스모크 테스트 & 방식 D 본 학습**: `512 envs` FPS·VRAM 측정 후 PC 1/PC 2 동시 학습 및 `Baseline 1/2` 대비 검증
