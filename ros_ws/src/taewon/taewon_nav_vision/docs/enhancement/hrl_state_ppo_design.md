# M0609 계층적 강화학습(HRL) 구성안 — 방식 D 독립병렬 · 상태공간 PPO

> **참고 문헌 및 기준 문서**:
> - *VGPA: Vision-Based Obstacle Separation for Strawberry Harvesting in Clusters Using HRL* (`arXiv:2607.13799v1`)
> - [hrl_2pc_parallel_guide.md](file:///home/rokey/Downloads/hrl_2pc_parallel_guide.md) (방식 D: 2PC 독립 병렬 실행 가이드)
> - [rl_design_v3.md](file:///home/rokey/cobot3-taewon/ros_ws/src/taewon/taewon_nav_vision/docs/enhancement/rl_design_v3.md) (결합 로봇 · 물리 줄기 · `harvest_eval` 기준)
> - [final_test.usd](file:///home/rokey/cobot3-taewon/world/integration/final_test.usd) / [damage.yaml](file:///home/rokey/cobot3-taewon/ros_ws/src/Hoteasik/harvest_eval/config/damage.yaml)
> **작성일**: 2026-12-15

---

## 1. 개요 및 핵심 설계 방향

본 구성안은 밀집 딸기 군집 환경에서의 수확 성공률을 극대화하기 위해, **VGPA 논문의 계층적 강화학습(HRL) 구조**를 우리 프로젝트의 **상태공간(State-space) + 병렬 PPO + 방식 D(2PC 독립 병렬)** 체계로 재설계한 구현안이다.

| 설계 축 | 적용 방식 | 채택 이유 |
| :--- | :--- | :--- |
| **계층 구조 (HRL)** | **High-Level Option Policy** + **Low-Level Skill Policies** | 접근·장애물 분리·회수의 성격이 달라 하위 스킬을 분리해야 간섭(망각) 없이 수렴 |
| **관측·제어 방식** | **상태공간(State-space) PPO** (`38~42차원` + 4D Cartesian) | 픽셀 RGB-D + DDPG 대비 Isaac Sim 병렬 학습 속도·안정성이 압도적으로 높음 |
| **2PC 병렬 전략** | **방식 D: 2PC 독립 병렬 실행** (`통신 지연 0`) | 1Gbps 랜선 DDP 병목 없이 두 PC의 GPU를 100% 가동해 실험 효율 2배 확보 |
| **로봇 및 물리** | **MiR250 + 아웃리거 4개 + M0609 + 커스텀 그리퍼** + 물리 줄기 풀 | 실제 통합 씬과 동일한 기구학·충돌·`harvest_eval` 멍 지표 반영 |
| **적재 처리** | **RL(회수 완료) + Rule-based IK(상자 투하)** 하이브리드 | 장애물 없는 후방 적재는 Rule-based IK로 100% 안정 처리해 RL 탐색 시간 절감 |

---

## 2. 결합 로봇 및 물리 환경 사양

### 2.1 로봇 및 작업 공간
* **결합 로봇 (`final_test.usd`)**: `/World/MiR250` (아웃리거 4개 전개) + `MountPedestal` + `/World/M0609` (`base_link z=0.554 m`) + 커스텀 그리퍼 (`finger_joint`, 스펀지 `left/right_grip_pad_joint`, 니퍼 `left/right_nipper_tip`)
* **적재로봇 및 상자**: `/World/Robot_Harvest/MiR250` 위 `/World/Crates/empty_harvest_0` (`r_xy <= 0.75 m` 개구부 투하)

### 2.2 물리 기반 줄기·딸기 풀 & `harvest_eval` 멍 지표 연동
* **물리 풀(Pool 재사용)**: 로봇당 **목표 1개 + 방해 딸기·줄기·잎 0~3개**를 초기화 시 1회 생성 (`Stem_Root ─[탄성 D6 조인트]─> Stem_Link(캡슐 RigidBody) + Leaf(경량 판형 Collider) ─[CutJoint]─> Fruit`)하고, `reset()` 시 위치·줄기 길이(`4~8 cm`)·기울기(`±20°`)·반경(`14~22 mm`)만 재설정한다. 그리퍼가 줄기·잎을 밀면 탄성으로 옆으로 제쳐진다.
* **팀 공통 멍/손상 지표 (`harvest_eval`)**:
  * 파지 압력 임계 힘 `f_grip_n = 10.0 N`, 충격 임계 충격량 `j_impact_ns = 0.02 N·s`
  * 등급 `none (< 0.1)` / `light (0.1 ~ 0.5)` / `severe (>= 0.5)`
  * 평가 집계: `cut_damage_mean` (수확 딸기 평균 멍), `severe 비율`, `neighbor_damaged` (이웃 미절단 딸기 손상 수)

---

## 3. 계층적 MDP 설계 (State-space HRL + PPO)

### 3.1 계층 역할 분담
1. **High-Level Policy (`π_H`, Discrete Option PPO)**:
   * 주기적(예: `10 steps`마다 또는 Option 종료 조건 달성 시)으로 현재 가림/밀집 상태와 파지 상태를 보고 **4개 Option 중 1개**를 선택한다.
   * `Option 0 (Direct Push-Approach)`: 가림이 약할 때 줄기·잎을 부드럽게 스치며 목표 줄기로 직접 접근
   * `Option 1 (Active Obstacle Separation)`: VGPA 핵심 아이디어 — 가림이 심할 때 접근 전 **다른 줄기·잎을 먼저 옆으로 밀어 제쳐(Push-Aside)** 파지 공간을 확보
   * `Option 2 (Grasp & Cut Trigger)`: 목표 정렬 완료 시 **Phase Coordinator**를 호출해 TCP 동결 후 스펀지 파지·절단(`finger_joint >= 1.130 rad`)
   * `Option 3 (Safe Retract)`: 절단 후 파지 딸기 보호 구를 포함해 베드 밖 안전 회수 구역(`y <= bed_min_y - 0.15 m`)까지 무충돌 회수
2. **Low-Level Skill Policies (`π_L`, Continuous State-space PPO)**:
   * **Skill A (`Push-Aside Approach Skill`, PC 1 전담)**: Option 0/1 수행 — **우회 회피가 아니라 가리는 줄기·잎을 멍 임계(`j_impact < 0.02 N·s`, `f < 10 N`) 이하의 부드러운 힘으로 밀어내며** 목표 파지점까지 진입·정렬
   * **Skill B (`Retract Skill`, PC 2 전담)**: Option 3 수행 — 이미 파지한 딸기가 주변 열매·베드·MiR250 차체에 부딪히지 않도록 안전 회수 구역으로 탈출

### 3.2 상태공간 관측 (State-Space Observation)
* **Low-Level 관측 (`40차원`, `Box(-10, 10)`)**:
  * `q / π` (6) + `clip(dq / 3.0, -1, 1)` (6) + `rel_subgoal` (3) + `[sin(ψ_err), cos(ψ_err)]` (2) + 최근접 장애물 3개 `(rel_xyz, d_surf)` (12) + `prev_action` (4) + `option_onehot` (4) + `[finger_norm, is_holding, occlusion_score]` (3)
* **High-Level 관측 (`12차원`)**:
  * 목표 거리 `dist` (1), `yaw_err` (2), 전방 ROI 내 방해 딸기 수 및 최근접 `d_surf_min` (2), `occlusion_score` (가림 정도, 1), `is_holding` (1), `in_safe_zone` (1), 직전 Option 성공/충돌 플래그 (4)

### 3.3 행동 공간 및 안전 제약
* **Low-Level 행동 (4차원 `[-1, 1]`)**: `(Δx, Δy, Δz)` 최대 `5 mm/step`, `Δyaw` 최대 `2 deg/step` (Pitch·Roll 수평 고정 + `LulaKinematicsSolver` IK)
* **작업공간 하드 제약**: `z ∈ [0.05, 0.50] m`, `r_xy ∈ [0.35, 0.78] m`, 베드 내부 진입 차단, 회수 중 MiR250 차체/아웃리거 AABB 보호

### 3.4 보상 함수 설계 (VGPA + `harvest_eval` 멍 방지)
* **High-Level 보상 (`r_H`)**:
  * Sub-goal 달성 시 `+5.0` (`Approach/Separate`), 절단 성공 `+10.0`, 회수 완료 `+20.0`, 불필요한 Option 전환 `-0.5`, 강한 충돌/낙하 `-15.0`
* **Low-Level 보상 (`r_L`)**:
  * **진행/정렬**: `r_prog = clip(50*(d_prev - d_curr), -0.5, 0.5)`, `r_yaw`
  * **줄기·잎 밀어내기 허용 (`Skill A` 핵심)**: 접근 중 **줄기·잎과의 부드러운 접촉(`j_impact < 0.02 N·s`, `f < 10 N`)은 페널티를 주지 않고(허용)**, 밀어내어 목표 전방 ROI 여유 공간이 넓어지면 `+2.0` 보너스를 부여한다.
  * **멍/손상 방지**: 근접 5 cm 이내 저속 유도 `r_gentle = -0.05 * max(0, ||dq|| - 0.8)` + **이웃 열매/줄기에 `j_impact >= 0.02 N·s` 또는 `f >= 10 N` 이상의 과도한 충격(멍 유발) 시 `-5.0` 페널티**
  * **안전/효율**: 베드/차체 근접 `r_near = -15.0 * max(0, 0.02 - d_bed_min)`, 베드·차체 강한 충돌 `-15.0`, `Skill B(회수)` 중 파지 딸기 접촉 `-1.5`, `r_smooth`, `r_time = -0.02`, `r_ik_fail = -5.0`

---

## 4. 방식 D (2PC 독립 병렬) 학습 파이프라인

`hrl_2pc_parallel_guide.md`의 **방식 D (통신 지연 0, 독립 병렬)** 및 **계층별 분리 학습(하위 정책 Freeze → 상위 정책 학습)** 원칙을 그대로 따른다.

### 4.1 1단계: 하위 스킬 독립 병렬 학습 (PC 1 ↔ PC 2 동시 실행)
| 구분 | **PC 1 (태원)** | **PC 2 (태호)** |
| :--- | :--- | :--- |
| **전담 스킬** | **Skill A (`Approach & Separate`)** 학습 | **Skill B (`Retract`)** 학습 + **`Baseline 1/2` 100시드 측정** |
| **병렬 환경** | `8 ~ 12 envs` PPO (`--run_name pc1_skill_a`) | `8 ~ 12 envs` PPO (`--run_name pc2_skill_b`) |
| **탐험 전략** | Stage 1(단순) → Stage 2(군집·가림 분리) 커리큘럼 + `VecNormalize` 승계 | 절단 직후 리셋 → 도메인 랜덤화 회수 커리큘럼 + `VecNormalize` 승계 |
| **산출물** | `skill_a.zip` + `skill_a_vecnorm.pkl` | `skill_b.zip` + `skill_b_vecnorm.pkl` |

### 4.2 2단계: 하위 스킬 고정(Freeze) 후 High-Level Policy 독립 병렬 탐색
1. PC 1과 PC 2가 완성된 `skill_a` / `skill_b` 가중치(+ `_vecnorm.pkl`)를 서로 공유해 **동결(Freeze)**한다.
2. 양쪽 PC에서 **방식 D(다른 시드/하이퍼파라미터)**로 High-Level PPO를 동시 실행한다:
   * **PC 1**: `--seed 42 --run_name pc1_hl_s42` (기본 전문가 가이던스 감쇠율)
   * **PC 2**: `--seed 100 --run_name pc2_hl_s100` (변형 학습률 `lr=2e-4` 또는 가림 임계값 변형)
3. **로그 관리**: 모든 TensorBoard 로그는 `pc1_*`, `pc2_*` 접두사로 분리 저장해 비교 시 덮어쓰기를 방지한다.

---

## 5. 검증 방법 · 정량 지표 · 학습 전후 비교

* **고정 시드 체계**: Train 시드 / Val 시드(`5000+`) / Test 시드(`1000~1099`, 100회) 완전 분리
* **학습 전·후 비교 대상 (100 고정 시드, `Fisher 정확 검정` & `Wilcoxon 검정`)**:
  * **Baseline 1**: 직선 IK 접근 + 절단 + 직선 후퇴 + Rule-based IK 적재
  * **Baseline 2**: 단일 장애물 측면 우회 휴리스틱 + Rule-based IK 적재
  * **제안 HRL (State-space PPO + Rule-based IK)**

| 평가지표 | 측정 출처 | 목표 기준 |
| :--- | :--- | :--- |
| **전 주기 수확 성공률 (%)** | E2E 시뮬레이션 | **≥ 88%** (밀집 가림 포함 Baseline 대비 유의미 향상) |
| **접근 / 회수 충돌률 (%)** | 물리 접촉 판정 | 접근 **≤ 8%**, 회수 **≤ 5%** |
| **파지 낙하율 (%)** | 절단~투하 구간 | **≤ 2% (목표 0%)** |
| **수확 딸기 평균 멍 (`cut_damage_mean`)** | `harvest_eval` | **Baseline 대비 유의미 감소 (`severe` 등급 최소화)** |
| **이웃 딸기 손상 (`neighbor_damaged`)** | `harvest_eval` | **Baseline 대비 50% 이상 감소** |
