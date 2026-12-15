# M0609 결합 수확로봇 수확·회수(RL) + 적재(Rule-based IK) 구성안 (v3.2)

> **기반 설계서**: [rl_approach_design_v2.md](file:///home/rokey/cobot3-taewon/ros_ws/src/taewon/taewon_nav_vision/docs/enhancement/rl_approach_design_v2.md)  
> **기준 통합 씬**: [final_test.usd](file:///home/rokey/cobot3-taewon/world/integration/final_test.usd)  
> **참고 브리지**: [sim_bridge_node.py](file:///home/rokey/cobot3-taewon/isaac_ws/isaacpjt/taewon/sim_bridge_node.py)  
> **작성일**: 2026-12-15

---

## 1. 개요 및 기존 v2 대비 확장 방향

기존 `v2` 설계서는 **M0609 팔 단독 환경**에서 딸기 줄기 앞 접근·정렬(`dist < 15 mm`)까지만 학습 대상으로 삼았다.  
본 **v3.2 구성안**은 실제 프로젝트 통합 씬([final_test.usd](file:///home/rokey/cobot3-taewon/world/integration/final_test.usd))과 동일한 결합 로봇을 사용하여, **가장 충돌 위험이 큰 구간(접근 → 스펀지 파지·절단 → 베드 밖 무충돌 회수)은 RL**로 학습하고, **장애물이 없는 후방 이송·적재 구간은 Rule-based IK**로 처리하는 **하이브리드 구조**이다.

| 구분 | 기존 v2 설계서 | 신규 v3.2 구성안 (확정) |
| :--- | :--- | :--- |
| **로봇 구성** | M0609 + 커스텀 그리퍼 (단독 고정) | **MiR250 + 4개 아웃리거 + MountPedestal + M0609 + 커스텀 그리퍼** |
| **RL 작업 범위** | 줄기 앞 접근 및 Yaw 정렬 | **① 접근·정렬 → ② 스펀지 파지·절단 → ③ 베드 밖 안전 구역까지 무충돌 회수** |
| **적재 처리** | 범위 외 | **Rule-based IK**: RL 회수 완료 지점 → 적재로봇(`/World/Robot_Harvest/MiR250`) 위 상자 투하 |
| **충돌 대상** | 고설베드 + 인접 딸기·줄기 | 위 항목 + **MiR250 차체/아웃리거 + 파지 중인 딸기 본체** |
| **행동 공간** | 4차원 `(Δx, Δy, Δz, Δyaw)` | **4차원 Cartesian `(Δx, Δy, Δz, Δyaw)` + 휴리스틱 그리퍼 조율** *(arXiv:2607.14708 반영)* |
| **알고리즘** | SAC/PPO 선택 | **병렬 PPO (8~16대)** 중심 (예상 학습 시간 약 25~45분) |

---

## 2. 결합 로봇 및 작업 환경 사양 (`final_test.usd` 실측 기반)

[final_test.usd](file:///home/rokey/cobot3-taewon/world/integration/final_test.usd) 내부 수확로봇 계층과 [sim_bridge_node.py](file:///home/rokey/cobot3-taewon/isaac_ws/isaacpjt/taewon/sim_bridge_node.py)의 제어 규약을 그대로 반영한다.

### 2.1 결합 로봇 기구학 구조
1. **모바일 베이스 (`/World/MiR250`)**:
   * 차체 + `MountPedestal` (`AdapterPlate z=0.318 m`, `PedestalColumn z=0.441 m`)
   * **4개 아웃리거**: `outrigger_FL_joint`, `outrigger_FR_joint`, `outrigger_RL_joint`, `outrigger_RR_joint` (`PhysicsPrismaticJoint`)
     * 주행 시 수축 `OUTRIGGER_RETRACT_M = 0.055 m` / 수확 작업 시 전개 `OUTRIGGER_EXTEND_M = -0.004 m`
     * RL 학습 에피소드는 **수확 위치 정차 및 아웃리거 전개 완료 상태**에서 시작한다.
2. **매니퓰레이터 (`/World/M0609`)**:
   * `MiR250` 상단 페데스탈 위에 장착 (`base_link` 높이 `z = 0.554 m`)
   * 6축 관절 (`joint_1` ~ `joint_6`), 기준 홈/스캔 자세 기반 Lula IK(`LulaKinematicsSolver`) 사용
3. **커스텀 그리퍼 (RG2 + 스펀지 패드 + 니퍼 날)**:
   * `finger_joint` (`PhysicsRevoluteJoint`): 그리퍼 개폐 구동
   * `left_grip_pad_joint`, `right_grip_pad_joint` (`PhysicsPrismaticJoint`): **내부 스펀지 패드** (줄기를 완충 파지)
   * `left_nipper_tip`, `right_nipper_tip` (`left/right_triangle_blade_joint`): **절단 날**
   * 절단/투하 물리 판정 기준 (`sim_bridge_node.py` 동일):
     * 절단 트리거: `finger_joint >= 1.130 rad (CUT_TRIGGER_RAD)` 및 팁-목표 거리 `<= 0.12 m`
     * 투하(Release) 임계: `finger_joint < 0.95 rad (RELEASE_THRESHOLD_RAD)`
4. **적재 로봇 및 적재함 (`/World/Robot_Harvest/MiR250` + `/World/Crates/empty_harvest_0`)**:
   * `final_test.usd` 실측 기준, 수확로봇(`/World/MiR250`, `(-1.500, 1.920, 0.000)`) 바로 뒤/옆에 적재로봇(`/World/Robot_Harvest/MiR250`, `(-1.496, 1.050, 0.000)`)이 정차하고, 그 상단에 수확 상자(`/World/Crates/empty_harvest_0`, 중심 `(-1.500, 1.050, 0.537)`, 상단 테두리 높이 `z=0.577 m`)가 놓여 있다.
   * M0609 베이스 기준 상대 위치는 약 `(0.00, -0.87, +0.023) m`로 최대 도달 거리 경계에 가까우므로, Rule-based IK 적재 시에는 **적재로봇 정차 간격을 `0.72 ~ 0.75 m` 이내로 유지하거나 수확로봇 쪽 상자 개구부(`r_xy <= 0.75 m`)를 투하 목표점으로 설정**해 `IK fail`을 방지한다.
   * 학습 및 E2E 검증 시 적재로봇의 정차 편차(코너/통로 진입 오차 포함)를 반영해 상자 위치를 `r_xy <= 0.75 m` 범위 내 `±0.05 m` (XY), `±15°` (Yaw)로 변동 검증한다.

### 2.2 확장된 충돌 및 안전 모델
* **그리퍼 근사 구(Sphere)**: 기존 3구(`tcp`, `mid`, `body`) 유지
* **파지 딸기 보호 구 (Phase 2 전용)**: 절단 후 그리퍼에 딸기가 물려 있는 동안은 **파지된 딸기 중심 + 반경(`r ≈ 0.020 m`)**을 추가 충돌 검사 구에 포함한다. (딸기를 들고 나오다가 다른 딸기나 베드에 부딪히는 것 방지)
* **차체/적재함 금지 영역**:
  * 고설베드 프레임 AABB
  * **MiR250 차체·아웃리거 하우징 AABB** (회수 중 로봇 팔이 차체/아웃리거를 치지 않도록 보호)
  * **적재함 테두리(`Rim`/`Wall`)**: 투하 시 상단 개구부 위로 진입하도록 유도

### 2.3 물리 기반 줄기·딸기 모델 및 매 에피소드 랜덤 생성
기존 단순 기하 거리 계산 대신, **실제 물리 콜라이더·탄성 조인트를 가진 줄기·딸기 유닛**을 매 에피소드 무작위로 생성해 학습한다.

1. **줄기·딸기 물리 계층 (`final_test.usd`의 `CutJoint` 구조 확장)**:
   * `Stem_Root` (베드 측 고정 앵커) ─ `[탄성 조인트: D6/Spherical, Stiffness + Damping 적용]` ─> `Stem_Link` (캡슐 `RigidBody + Collider`, 반경 `3~4 mm`) ─ `[CutJoint]` ─> `Fruit` (타원/구 `RigidBody + Collider`)
   * **물리 상호작용**: 그리퍼나 팔이 줄기 또는 인접 딸기를 스치면 실제로 **휘어지고 흔들리며**, 접촉/변위 발생 시 `r_contact = -1.5` 페널티가 부과된다.
   * **절단 연동**: Phase 1에서 `finger_joint >= 1.130 rad` 달성 시 목표 딸기의 `CutJoint`가 해제(`physics:jointEnabled=False`)되고, `Fruit`은 스펀지 패드 사이에서 파지 상태로 전환되어 회수된다.
2. **에피소드별 랜덤 생성 (`Procedural Spawner`)**:
   * 병렬 8~16대 시뮬레이션 속도를 유지하기 위해 전체 밭이 아닌 **로봇당 작업 구역 내 목표 1개 + 방해 딸기·줄기 `0~3개`만** 물리 활성화한다.
   * `reset()` 때마다 베드 앞 유효 작업 범위(`r_xy ∈ [0.38, 0.72] m`, `z ∈ [0.18, 0.36] m`) 내에 아래 파라미터를 무작위 샘플링한다:
     * **목표 딸기·줄기 (1개)**: 위치 `(x, y, z)`, 줄기 길이(`4 ~ 8 cm`), 줄기 기울기(Pitch/Roll `±20°`), 딸기 반경(`14 ~ 22 mm`, Stage 4 기준)
     * **방해 딸기·줄기 (`0~3개`, Stage 2~4)**: 목표 주변 `4 ~ 12 cm` 반경 내에 상호 최소 간격 `3.5 cm`를 유지하며 무작위 배치
   * **접근 목표점 및 풀(Pool) 재사용**: 줄기 상단 절단 목표점의 실제 물리 좌표를 매 스텝 `rel_target`으로 갱신하며, 매 에피소드 Prim 생성·삭제 대신 초기화 시 로봇당 `목표 1개 + 방해 3개` 풀을 1회만 생성해 `reset()` 시 위치·각도·`CutJoint`만 재설정한다.

---

## 3. MDP 설계 (RL: 접근·파지·절단·회수 3-Phase)

### 3.1 작업 Phase 정의
RL 에피소드 1회는 아래 3개 Phase를 거치며, **베드 밖 안전 회수 구역 도달 시 RL을 성공 종료**하고 **Rule-based IK 적재 핸들러**로 제어권을 넘긴다.

1. **Phase 0 (`Approach`)**: 줄기 앞 목표 지점 접근 및 Yaw 정렬
2. **Phase 1 (`Grasp & Cut`)**: 스펀지 패드로 줄기를 파지하면서 `finger_joint`를 닫아 절단 수행
3. **Phase 2 (`Retract`)**: 파지한 딸기를 들고 베드·인접 딸기·줄기·차체를 피해 베드 밖 안전 회수 구역(`y <= bed_min_y - 0.15 m`)까지 무충돌 후퇴

### 3.2 관측 공간 (38차원, `Box(-10.0, 10.0, shape=(38,))`)
기존 `v2`의 33차원 골격에 **Phase 정보(3) + 그리퍼/파지 상태(2)**를 추가한다. (그리퍼 개폐는 휴리스틱 Phase Coordinator가 담당하고, 적재함 이동은 Rule-based IK가 담당하므로 `prev_action`은 4차원 유지, `rel_crate`는 제외한다.)

| 항목 | 차원 | 설명 |
| :--- | :---: | :--- |
| 관절 각도 `q / π` | 6 | M0609 6축 관절 각도 |
| 관절 속도 `clip(dq / 3.0, -1, 1)` | 6 | M0609 6축 각속도 |
| 목표 줄기 상대 위치 `rel_target` | 3 | `stem_target - tcp_pos` (Phase 2에서는 0 마스킹) |
| Yaw 오차 `[sin(ψ_err), cos(ψ_err)]` | 2 | 목표 접근 각도 오차 |
| 최근접 장애물 3개 `(rel_x, rel_y, rel_z, d_surf)` | 12 | 인접 딸기·베드·차체 중 표면 거리 가장 가까운 3개 |
| 직전 행동 `prev_action` | 4 | `(Δx, Δy, Δz, Δyaw)` |
| **현재 Phase 원-핫 `phase_onehot`** | **3** | `[Approach, Grasp&Cut, Retract]` |
| **그리퍼/파지 상태 `[finger_norm, is_holding]`** | **2** | `finger_joint / 1.2`, 절단 후 파지 여부 (`0` 또는 `1`) |

### 3.3 행동 공간 (4차원 `Box(-1.0, 1.0, shape=(4,))`) + 휴리스틱 그리퍼 조율
`arXiv:2607.14708`의 *Heuristic Phase Coordination* 구조를 채택하여, **연속 공간 모션(회피·접근·회수)은 PPO가 전담**하고 **그리퍼 개폐 이벤트는 Phase Coordinator가 안전하게 제어**한다. (조기 낙하·허공 절단 탐색 낭비를 원천 차단)
* `act[0:3]`: Cartesian TCP 위치 증분 `(Δx, Δy, Δz)` — 최대 `5 mm/step`
* `act[3]`: TCP `Δyaw` — 최대 `2 deg/step` (Pitch·Roll 수평 접근 고정 + Lula IK)
* **그리퍼 조율 규칙 (`Phase Coordinator`)**:
  * **Phase 0 (`Approach`)**: 그리퍼 열림 고정 (`finger_joint = 0.0 rad`)
  * **Phase 1 (`Grasp & Cut`)**: 목표 정렬(`dist < 15 mm`, `|yaw_err| < 20°`) 2스텝 유지 시 자동 진입 → **약 10스텝 동안 TCP 이동을 동결(`act = 0` 마스킹)한 채** 스펀지 패드로 줄기를 감싸며 `finger_joint`를 닫아 `>= 1.130 rad` 도달 시 절단·파지 완료
  * **Phase 2 (`Retract`)**: 파지 유지(`finger_joint` 잠금) 상태로 베드 밖 안전 구역까지 RL이 회수 → 종료 후 Rule-based IK가 상자 위에서 `< 0.95 rad`로 열어 투하

### 3.4 보상 함수 설계 (v2 계수 계승 + Phase별 보상)

#### ① 전 Phase 공통 안전·효율 보상 (v2 기준 유지)
* **근접 회피**: `r_near = -15.0 * max(0.0, 0.02 - d_surf_min)` *(Phase 2에서는 파지 딸기 표면 포함)*
* **접촉 페널티**: `r_contact = -1.5` (인접 딸기·숨겨진 줄기 접촉 시)
* **강한 충돌 종료**: `r_term = -15.0` (베드/MiR250 차체/적재함 벽면 강한 충돌 시 즉시 종료)
* **평활도 / 시간 / IK 실패**: `r_smooth = -0.01 * ||Δact||²`, `r_time = -0.02`, `r_ik_fail = -5.0`
* **근접 감속·손상 방지 (`DRFW-TQC` 반영)**: 목표 5 cm 이내(`dist < 0.05 m`) 접근 시 과도한 관절 속도(`||dq||`)나 급가속으로 스펀지가 딸기를 치지 않도록 `r_gentle = -0.05 * max(0, ||dq|| - 0.8)` 적용

#### ② Phase별 진행·달성 보상
* **Phase 0 (`Approach`)**:
  * 거리 감소 `r_prog = clip(50.0 * (d_prev - d_curr), -0.5, 0.5)` + `r_yaw`
  * `dist < 0.015 m` & `|ψ_err| < 20°` 2스텝 유지 시 **Phase 0 완료 보너스 `+5.0`** → Phase 1 진입
* **Phase 1 (`Grasp & Cut`)**:
  * Phase Coordinator가 **TCP 이동을 동결한 상태**로 스펀지 파지 및 `finger_joint >= 1.130 rad` 절단을 수행 → 절단·파지 성공 시 **보너스 `+10.0`** → Phase 2 진입 (딸기 `kinematicEnabled=True`, 관절 해제)
* **Phase 2 (`Retract` — 베드 밖 안전 회수)**:
  * **회수 탈출 유도**: 절단 지점으로부터 베드 앞 안전 회수 영역(`y <= bed_min_y - 0.15 m`, `z >= 0.20 m`)으로 빠져나올수록 거리 감소 보상 `r_prog_retract = clip(50.0 * (y_prev - y_curr), -0.5, 0.5)` 부여
  * 안전 회수 구역(`y <= bed_min_y - 0.15 m`, `z >= 0.20 m`, `d_surf_min >= 0.02 m`) 도달 시 **최종 RL 회수 성공 보상 `+20.0`** (에피소드 성공 종료 → 이후 Rule-based IK가 적재함 투하 수행)

---

## 4. 4단계 커리큘럼 학습 전략 (병렬 PPO) + Rule-based IK 적재

| 단계 | 학습 내용 | 환경 난이도 (장애물/잡음) | 목표 및 다음 단계 기준 |
| :---: | :--- | :--- | :--- |
| **Stage 1** | **접근 + 파지·절단 기본기** | 방해 딸기 0개, 줄기 0개 | `Approach -> Grasp&Cut` 성공률 `>= 90%` |
| **Stage 2** | **군집 회피 접근 + 절단** | 방해 딸기 1~3개 + 줄기 2개 | 충돌률 낮추며 절단 성공률 `>= 85%` |
| **Stage 3** | **무충돌 회수 집중** | 절단 직후 상태로 리셋 → 안전 회수 구역 탈출 집중 | 파지 딸기 포함 회수 성공률 `>= 90%` |
| **Stage 4** | **전 주기 통합 (RL) + 도메인 랜덤화** | `Approach -> Cut -> Retract` 연속 연결 + 딸기 크기 변이 + 잡음 | 회수 완료 성공률 `>= 85%` + 100고정 시드 평가 |

### 4.1 Stage 4 & 후속 Rule-based IK 적재 동작
* **Stage 4 (RL 통합 + 도메인 랜덤화)**: Stage 1~3의 개별 역량을 하나로 연결하고, 숨겨진 줄기·센서 잡음·딸기 크기 변이(`14~22 mm`)를 인가해 실제 환경에서 절단 직후 곧바로 안전하게 회수하는 일반화 정책을 완성한다.
* **Rule-based IK 적재 (RL 종료 직후 실행)**:
  1. RL이 베드 밖 안전 회수 구역(`y <= bed_min_y - 0.15 m`)에서 정지하며 성공 종료
  2. **상공 선회 경유점**: `MiR250` 페데스탈·차체 충돌을 피하기 위해 상공 안전 높이(`z_base >= 0.30 m`)로 들어 올리며 `joint_1`을 후방 적재함 방향으로 선회
  3. **투하 및 복귀**: `empty_harvest_0` 상자 개구부 목표점(`r_xy <= 0.75 m`, 테두리 `z = 0.577 m` 위 상공 → 내부 하강)으로 `LulaKinematicsSolver` IK 이동 후 `finger_joint < 0.95 rad`로 그리퍼를 열면 `Fruit`의 `kinematicEnabled=False`로 전환해 상자 안으로 중력 낙하시키고 스캔 자세로 복귀

* **병렬 환경 구성**: `M0609ParallelVecEnv`를 결합 로봇(`/World/Env_i/MiR250` + `/World/Env_i/M0609`) 단위로 확장해 **8 ~ 16대 병렬 PPO**로 학습한다.
* **`VecNormalize` 승계 규칙 (`v2` 계승)**: `VecNormalize(norm_obs=True, norm_reward=False, clip_obs=10.0)`를 사용하며, Stage 전환(`1 → 2 → 3 → 4`) 시 모델 가중치(`.zip`)와 정규화 통계(`_vecnorm.pkl`)를 반드시 함께 승계한다.
* **리셋 최적화**: 매 에피소드마다 `MiR250`과 아웃리거는 전개된 정차 상태로 고정 초기화하고, 팔 관절과 딸기 상태만 리셋하여 시뮬레이션 속도를 유지한다.

---

## 5. 검증 방법 · 단계별 정량 지표 · 학습 전후 비교 계획

### 5.1 검증 수행 절차 (3단계 검증 체계)
1. **학습 전 환경·물리·보상 검증 (Unit & Smoke Check)**:
   * **보상 단조성 검증**: `① 무충돌 절단·회수 성공 > ② 일반 접근·회수 > ③ 접촉 발생 > ④ 강한 충돌/조기 낙하` 순위 자동 테스트 통과 확인
   * **물리 연동 검증**: 탄성 조인트가 적용된 줄기·딸기 스폰(`Procedural Spawner`), 접촉 시 물리 흔들림 및 페널티, `finger_joint >= 1.130 rad` 절단(`CutJoint` 해제)·파지(`kinematicEnabled=True`), 회수 중 파지 딸기 구 충돌 판정, `MiR250`/아웃리거 전개 및 충돌 AABB 정상 작동 확인
2. **학습 중 실시간 검증 (`ValMetricsCallback` & TensorBoard)**:
   * 학습 시드와 분리된 **고정 검증 시드(`seed=5000+`)**에서 매 `5,000` 스텝마다 결정론적(`deterministic=True`) 평가 20회 이상 수행
   * TensorBoard에 `val/success_rate`, `val/approach_collision_rate`, `val/retract_collision_rate`, `val/drop_rate`, `val/mean_reward`, `val/mean_steps` 실시간 기록
3. **최종 E2E 통합 검증 (RL 회수 + Rule-based IK 적재)**:
   * **고정 테스트 시드(`seed=1000~1099`, 100회)**에서 RL(접근·절단·회수) + Rule-based IK(상자 투하)까지 전 주기를 연결해 최종 성적 산출

### 5.2 단계별 학습 결과 지표 및 통과 기준 (Stage 1 ~ 4)

| 단계 | 핵심 검증 지표 (고정 검증 시드) | 다음 단계 승계 통과 기준 |
| :--- | :--- | :--- |
| **Stage 1** (접근+절단) | 절단 성공률, 접근 정밀도(`dist`, `yaw_err`), 평균 스텝 | `val/success_rate >= 90%`, `val/collision_rate <= 5%` |
| **Stage 2** (군집 회피+절단) | 방해 딸기·줄기 회피 절단 성공률, 접촉·충돌률 | `val/success_rate >= 85%`, `val/collision_rate <= 10%` |
| **Stage 3** (무충돌 회수) | 안전 회수 구역 도달률, **회수 충돌률**, **파지 낙하율** | `val/success_rate >= 90%`, `val/retract_collision_rate <= 5%`, `drop_rate = 0%` |
| **Stage 4** (전 주기 E2E) | **RL 회수 완료율**, 접근·회수 분리 충돌률, 낙하율, IK 실패율 | `val/success_rate >= 85%`, 총 충돌률 `<= 10%`, `drop_rate <= 2%` |

### 5.3 학습 전·후 정량 비교 방법 (Baseline vs RL)
동일한 난이도(Stage 4 조건: 방해 딸기 2~3개 + 숨겨진 줄기 2개 + 딸기 크기 변이 + 센서 노이즈)와 **동일한 100개 고정 시드(`seed=1000~1099`)**에서 학습 전 규칙 기반 모델과 학습 후 RL 모델을 1:1 비교한다.

* **비교 대상 (`v2` 6절 기준 계승)**:
  * **학습 전 Baseline 1 (Rule-based 직선)**: 직선 IK 접근 + 고정 거리(`15 mm`) 도달 시 즉시 절단 + 직선 후퇴(회수) + Rule-based IK 적재
  * **학습 전 Baseline 2 (휴리스틱 우회)**: 최근접 장애물 1개에 대해 측면 우회 경유점을 1회 삽입하는 규칙 기반 제어기 + Rule-based IK 적재
  * **학습 후 (RL v3.2 Hybrid)**: PPO 정책(접근·무충돌 회수) + Phase Coordinator(스펀지 파지·절단) + Rule-based IK 적재
* **통계 검정 (`v2` 계승)**: 100고정 시드 쌍대 비교 결과에 대해 성공률/충돌률은 **Fisher 정확 검정**, 위치 오차(`median` / `p95`) 및 스텝 수는 **Wilcoxon 부호순위 검정**으로 유의성(`p < 0.05`)을 확인한다.
* **정량 성과 비교표 (측정 항목 및 목표)**:

| 평가지표 | 측정 정의 | 학습 전 (Baseline) | 학습 후 (RL v3.2 목표) |
| :--- | :--- | :---: | :---: |
| **전 주기 성공률 (%)** | 접근·절단·회수·적재함 투하까지 무충돌/무낙하 완료 비율 | 실측 기록 (기준선) | **Baseline 대비 향상 (≥ 85%)** |
| **접근 충돌률 (%)** | 접근~절단 중 인접 딸기·줄기·베드 접촉/충돌 에피소드 비율 | 실측 기록 (예: ~20%) | **50% 이상 상대 감소 (≤ 8%)** |
| **회수 충돌률 (%)** | 절단 후 회수 중 파지 딸기·그리퍼의 주변 충돌 비율 | 실측 기록 (기준선) | **≤ 5%** |
| **파지 낙하율 (%)** | 절단 후 적재 전 그리퍼 조기 열림/낙하 비율 | 실측 기록 (기준선) | **≤ 2% (목표 0%)** |
| **평균 사이클 스텝 / 시간** | 에피소드 시작~투하 완료까지 소요 스텝 수 및 시간(s) | 실측 기록 (기준선) | **Baseline과 동등 이하 유지** |

---

## 6. 다음 구현 순서 (협의 후 진행)
1. **결합 로봇 단일 에셋/스테이지 검증**: `final_test.usd`에서 수확로봇(`MiR250` + 아웃리거 + `M0609` + 적재함)을 분리/참조하는 경량 RL 전용 서브 씬 또는 스포너 작성
2. **RL 환경 구현 (`harvest_retract_env.py` / `harvest_retract_vec_env.py`)**: 38차원 관측, 4차원 행동 + Phase Coordinator(스펀지 파지·절단), 파지 딸기 충돌 검사 + Rule-based IK 적재 핸들러 구현
3. **보상 순위 & 물리 스모크 테스트**: 절단·파지·투하 물리 연동이 RL 스텝 루프 안에서 정상 동작하는지 검증 후 Stage 1부터 순차 학습 시작

---

## 7. GPU PC 2대 활용 학습 전략

현재 구조는 1대의 PC에서도 **8~16대 병렬 PPO**로 빠르게 학습(전체 약 25~45분)할 수 있으므로, 네트워크 동기화 오버헤드가 큰 분산 러너보다 **2대의 PC를 독립 병렬 실행해 탐색 효율과 개발 속도를 2배로 높이는 전략**이 가장 효율적이다.

### 7.1 권장 운영 방식: 역할 분담 + 다중 시드/하이퍼파라미터 병렬 탐색

| 활용 단계 | **GPU PC 1** | **GPU PC 2** | 기대 효과 |
| :--- | :--- | :--- | :--- |
| **초기 검증 & 선행 학습** | `Stage 1 → Stage 2` (접근·군집 회피·절단) 순차 학습 | **동시에** `Baseline 1/2` 100시드 벤치마크 + `Stage 3` (무충돌 회수) 선행 검증 | 대기 시간 없이 기준선 측정과 회수 튜닝 동시 완료 |
| **Stage 4 통합 & 튜닝** | `seed=0`, 기본 보상 계수(`r_near=-15.0`)로 Stage 4 학습 | `seed=1`, **변형 설정**(`r_near=-25.0` 또는 `lr=2e-4`)으로 동시 학습 | 시드 편차·보상 튜닝 시행착오를 한 번에 2배속 검증 |
| **최종 모델 선발** | 동일 **100 고정 시드(`seed=1000~1099`)** 평가 | 동일 **100 고정 시드(`seed=1000~1099`)** 평가 | 성공률·충돌률·통계 검정 결과가 가장 우수한 모델 1종 채택 |

### 7.2 (선택) 단일 대규모 학습 가속 (Multi-Node Rollout)
* Stage 4 도메인 랜덤화 학습량을 `200만+ steps` 이상으로 크게 늘려야 할 경우에만 고려한다.
* **PC 1**을 Learner + `16 envs`, **PC 2**를 Remote Rollout Worker `16 envs`로 연결(gRPC/ZMQ 또는 Ray RLlib)해 **총 32 envs**로 데이터를 수집한다.
* 다만 현재 SB3 기반 커리큘럼에서는 셋업 복잡도와 네트워크 직렬화 지연 대비 **7.1의 독립 병렬 탐색 + Best 모델 채택**이 훨씬 안정적이고 빠르다.

### 7.3 두 PC 간 동기화 규약
1. **코드·에셋 일치**: 두 PC 모두 동일한 Git 커밋과 동일한 USD/URDF(`final_test.usd`, 커스텀 그리퍼 USD)를 사용한다.
2. **체크포인트 쌍(Pair) 전달**: Stage 승계나 모델 공유 시 반드시 **`.zip`과 `_vecnorm.pkl`을 함께** 복사(`scp` 등)한다.
3. **공통 평가 시드**: 비교 공정성을 위해 두 PC의 최종 `--eval`은 반드시 동일한 `seed=1000~1099` (100회)로 실행한다.
