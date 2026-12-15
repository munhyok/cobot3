# M0609 계층적 강화학습(HRL) 논리구조 — 방식 D 독립병렬 · 상태공간 PPO

> **대응 구성안**: [hrl_state_ppo_design.md](file:///home/rokey/cobot3-taewon/ros_ws/src/taewon/taewon_nav_vision/docs/enhancement/hrl_state_ppo_design.md)  
> **참고 논문**: *VGPA* (`arXiv:2607.13799v1`) · [hrl_2pc_parallel_guide.md](file:///home/rokey/Downloads/hrl_2pc_parallel_guide.md)  
> **작성일**: 2026-12-15

---

## 1. 전체 계층적 제어 논리구조

우리 시스템은 **4개의 계층**이 위에서 아래로 명령을 내리고, 아래에서 위로 물리 상태와 보상/손상 피드백을 올려보내는 폐루프(Closed-Loop) 구조로 동작한다.

```mermaid
flowchart TD
    ENV["Isaac Sim PhysX + 물리 줄기·딸기 풀 + harvest_eval 멍 센서"]
    STATE["상태공간 관측 추출기 (State Extractor: 12D High / 40D Low)"]
    HL["상위 계층: High-Level Option Policy (State-space PPO)"]
    VG["가림 판단 & 초기 전문가 가이던스 (State-Guided Curriculum)"]
    LL_A["하위 스킬 A: Push-Aside Approach (줄기·잎 밀어내기 진입, PPO)"]
    LL_B["하위 스킬 B: Safe Retract (PPO)"]
    PC["휴리스틱 Phase Coordinator (TCP 동결 · 스펀지 파지 · CutJoint 절단)"]
    RB["Rule-based IK 적재 핸들러 (상공 선회 → 상자 투하 → 중력 낙하)"]
    GATE["안전·기구학 게이트 (작업공간 Clip + Lula IK + 차체/베드 충돌 차단)"]

    ENV -->|"관절/TCP/줄기좌표/접촉력"| STATE
    STATE -->|"12D 상태 (가림·거리·파지)"| HL
    VG -.->|"초기 옵션 가이던스 (점진 감쇠)"| HL
    HL -->|"Option 0/1"| LL_A
    HL -->|"Option 2 (정렬 완료 시)"| PC
    HL -->|"Option 3 (절단 완료 시)"| LL_B
    STATE -->|"40D 상태 + Option One-hot"| LL_A
    STATE -->|"40D 상태 + Option One-hot"| LL_B
    LL_A -->|"4D ΔTCP (Δx,Δy,Δz,Δyaw)"| GATE
    LL_B -->|"4D ΔTCP (Δx,Δy,Δz,Δyaw)"| GATE
    PC -->|"finger_joint >= 1.130 rad"| ENV
    GATE -->|"6축 관절 목표 q_cmd"| ENV
    LL_B -->|"안전 회수 구역 도달 시 제어권 이관"| RB
    RB -->|"상자 위 개방 (< 0.95 rad)"| ENV
```

---

## 2. 계층별 상세 논리 흐름

### 2.1 상태공간 관측 및 가림(`Occlusion`) 판단 논리
VGPA 논문은 카메라 RGB-D + YOLOv11로 ROI 내 방해 딸기를 찾지만, 본 구조는 시뮬레이터와 3D 인식 결과를 **상태공간 벡터**로 직결해 연산 병목을 없앤다.

1. **ROI 가림 점수(`occlusion_score ∈ [0, 1]`) 계산**:
   * 목표 딸기 전방 접근 원뿔(그리퍼 반경 `~4 cm`, 거리 `12 cm` 이내) 안에 다른 줄기·잎·방해 딸기가 얼마나 겹쳐 있는지 거리 기반으로 산출한다.
   * `occlusion_score`가 높으면(`>= 0.5`) 단순 직선 진입 시 이웃 열매에 멍이 들 수 있으므로 **먼저 줄기·잎을 옆으로 밀어 제치는 동작(`Option 1`)**을 선택하도록 상위 정책에 알린다. (단, 회피 우회가 아니라 **물리적으로 부드럽게 밀어내고 진입**한다.)
2. **이원화된 상태 표현**:
   * **High-Level (`12D`)**: 거시적 판단용 (`dist`, `yaw_err`, `ROI 내 장애물 수`, `d_surf_min`, `occlusion_score`, `is_holding`, `in_safe_zone`, 직전 옵션 결과)
   * **Low-Level (`40D`)**: 정밀 제어용 (`q`, `dq`, `rel_subgoal`, `yaw_err`, 최근접 장애물 3개 `(rel_xyz, d_surf)`, `prev_action`, `option_onehot`, `gripper/occlusion 상태`)

---

### 2.2 상위 계층(High-Level Semi-MDP) 옵션 선택 및 전환 논리
상위 정책은 매 물리 스텝마다 바뀌지 않고, **하나의 Option이 완료되거나 최대 유지 스텝(`K = 10 steps`)에 도달할 때마다** 다음 Option을 결정한다(Semi-MDP).

```mermaid
sequenceDiagram
    participant HL as "High-Level Policy (PPO)"
    participant VG as "State-Guided Module"
    participant LL as "Low-Level Skill (A / B)"
    participant PC as "Phase Coordinator"
    participant IK as "Rule-based IK Place"

    Note over HL,VG: 에피소드 시작 (스캔 자세, 아웃리거 전개)
    HL->>VG: 가림 상태 확인 (초기 학습 시 전문가 비율 D 적용)
    alt 가림 심함 (occlusion_score >= 0.5)
        HL->>LL: Option 1 (Obstacle Separation) + push_subgoal
        LL-->>HL: 방해 딸기 저속 밀어내기 완료 (ROI 확보)
    end
    HL->>LL: Option 0 (Direct Approach) + target_stem_subgoal
    LL-->>HL: 목표 정렬 완료 (dist < 15mm, |yaw_err| < 20도, 2스텝)
    HL->>PC: Option 2 (Grasp & Cut Trigger)
    PC-->>HL: TCP 동결(10스텝) + 스펀지 파지 + CutJoint 절단 (is_holding=1)
    HL->>LL: Option 3 (Safe Retract) + safe_zone_subgoal
    LL-->>HL: 베드 밖 안전 구역 도달 (y <= bed_min_y - 0.15m)
    HL->>IK: 제어권 이관 (RL 성공 종료)
    IK-->>IK: 상공 선회(z>=0.30m) -> 상자(r_xy<=0.75m) 하강 -> 투하
```

* **State-Guided Option Supervision (VGPA 식 (3) 적용)**:
  * 상위 정책 학습 초기에는 비정상성(Non-stationarity) 때문에 잘못된 Option을 고르기 쉽다.
  * 초기에는 규칙 기반 가이던스(`occlusion_score >= 0.5`면 `Option 1`, 정렬되면 `Option 2`, 파지 후엔 `Option 3`) 비율 `D`를 높게 주다가, 상위 정책 성공률 `EMA(sr_H)`가 올라갈수록 로지스틱 곡선을 따라 RL 자체 결정 비율을 `100%`에 가깝게 높인다.

---

### 2.3 하위 계층(Low-Level Skills) 실행 및 안전/손상 게이트
하위 스킬이 출력한 4차원 연속 행동 `act = (Δx, Δy, Δz, Δyaw)`는 바로 로봇에 들어가지 않고 **3단계 안전 게이트**를 거친다.

1. **작업공간 하드 클리핑 (`_clip_workspace`)**:
   * 높이 `z ∈ [0.05, 0.50] m`, 도달 반경 `r_xy ∈ [0.35, 0.78] m`
   * 베드 내부(`y > bed_min_y - 0.015 m`) 및 `MiR250` 차체·아웃리거 AABB 침투 차단
2. **기구학 역산 (`LulaKinematicsSolver`)**:
   * 수평 접근(Pitch·Roll 고정) + `Δyaw` 회전 행렬을 적용해 6축 관절 해 `q_sol` 계산
   * IK 실패 또는 관절 한계(`±0.01 rad` 여유) 침범 시 즉시 `ik_fail (-5.0)` 종료
3. **물리 손상·밀어내기 판정 (`PhysX + harvest_eval`)**:
   * **접근 중 줄기·잎 밀어내기 (`Skill A`)**: 가리는 줄기·잎에 `j_impact < 0.02 N·s`, `f < 10 N` 이하의 부드러운 힘으로 닿아 옆으로 밀어내는 것은 **정상 동작으로 허용(페널티 없음)**하며, 전방 공간 확보 시 보상을 준다.
   * **멍 임계 감시**: `Option 0/1` 중이라도 이웃 열매·줄기에 `j_impact >= 0.02 N·s` 또는 `f >= 10 N` 이상의 과도한 충격(멍 유발)이 발생하면 즉시 손상 페널티(`-5.0`)를 부과해 저속(`||dq|| <= 0.8`) 밀어내기만 학습시킨다.
   * **파지 딸기 보호 (`Skill B`)**: `is_holding == 1`인 회수 구간에서는 그리퍼 3구뿐 아니라 **파지된 딸기 구(`r ≈ 0.020 m`)**까지 충돌 검사에 포함해 무충돌 탈출을 보장한다.

---

## 3. 방식 D (2-PC 독립 병렬 학습) 실행 논리구조

네트워크 동기화(DDP) 없이 두 PC가 독립적으로 가동되어 **1) 하위 스킬 병렬 완성 → 2) Freeze 후 상위 정책 병렬 탐색** 순으로 합류한다.

```mermaid
flowchart LR
    subgraph P1["1단계: 하위 스킬 독립 학습 (통신 0)"]
        PC1_A["PC 1 (태원): Skill A (Approach & Separate) PPO 학습"]
        PC2_B["PC 2 (태호): Skill B (Retract) PPO 학습 + Baseline 1/2 측정"]
    end

    subgraph SYNC["모델 동결 및 파일 공유 (.zip + _vecnorm.pkl)"]
        FREEZE["Skill A + Skill B 가중치·정규화 통계 고정 (Freeze)"]
    end

    subgraph P2["2단계: 상위 정책 방식 D 병렬 탐색"]
        PC1_H["PC 1: High-Level PPO (seed=42, run=pc1_hl_s42)"]
        PC2_H["PC 2: High-Level PPO (seed=100, lr=2e-4, run=pc2_hl_s100)"]
    end

    subgraph EVAL["최종 선발 (동일 100 고정 시드: 1000~1099)"]
        SELECT["성공률 · 충돌률 · harvest_eval 멍 지표 통계 검정 -> Best 1종 채택"]
    end

    PC1_A --> FREEZE
    PC2_B --> FREEZE
    FREEZE --> PC1_H
    FREEZE --> PC2_H
    PC1_H --> EVAL
    PC2_H --> EVAL
```

### 3.1 Handoff(스킬 연결 지점) 정합 보장 논리
PC 1(`Skill A`)과 PC 2(`Skill B`)가 서로 독립적으로 학습해도 나중에 매끄럽게 이어지도록, 두 환경의 **경계 분포를 코드 레벨에서 동일하게 고정**한다.
* **`Skill A` 종료 상태 == `Skill B` 시작 상태**:
  * `Skill A`가 목표 줄기 앞(`dist < 15 mm`, `|yaw_err| < 20°`)에 정렬해 `Phase Coordinator`가 절단을 마친 직후의 `(q, tcp_pose, 방해 딸기 배치)` 분포를
  * `Skill B`의 `reset()` 초기 상태로 그대로 샘플링한다.
* **정규화 통계 분리 (`VecNormalize`)**:
  * `skill_a_vecnorm.pkl`과 `skill_b_vecnorm.pkl`을 각각 별도로 저장·동결해, 상위 정책 실행 시 선택된 Option에 맞는 `VecNormalize` 통계를 적용한다.
