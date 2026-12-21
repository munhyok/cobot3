# 딸기 수확 HRL 플로우차트 (Option-Critic · Isaac Lab · 2PC 독립 학습)

- 작성일: 2026-12-15
- 작성자: hoteasik
- 설계 문서: `docs/superpowers/specs/2026-12-15-strawberry-hrl-option-critic-design.md`
- 기준 코드: `ros_ws/src/integration/strawberry_zone_harvest_v2` (+ 문혁 `strawberry_motion_node.py`)
- 작업 폴더: `ros_ws/src/RL/` (`COLCON_IGNORE`)
- 표기: `(제안값)` = 검증 전 수치, ⚠ = 미결

---

## 0. 한눈에 보기

| 항목      | 결정                                                          |
| ------- | ----------------------------------------------------------- |
| 플랫폼     | Isaac Lab 2.3 계열 (Isaac Sim 5.1.0)                          |
| 알고리즘    | PPO 기반 Option-Critic (PPOC), 직접 구현 (RSL-RL 에 없음)            |
| 상위 선택지  | O0 재관측 · O1 밀어내기 · O2 접근 (셋 다 RL)                           |
| 설계 원칙   | **안 되는 위치(금지 조건)만 정하고 그 밖은 RL 이 자유롭게** — 고정 자세·고정 거리 없음     |
| 학습 씬    | 합성 탄성 체인 (실제 품종 USD 실측 분포로 랜덤화)                             |
| 평가      | (가) Isaac Lab 안 → 통과 후 (나) v2 ROS 스택                        |
| 자동 실행   | 잡기·절단(휴리스틱) → O3 회수(RL)                                     |
| 밀어내기 판단 | VG 가이드(규칙 비율 점감) + 밀기·접촉 벌점                                 |
| 2PC     | PC1 = O2 접근, PC2 = O1 밀어내기 · O3 회수 → 옵션 고정 후 상위 학습 (PC별 시드) |
| 비교실험    | 순수 Option-Critic, 옵션 2 · 4 (PC2)                            |

---

## 1. 전체 구조 (계층)

```mermaid
flowchart TB
    subgraph RULE[규칙 계층 - v2 유지]
      R1[구역 정지 · 관측 자세 6방향 · 탐지 3회]
      R2[카메라-위 경로 계획<br/>IK · FK 검사]
      R3[사전 접근 · 관측 자세 복귀]
    end
    subgraph HIGH[상위 정책 - Option-Critic]
      H1[옵션 선택 π_Ω]
      H2[종료 함수 β]
      H3[VG 가이드<br/>규칙 비율 점감]
    end
    subgraph LOW[옵션 계층]
      O0[O0 재관측<br/>RL · 관측 시점 학습]
      O1[O1 밀어내기<br/>RL · PC2]
      O2[O2 접근<br/>RL · PC1]
      CUT[잡기·절단<br/>휴리스틱]
      O3[O3 회수<br/>RL · PC2 · 자동]
    end
    R1 --> R2 --> R3 --> H1
    H3 -.-> H1
    H1 --> O0 & O1 & O2
    O1 & O2 --> H2 --> H1
    O0 --> H1
    O2 --> CUT --> O3 --> R3
```

---

## 2. 실행 흐름 (딸기 1개)

```mermaid
flowchart TD
    A[구역 정지 · 관측 자세 6방향 · 탐지 3회<br/>v2 규칙] --> B{카메라-위 경로<br/>기구학 가능?}
    B -- 아니오 --> SKIP[건너뜀 X<br/>밀어내기로 해결 안 됨]
    B -- 예 --> C[사전 접근<br/>목표 10 cm 앞 · 니퍼 0.90 rad]
    C --> H{상위 정책<br/>Option-Critic + VG}
    H -- O0 --> O0[재관측 RL<br/>금지 조건 밖에서 시점 선택 → 촬영 → TF2<br/>/vision/observe_target_region]
    O0 -- 끝난 위치에서 그대로 --> H
    H -- O1 --> O1[밀어내기 RL<br/>가려졌을 때만]
    O1 -- 종료 β --> H
    H -- O2 --> O2[접근 RL]
    O2 -- 종료 β / 실패 --> H
    O2 -- 파지점 ≤ 1 cm · 자세 ±10° --> CUT[잡기·절단 휴리스틱<br/>1.06 → 1.165 rad]
    CUT -- finger ≥ 1.130 rad --> O3[회수 RL 자동<br/>딸기 유지 · 무충돌]
    CUT -- 실패 --> H
    O3 --> RET[관측 자세 복귀 v2]
    RET --> NEXT[다음 딸기]
```

- 전 구간 제약: `카메라 z − 그리퍼 중심 z ≥ 0.02 m` (`min_camera_above_m`). 위반 시 벌점 + 종료.

---

## 3. 옵션 정의

| 옵션 | 시작 조건 | 동작 | 종료 조건 | 비용·벌점 |
|---|---|---|---|---|
| O0 재관측 | 상위 선택 | EE 증분으로 시점 이동 + 촬영 행동 → 1회 탐지 → TF2 (규칙 복귀 없음) | 촬영 행동 | 호출 고정 벌점, 이동 시간 벌점, 금지 조건 위반 촬영 벌점 |
| O1 밀어내기 | 상위 선택 (가려졌을 때 의도) | EE 증분 (Δx, Δy, Δz, Δyaw) | 목표 ROI 안 장애물 없음 / β | 선택 벌점, 목표 접촉 벌점 |
| O2 접근 | 상위 선택 | EE 증분 | 파지점 ≤ 1 cm · 자세 ±10° / β | 이웃 접촉 벌점 |
| 잡기·절단 | O2 도달 | 1.06 rad (0.2 s) → 1.165 rad | `finger ≥ 1.130 rad` | - |
| O3 회수 | 절단 성공 (자동) | EE 증분, 파지 유지 | 베드 밖 안전 구역 | 낙하·줄기 충돌 벌점 |

### 3.1 O0 재관측 금지 조건 (그 밖은 RL 이 자유롭게 선택)

| 금지 조건 | 근거 | 값 |
|---|---|---|
| 카메라–목표 거리 < `d_min` | D455 깊이 최소 거리 | 0.45 m (제안값, 실측 필요) |
| 카메라–목표 거리 > `d_max` | 깊이 오차 | 1.0 m (제안값) |
| 목표가 시야각 밖 | FOV | D455 컬러 FOV + 여유 |
| 시선이 니퍼·장애물·잎에 막힘 | 가림 | 레이캐스트 |
| 카메라가 그리퍼보다 아래 | v2 제약 | < 0.02 m |
| IK 불가 · 관절 한계 · 충돌 | 기구학 | - |
| 촬영 시 EE 속도 큼 | 흐림 · 동기 | > 0.02 m/s (제안값) |

```mermaid
flowchart LR
    S[O0 시작<br/>현재 위치] --> M[RL: EE 증분 이동]
    M --> C{촬영 행동?}
    C -- 아니오 --> M
    C -- 예 --> V{금지 조건<br/>하나라도 걸림?}
    V -- 예 --> F[촬영 실패 · 벌점<br/>O0 종료]
    V -- 아니오 --> OK[1회 탐지 · TF2<br/>관측 스냅샷 갱신 · O0 종료]
```

- 학습 중에는 렌더링 없이 거리 · FOV 각 · 레이캐스트로 금지 조건을 계산한다.

### 3.2 가림 등급 (제안값)

사전 접근점 → 파지점 직선 통로(반지름 = 니퍼 반폭 + 1 cm) 안의 장애물 딸기 단면 점유율

| 등급 | 점유율 | 기대 행동 |
|---|---|---|
| 없음 | 0 % | O2 바로 (밀어내기 사용률 ≈ 0) |
| 약 | < 30 % | 대부분 O2 |
| 중 | 30 ~ 60 % | O1 → O0 → O2 |
| 강 | > 60 % | O1 반복 → O0 → O2 |

---

## 4. 상위 정책 가이드 (VG)

```mermaid
flowchart LR
    S[에피소드 시작] --> D{이번 에피소드가<br/>VG 에피소드?<br/>비율 D}
    D -- 예 --> RULE{규칙 판정}
    RULE -- 가림 ∧ 기구학 가능 --> P1[O1]
    RULE -- 밀어낸 뒤 관측 낡음 --> P0[O0]
    RULE -- 그 외 --> P2[O2]
    D -- 아니오 --> PI[학습 정책 π_Ω 선택]
    P1 & P0 & P2 & PI --> UPD[상위 성공률 EMA 갱신]
    UPD --> SCH[D 감소<br/>VGPA 식 3: α_max → α_min]
    SCH --> S
```

---

## 5. 2PC 학습 흐름

```mermaid
flowchart LR
    G[같은 git 커밋 · 같은 USD] --> P1A
    G --> P2A
    subgraph PC1
      P1A[O2 접근 사전학습<br/>seed 여러 개] --> P1B[최고 .pt 선택]
      P1C[상위 학습 a<br/>옵션 고정 · seed=0] --> P1D[평가 seed 1000~1099]
    end
    subgraph PC2
      P2A[O1 밀어내기 · O3 회수<br/>사전학습] --> P2B[최고 .pt 선택]
      P2C[상위 학습 a<br/>옵션 고정 · seed=1 · 설정 변형] --> P2D[평가 seed 1000~1099]
      P2E[비교: 순수 OC<br/>옵션 2 · 4] --> P2D
    end
    P1B --> S[(공유 폴더<br/>O1·O2·O3 .pt)]
    P2B --> S
    S --> P1C
    S --> P2C
    P1D --> SEL[최종 1종 선발<br/>v2 대비 p < 0.05]
    P2D --> SEL
```

| 단계 | PC1 | PC2 |
|---|---|---|
| ① 사전학습 | O2 접근 | O1 밀어내기, O3 회수 |
| ① O0 재관측 | 가능 (`--option observe`) | 가능 (`--option observe`) |
| ② 교환 | `.pt` (정규화 통계 포함) → 공유 폴더 | 동일 |
| ③ 상위 학습 | (a) seed=0 | (a) seed=1 + 숙고 비용·VG 감소 속도 변형 |
| ④ 비교 | — | (b) 순수 OC, 옵션 2 · 4 |
| ⑤ 평가 (가) | Isaac Lab 안, seed 1000~1099, `final_test_c40~c90.usd` 배치 + v2 규칙 재현과 비교 | 동일 |
| ⑥ 평가 (나) | (가) 통과 후 v2 ROS 스택 연동 | 동일 |

- 실행 이름 접두사 `pc1_`, `pc2_`. 시드·하이퍼파라미터는 Hydra 오버라이드로만 바꾼다.

---

## 6. 재관측 서비스 (실행·평가 전용)

```mermaid
sequenceDiagram
    participant HP as 상위 정책
    participant ARM as 팔 제어
    participant OBS as /vision/observe_target_region
    participant DET as 탐지기 · RGB-D
    participant TF as TF2
    HP->>ARM: O0 선택 → RL 이 시점 이동 (금지 조건 밖)
    ARM-->>HP: 촬영 행동 (EE 정지)
    HP->>OBS: 목표 좌표(m0609_base), ROI 반경 0.05 m
    OBS->>DET: 1회 탐지 (덜 익은 딸기 포함)
    DET-->>OBS: 박스 · 키포인트 · 깊이
    OBS->>TF: lookup(m0609_base ← camera, 촬영 시각)
    TF-->>OBS: 변환
    OBS-->>HP: 보정 목표 · ROI 장애물(좌표·숙도) · 깊이 유효 비율
    HP->>HP: 끝난 위치에서 다음 옵션 선택
```

- 학습 중에는 카메라·YOLO 대신 USD 정답 위치 + 탐지 오차·누락 노이즈로 같은 형식의 관측을 만든다.

---

## 7. 평가 지표

| 지표 | 목적 |
|---|---|
| 전 주기 성공률 | 주 지표 |
| 가림 등급별 성공률 | 가림 대응 효과 |
| 가림 없음 장면의 밀어내기 사용률 | 불필요한 밀기 (≈ 0 이어야 함) |
| O0 호출 수 · 소요 시간 | 실행 리소스 |
| 접근·회수 충돌률, 낙하율 | 안전·손상 |
| v2 규칙 기반 대비 | p < 0.05 |

---

## 8. 미결 ⚠

1. (해결) 모든 옵션은 어느 PC 에서나 `--option` 인자로 학습 가능
2. `ObserveRegion.srv` 정의 위치
3. PAES 를 PPO 에도 넣을지
4. `d_min` · `d_max`, ROI 반경, O0 벌점 실측값
