# integration_RL 설계 · 플로우차트 (RL 모델을 integration_v3 통합 시뮬레이션에 연결)

- 작성일: 2026-12-17
- 상태: **1차 구현 완료 (Isaac 통합 시뮬레이션 검증 전).** 구현에서 바뀐 점은 바로 아래 박스
- 기준 코드: `ros_ws/src/integration/integration_v3` (full cycle: 주행 → 정차 → 수확 → 적재 → 교환)
- 기준 모델: `~/shared/strawberry_hrl/pc2_v4_oc_seed7.pt` (v4 named Option-Critic)
- 관련 문서: `~/shared/strawberry_hrl/RL/README_V4.md`, `RL/V4_NPZ_FORMAT.md`, `~/shared/strawberry_hrl/지표/V4_학습지표_해설.md`
- 표기: ✅ = 코드/측정으로 확인한 사실, 🔶 = 결정(제안), ⚠ = 미결


> **구현 반영 (2026-12-17 저녁) — 아래 본문보다 이 박스가 우선한다.**
> - 위치·방식: `ros_ws/src/integration/RL/` (패키지 `integration_rl`) = integration_v3 **전체 복사(방식 B, 다른 PC 재현성)** + 모션 노드 복사본 `rl_motion_node.py`.
> - RL 은 **"사전 접근점 → 목표" 접근 구간만**. 사전 접근 이동·절단·재시도·후퇴·작업영역 밖 처리(규칙 계획기의 yaw 후보·IK 실패 처리)는 원본 규칙 그대로 (§4 그림의 사전 접근·후퇴 박스는 규칙 코드로 대체). §9-3 미결 해소.
> - **베드 방향 프레임 추가**: 학습은 베드 = 로봇 +x(J1≈0), 통합은 베드 = m0609_base ±y (관측 J1 = ±90°). 베이스를 z 축 ±90° 돌린 가상 프레임에서 관측·행동 계산 (`rl_frame_mode=side`). 기구학 폐루프 확인: 이 처리 있음 40/40 성공, 없음 0/40.
> - `fruit_center_offset` 기본 **0** (목표·장애물 모두 같은 검출기 파지점 → 상대 위치가 학습과 같아짐). §5-1 의 0.02 제안 대체.
> - 옵션: 상위 정책이 observe·push 를 고르면 approach 로 대체 (접근 중 장애물 재관측이 없어 push 종료 판정 불가).
> - 노드 이름은 `strawberry_motion_node` 유지 → `harvest_params.yaml` 규칙 설정 그대로 적용. 런치 인자 `rl_enabled:=false` 로 같은 패키지에서 원본 규칙 접근과 비교.
> - 사용법·확인 결과: `ros_ws/src/integration/RL/README.md` 맨 위.
---

## 0. 한눈에 보기

| 항목            | 내용                                                                                            |
| ------------- | --------------------------------------------------------------------------------------------- |
| 목적            | integration_v3 의 전체 흐름은 그대로 두고, **딸기 1개를 따는 팔 동작만 RL 모델로** 바꾼다                                |
| 교체 지점         | `/motion/harvest_stem` (HarvestStem 액션) 서버. 지금은 문혁 `strawberry_motion_node` ✅                 |
| 새 노드          | `integration_RL/rl_harvest_node` — 같은 액션 이름·타입으로 서버 제공 🔶                                     |
| 나머지 노드        | integration_v3·strawberry_harvest 노드를 **재사용** (복사·수정 없음) 🔶                                   |
| 추론            | `.npz` + numpy (`hrl_harvest/npz_policy.py` 복사). ROS 파이썬에 torch 없음 ✅                          |
| 모델 성능 (학습 환경) | 수확 76.0% (seed 777, 200ep), 상위 정책이 approach 100% 선택 ✅                                         |
| 시뮬 월드         | `run_full_cycle_sim.py` 기본 = `final_test_v3.usd` — 학습 월드와 같음 ✅                                |
| 실행            | `ros2 launch integration_RL full_cycle_rl.launch.py` (Isaac 쪽은 기존 `run_full_cycle_sim.py`) 🔶 |

---

## 1. 범위

**목표**
- 같은 시뮬레이션(Isaac `final_test_v3.usd` + ROS full cycle) 에서 RL 모델이 실제로 딸기를 따는 것을 보여 준다.
- 기존 규칙 기반 모션 노드와 **같은 입력(HarvestStem goal) · 같은 출력(result)** 으로 바꿔 끼울 수 있게 한다.

- 미숙 딸기 위치는 **비전으로** 얻는다 (시뮬 정답 좌표는 실행에 쓰지 않음 → 다른 환경·실로봇에도 같은 노드 사용). 결정: 2026-12-17 사용자.

**범위 밖 (이번에 안 함)**
- 실제 로봇 배포, 재학습.
- integration_v3 / strawberry_harvest / Hoteasik perception 코드 수정.

---

## 2. 지금 흐름과 교체 지점

```mermaid
flowchart LR
    ISAAC["Isaac Sim<br/>run_full_cycle_sim.py<br/>(final_test_v3.usd)"]
    NAV["Nav2 + zone_patrol"]
    COORD["harvest_coordinator_v2<br/>(관측 자세 · 탐지 · 카메라-위 경로 계획)"]
    VIS["/vision/get_grasp_point<br/>(GetGraspPoint)"]
    MOTION["strawberry_motion_node<br/>(규칙 기반 접근·절단·후퇴)"]:::old
    RL["rl_harvest_node<br/>(RL 접근 + 절단 + 후퇴)"]:::new
    ADP["robot_control_adapter"]
    CUT["gripper_cutter_ctrl<br/>/gripper/cut_and_shake"]
    PLACE["crate_manager · place_controller<br/>transport_exchange"]

    NAV -- "/zone/active_id, /robot/world_pose" --> COORD
    COORD -- "GetGraspPoint 요청" --> VIS
    COORD -- "HarvestStem goal<br/>/motion/harvest_stem" --> MOTION
    COORD -. "같은 액션 이름 (교체)" .-> RL
    MOTION -- "/adapter/arm_joint_target<br/>/adapter/gripper_joint_target" --> ADP
    RL -- "같은 토픽" --> ADP
    RL -- "GripCutShake" --> CUT
    ADP -- "/joint_command" --> ISAAC
    ISAAC -- "/joint_states, 카메라, /sim/*" --> ADP
    COORD --> PLACE

    classDef old fill:#eee,stroke:#999,color:#777,stroke-dasharray: 4 3
    classDef new fill:#e6f4ea,stroke:#2e7d32
```

확인된 인터페이스 ✅
- 코디네이터 → `HarvestStem` goal: `berry_id`, `target_pose_base`(frame `m0609_base`, 위치 + 카메라-위 접근 자세), `backup_joints`(IK warm start), 재시도 횟수.
- 모션 노드 출력: `/adapter/arm_joint_target`(JointState), `/adapter/gripper_joint_target`(Float64). 입력: `/joint_states`, `/adapter/gripper_holding`, `/sim/cut_event`, `/sim/cut_feedback_enabled`. 절단: `/gripper/cut_and_shake`(GripCutShake) 클라이언트.
- `rl_harvest_node` 는 이 입출력을 그대로 따르므로 **코디네이터·어댑터·Isaac 쪽은 바뀌지 않는다.** 한 번에 하나의 노드만 `/motion/harvest_stem` 을 제공해야 하므로 integration_RL 런치에서는 `strawberry_motion_node` 를 띄우지 않는다.

---

## 3. 패키지 구성 🔶

```
ros_ws/src/integration/integration_RL/
├── package.xml, setup.py, setup.cfg, resource/integration_RL
├── integration_RL/
│   ├── rl_harvest_node.py      # HarvestStem 액션 서버 (§4)
│   ├── rl_policy.py            # npz_policy.py 복사 (numpy 추론, 의존성 numpy 만)
│   ├── rl_obs.py               # ROS 상태 → 관측 40차원 (순수 numpy, 단위 테스트 대상)
│   ├── rl_control.py           # 행동 → TCP 목표 → IK (순수 numpy, 단위 테스트 대상)
│   └── obstacle_vision.py      # 미숙 딸기 위치: GetGraspPoint(min_ripeness=0) 결과에서 고르기 (§5-1)
├── config/rl_harvest.yaml      # 모델 경로, 주기, 임계값 (§7)
├── models/pc2_v4_oc_seed7.npz  # tools/export_policy_npz.py 로 내보낸 파일
├── launch/full_cycle_rl.launch.py   # integration_v3 full_cycle 과 같되 motion 노드만 교체
└── test/                        # rl_obs · rl_control · rl_policy 단위 테스트 (ROS 불필요)
```
- IK·FK 는 `strawberry_harvest.m0609_kinematics` 를 **import** 해서 쓴다 (학습 환경 `RL/deps/` 와 같은 파일의 원본).
- 런치는 integration_v3 의 `full_cycle_mir250.launch.py` 노드 목록을 그대로 쓰고 `strawberry_motion_node` 대신 `rl_harvest_node` 를 넣는다.

---

## 4. rl_harvest_node 동작 흐름

```mermaid
flowchart TD
    G["HarvestStem goal 수신<br/>target_pose_base (m0609_base)"] --> P0{"목표가 학습 작업영역 안?<br/>(§6-6 범위, 사전 접근 IK 가능)"}
    P0 -- 아니오 --> F0["result: success=false<br/>fail_reason=out_of_workspace"]
    P0 -- 예 --> V["미숙 딸기 스냅샷 (§5-1)<br/>관측 자세에서 /vision/get_grasp_point<br/>min_ripeness = 0 → 미숙만 골라 목표 근처 4개"]
    V --> P1["사전 접근 이동<br/>목표 − 0.10 m × 수평 접근방향<br/>자세 = 수평 + 카메라 위 (roll 0°)<br/>IK 후 관절 보간 (최대 15°/s)"]
    P1 --> OBS["관측 40차원 구성 (§5)"]
    OBS --> SEL{"옵션 선택이 필요한가?<br/>(시작 · push 완료 · 절단 실패)"}
    SEL -- 예 --> PI["π_Ω argmax → 옵션 o"]
    SEL -- 아니오 --> ACT
    PI --> ACT["행동 a = option_o(obs) 평균, [−1,1]"]
    ACT --> CTRL["TCP 목표 = TCP + a[0:3]·0.01 m<br/>yaw += a[3]·0.05 rad<br/>IK (warm start = 현재 관절)"]
    CTRL --> PUB["/adapter/arm_joint_target 발행<br/>(30 Hz, 학습과 같은 1/30 s)"]
    PUB --> CHK{"판정"}
    CHK -- "cam 높이 < 0.02 m" --> F1["중단 → 안전 후퇴<br/>fail_reason=camera_below"]
    CHK -- "300 스텝 (10 s) 초과" --> F2["중단 → 안전 후퇴<br/>fail_reason=approach_timeout"]
    CHK -- "TCP−목표 ≤ 0.025 m<br/>그리고 |yaw 오차| ≤ 10°" --> CUT["절단<br/>/gripper/cut_and_shake (GRIP_CUT_SHAKE)"]
    CHK -- 계속 --> OBS
    CUT -- 실패 --> SEL
    CUT -- 성공 --> RET["후퇴<br/>수평 자세 유지, x −0.15 m 직선<br/>(관절 한계 시 위로 조금 올림)"]
    RET --> OK["result: success=true"]
```

학습 환경과 맞춘 값 ✅ (`envs/harvest_env.py`, `harvest_v4_env.py`, `configs/hrl.yaml`)
- 정책 주기 1/30 s, 행동 스케일 위치 0.01 m · yaw 0.05 rad, 사전 접근 거리 0.10 m, 접근 성공 0.025 m · 10°, 카메라 기준 0.02 m, 에피소드 10 s.
- 사전 접근 자세 = `build_horizontal_approach_quat(목표)` + `roll_about_tool_z(…, 0°)` — 학습 리셋 IK 와 같은 함수.

옵션 처리 🔶
- 상위 정책은 학습 환경 평가에서 approach 를 100% 골랐다 ✅. 그래도 OC 구조를 따르기 위해 π_Ω 로 고른다.
- push 를 고르면 push actor 를 같은 루프로 실행하고, 통로가 비면(§5 장애물 기준) 다시 선택한다.
- observe 를 고르면: 학습 환경에서도 고정 동작(매크로)이었고 평가에서 0% 였으므로, **이번에는 지원하지 않고 경고 후 approach 로 대체**한다.

---

## 5. 관측 40차원 — ROS 에서 만드는 방법

모든 위치는 **`m0609_base` 프레임** (학습 환경의 로봇 로컬 프레임과 같은 기준: 리셋 IK 가 이 프레임에서 풀림 ✅).

| 인덱스 | 이름 | ROS 출처 | 계산 |
|---|---|---|---|
| 0–5 | 관절각 | `/joint_states` joint_1..6 | 그대로 [rad] |
| 6–11 | 관절속도 | `/joint_states` velocity | 그대로. 없으면 차분 (⚠2) |
| 12–14 | TCP 위치 | FK(관절각) | `m0609_kinematics.forward_kinematics` (gripper_center, TCP 0.244 m) |
| 15–16 | yaw (sin, cos) | FK 회전 | 툴 +Z 의 수평 각 |
| 17 | 니퍼 | `/joint_states` finger_joint | 그대로 [rad] |
| 18–20 | 목표 − TCP | goal `target_pose_base` 위치 − TCP | |
| 21–36 | 미숙 딸기 4슬롯 (목표 기준 x,y,z, 유효) | `obstacle_vision` (§5-1) | 미숙 딸기 위치 − 목표, 목표에서 가까운 4개, 없으면 0 |
| 37 | 스냅샷 경과 시간 | 미숙 딸기 스냅샷을 찍은 뒤 지난 시간 [s] | 학습 환경 의미와 같음 (마지막 촬영 이후) |
| 38 | 카메라 여유 | FK + 카메라 오프셋 `(-0.0115, 0.0450, 0.0526)` | (카메라 z − TCP z) − 0.02 |
| 39 | 파지 중 | 절단 성공 후 1 | 접근 중에는 0 |

### 5-1. 미숙 딸기 위치 — 비전 파이프라인

확인된 사실 ✅ (`ros_ws/src/Hoteasik/perception/grasp_point_detector.py`, `grasp.py`)
- 검출기는 YOLO 포즈 모델로 **완숙·미숙 모두** 검출하고(클래스 = ripe/unripe 또는 착색 단계), 키포인트(줄기 점·꼭지)와 depth 로 딸기마다 3D 파지점을 계산해 `m0609_base` 로 바꾼다.
- `GetGraspPoint` 서비스는 응답에서 `ripeness < request.min_ripeness` 인 딸기를 뺀다 → **`min_ripeness = 0.0` 으로 부르면 미숙 딸기도 위치·숙도와 함께 온다.** 검출기 코드는 고치지 않는다.
- `/vision/berry_bboxes` 는 걸러진 딸기의 픽셀 bbox 만 담아 이 용도로는 쓸 수 없다.

```mermaid
flowchart LR
    A["goal 수신<br/>(팔 = 코디네이터 관측 자세)"] --> B["/vision/get_grasp_point<br/>scan_trigger=true, min_ripeness=0.0"]
    B --> C["숙도 < unripe_threshold 만 남김<br/>(코디네이터 min_ripeness 와 같은 값)"]
    C --> D["목표 자신 제외<br/>(목표와 2 cm 안 = 같은 딸기)"]
    D --> E["파지점 → 과실 중심 보정<br/>z − fruit_center_offset_m"]
    E --> F["목표에서 가까운 4개<br/>관측 21–36, 스냅샷 시각 기록"]
```

결정(제안) 🔶
- 호출 시점: goal 을 받은 직후, 팔이 아직 코디네이터의 **관측 자세**에 있을 때 1회. 학습 환경의 "마지막 촬영 스냅샷" 과 같은 의미다. 접근 중에는 다시 부르지 않는다 (observe 미지원, §4).
- 미숙 판정: `ripeness < unripe_threshold` (기본 = 코디네이터 `min_ripeness`).
- 파지점은 꼭지 근처 점이므로 학습의 "과실 몸통 위치" 와 차이가 있다 → `fruit_center_offset_m`(기본 0.02 m, 아래로) 로 보정하고 §8-2 에서 실측해 정한다.

위험과 확인 방법
| 위험 | 내용 | 확인 |
|---|---|---|
| 검출 누락·오차 | 학습은 위치 노이즈 σ 5 mm · 슬롯 누락 10% 로 학습됨 (`snapshot_sigma_m`, `snapshot_dropout`) ✅. 실제 검출이 이보다 나쁘면 성능 저하 | §8-2: 시뮬에서 비전 결과를 정답 좌표(`RL/v4_data/berry_coords.json`)와 비교해 오차·누락률 측정 (**검증에만** 사용) |
| ROI·거리 필터 | 검출기는 ROI 박스, 카메라 z 범위, 베이스 z 하한으로 거른다 ✅ → 목표 옆 미숙 딸기가 빠질 수 있음 | 같은 측정에서 누락 원인 분류 |
| 부수 효과 | 서비스 호출 때마다 `/vision/berry_bboxes`, `/grasp_service_image`, `/tmp/grasp_raw_latest.png` 가 갱신된다 ✅ → 코디네이터 순서 이미지가 이 호출 결과로 바뀔 수 있음 | §8-3 에서 순서 이미지 확인. 문제 시 별도 서비스 이름으로 검출기 하나 더 띄우는 방안 |
| 지연 | 서비스 1회 = 추론 1회 + 시간 제한(`service_time_limit`) | goal 처리 시간에 포함, 로그로 측정 |

---

## 6. 학습 환경과 다른 점 · 대응

| # | 차이 | 영향 | 대응 |
|---|---|---|---|
| 1 | **미숙 딸기 3D 위치 출처**. 학습: 시뮬 정답 위치 + 노이즈. ROS: 비전 검출 | 검출 오차·누락이 학습 가정(σ 5 mm, 누락 10%)보다 크면 성능 저하 | **비전으로 결정** — §5-1. 시뮬 정답은 오차 측정에만 사용 |
| 2 | 관절 제어 경로. 학습: Isaac Lab DifferentialIK + PD (120 Hz 물리). ROS: adapter → `/joint_command` (60 Hz) | 추종 지연·오차 | 정책은 매 스텝 현재 상태로 다시 판단(폐루프)하므로 작은 오차는 흡수. §8 검증 2단계에서 추종 오차 측정 |
| 3 | 절단. 학습: 니퍼 각도 스크립트. ROS/Isaac: `PlantVariantCutter` 절단 물리 + `/gripper/cut_and_shake` | 절단 판정 방식 다름 | 기존 서비스를 그대로 사용 (문혁 모션 노드와 같은 방식) |
| 4 | 후퇴. 학습: 고정 매크로 (x −1 cm/스텝, 팔꿈치 한계 시 z 상승) | 학습된 동작이 아님 | 노드가 직선 후퇴를 직접 계획 (§4). 학습 때 발견한 "잡은 딸기 충돌체 걸림" 은 실제 절단 물리에서는 없음 |
| 5 | 목표 자세. 코디네이터는 카메라-위 경로 계획으로 yaw 후보를 고른다 ✅ | RL 은 수평 + 베이스→목표 yaw 로 학습 | goal 의 orientation 은 쓰지 않고 학습과 같은 수평 자세 사용 (위치만 사용). 경로 검사(카메라 위)는 매 스텝 cam 판정으로 대신 |
| 6 | 작업영역. 학습 목표 로컬 x 0.59~0.70 m, 시작 범위 ±0.15 m ✅ | 범위 밖 목표는 성능 미보장 | 범위 밖이면 거절(`out_of_workspace`) 또는 기존 모션 노드로 넘김 (⚠3) |

---

## 7. 설정값 (config/rl_harvest.yaml) 🔶

| 키 | 기본값 | 근거 |
|---|---|---|
| `model_path` | `models/pc2_v4_oc_seed7.npz` | §0 |
| `control_hz` | 30.0 | 학습 정책 주기 |
| `action_pos_scale_m` / `action_yaw_scale_rad` | 0.01 / 0.05 | npz meta |
| `approach_tol_m` / `approach_yaw_tol_deg` | 0.025 / 10 | hrl.yaml |
| `min_camera_above_m` | 0.02 | hrl.yaml · approach_planner 와 같음 |
| `max_policy_steps` | 300 | 학습 에피소드 10 s |
| `pre_approach_dist_m` | 0.10 | hrl.yaml |
| `retreat_dist_m` | 0.15 | v4 안전구역 |
| `vision_service` | `/vision/get_grasp_point` | 검출기 서비스 (§5-1) |
| `unripe_threshold` | 코디네이터 `min_ripeness` 와 같은 값 | 이보다 낮으면 미숙 |
| `same_berry_radius_m` | 0.02 | 목표 자신 제외 반경 |
| `fruit_center_offset_m` | 0.02 | 파지점 → 과실 중심 보정 (§8-2 실측 후 확정) |

---

## 8. 검증 단계 🔶

| 단계 | 내용 | 통과 기준 |
|---|---|---|
| 1. 단위 테스트 (ROS·Isaac 불필요) | `rl_obs` 로 만든 관측이 학습 환경 `assemble_obs` 와 같은지(같은 입력), `rl_control` 의 IK 목표, npz 추론 = torch | 관측 오차 1e-5 이내, 기존 npz 테스트 통과 |
| 2. 정지 확인 (Isaac + ROS, 수확 없이) | 사전 접근 이동만 실행, 관측·추종 오차 로그. 비전 미숙 딸기 위치를 정답 좌표(`berry_coords.json`)와 비교 | 사전 접근 TCP 오차 < 1 cm, 관측 NaN 없음. 미숙 딸기 위치 오차·누락률 기록 → 학습 가정(σ 5 mm, 누락 10%)과 비교, `fruit_center_offset_m` 확정 |
| 3. 구역 1곳 수확 | `run_full_cycle_sim.py` + `full_cycle_rl.launch.py`, 구역 하나 | HarvestStem 결과가 끝까지 나옴, 카메라-위 위반 없음 |
| 4. 전체 순회 | 9개 정차 구역 | 수확 성공률을 기존 모션 노드와 같은 조건으로 비교 |

---

## 9. 미결 (결정 필요)

1. ~~미숙 딸기 위치 출처~~ → **비전으로 결정** (2026-12-17, §5-1).
2. ⚠2 `/joint_states` 에 velocity 가 실리는지 (Isaac 브리지 설정) — 구현 첫 단계에서 확인.
3. ⚠3 작업영역 밖 목표 처리: 거절 vs 기존 모션 노드로 넘김(두 노드를 다른 액션 이름으로 띄우고 노드 안에서 위임).

---

## 10. 근거 파일

- 인터페이스: `ros_ws/src/munhyok/strawberry_harvest_msgs/action/HarvestStem.action`, `srv/GripCutShake.srv`, `ros_ws/src/Hoteasik/strawberry_msgs/srv/GetGraspPoint.srv`
- 교체 대상: `ros_ws/src/munhyok/strawberry_harvest/strawberry_harvest/strawberry_motion_node.py` (L99–136 토픽·서비스·액션)
- 코디네이터 goal 생성: `ros_ws/src/integration/integration_v3/integration_v3/harvest_coordinator_v2_node.py` `_harvest()`
- 런치: `integration_v3/launch/full_cycle_mir250.launch.py`
- 학습 환경 기준값: `~/shared/strawberry_hrl/RL/envs/harvest_env.py`, `envs/harvest_v4_env.py`, `configs/hrl.yaml`, `hrl_harvest/env_logic.py`
- 모델·추론: `~/shared/strawberry_hrl/pc2_v4_oc_seed7.pt`, `RL/tools/export_policy_npz.py`, `RL/hrl_harvest/npz_policy.py`, `RL/V4_NPZ_FORMAT.md`
- 평가: `RL/logs/eval_v4/oc_pc2_v4_oc_seed7_20261217_182405.json`, `oc_pc1_v4_oc_seed8_20261217_191658.json`
