# 딸기 수확 로봇 시스템 아키텍처 및 ROS 2 인터페이스 명세서

> 최신 기준 문서는 [strawberry_robot_flowchart_main_1.md](strawberry_robot_flowchart_main_1.md)입니다. 이 문서는 통합 전 원문으로 보존합니다.

본 문서는 비전(Intel RealSense RGB-D) 기반 딸기 줄기 탐지부터 좌표 변환(TF2), 경로 생성(MoveIt 2), 근접 파지·절단 및 적재함 이송까지의 전체 파이프라인과 ROS 2 인터페이스 규격을 정의합니다.

---

## 1. 시스템 동작 원리 및 설계 핵심

1. **Look-then-Move & Eye-in-Hand 기반 정밀 접근**
   * 근접 시 발생하는 스테레오 뎁스 노이즈(Min-Z 한계)를 회피하기 위해, 최적 거리(30~50cm)에서 1차 스캔 좌표를 확정한 뒤 MoveIt `RRTConnect`로 접근하고, 마지막 파지 구간은 직선 보간(`Cartesian Path` / `LIN`)으로 진입합니다.
   * 이동 완료 후 정지 상태에서 서비스(`/vision/check_stem_bbox`)를 호출하여 모션 블러 없는 프레임으로 BBox 정렬 및 절단 완료 여부를 동기 검증합니다.
2. **예외 복구(Retry) 루프**
   * 경로 생성 실패 시 즉시 스킵(`ROUTE FAIL`) 처리하며, BBox 중앙 정렬 이탈 시에는 DB에 백업된 관절 각도(`planned_joints`)로 후진 후 최대 3회 재접근합니다.
   * 절단 후 잔여 줄기가 탐지될 경우 하단 털기 모션(`MODE_SHAKE_ONLY`)을 최대 2회 재시도합니다.

---

## 2. 전체 시스템 플로우차트 (Mermaid)

* **컬러 규칙:** 🟢 입력(Input) | 🟣 출력(Output) | 🔵 처리(Process) | 🟡 판단(Decision) | 🟠 예외(Exception)

```mermaid
flowchart LR
    subgraph LEFT_COL[" "]
        direction TB
        subgraph S1["1. 비전 좌표 수신 및 TF2 변환 (TF Route Node)"]
            START(["Vision 딸기 줄기 3D 좌표 수신<br/>• 파일 이름: vision_stem_detector.py<br/>• 통신 방법: Service (Server)<br/>• 채널명: /vision/get_stem_pose<br/>• 데이터 형식: strawberry_msgs/srv/GetStemPose"]) --> TF_CONV["Eye-in-Hand 기반 TF2 좌표 변환<br/>• 파일 이름: tf_route_node.py<br/>• 알고리즘: Hand-Eye Calibration (tf2_ros)<br/>• 변환 축: camera_color_optical_frame -> base_link<br/>• 데이터 형식: geometry_msgs/TransformStamped"]
            PLAN["접근(Pre-grasp) 및 직선 진입 경로 생성<br/>• 파일 이름: tf_route_node.py<br/>• 알고리즘: MoveIt 2 OMPL (RRTConnect) + IK<br/>• 로봇 인터페이스: moveit_msgs/action/MoveGroup<br/>• 데이터 형식: strawberry_msgs/srv/PlanApproach"]
        end

        subgraph S2["2. 경로 검증 및 DB 기록 (ROS Main Node)"]
            ROUTE_CHK{"경로 생성<br/>성공 유무?"}
            ERR_ROUTE["[예외 1] 역기구학(IK) 실패 / 충돌 경로<br/>• 파일 이름: exception_handler.py<br/>• 통신 방법: Service Response (success: false)<br/>• 반환 상태: [ROUTE FAIL] -> 대상 스킵<br/>• DB 기록: fail_reason='PLAN_FAIL'"]
            ROUTE_OK["경로 생성 성공 & DB 트랜잭션 저장<br/>• 파일 이름: ros_main_node.py<br/>• 통신 방법: Service Response [ROUTE SUCCEED]<br/>• DB 적재: harvest_logs (pregrasp_joints, grasp_pose)"]
        end
    end

    subgraph MID_COL[" "]
        direction TB
        subgraph S3["3. 2단계 접근 모션 및 BBox 서비스 검증 (Motion Node)"]
            MOVE_APPROACH["[1단계] 딸기 전방(Pre-grasp) 원거리 접근<br/>• 파일 이름: strawberry_motion_node.py<br/>• 통신 방법: Action (Server: /motion/approach_target)<br/>• 알고리즘: OMPL RRTConnect 궤적 추종 (Joint Space)<br/>• 로봇 인터페이스: dsr_msgs2/srv/MoveJoint (.srv)"]
            MOVE_LIN["[2단계] 줄기 초근접 직선 진입 (Fine Approach)<br/>• 파일 이름: strawberry_motion_node.py<br/>• 통신 방법: Action (Server: /motion/linear_insert)<br/>• 알고리즘: MoveIt Cartesian Path / Pilz (LIN)<br/>• 로봇 인터페이스: dsr_msgs2/srv/MoveLine (.srv)"]
            CHECK_ALIGN["⭐줄기 BBox 중앙 정렬 서비스 요청<br/>• 파일 이름: stem_tracker.py<br/>• 통신 방법: Service (Client: /vision/check_stem_bbox)<br/>• 알고리즘: YOLO11n (BBox) + ROI OpenCV 중심선 추출 + 다중 프레임 오차(px)<br/>• 데이터 형식: strawberry_msgs/srv/CheckStemBBox (ALIGN)"]
            BBOX_CHK{"줄기 BBox가<br/>중앙 허용오차 내인가?"}
            ERR_BBOX["[예외 2] BBox 중앙 이탈 (오차 초과)<br/>• 파일 이름: exception_handler.py<br/>• 동작: 후진 후 DB 저장 Pre-grasp 관절값 복귀 (최대 3회)<br/>• 로봇 인터페이스: dsr_msgs2/srv/MoveJoint (.srv)<br/>• DB 기록: reapproach_count 증가"]
        end

        subgraph S4["4. 파지·절단 및 하단 털기 (End-Effector Node)"]
            GRIP_CUT["그리퍼 파지·절단 및 하단 털기 모션<br/>• 파일 이름: gripper_cutter_ctrl.py<br/>• 통신 방법: Service (Client: /gripper/cut_and_shake)<br/>• 로봇 인터페이스: dsr_msgs2/srv/SetToolDigitalOutput<br/>• 데이터 형식: strawberry_msgs/srv/GripCutShake"]
            CHECK_CUT["절단 완료(BBox 소실) 서비스 확인<br/>• 파일 이름: stem_tracker.py<br/>• 통신 방법: Service (Client: /vision/check_stem_bbox)<br/>• 데이터 형식: strawberry_msgs/srv/CheckStemBBox (CUT)"]
            CUT_CHK{"딸기 줄기가<br/>잘 절단되었나요?"}
            ERR_CUT["[예외 3] 잔여 줄기 탐지 (절단 미흡)<br/>• 파일 이름: exception_handler.py<br/>• 동작: 줄기 털기 모션 재시도 (최대 2회)<br/>• 통신 방법: Service (MODE_SHAKE_ONLY)<br/>• DB 기록: shake_retry_count 증가"]
        end
    end

    subgraph RIGHT_COL[" "]
        direction TB
        subgraph S5["5. 적재함 이송 및 사이클 완료 (Outbound)"]
            BASKET["적재함 이동 및 그리퍼 개방<br/>• 파일 이름: strawberry_motion_node.py<br/>• 통신 방법: Action (Client: /motion/move_to_basket)<br/>• 로봇 인터페이스: follow_joint_trajectory (.action)<br/>• 데이터 형식: strawberry_msgs/action/MoveBasket"]
            DB_FINAL["최종 수확 결과 DB 업데이트<br/>• 파일 이름: db_logger_node.py<br/>• DB 적재: status='SUCCESS', cycle_time_sec"]
            END_NODE(["수확 사이클 종료"])
        end

        subgraph KPI_GRP["평가지표 (KPI)"]
            KPI_BOX["[핵심 평가지표 (Evaluation Metrics)]<br/>• 1. 줄기 탐지 및 파지 정밀도: BBox 중심 오차 <= 5mm, 파지 성공률 >= 90%<br/>• 2. 절단 완결성: 1차 절단 성공률 >= 95% (털기 재시도 포함 98%)<br/>• 3. 수확 사이클 타임: 탐지~적재 완료까지 개체당 <= 12.0초<br/>• 4. 경로 생성 및 복구율: RRTConnect 성공률 >= 98%, 예외 복구율 >= 85%"]
        end
    end

    %% 메인 및 예외 흐름 연결
    START --> TF_CONV
    TF_CONV --> PLAN
    PLAN --> ROUTE_CHK
    ROUTE_CHK -- "NO" --> ERR_ROUTE
    ERR_ROUTE --> END_NODE
    ROUTE_CHK -- "YES" --> ROUTE_OK

    ROUTE_OK --> MOVE_APPROACH
    MOVE_APPROACH --> MOVE_LIN
    MOVE_LIN --> CHECK_ALIGN
    CHECK_ALIGN --> BBOX_CHK
    BBOX_CHK -- "NO" --> ERR_BBOX
    ERR_BBOX -. "Pre-grasp 관절값 복귀 후 재진입" .-> MOVE_APPROACH
    BBOX_CHK -- "YES" --> GRIP_CUT

    GRIP_CUT --> CHECK_CUT
    CHECK_CUT --> CUT_CHK
    CUT_CHK -- "NO" --> ERR_CUT
    ERR_CUT -. "털기 모션 재시도" .-> GRIP_CUT
    CUT_CHK -- "YES" --> BASKET

    BASKET --> DB_FINAL
    DB_FINAL --> END_NODE

    %% 스타일 정의
    classDef inputGreen fill:#dcfce7,stroke:#16a34a,stroke-width:1.5px,color:#14532d
    classDef outputPurple fill:#ede9fe,stroke:#7c3aed,stroke-width:1.5px,color:#1e1b4b
    classDef processBlue fill:#dbeafe,stroke:#2563eb,stroke-width:1.5px,color:#1e3a8a
    classDef decisionYellow fill:#fef9c3,stroke:#ca8a04,stroke-width:1.5px,color:#713f12
    classDef exceptionOrange fill:#ffedd5,stroke:#ea580c,stroke-width:1.5px,color:#431407
    classDef gray fill:#f3f4f6,stroke:#4b5563,stroke-width:1.5px,color:#111827
    classDef ghost fill:transparent,stroke:transparent,color:transparent

    class START inputGreen
    class ROUTE_OK,BASKET,DB_FINAL outputPurple
    class TF_CONV,PLAN,MOVE_APPROACH,MOVE_LIN,CHECK_ALIGN,GRIP_CUT,CHECK_CUT processBlue
    class ROUTE_CHK,BBOX_CHK,CUT_CHK decisionYellow
    class ERR_ROUTE,ERR_BBOX,ERR_CUT exceptionOrange
    class END_NODE,KPI_BOX gray
    class LEFT_COL,MID_COL,RIGHT_COL ghost
```

---

## 3. ROS 2 통신 인터페이스 요약표

카메라 원본 이미지 토픽(`/camera/color/image_raw`)은 비전 노드 내부에서만 구독하며, 제어 노드 간 통신은 요청-응답 동기화가 보장되는 **Service 4종**과 장시간 모션 추종을 위한 **Action 2종**으로 구성합니다.

| 구분 | 채널명 | 인터페이스 타입 | 통신 방향 (Client $\rightarrow$ Server) | 호출 시점 및 역할 |
| :--- | :--- | :--- | :--- | :--- |
| **Service** | `/vision/get_stem_pose` | `strawberry_msgs/srv/GetStemPose` | `Main Node` $\rightarrow$ `Vision Node` | 스캔 위치 정지 후 3D 줄기 좌표 요청 |
| **Service** | `/tf_route/plan_approach` | `strawberry_msgs/srv/PlanApproach` | `Main Node` $\rightarrow$ `TF Route Node` | TF2 좌표 변환 + `RRTConnect` 접근 경로 생성 |
| **Service** | `/vision/check_stem_bbox` | `strawberry_msgs/srv/CheckStemBBox` | `Motion Node` $\rightarrow$ `Vision Node` | ① 근접 이동 후 중앙 정렬 확인<br/>② 하단 털기 후 절단 완료 확인 |
| **Service** | `/gripper/cut_and_shake` | `strawberry_msgs/srv/GripCutShake` | `Motion Node` $\rightarrow$ `Gripper Ctrl` | 그리퍼 파지·절단 및 하단 털기 모션 실행 |
| **Action** | `/motion/harvest_stem` | `strawberry_msgs/action/HarvestStem` | `Main Node` $\rightarrow$ `Motion Node` | 근접 이동 $\rightarrow$ BBox 서비스 검사 $\rightarrow$ 절단 전체 시퀀스 |
| **Action** | `/motion/move_to_basket` | `strawberry_msgs/action/MoveBasket` | `Motion Node` $\rightarrow$ `Robot Ctrl` | 절단 완료 후 적재함 이송 및 투하 |

---

## 4. 커스텀 인터페이스 상세 명세 (`strawberry_msgs`)

별도의 인터페이스 전용 패키지(`strawberry_msgs`, `ament_cmake`)로 분리하여 노드 간 코드 의존성을 최소화합니다.

### 4.1 Service (`.srv`)

#### ① `GetStemPose.srv`
스캔 위치에서 다중 프레임 중앙값(Median) 필터링을 거친 3D 줄기 좌표를 반환합니다.
```text
# Request
bool scan_trigger                          # 스캔 요청 트리거
float32 min_ripeness                       # 최소 숙도 기준 (예: 0.8)
---
# Response
bool success                               # 탐지 성공 여부
string message                             # 상태/실패 메시지 (예: "No ripe berry", "Depth noise")
geometry_msgs/PoseStamped[] stem_poses     # camera_color_optical_frame 기준 3D 좌표 리스트
float32[] ripeness_scores                  # 각 개체의 숙도 점수
```

#### ② `PlanApproach.srv`
카메라 기준 좌표를 `base_link`로 TF2 변환하고 MoveIt 2(`RRTConnect`)로 접근 경로를 생성한 뒤 DB 적재용 백업 데이터를 반환합니다.
```text
# Request
geometry_msgs/PoseStamped target_pose_cam  # 카메라 기준 목표 좌표
---
# Response
bool success                               # 경로 생성 성공 여부 ([ROUTE SUCCEED] / [ROUTE FAIL])
string status_code                         # "ROUTE_SUCCEED" | "IK_FAIL" | "COLLISION_FAIL"
geometry_msgs/PoseStamped target_pose_base # base_link로 변환된 좌표 (DB 저장용)
float64[] planned_joints                   # 목표 지점 6축 관절 각도 J1~J6 (재접근 백업용)
moveit_msgs/RobotTrajectory trajectory     # 생성된 접근 궤적
```

#### ③ `CheckStemBBox.srv`
근접 이동 직후 파지 정렬 상태와 절단 후 잔여 줄기 소실 여부를 단일 서비스의 모드(`mode`) 분기로 검증합니다.
```text
# Request
uint8 MODE_CHECK_ALIGN = 0                 # 파지 전: 줄기 BBox 중앙 정렬 여부 확인
uint8 MODE_CHECK_CUT = 1                   # 절단 후: 줄기 BBox 소실(절단 완료) 여부 확인
uint8 mode
float32 tolerance_px                       # 중앙 허용 오차 반경 (예: 25.0 px)
---
# Response
bool is_valid                              # ALIGN 모드: 오차 이내면 true / CUT 모드: 줄기 소실 시 true
bool detected                              # 실제 프레임에서 줄기 BBox 탐지 여부
float32 center_offset_x                    # 화면 중앙 대비 X축 픽셀 오차 (px)
float32 center_offset_y                    # 화면 중앙 대비 Y축 픽셀 오차 (px)
string message                             # 판정 요약 (예: "Aligned", "Offset exceeded", "Cut confirmed")
```

#### ④ `GripCutShake.srv`
그리퍼·커터 일체형 말단 장치의 파지·절단 및 하단 털기 모션을 순차 실행하거나, 미절단 예외 시 털기 모션만 단독 재시도합니다.
```text
# Request
uint8 MODE_GRIP_CUT_SHAKE = 0              # 전체 실행 (파지 -> 절단 -> 하단 털기)
uint8 MODE_SHAKE_ONLY = 1                  # 예외 복구용 (줄기 털기 모션만 재시도)
uint8 mode
uint8 shake_count                          # 하단 털기 왕복 횟수 (기본 2회)
---
# Response
bool success                               # 하드웨어(디지털 출력/모션) 실행 완료 여부
string message
```

---

### 4.2 Action (`.action`)

#### ① `HarvestStem.action`
`[ROUTE SUCCEED]` 이후 근접 직선 이동(`LIN`), BBox 서비스 검증, 재접근 루프, 파지·절단·털기까지 전체 수확 모션을 제어합니다.
```text
# Goal
string berry_id                            # DB 로깅용 개체 ID
geometry_msgs/PoseStamped target_pose_base # base_link 기준 목표 좌표
float64[] backup_joints                    # BBox 이탈 재접근 시 복귀할 관절 각도
uint8 max_reapproach_retries               # 최대 재접근 허용 횟수 (기본 3)
uint8 max_shake_retries                    # 최대 털기 재시도 횟수 (기본 2)
---
# Result
bool success                               # 최종 절단 성공 여부
string fail_reason                         # "" | "BBOX_LOST" | "CUT_FAIL"
uint8 reapproach_count                     # 실제 수행된 재접근 횟수 (DB 기록용)
uint8 shake_retry_count                    # 실제 수행된 털기 재시도 횟수 (DB 기록용)
float32 elapsed_sec                        # 모션 소요 시간(초)
---
# Feedback
string current_stage                       # "APPROACHING_LIN" | "CHECKING_BBOX" | "REAPPROACHING" | "GRIP_AND_CUT" | "SHAKING"
float32 bbox_offset_error                  # 현재 줄기 BBox 중앙 오차(px)
```

#### ② `MoveBasket.action`
절단 완료 판정(`YES`) 후 파지한 딸기를 적재함 구역으로 이송하고 그리퍼를 개방합니다.
```text
# Goal
uint8 basket_slot                          # 적재함 구역 번호 (기본 0)
bool release_gripper                       # 도착 후 그리퍼 개방 여부 (true)
---
# Result
bool success                               # 적재 및 홈 복귀 완료 여부
string message
---
# Feedback
float32 progress_ratio                     # 궤적 진행률 (0.0 ~ 1.0)
```

---

## 5. 로봇 제어 인터페이스 양식 (두산 M0609 + MoveIt 2 기준)

| 제어 단계 | 인터페이스 유형 | ROS 2 메시지 / 서비스 / 액션 양식 | 주요 필드 (Payload) |
| :--- | :--- | :--- | :--- |
| **원거리 경로 이동** | Action | `moveit_msgs/action/MoveGroup` | `request.workspace_parameters`, `goal_constraints` (목표 Pose) |
| **근접 직선 진입** | Service | `dsr_msgs2/srv/MoveLine` | `pos[6]` ($x,y,z,rx,ry,rz$), `vel[2]`, `acc[2]`, `ref` (`DR_BASE`) |
| **재접근 후진 이동** | Service | `dsr_msgs2/srv/MoveJoint` | `pos[6]` ($J_1 \sim J_6$ 안전 후퇴 각도), `vel`, `acc` |
| **그리퍼 파지/절단** | Service | `dsr_msgs2/srv/SetToolDigitalOutput` | `index` (1: 그리퍼 닫기, 2: 커터 작동), `value` (`1`/`0`) |
| **궤적 추종 실행** | Action | `control_msgs/action/FollowJointTrajectory` | `trajectory.joint_names`, `points[].positions`, `velocities` |

---

## 6. DB 적재 데이터 스키마 (`harvest_logs`)

예외 재접근 복구 및 수확 성능 분석을 위해 데이터베이스에 적재되는 테이블 구조입니다.

| 컬럼명 | 데이터 타입 | 설명 |
| :--- | :--- | :--- |
| `session_id` | `VARCHAR` | 수확 작업 세션 고유 ID |
| `berry_id` | `VARCHAR` | 개별 탐지 딸기 객체 식별자 (PK) |
| `stem_pose_cam` | `JSON / FLOAT[3]` | 카메라 광학 좌표계 기준 초기 탐지 좌표 $(x, y, z)$ |
| `stem_pose_base` | `JSON / FLOAT[7]` | TF2 변환 후 로봇 `base_link` 기준 목표 Pose $(x, y, z, q_x, q_y, q_z, q_w)$ |
| `planned_joints` | `FLOAT[6]` | 경로 생성 성공 시점의 6축 관절 각도 ($J_1 \sim J_6$, 재접근 복구용 백업) |
| `bbox_offset_px` | `FLOAT[2]` | 근접 이동 후 카메라 중앙 대비 줄기 BBox 픽셀 오차 $(\Delta u, \Delta v)$ |
| `reapproach_count` | `INT` | BBox 이탈 재접근 수행 횟수 |
| `shake_retry_count` | `INT` | 잔여 줄기 털기 모션 재시도 횟수 |
| `status` | `VARCHAR` | 최종 수확 결과 (`SUCCESS` / `FAIL`) |
| `fail_reason` | `VARCHAR` | 실패 시 원인 코드 (`PLAN_FAIL` / `BBOX_LOST` / `CUT_FAIL`) |
| `cycle_time_sec` | `FLOAT` | 좌표 수신부터 적재함 투하 완료까지 소요 시간(초) |

---

## 7. 핵심 평가지표 (Evaluation Metrics)

| 평가 항목 | 측정 지표 정의 | 목표 기준 |
| :--- | :--- | :--- |
| **줄기 탐지 및 파지 정밀도** | 3D 목표 좌표와 실제 그리퍼 TCP 도달 위치 간 오차 및 파지 성공률 | 오차 $\le 5\text{ mm}$, 파지 성공률 $\ge 90\%$ |
| **절단 완결성** | 파지 후 1차 절단 및 하단 털기 재시도를 포함한 최종 절단 성공률 | 1차 $\ge 95\%$, 재시도 포함 $\ge 98\%$ |
| **수확 사이클 타임** | 개체 1개당 좌표 수신 $\rightarrow$ 접근 $\rightarrow$ 파지·절단 $\rightarrow$ 적재함 투하 소요 시간 | 개체당 $\le 12.0\text{ sec}$ |
| **경로 생성 및 예외 복구율** | `RRTConnect` 경로 생성 성공률 및 BBox 이탈/미절단 예외 복구 성공률 | 경로 생성 $\ge 98\%$, 예외 복구 $\ge 85\%$ |