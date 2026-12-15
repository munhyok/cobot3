# Project 3 기능 플로우차트(1~5단계: 시뮬레이션 시작 ~ 매니퓰레이터 정지)

> 최신 기준 문서는 [strawberry_robot_flowchart_main_1.md](strawberry_robot_flowchart_main_1.md)입니다. 이 문서는 통합 전 원문으로 보존합니다.

- **기준 플로우:** 스마트팜 딸기 수확 로봇 시스템 (정상 수확 플로우 12단계 중 **1~5단계**)
- **작성 기준:** 노션 `플로우 차트 양식` 필수 요소 8종 및 `인터페이스 자료(매니퓰레이터 nova)` 규격 반영
  - 예외 포함 / 파일 이름 / 데이터 형식 / 알고리즘 / 통신방법 / 평가지표 / 로봇 인터페이스 양식 / DB로 들어갈 데이터
- **확정 설계 방침:**
  1. **노드 구조:** 노션 4단계 표준 템플릿(`1. Inbound → 2. Validation → 3. 가공·제어 + 예외 정지/취소 → 4. Outbound`) 준수
  2. **통로 주행 및 구역 진입 (2~3단계):** **편도 1열씩 순회(한쪽 훑기 → 통로 밖 베드 끝 회차 후 재진입 → 반대편 훑기)** 전략으로 항상 로봇 기준 `left` 베드만 작업하며, `config/zones.yaml`(`dict`)의 `robot_bounds`에 대해 **`2D AABB 지오펜싱` + 히스테리시스 마진 + FSM(`PENDING → ACTIVE → DONE`)**으로 진입 판정
  3. **딸기 유효 영역 & 이동 중 탐지 (4단계):** 수확 Zone 진입 시 저속 감속(`0.2~0.3 m/s`) 후 상시 추론 + **M0609 실효 작업 범위(4대 기준: 충돌 방지·수확 가능·기체 안정성 ~80%·적재 가능 `loading_clearance`) 필터링** + **K-of-N 연속 프레임 검증(5프레임 중 3회+, `confidence >= 0.75`)** + **완숙 여부 판별(미완숙 시 지나감)**
  4. **최적의 작업 위치 (5단계):** **2D BBox X축 중심 정렬 + 3단계 Depth 기반 M0609 실효 작업 반경(`[r_min, r_safe_max]`) 및 적재 여유(`loading_clearance`) 검증** 후 `CancelGoal` 정지
  5. **6단계 인계 인터페이스:** 노션 규격 **`/robot/world_pose` (`geometry_msgs/msg/PoseStamped`, Topic `Reliable + Transient Local`)** 단일 채널로 통일

---

## 1. 전체 플로우차트 (노션 4단계 표준 템플릿 적용, 1~5단계)

```mermaid
flowchart TD
    subgraph SG1["1. 데이터 수신 및 요청 - Inbound (1~2단계)"]
        START(["시작: 시뮬레이션 및 통로 주행"]) --> S1["1. 시뮬레이션 시작\n파일: sim_launch.py\n통신: Isaac Sim API / Topic Pub (/sim/ready)\n형식: .usd, .yaml, std_msgs/Bool"]
        S1 --> S2_IN["2. 주행 목표 및 센서/위치 데이터 수신\n파일: nav2_patrol_node.py\n통신: Action Client / Topic (Sub)\n채널: /navigate_through_poses, /odom, /scan, /tf\n형식: NavigateThroughPoses (.action), Odometry (.msg)"]
    end

    subgraph SG2["2. 상태 검증 및 통신 예외 - Validation"]
        S2_IN --> V1{"경로 좌표(map frame) 및\nNav2 서버·TF/센서(QoS, 200ms) 정상?"}
        V1 -- "실패 (Invalid / Timeout)" --> E_VAL["[예외 302] ERR_TF_OR_SENSOR_TIMEOUT\n파일: nav_exception_handler.py\n통신: Action Abort / Topic (Pub: /cmd_vel 0)\n형식: geometry_msgs/Twist (.msg)"]
        E_VAL --> END_ERR(["안전 정지 및 DB 오류 기록"])
    end

    subgraph SG3["3. 데이터 가공 및 제어 연산 (2~5단계)"]
        V1 -- "성공 (Valid)" --> S2_NAV["2. Nav2 전역·지역 경로 계획 및 주행 제어 (NAV_MOVING)\n파일: nav2_bt_navigator / controller_server\n알고리즘: Smac/NavFn(전역) · DWB/MPPI(지역) · Costmap\n형식: nav_msgs/Path (.msg), Twist (.msg)"]
        S2_NAV --> C_ZONE{"3. 수확 공간(Zone) 진입?\n(zone_camera_bridge.py)"}
        C_ZONE -- "미진입" --> C_END_ROW{"통로 끝 Waypoint\n도달? (SUCCEEDED)"}
        C_END_ROW -- "아니오" --> S2_NAV
        C_END_ROW -- "예" --> OUT_ROW["NAV_ROW_COMPLETED\n다음 열 전환 또는 IDLE 복귀"]

        C_ZONE -- "진입" --> S3_CAM["3. 감속(0.2~0.3 m/s) · M0609 Scan Pose 전환 · RGB-D 갱신\n파일: zone_camera_bridge.py, zones.yaml\n통신: Service (/dsr01/motion/move_joint) + Topic (/camera/color/image_raw, /zone/active)\n형식: sensor_msgs/Image, PointCloud2"]
        S3_CAM --> C_CAM{"RGB-D 프레임 수신 정상?\n(타임아웃 <= 200ms)"}
        C_CAM -- "드롭 / 타임아웃" --> E_CAM["[예외 E3] 프레임 드롭 로그 기록\n및 스트림 재요청"]
        E_CAM --> S3_CAM

        C_CAM -- "정상" --> S4_DET["4. 1차 객체 탐지 - 완숙 & 실효범위 필터\n파일: strawberry_detector_node.py, robot_workspace.yaml\n알고리즘: YOLO + K-of-N(5중 3회, >=0.75) + 4대기준 Workspace\n통신: Topic (Pub: /vision/strawberry_detected)"]
        S4_DET --> C_DET{"M0609 실효범위 내\n완숙 딸기 확정?"}
        C_DET -- "미감지 / 범위외 / 미완숙(x)" --> S2_NAV

        C_DET -- "완숙 딸기 확정" --> S5_STOP["5. 최적 작업 위치 정지 (NAV_STOPPED_BY_TARGET)\n파일: base_stop_align_node.py / nav2_patrol_node.py\n알고리즘: BBox X중심 + Depth M0609 작업반경 검증 -> CancelGoal\n통신: Action Cancel / Topic (Pub: /cmd_vel 0)"]
        S5_STOP --> C_BLK{"장애물 막힘 또는\n정지 오차 초과?"}
        C_BLK -- "경로 차단 / 복구 실패" --> E_BLK["[예외 301] ERR_NAV_BLOCKED\n파일: nav_exception_handler.py\n통신: Action Cancel / Topic (Pub: /cmd_vel 0)"]
        E_BLK --> END_ERR
        C_BLK -- "정지 오차 초과(슬립)" --> E_SLIP["[예외 E5] 미세 전/후진 보정(최대 2회)\n실패 시 해당 딸기 스킵 후 주행 재개"]
        E_SLIP --> S2_NAV
    end

    subgraph SG4["4. 피드백 및 결과 송신 - Outbound (6단계 인계)"]
        C_BLK -- "정지 완료 (|v| < 0.005 m/s)" --> S5_OUT["정지 상태 및 월드 좌표 송신\n파일: nav2_patrol_node.py\n통신: Topic (Pub: /robot/world_pose, Transient Local)\n형식: geometry_msgs/PoseStamped (frame_id: map)"]
        S5_OUT --> END_OK(["5단계 종료 -> 6단계(월드 좌표 활용) 진행"])
    end
```

---

## 2. 단계별 상세 명세 (8개 필수 항목)

### 1단계: 시뮬레이션 시작
| 항목 | 내용 |
| :--- | :--- |
| **단계 설명** | Isaac Sim 로봇 친화적 온실 환경 로드, **고정 위치 스폰 + M0609 홈 포즈 고정(`/dsr01/motion/move_joint` 등)**, ROS 2 브리지 기동 및 **1~2초 센서/Costmap 안정화 대기** *(S.R 피드백 반영: 온도 센서 등 재배 관련 요소 제외)* |
| **파일 이름** | `launch/sim_launch.py`, `worlds/strawberry_greenhouse.usd`, `config/sim_params.yaml` |
| **데이터 형식** | `.usd` (3D 씬/에셋), `.yaml` (파라미터·토픽 매핑), `std_msgs/Bool` (초기화 완료 신호) |
| **알고리즘** | USD Stage 비동기 로드 → Physics Stepper 동기화 → `doosan-robot2` 홈 포즈 정렬 → ROS 2 OmniGraph Bridge 활성화 및 노드 헬스체크 |
| **통신 방법** | Isaac Sim Python API / ROS 2 Topic Pub-Sub (`/sim/ready`) / Service (`/dsr01/motion/move_joint`, `/dsr01/system/get_robot_state`) |
| **로봇 인터페이스 양식** | `/clock` (`rosgraph_msgs/Clock`), `/tf`, `/tf_static` (`tf2_msgs/TFMessage`), `/joint_states` (`sensor_msgs/JointState`), `/sim/ready` (`std_msgs/Bool`) |
| **평가 지표** | 시뮬레이션 초기화 소요 시간(sec), 필수 노드 기동 성공률(%), Real-Time Factor (RTF ≥ 0.8 목표) |
| **DB로 들어갈 데이터** | `sim_sessions` (`session_id`, `world_file`, `start_time`, `init_duration_ms`, `status`, `error_code`) |
| **예외 포함** | `E1`: USD 로드 실패, Physics 초기화 타임아웃(>30s), 필수 ROS 2 노드 미응답 시 재시도(최대 3회) 후 오류 로그 저장 및 안전 중단 |

---

### 2단계: 매니퓰레이터 길을 따라 이동
| 항목 | 내용 |
| :--- | :--- |
| **단계 설명** | 모바일 매니퓰레이터(`Nova Carter` 베이스 + `Doosan M0609` 암)가 **입구 정렬점(`WP0`)에서 정렬 후 한쪽 열 훑기 → 통로 밖 회차(베드 끝 돌아 재진입) → 반대편 훑기** 순서로 자율주행 *(앞·뒤 적재 로봇 `MiR` 각 1대씩 편대 추종; LiDAR 장애물 오인 방지 간격 유지)* |
| **파일 이름** | `src/strawberry_nav/nav2_patrol_node.py`, `src/strawberry_nav/nav_exception_handler.py`, `config/nav_waypoints.yaml` |
| **데이터 형식** | `nav2_msgs/action/NavigateThroughPoses` (`.action`), `nav_msgs/Odometry`, `geometry_msgs/Twist`, `tf2_msgs/TFMessage`, `sensor_msgs/LaserScan` (또는 `PointCloud2`) |
| **알고리즘** | Nav2 기반 **Smac/NavFn(전역 경로 계획) · DWB/MPPI(지역 제어) · Costmap(동적 장애물 회피)** |
| **통신 방법** | ROS 2 Action (`/navigate_through_poses`, `CancelGoal` 포함) + ROS 2 Topic Pub-Sub (`/cmd_vel`, `/odom`, `/tf`, `/scan`) |
| **로봇 인터페이스 양식** | Action: `/navigate_through_poses` (`nav2_msgs/action/NavigateThroughPoses`)<br>입력 Topic: `/odom` (`Odometry`), `/tf`, `/tf_static` (`TFMessage`), `/scan` 또는 `/front_3d_lidar/scan` (`LaserScan`) / `/front_3d_lidar/lidar_points` (`PointCloud2`) *(bringup 확인 후 `sim_params.yaml` 매핑)*<br>출력 Topic: `/cmd_vel` (`geometry_msgs/msg/Twist`) |
| **평가 지표** | 경로 추종 오차(CTE: Cross-Track Error, cm), 주행 속도 안정성(m/s), 충돌 횟수(0회 목표) |
| **DB로 들어갈 데이터** | `nav_logs` (`session_id`, `timestamp`, `robot_x`, `robot_y`, `yaw`, `linear_vel`, `cte_m`, `nav_state_code`) |
| **예외 포함** | `ERR_TF_OR_SENSOR_TIMEOUT (302)`: `/tf` 변환 불가 또는 `/odom`·`/scan` **200ms 이상 미수신** 시 주행 차단(`Abort`) 및 감속 정지<br>`ERR_NAV_BLOCKED (301)`: Costmap 경로 차단 및 Nav2 Recovery 실패(`ABORTED`) 시 `/cmd_vel` 0 고정 및 관리자 알람 |

---

### 3단계: 수확 공간 진입 시 카메라 이미지 갱신
| 항목 | 내용 |
| :--- | :--- |
| **단계 설명** | `zones.yaml`(`dict`, M0609 실효 작업 폭 기준 분할)의 `robot_bounds`에 로봇이 진입하면 주행 속도를 저속(`0.2~0.3 m/s`)으로 감속하고, **M0609를 `Home Pose → Scan Pose`(관측 자세)로 전환**한 뒤 RGB-D 카메라 영상을 비전 노드로 갱신·송신 *(구역 이탈 시 `Home Pose` 복귀)* |
| **파일 이름** | `src/strawberry_vision/zone_camera_bridge.py`, `config/zones.yaml` (`dict` 구조: `robot_bounds`, `route_order`, `status`) |
| **데이터 형식** | `sensor_msgs/Image` (RGB: `rgb8`, Depth: `32FC1`), `sensor_msgs/CameraInfo`, `sensor_msgs/PointCloud2`, `std_msgs/Bool` (`/zone/active`) |
| **알고리즘** | **2D AABB 지오펜싱**(`TF2: map → base_link` + `robot_bounds`) + **히스테리시스 마진(`0.05~0.10m`)** + **FSM(`PENDING → ACTIVE → DONE`)** → 진입 시 저속 전환 + **`Scan Pose` 관절 이동** 후 RGB-D 송신 |
| **통신 방법** | ROS 2 Topic Pub-Sub (Best-Effort QoS, `/camera/color/image_raw`, `/camera/depth/image_raw`, `/zone/active`) + Service (`/dsr01/motion/move_joint`) |
| **로봇 인터페이스 양식** | 입력: `/odom` (`Odometry`), `/tf`, `/tf_static` (`TFMessage`)<br>출력: `/camera/color/image_raw` (또는 구성별 `/.../image_raw`), `/camera/depth/image_raw` (`sensor_msgs/Image`), `/zone/active` (`std_msgs/Bool`) *(실제 토픽명은 `ros2 topic list -t`로 확인 후 매핑)* |
| **평가 지표** | 프레임 수신률(FPS ≥ 15), 영상 전송 지연시간(Latency < 100ms), Zone 진입/이탈 판정 정확도(%) |
| **DB로 들어갈 데이터** | `zone_events` (`session_id`, `zone_id`, `enter_time`, `exit_time`, `frame_count`, `dropped_frames`) |
| **예외 포함** | `E3`: Zone 진입 후 카메라 프레임 타임아웃(>200ms) 또는 RGB-Depth 타임스탬프 불일치 시 프레임 드롭 카운트 기록 및 스트림 재요청 |

---

### ★ [핵심 포인트] 4단계: 1차 객체 탐지 (딸기 유무 및 완숙 확인)
| 항목 | 내용 |
| :--- | :--- |
| **단계 설명** | 저속 주행(`0.2~0.3 m/s`) 중 비전 AI 모델이 영상 프레임 내에서 수확 대상(**완숙 딸기**)을 탐지하고, **Doosan M0609 구동 범위(Workspace: `r_min~r_max`, `z_min~z_max`) 내부 객체만** 유효 대상으로 확정 *(건너편 베드 오탐 차단, 미완숙 시 지나감)* |
| **파일 이름** | `src/strawberry_vision/strawberry_detector_node.py`, `models/strawberry_yolo.pt` (또는 `.onnx`), `config/robot_workspace.yaml` |
| **데이터 형식** | 입력: `sensor_msgs/Image`, `sensor_msgs/PointCloud2` / 출력: `std_msgs/Bool` (`/vision/strawberry_detected`) 및 `vision_msgs/Detection2DArray` (`detected`, `ripeness`, `confidence`, `bbox`) |
| **알고리즘** | 경량 객체 탐지(YOLOv8n/s 또는 RT-DETR) + **완숙 여부 분류** + **M0609 구동 범위(Workspace) 필터링** + **K-of-N 연속 프레임 검증(5프레임 중 3회+, `confidence >= 0.75`)** |
| **통신 방법** | ROS 2 Topic Pub-Sub (`/vision/strawberry_detected`, `/vision/strawberry_1st_det`) |
| **로봇 인터페이스 양식** | 입력: `/camera/color/image_raw`, `/camera/depth/image_raw`<br>출력: `/vision/strawberry_detected` (`std_msgs/Bool`: `True` 시 2단계 Nav2 Goal Cancel 트리거), `/vision/strawberry_1st_det` (`Detection2DArray`) |
| **평가 지표** | Precision, Recall, mAP@0.5, 완숙 분류 정확도(%), 추론 속도(Inference Time < 50ms/frame), 구동 범위 외 오탐 차단율(%) |
| **DB로 들어갈 데이터** | `detection_events` (`session_id`, `zone_id`, `timestamp`, `detected`, `is_ripe`, `in_robot_workspace`, `confidence`, `bbox_xywh`, `k_of_n_passed`, `inference_ms`) |
| **예외 포함** | `E4`: 딸기 미감지, M0609 구동 범위 외부 객체, K-of-N 미달, 또는 **미완숙(`is_ripe == False`)**일 경우 정지 트리거를 발행하지 않고 저속 주행 유지(지나감) |

---

### 5단계: 매니퓰레이터 정지 및 월드 좌표 인계
| 항목 | 내용 |
| :--- | :--- |
| **단계 설명** | 완숙 딸기가 확정 감지되면 `/vision/strawberry_detected == True`를 통해 Nav2 `CancelGoal`을 실행하고, **2D BBox 중심 정렬 + Depth 기반 M0609 실효 작업 반경(`[r_min, r_safe_max]` — 충돌·수확·안정성 ~80%·앞/뒤 적재 로봇 상자 도달 여유 `loading_clearance`) 검증**으로 정밀 정지 후 6단계에 월드 좌표 전달 |
| **파일 이름** | `src/strawberry_nav/base_stop_align_node.py`, `src/strawberry_nav/nav2_patrol_node.py`, `config/robot_workspace.yaml` |
| **데이터 형식** | 입력: `std_msgs/Bool`, `vision_msgs/Detection2DArray`, `sensor_msgs/Image`(Depth), `nav_msgs/Odometry`<br>출력: `geometry_msgs/Twist`, `geometry_msgs/PoseStamped` (`/robot/world_pose`, `frame_id: "map"`) |
| **알고리즘** | 1) `/vision/strawberry_detected == True` 수신 시 Nav2 `CancelGoal` + BBox 중심 X축 편차 및 4대 기준 실효 작업 반경(`[r_min, r_safe_max]` + `loading_clearance`) 검증<br>2) 감속 정지 후 안정화 확인(`|v| < 0.005 m/s`)<br>3) `/robot/world_pose` (`Transient Local`) 발행으로 6단계 인계 |
| **통신 방법** | ROS 2 Topic Pub-Sub (`/cmd_vel`, `/robot/world_pose` — `Reliable + Transient Local`) |
| **로봇 인터페이스 양식** | Topic 출력: `/cmd_vel` (`Twist`: `0.0`), `/robot/world_pose` (`geometry_msgs/msg/PoseStamped`, `frame_id: "map"`) |
| **평가 지표** | 정지 위치 정밀도(Position Error ≤ ±20mm), 정지 소요 시간(sec), M0609 작업 반경(Reachability) 만족률(%) |
| **DB로 들어갈 데이터** | `stop_pose_logs` (`session_id`, `zone_id`, `timestamp`, `stop_x`, `stop_y`, `stop_yaw`, `target_depth_m`, `stop_error_mm`, `is_reachable`, `status`) |
| **예외 포함** | `E5`: 제동 슬립으로 작업 반경 이탈 시 미세 전/후진 보정(최대 2회, 실패 시 스킵 후 주행 재개) |

---

## 3. 액션 상태 및 에러 코드 (`매니퓰레이터(nova)` 기준)

| 상태 / 에러 코드 | 발생 조건 | 후속 동작 |
| :--- | :--- | :--- |
| `NAV_MOVING` | `NavigateThroughPoses` 수락 후 통로 주행 중 | 카메라 활성화(3단계) 및 1차 딸기 탐지(4단계) 병렬 가동 |
| `NAV_STOPPED_BY_TARGET` | `/vision/strawberry_detected == True` 수신 | Nav2 Goal Cancel + `/cmd_vel` 0 발행 후 5·6단계(정지 및 `/robot/world_pose` 송신)로 전이 |
| `NAV_ROW_COMPLETED` | 통로 끝 최종 Waypoint 도달(`SUCCEEDED`) | 다음 고설 베드 열(Row)로 전환하거나 대기 상태(`IDLE`) 복귀 |
| `ERR_NAV_BLOCKED (301)` | Costmap 경로 차단 및 Nav2 Recovery 실패(`ABORTED`) | 주행 중단, `/cmd_vel` 0 고정 및 관리자 알람 발행 |
| `ERR_TF_OR_SENSOR_TIMEOUT (302)` | `/tf` 변환 불가 또는 `/odom`·`/scan` 200ms 이상 미수신 | 주행 시작 차단(`Abort`) 또는 즉시 감속 정지 |

---

## 4. DB 저장 데이터 요약 (PostgreSQL / SQLite 공통 스키마 기준)

| 테이블명 | 관련 단계 | 주요 저장 컬럼 |
| :--- | :--- | :--- |
| `sim_sessions` | 1단계 | `session_id`, `world_file`, `start_time`, `init_duration_ms`, `status`, `error_code` |
| `nav_logs` | 2단계 | `session_id`, `timestamp`, `robot_x`, `robot_y`, `yaw`, `linear_vel`, `cte_m`, `nav_state_code` |
| `zone_events` | 3단계 | `session_id`, `zone_id`, `enter_time`, `exit_time`, `frame_count`, `dropped_frames` |
| `detection_events` | 4단계 | `session_id`, `zone_id`, `timestamp`, `detected`, `is_ripe`, `in_robot_workspace`, `confidence`, `bbox_xywh`, `k_of_n_passed`, `inference_ms` |
| `stop_pose_logs` | 5단계 | `session_id`, `zone_id`, `timestamp`, `stop_x`, `stop_y`, `stop_yaw`, `target_depth_m`, `stop_error_mm`, `is_reachable`, `status` |

---

## 5. 설계 결정 및 6단계 인계 방식 선정 이유

### 5.1 이동 중 객체 탐지 방식 (4단계: Zone 진입 후 저속 감속 + K-of-N 연속 프레임 검증)
- **플로우 정합성:** 기존 12단계 흐름(3단계 Zone 진입 시 영상 갱신 → 4단계 탐지 → 5단계 정지)과 자연스럽게 맞물립니다. 매 구역마다 먼저 정지해 스캔하면 불필요한 가감속이 반복되어 전체 수확 사이클 시간이 길어집니다.
- **오탐·미탐 방지:** 주행 중 단일 프레임만 사용하면 모션 블러나 잎 가림으로 잘못 정지할 수 있으므로, `0.2~0.3 m/s` 저속 감속 상태에서 **5프레임 중 3회 이상(`confidence >= 0.75`)** 검증을 거쳐 안정성을 확보합니다.
- **미완숙 딸기 스킵:** 노션 분배 메모(`완숙이 x 지나가`)에 따라 완숙이 아닌 객체는 정지 트리거를 발생시키지 않고 주행을 유지합니다.

### 5.2 최적의 작업 위치 산출 기준 (5단계: BBox 중심 + 4대 기준 실효 작업 구역)
- **후속 단계(7~12단계) 실패 방지:** M0609 최대 반경에 딱 맞춰 정지하면 베드와 충돌하거나(충돌 방지), 팔이 끝까지 뻗어 기체 밸런스가 흔들리고(기체 안정성), 적재 로봇/상자 진입 여유가 없어 11~12단계 적재가 막힐 수 있습니다(적재 가능).
- **4대 안전 마진 적용:** 따라서 M0609 최대 반경의 ~80% 이내 유효 범위(`[r_min, r_safe_max]`)와 적재 로봇 접근 여유(`loading_clearance`)를 모두 만족할 때만 정지·수확 대상으로 확정합니다.
- **추가 비용 최소화:** 3단계에서 이미 RGB-D 데이터를 송신하므로, Depth 기반 거리 검증만으로 복잡한 연산 없이 핵심 기능을 빠르게 구현할 수 있습니다.

### 5.3 6단계 인계 인터페이스 (`/robot/world_pose` Topic 단일 사용)
- **팀원 인터페이스 호환:** 노션 `매니퓰레이터(nova)` 인터페이스 표에 6단계로 넘기는 공식 채널이 `/robot/world_pose` (`geometry_msgs/msg/PoseStamped`, `frame_id: "map"`, Topic)로 정의되어 있으므로, 노션 규격 그대로 Topic 단일 채널로 통일합니다.
- **유실 방지:** Topic 단독 사용 시 6단계 노드가 늦게 구독하더라도 정지 직후 좌표를 놓치지 않도록 **`Reliable + Transient Local` QoS**를 적용합니다. *(6단계 구독자 쪽도 동일 QoS 적용 필요)*

### 5.4 통로 구역 진입 판정 요약 (`3단계`)
- **2D AABB:** `zones.yaml`(`dict`)의 `robot_bounds` 사각형 안에 로봇 `(x, y)`가 들어왔는지 판정
- **히스테리시스 마진 (`0.05~0.10m`):** 경계선에서 오차로 판정이 깜빡이지 않도록 이탈 시 여유 폭 적용
- **FSM (`PENDING → ACTIVE → DONE`):** 이미 지나간 구역을 다시 실행하지 않도록 완료 상태 잠금
