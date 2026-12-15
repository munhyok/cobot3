# 딸기 수확 로봇 통합 기술 명세 (v3)
++ 쿼터니안각+rad으로 통합 :이유 아이작심에서는 쿼터니언 사용
## 0. 문서 정보

- 작성일: 2026-12-10
- 성격: 팀원들이 코드를 구현할 때 기준으로 삼는 **단일 문서**. 각 파트의 원문 내용을 그대로 옮기되, 아래 결정 사항에 맞춰 이름·인터페이스·단위·DB를 통일했다.
- 원본 문서 (통합 전 원문으로 보존)
  - `start_flowchart_taewon.md` — 1~5단계
  - `perception_part_spec_hoteasik.md` — 6~7단계
  - `strawberry_collect_munhyok.md` — 8~10단계
  - `strawberry_loading_minkwan.md` — 11~12단계, A/B 상자 교환, DB
  - 이 파일의 v2 (메인 v2) — 캘리브레이션, 학습, 평가
- 장비 인터페이스 근거: `docs/code/interface.md`
- 설계 근거: `docs/superpowers/specs/2026-12-10-flowchart-integration-design.md`
- 표기: `(제안값)` = 검증 전 수치, `⚠ 합의 필요` = 팀 확인 전 항목(9장에 모음), ⭐ = 필수 검증 지점(CP)

### 0.1 단계별 담당

| 단계 | 내용 | 담당 | 본문 |
|---|---|---|---|
| 1 | 시뮬레이션 시작 | 태원 (원문에 포함, ⚠ 합의 필요: 담당 확정) | 4.1 |
| 2 | 매니퓰레이터 길을 따라 이동 | 태원 | 4.1 |
| 3 | 수확 공간 진입 시 카메라 이미지 송신 | 태원 | 4.1 |
| 4 | 객체 탐지 (원거리 존재 판별) | 태원 | 4.1 |
| 5 | 딸기 감지 시 매니퓰레이터 정지 | 태원 | 4.1 |
| 6 | 매니퓰레이터 월드 좌표 송신·기록 | 태원(송신) / 호태식(수신·기록) | 4.1, 4.2 |
| 7 | 객체 상세 탐지 (파지점 좌표 x, y, z) | 호태식 | 4.2 |
| 8 | 그리퍼를 딸기 앞으로 이동 | 문혁 | 4.3 |
| 9 | 그리퍼로 딸기 파지 | 문혁 | 4.3 |
| 10 | 줄기 절단 | 문혁 | 4.3 |
| 11 | 적재 공간으로 이동 | 민관 | 4.4 |
| 12 | 적재 (+ A/B 교대, 상자 교환) | 민관 | 4.4 |
| 공통 | 캘리브레이션, 모델 학습, 성능 평가 | ⚠ 담당 미정 | 4.5 |

### 0.2 확정된 결정

| # | 결정 |
|---|---|
| D1 | 5→6 인계는 태원 기준 `/robot/world_pose` (`geometry_msgs/msg/PoseStamped`, `frame_id=map`, Reliable + Transient Local). 호태식 원문의 관측 준비 토픽·월드 기준 토픽 입력은 폐지(10장). |
| D2 | Scan Pose 전환은 태원 3단계에서 1회. 다중 관측 자세 순회와 재관측 요청 서비스는 폐지. |
| D3 | 카메라 깊이 토픽은 두 가지 모두 기재: 태원 `/camera/depth/image_raw` (32FC1, m), 호태식 `/camera/aligned_depth_to_color/image_raw` (16UC1, mm). **D13 이후 호태식 7단계는 시뮬레이션 씬(`pick_place_cube_ros.usd`)의 실제 토픽 `/rgb`, `/depth` (32FC1, m), `/camera_info`를 쓴다(4.2.2).** 태원 4단계 토픽 이름은 ⚠ 합의 필요. |
| D4 | 4단계(원거리 존재 판별, 태원)와 7단계(상세 탐지, 호태식)는 별개 탐지이며 서로 다른 모델을 쓴다. |
| D5 | 7→8 인계는 Service. 카메라→베이스 변환은 호태식 담당. ~~문혁 원문의 `/vision/get_stem_pose` (`GetStemPose`), 응답 `PoseStamped` (m, quaternion)~~ → **D13으로 변경**. |
| D6 | 경로 생성 실패 시 접근 방향을 바꿔 재시도한다. 딸기당 최대 3회 (제안값), 소진 시 `ROUTE_FAIL`로 건너뜀. ~~호태식 `/perception/recompute_approach` 서버~~ → **D13으로 문혁 `tf_route_node.py` 내부 처리(`PlanApproach.attempt`)로 변경, 서비스 폐지**. |
| D13 | **7→8 인계 내용은 파지점 x, y, z만.** 서비스 `/vision/get_grasp_point` (`GetGraspPoint`), 응답 `geometry_msgs/PointStamped[] grasp_points` (`frame_id=m0609_base`, m). 자세(quaternion)와 접근 방향은 문혁 `tf_route_node.py`가 파지점으로부터 만든다. 줄기 절단점 검출(옛 H15~H17, CP4)은 호태식 파이프라인에서 빠지고, 줄기 정렬·절단 확인은 문혁 `stem_tracker.py`(D7)가 맡는다. (2026-12-11, ⚠ 문혁 확인 필요) |
| D7 | `/vision/check_stem_bbox` (정렬 확인·절단 확인) 서버는 문혁 파트. |
| D8 | 10→11 경계는 민관 기준: `HarvestStem`은 절단에서 끝나고 `CutDone` 발행 → `PlaceBerry`가 `MoveBasket`을 감싼다. 최종 수확 성공은 `PlaceResult` 이후에 기록. |
| D9 | 메시지 패키지는 기존 정의 우선: `strawberry_msgs` 단일. |
| D10 | 이름은 1장 규칙으로 통일. |
| D11 | 중앙 DB는 MongoDB. rosbag 원본은 드라이브, 작업 로그와 학습 데이터는 MongoDB. 손상률 집계용 변수를 둔다. |
| D12 | 이미지(촬영·학습·적재 후)는 MongoDB GridFS에 저장. |

---

## 1. 공통 규약

### 1.1 좌표계 이름

| 대상 | 이름 | 비고 |
|---|---|---|
| 전역 지도 | `map` | Nav2 |
| 오도메트리 | `odom` | Nav2 |
| 수확 로봇 AMR 본체 (Nova Carter) | `base_link` | 대형(A/B) 기준 좌표계도 이것. 진행 방향 `+X`, 좌측 `+Y`, 위 `+Z` |
| M0609 팔 베이스 | `m0609_base` | `base_link` → `m0609_base`는 고정 변환 `T_amr_m0609` (URDF, ⚠ 합의 필요: 값) |
| M0609 툴 끝 | `m0609_tcp` | |
| 손목 카메라 광학 프레임 | `camera_color_optical_frame` | Hand-eye `m0609_tcp → camera_color_optical_frame` |
| 적재 로봇 A / B | `robot_a/base_link`, `robot_b/base_link` | A = FRONT, B = REAR |
| 상자 | `crate_<crate_id>` | 슬롯 좌표 기준 |

### 1.2 단위와 자세 표현

- 모든 ROS 인터페이스(토픽·서비스·액션·TF)는 **m, rad, quaternion, s, N**.
- 두산 드라이버 서비스는 `MoveJoint.pos` = deg, `MoveLine.pos` = mm + ZYZ(deg), `MoveLine.vel` = [mm/s, deg/s]. 이 변환은 **`robot_control_adapter.py` 한 곳에서만** 하고, 변환 후 다시 quaternion으로 되돌려 0.1° 이내인지 왕복 검증한다.
- 다른 노드가 두산 서비스를 직접 쓰는 경우(태원 Scan Pose `move_joint`, 문혁 `exception_handler.py`의 재접근 후진 `move_joint`, `ros_main_node.py`의 `get_current_pose`, 호태식 H4의 `fkin`)에도 `robot_control_adapter.py`가 제공하는 변환 함수(`to_dsr_posj`, `from_dsr_posx`, `to_dsr_posx` 등)만 쓴다. 노드 안에서 직접 mm·deg·ZYZ를 계산하지 않는다. 예를 들어 DB에 rad로 저장한 `planned_joints`도 이 함수로 deg로 바꾼다.
- 깊이 영상은 원본 단위를 유지한다(32FC1 = m, 16UC1 = mm). 역투영 후 좌표는 m.

### 1.3 ID와 이름

| 항목 | 규칙 |
|---|---|
| 딸기 | `berry_id` (모든 파트 공통) |
| 세션·구역 | `session_id`, `zone_id` |
| 촬영·탐지 | `capture_id`, `detection_id` |
| 적재 작업 / 교환 작업 | `task_id` / `mission_id` |
| 이벤트 | `event_id` (UUID, 민관 `EventMeta`) |
| 메시지 패키지 | `strawberry_msgs` (`ament_cmake`) |
| ROS 2 배포판 | Jazzy |
| 두산 namespace | `dsr01` (launch 인자) |
| 적재 로봇 namespace | `/robot_a`, `/robot_b` (`<r>`로 표기) |

### 1.4 QoS 기본값 (민관 원문 3.3)

| 대상 | 설정 / 동작 |
|---|---|
| 작업 결과·오류·작업 상태 | Reliable + Volatile + 유한 KeepLast; 디스크 outbox와 업무 ACK를 병행 |
| 로봇·상자 상태 | Reliable + Volatile; 상태 변화 시와 주기적 발행. 기동 시 최신 스냅샷 수신 전에는 `READY`로 판단하지 않음 |
| 위치 인계 `/robot/world_pose` | Reliable + Transient Local (태원 원문) — 구독자도 같은 QoS |
| LaserScan / Odometry / 카메라 | SensorData QoS(Best-Effort); 수신 시각으로 신선도 검사 |
| Service | Reliable + Volatile; `request_id` 기준으로 같은 요청의 부수 효과 중복 실행 방지 |
| Action | Goal/Feedback/Result 사용; 서버의 수락과 작업 완료를 구분. 결과 불명 시 기존 Goal 상태를 조회하고 물리 동작을 새 Goal로 무조건 재실행하지 않음 |
| 로컬 감시 시간 | 단조 시계 기준. 센서 stamp는 동일 시간축인지 함께 검사 |
| 시뮬레이션 시간 | `use_sim_time` 일치. 시뮬레이션 일시 정지·시간 역행은 실행 차단 및 상태 재동기화 |

### 1.5 DB와 데이터 저장

- 중앙 DB: **MongoDB** (멀티 도큐먼트 트랜잭션 사용을 위해 replica set, 단일 서버도 1-member replica set).
- 이미지: MongoDB **GridFS** `images` 버킷.
- rosbag: 드라이브에 저장, DB에는 `rosbag_uri`와 `bag_time_ns`만 기록.
- 생산자 로컬 outbox: SQLite (중앙 DB 장애 대비 로컬 버퍼).
- 상세는 6장.

### 1.6 흐름도 색상과 기호

| 분류 | 색 | 모양 |
|---|---|---|
| 입력 | 🟢 연두 `#D3F9D8` | 사각형 (민관 흐름도는 평행사변형) |
| 출력 | 🟣 보라 `#E5DBFF` | 사각형 (민관 흐름도는 평행사변형) |
| 처리 | 🔵 파랑 `#D0EBFF` | 사각형 |
| 판단 | 🟡 노랑 `#FFF3BF` | 마름모 |
| 예외 | 🟠 주황 `#FFD8A8` | 사각형 |
| ⭐ CP | 빨간 굵은 테두리 | 원래 분류 색 유지 |

노드 ID 접두어: 태원 `T`, 호태식 `H`, 문혁 `M`, 민관 `L`, 공통 `CAL`·`TR`·`EV`.

---

## 2. 전체 흐름도

12단계 정상 흐름과 파트 경계를 한 장에 보여 준다. 화살표 라벨은 3장의 경계 채널이다. 단계별 세부 노드는 4장에 있다.

```mermaid
flowchart TD
  subgraph PT["태원 — 1~5단계 (4.1)"]
    S1["1. 시뮬레이션 시작<br/>sim_launch.py"]
    S2["2. 통로 주행 (NAV_MOVING)<br/>nav2_patrol_node.py"]
    S3["3. 수확 구역 진입 · 감속 · Scan Pose · RGB-D 송신<br/>zone_camera_bridge.py"]
    S4{"4. 원거리 탐지<br/>완숙 딸기 확정?<br/>strawberry_detector_node.py"}
    S5["5. 정지 · 월드 좌표 송신<br/>base_stop_align_node.py"]
  end

  subgraph PH["호태식 — 6~7단계 (4.2)"]
    S6["6. 월드 좌표 수신 · T_world_base 기록<br/>perception/world_reference.py"]
    S7["7. 상세 탐지 · 파지점 x, y, z (m0609_base)<br/>GetGraspPoint 서버"]
  end

  subgraph PM["문혁 — 8~10단계 (4.3)"]
    O1["오케스트레이터<br/>ros_main_node.py"]
    S8["8. 파지점 → 자세 생성 · 경로 생성(접근 방향 재시도 최대 3회) · 딸기 앞 접근 · BBox 정렬 확인<br/>tf_route_node.py, strawberry_motion_node.py"]
    S9["9. 파지<br/>gripper_cutter_ctrl.py"]
    S10["10. 절단 · 털기 · 절단 확인<br/>gripper_cutter_ctrl.py, stem_tracker.py"]
  end

  subgraph PL["민관 — 11~12단계 (4.4)"]
    S11["11. 대상 A/B 선택 · 슬롯 예약 · 상자 위 이동<br/>fleet_manager.py, place_controller.py"]
    S12["12. 하강 · 그리퍼 개방 · 적재 확인<br/>robot_control_adapter.py"]
    SX["상자 교환 · 복귀 (병행)<br/>transport_controller.py"]
  end

  subgraph PC["공통 (4.5, ⚠ 담당 미정)"]
    CAL["캘리브레이션 Hand-eye"]
    TR["모델 학습 · 배포"]
    DB[("MongoDB<br/>로그 · 학습 데이터 · GridFS")]
  end

  S1 --> S2 --> S3 --> S4
  S4 -->|미감지 · 범위 밖 · 미완숙: 지나감| S2
  S4 -->|확정: /vision/strawberry_detected| S5
  S5 -->|/robot/world_pose| S6
  S5 -->|/robot/world_pose| O1
  O1 -->|/vision/get_grasp_point 요청| S7
  S7 -->|응답: m0609_base PointStamped 목록| O1
  O1 -->|대상 없음| R0["/nav/resume_patrol ⚠"]
  R0 --> S2
  O1 -->|딸기 1개씩| S8
  S8 --> S9 --> S10
  S10 -->|/harvest/cut_done| S11
  S11 --> S12
  S12 -->|잔여 슬롯 없음| SX
  S12 -->|/farm/harvest_ready| O1
  SX -.->|READY 복귀| S11
  CAL -.->|tf_static m0609_tcp → camera| S7
  TR -.->|배포 모델| S4
  TR -.->|배포 모델| S7
  S6 -.-> DB
  S7 -.-> DB
  S10 -.-> DB
  S12 -.-> DB

  classDef input fill:#D3F9D8,stroke:#2F9E44,stroke-width:2px,color:#123D1E;
  classDef output fill:#E5DBFF,stroke:#7048E8,stroke-width:2px,color:#2B1A66;
  classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
  classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
  classDef exception fill:#FFD8A8,stroke:#E8590C,stroke-width:2px,color:#5C2400;
  class S1,S6 input;
  class S5,S12,R0,DB output;
  class S2,S3,S7,O1,S8,S9,S10,S11,SX,CAL,TR process;
  class S4 decision;
```

---

## 3. 파트 경계 계약

파트 사이에서 오가는 인터페이스는 아래 표가 유일한 기준이다. 4장 각 절은 이 표와 같은 이름·타입·QoS를 쓴다. 메시지 필드 정의는 5장.

| 경계 | 채널 | 타입 | 방향 (Pub/Client → Sub/Server) | QoS / 제한 |
|---|---|---|---|---|
| 5→6 | `/robot/world_pose` | `geometry_msgs/msg/PoseStamped` (`frame_id=map`, AMR `base_link` 자세) | `nav2_patrol_node.py` → `ros_main_node.py`, `perception/world_reference.py` | Reliable + Transient Local |
| 6/7→8 | `/vision/get_grasp_point` | `strawberry_msgs/srv/GetGraspPoint` | `ros_main_node.py` → 호태식 `perception/grasp_point_server.py` | 처리 제한 3 s (D13) |
| 10→11 | `/harvest/cut_done` | `strawberry_msgs/msg/CutDone` | `ros_main_node.py` → `fleet_manager.py`, `db_node.py` | Reliable + Volatile + outbox |
| 12→다음 딸기 | `/farm/harvest_ready` | `strawberry_msgs/msg/HarvestReady` | `fleet_manager.py` → `ros_main_node.py` | `valid_for_sec` 이내만 유효 |
| 대상 없음→2 | `/nav/resume_patrol` | `std_srvs/srv/Trigger` | `ros_main_node.py` → `nav2_patrol_node.py` | ⚠ 합의 필요 (신규 제안) |

### 3.1 경계별 설명

- **5→6 `/robot/world_pose`**: 태원 `nav2_patrol_node.py`가 정지 완료(`|v| < 0.005 m/s`) 후 AMR `base_link`의 map 기준 자세를 1회 발행한다. Transient Local이므로 늦게 구독한 노드도 마지막 값을 받는다. 수신 측은 두 곳이다.
  - `ros_main_node.py`(문혁): 아래 세 조건을 **모두** 만족할 때만 "정지 완료"로 보고 `GetGraspPoint`를 요청한다. (1) `header.stamp`가 이미 처리한 마지막 stamp보다 새롭다. (2) 수신 시각 기준 stamp 경과가 2 s 이내다 (제안값). (3) 요청 직전 `/odom`의 `|v| < 0.005 m/s`다. Transient Local 때문에 노드를 재시작하면 직전 정지 위치의 값을 다시 받는데, 이 조건으로 그런 값을 거른다. 처리한 stamp는 재시작 후에도 남도록 로컬 outbox에 기록한다.
  - 호태식 `perception/world_reference.py`: `T_world_base = T_map_amr · T_amr_m0609`를 계산해 DB 기록용으로만 쓴다. 피킹 좌표 계산에는 쓰지 않는다.
- **6/7→8 `/vision/get_grasp_point`** (D13): `scan_trigger=true` 요청이 호태식 파이프라인(촬영 → 탐지 → 파지점 깊이 → 3D → 베이스 변환)을 시작한다. 응답은 `m0609_base` 기준 파지점 `PointStamped` 목록(x, y, z, m)이며 자세는 없다. confidence 내림차순(⚠ 합의 필요). 3 s 안에 끝나지 않으면 `success=false`, `message="CAPTURE_FAILED"`.
  - 응답 규칙: 대상이 1개 이상이면 `success=true`, `message="OK"`. CP3는 통과했지만 모든 딸기가 `SKIPPED`인 경우를 포함해 대상이 0개면 `success=false`, `message="NO_TARGET"`이고 배열은 비운다.
  - `ros_main_node.py`의 처리: `OK`면 8단계로 간다. `NO_TARGET`이면 `/nav/resume_patrol`을 호출한다. `CAPTURE_FAILED`이면 1회 더 요청하고 (제안값), 다시 실패하면 `ErrorLog`(`CAPTURE_FAILED`, WARN)를 남긴 뒤 `/nav/resume_patrol`을 호출한다. 서비스가 응답하지 않으면(5 s, 제안값) `CAPTURE_FAILED`와 같이 처리한다.
- **접근 방향 재시도 (문혁 내부, D6·D13)**: 파지점에는 자세가 없으므로 `tf_route_node.py`가 파지점으로부터 접근 자세를 만든다. `PlanApproach`가 IK_FAIL / JOINT_LIMIT / COLLISION_FAIL / WORKSPACE로 실패하면 `ros_main_node.py`가 같은 파지점에 `attempt`를 1 올려 다시 요청하고, `tf_route_node.py`는 기본 접근 방향을 수직축 기준 ±10°, ±20° 돌린 후보를 쓴다 (제안값). `FRAME_INVALID`이면 재시도하지 않는다. 3회 소진 시 `ROUTE_FAIL`로 건너뛴다. 옛 `/perception/recompute_approach`는 폐지.
- **10→11 `/harvest/cut_done`**: `HarvestStem` 성공 후 `ros_main_node.py`가 파지 상태(`/dsr01/io/get_tool_digital_input`)와 TCP(`/dsr01/system/get_current_pose`, `robot_control_adapter.py`의 변환 함수로 mm·ZYZ → m·quaternion `PoseStamped`)를 확인해 발행한다. `cut_confirmed && gripper_holding`일 때만 민관 적재가 시작된다. 실패·취소 시 발행하지 않는다.
- **12→다음 딸기 `/farm/harvest_ready`**: 민관 `fleet_manager.py`가 다음 수확을 받을 로봇이 준비되면 발행한다. `ros_main_node.py`는 응답 목록에 남은 딸기가 있으면 8단계로, 없으면 `/nav/resume_patrol`을 호출한다. 절단 실행 명령이 아니며, 시작 직전에 상태·실행권을 다시 확인한다.
- **대상 없음→2 `/nav/resume_patrol`**: 원문 어디에도 없던 인터페이스다. 정지 위치의 딸기를 모두 처리했거나(`SKIPPED` 포함) `GetGraspPoint`가 `NO_TARGET`이면 호출한다. 호출 전 팔이 Home/Scan Pose로 돌아와 있어야 한다.
- **오케스트레이터**: 6~12단계는 문혁 `ros_main_node.py`가 이어 준다. 순서는 `world_pose` 수신 → `GetGraspPoint` → `PlanApproach` → `HarvestStem` → `CutDone` → `HarvestReady` 수신 → 다음 딸기 또는 주행 재개.

```mermaid
sequenceDiagram
  participant NAV as 태원 nav2_patrol_node
  participant MAIN as 문혁 ros_main_node
  participant PER as 호태식 perception
  participant ROUTE as 문혁 tf_route_node / motion
  participant LOAD as 민관 fleet_manager / place_controller
  participant DB as MongoDB (db_node)
  NAV->>MAIN: /robot/world_pose (map)
  NAV->>PER: /robot/world_pose (map)
  PER-->>DB: T_world_base 기록
  MAIN->>PER: /vision/get_grasp_point (scan_trigger)
  PER-->>DB: capture, detection, strawberry
  PER->>MAIN: grasp_points (m0609_base, x·y·z), berry_ids
  alt 대상 없음
    MAIN->>NAV: /nav/resume_patrol
  else 딸기마다
    MAIN->>ROUTE: /tf_route/plan_approach (grasp_point, attempt=1)
    opt 경로 실패 (최대 3회)
      MAIN->>ROUTE: /tf_route/plan_approach (attempt+1, 접근 방향 회전 후보)
    end
    MAIN->>ROUTE: /motion/harvest_stem
    ROUTE->>MAIN: Result (success = 절단)
    MAIN->>LOAD: /harvest/cut_done
    LOAD-->>DB: PlaceResult, CrateStatus
    LOAD->>MAIN: /farm/harvest_ready
  end
```

---

## 4. 단계별 상세

### 4.1 1~5단계 — 시뮬레이션 시작 ~ 매니퓰레이터 정지 (태원)

원문: `start_flowchart_taewon.md`. 노드 구조는 노션 4단계 표준 템플릿(`1. Inbound → 2. Validation → 3. 가공·제어 + 예외 정지/취소 → 4. Outbound`)을 따른다.

**설계 방침 (원문)**
1. **통로 주행 및 구역 진입 (2~3단계):** 편도 1열씩 순회(한쪽 훑기 → 통로 밖 베드 끝 회차 후 재진입 → 반대편 훑기)로 항상 로봇 기준 `left` 베드만 작업한다. `config/zones.yaml`의 `robot_bounds`에 대해 2D AABB 지오펜싱 + 히스테리시스 마진 + FSM(`PENDING → ACTIVE → DONE`)으로 진입을 판정한다.
2. **이동 중 탐지 (4단계):** 수확 구역 진입 시 저속(`0.2~0.3 m/s`)으로 감속한 뒤 상시 추론한다. M0609 실효 작업 범위(4대 기준: 충돌 방지·수확 가능·기체 안정성 ~80%·적재 가능 `loading_clearance`) 필터링, K-of-N 연속 프레임 검증(5프레임 중 3회+, `confidence >= 0.75`), 완숙 판별(미완숙이면 지나감). 이 탐지는 **원거리 존재 판별 전용 모델**이며 7단계 상세 탐지와 별개다(D4).
3. **최적 작업 위치 (5단계):** 2D BBox X축 중심 정렬 + Depth 기반 M0609 실효 작업 반경(`[r_min, r_safe_max]`) 및 적재 여유(`loading_clearance`) 검증 후 `CancelGoal`로 정지한다.
4. **6단계 인계:** `/robot/world_pose` (`geometry_msgs/msg/PoseStamped`, Reliable + Transient Local) 단일 채널(3장).

```mermaid
flowchart TD
  subgraph TG1["1. 데이터 수신 및 요청 - Inbound (1~2단계)"]
    TSTART(["시작: 시뮬레이션 및 통로 주행"]) --> T1["1. 시뮬레이션 시작<br/>파일: sim_launch.py<br/>통신: Isaac Sim API / Topic Pub (/sim/ready)<br/>형식: .usd, .yaml, std_msgs/Bool"]
    T1 --> T2IN["2. 주행 목표 및 센서/위치 데이터 수신<br/>파일: nav2_patrol_node.py<br/>통신: Action Client / Topic (Sub)<br/>채널: /navigate_through_poses, /odom, /scan, /tf<br/>형식: NavigateThroughPoses (.action), Odometry (.msg)"]
  end

  subgraph TG2["2. 상태 검증 및 통신 예외 - Validation"]
    T2IN --> TV1{"경로 좌표(map frame) 및<br/>Nav2 서버·TF/센서(QoS, 200ms) 정상?"}
    TV1 -- "실패 (Invalid / Timeout)" --> TEVAL["[예외 302] ERR_TF_OR_SENSOR_TIMEOUT<br/>파일: nav_exception_handler.py<br/>통신: Action Abort / Topic (Pub: /cmd_vel 0)<br/>형식: geometry_msgs/Twist (.msg)"]
    TEVAL --> TENDERR(["안전 정지 및 DB 오류 기록"])
  end

  subgraph TG3["3. 데이터 가공 및 제어 연산 (2~5단계)"]
    TV1 -- "성공 (Valid)" --> T2NAV["2. Nav2 전역·지역 경로 계획 및 주행 제어 (NAV_MOVING)<br/>파일: nav2_bt_navigator / controller_server<br/>알고리즘: Smac/NavFn(전역) · DWB/MPPI(지역) · Costmap<br/>형식: nav_msgs/Path (.msg), Twist (.msg)"]
    T2NAV --> TCZONE{"3. 수확 공간(Zone) 진입?<br/>(zone_camera_bridge.py)"}
    TCZONE -- "미진입" --> TCROW{"통로 끝 Waypoint<br/>도달? (SUCCEEDED)"}
    TCROW -- "아니오" --> T2NAV
    TCROW -- "예" --> TOUTROW["NAV_ROW_COMPLETED<br/>다음 열 전환 또는 IDLE 복귀"]

    TCZONE -- "진입" --> T3CAM["3. 감속(0.2~0.3 m/s) · M0609 Scan Pose 전환 · RGB-D 갱신<br/>파일: zone_camera_bridge.py, zones.yaml<br/>통신: Service (/dsr01/motion/move_joint) ⚠ 실행권 합의 + Topic (/camera/color/image_raw, /zone/active)<br/>형식: sensor_msgs/Image, PointCloud2"]
    T3CAM --> TCCAM{"RGB-D 프레임 수신 정상?<br/>(타임아웃 <= 200ms)"}
    TCCAM -- "드롭 / 타임아웃" --> TECAM["[예외 E3] 프레임 드롭 로그 기록<br/>및 스트림 재요청"]
    TECAM --> T3CAM

    TCCAM -- "정상" --> T4DET["4. 1차 객체 탐지 (원거리 모델) - 완숙 & 실효범위 필터<br/>파일: strawberry_detector_node.py, robot_workspace.yaml<br/>알고리즘: YOLO + K-of-N(5중 3회, >=0.75) + 4대기준 Workspace<br/>통신: Topic (Pub: /vision/strawberry_detected)"]
    T4DET --> TCDET{"M0609 실효범위 내<br/>완숙 딸기 확정?"}
    TCDET -- "미감지 / 범위외 / 미완숙(x)" --> T2NAV

    TCDET -- "완숙 딸기 확정" --> T5STOP["5. 최적 작업 위치 정지 (NAV_STOPPED_BY_TARGET)<br/>파일: base_stop_align_node.py / nav2_patrol_node.py<br/>알고리즘: BBox X중심 + Depth M0609 작업반경 검증 -> CancelGoal<br/>통신: Action Cancel / Topic (Pub: /cmd_vel 0)"]
    T5STOP --> TCBLK{"장애물 막힘 또는<br/>정지 오차 초과?"}
    TCBLK -- "경로 차단 / 복구 실패" --> TEBLK["[예외 301] ERR_NAV_BLOCKED<br/>파일: nav_exception_handler.py<br/>통신: Action Cancel / Topic (Pub: /cmd_vel 0)"]
    TEBLK --> TENDERR
    TCBLK -- "정지 오차 초과(슬립)" --> TESLIP["[예외 E5] 미세 전/후진 보정(최대 2회)<br/>실패 시 해당 딸기 스킵 후 주행 재개"]
    TESLIP --> T2NAV
  end

  subgraph TG4["4. 피드백 및 결과 송신 - Outbound (6단계 인계)"]
    TCBLK -- "정지 완료 (|v| < 0.005 m/s)" --> T5OUT["정지 상태 및 월드 좌표 송신<br/>파일: nav2_patrol_node.py<br/>통신: Topic (Pub: /robot/world_pose, Reliable + Transient Local)<br/>형식: geometry_msgs/PoseStamped (frame_id: map)<br/>구독: ros_main_node.py, perception/world_reference.py"]
    T5OUT --> TENDOK(["5단계 종료 -> 6단계 (4.2, 4.3)"])
    TRESUME["주행 재개 요청 수신 ⚠<br/>Service 서버: /nav/resume_patrol (std_srvs/Trigger)<br/>호출: ros_main_node.py"] --> T2NAV
  end

  classDef input fill:#D3F9D8,stroke:#2F9E44,stroke-width:2px,color:#123D1E;
  classDef output fill:#E5DBFF,stroke:#7048E8,stroke-width:2px,color:#2B1A66;
  classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
  classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
  classDef exception fill:#FFD8A8,stroke:#E8590C,stroke-width:2px,color:#5C2400;
  class TSTART,T2IN,TRESUME input;
  class T5OUT,TOUTROW,TENDOK output;
  class T1,T2NAV,T3CAM,T4DET,T5STOP process;
  class TV1,TCZONE,TCROW,TCCAM,TCDET,TCBLK decision;
  class TEVAL,TECAM,TEBLK,TESLIP,TENDERR exception;
```

#### 1단계: 시뮬레이션 시작

| 항목 | 내용 |
| :--- | :--- |
| **단계 설명** | Isaac Sim 로봇 친화적 온실 환경 로드, **고정 위치 스폰 + M0609 홈 포즈 고정(`/dsr01/motion/move_joint` 등)**, ROS 2 브리지 기동 및 **1~2초 센서/Costmap 안정화 대기** *(S.R 피드백 반영: 온도 센서 등 재배 관련 요소 제외)* |
| **파일 이름** | `launch/sim_launch.py`, `worlds/strawberry_greenhouse.usd`, `config/sim_params.yaml` |
| **데이터 형식** | `.usd` (3D 씬/에셋), `.yaml` (파라미터·토픽 매핑), `std_msgs/Bool` (초기화 완료 신호) |
| **알고리즘** | USD Stage 비동기 로드 → Physics Stepper 동기화 → `doosan-robot2` 홈 포즈 정렬 → ROS 2 OmniGraph Bridge 활성화 및 노드 헬스체크 |
| **통신 방법** | Isaac Sim Python API / ROS 2 Topic Pub-Sub (`/sim/ready`) / Service (`/dsr01/motion/move_joint`, `/dsr01/system/get_robot_state`) |
| **로봇 인터페이스 양식** | `/clock` (`rosgraph_msgs/Clock`), `/tf`, `/tf_static` (`tf2_msgs/TFMessage`), `/joint_states` (`sensor_msgs/JointState`), `/sim/ready` (`std_msgs/Bool`) |
| **평가 지표** | 시뮬레이션 초기화 소요 시간(sec), 필수 노드 기동 성공률(%), Real-Time Factor (RTF ≥ 0.8 목표) |
| **DB 컬렉션** | `sim_sessions` (`session_id`, `world_file`, `start_time`, `init_duration_ms`, `status`, `error_code`) |
| **예외 포함** | `E1`: USD 로드 실패, Physics 초기화 타임아웃(>30s), 필수 ROS 2 노드 미응답 시 재시도(최대 3회) 후 오류 로그 저장 및 안전 중단 |

#### 2단계: 매니퓰레이터 길을 따라 이동

| 항목 | 내용 |
| :--- | :--- |
| **단계 설명** | 모바일 매니퓰레이터(`Nova Carter` 베이스 + `Doosan M0609` 암)가 **입구 정렬점(`WP0`)에서 정렬 후 한쪽 열 훑기 → 통로 밖 회차(베드 끝 돌아 재진입) → 반대편 훑기** 순서로 자율주행 *(앞·뒤 적재 로봇 `MiR` 각 1대씩 편대 추종 — 4.4의 A=FRONT, B=REAR; LiDAR 장애물 오인 방지 간격 유지)*. 정지 후에는 `/nav/resume_patrol` ⚠ 요청으로 주행을 재개한다. |
| **파일 이름** | `src/strawberry_nav/nav2_patrol_node.py`, `src/strawberry_nav/nav_exception_handler.py`, `config/nav_waypoints.yaml` |
| **데이터 형식** | `nav2_msgs/action/NavigateThroughPoses` (`.action`), `nav_msgs/Odometry`, `geometry_msgs/Twist`, `tf2_msgs/TFMessage`, `sensor_msgs/LaserScan` (또는 `PointCloud2`) |
| **알고리즘** | Nav2 기반 **Smac/NavFn(전역 경로 계획) · DWB/MPPI(지역 제어) · Costmap(동적 장애물 회피)** |
| **통신 방법** | ROS 2 Action (`/navigate_through_poses`, `CancelGoal` 포함) + ROS 2 Topic Pub-Sub (`/cmd_vel`, `/odom`, `/tf`, `/scan`) + Service 서버 `/nav/resume_patrol` ⚠ |
| **로봇 인터페이스 양식** | Action: `/navigate_through_poses` (`nav2_msgs/action/NavigateThroughPoses`)<br>입력 Topic: `/odom` (`Odometry`), `/tf`, `/tf_static` (`TFMessage`), `/scan` 또는 `/front_3d_lidar/scan` (`LaserScan`) / `/front_3d_lidar/lidar_points` (`PointCloud2`) *(bringup 확인 후 `sim_params.yaml` 매핑)*<br>출력 Topic: `/cmd_vel` (`geometry_msgs/msg/Twist`) |
| **평가 지표** | 경로 추종 오차(CTE: Cross-Track Error, cm), 주행 속도 안정성(m/s), 충돌 횟수(0회 목표) |
| **DB 컬렉션** | `nav_logs` (`session_id`, `timestamp`, `robot_x`, `robot_y`, `yaw`, `linear_vel`, `cte_m`, `nav_state_code`) |
| **예외 포함** | `ERR_TF_OR_SENSOR_TIMEOUT (302)`: `/tf` 변환 불가 또는 `/odom`·`/scan` **200ms 이상 미수신** 시 주행 차단(`Abort`) 및 감속 정지<br>`ERR_NAV_BLOCKED (301)`: Costmap 경로 차단 및 Nav2 Recovery 실패(`ABORTED`) 시 `/cmd_vel` 0 고정 및 관리자 알람 |

#### 3단계: 수확 공간 진입 시 카메라 이미지 갱신

| 항목 | 내용 |
| :--- | :--- |
| **단계 설명** | `zones.yaml`(`dict`, M0609 실효 작업 폭 기준 분할)의 `robot_bounds`에 로봇이 진입하면 주행 속도를 저속(`0.2~0.3 m/s`)으로 감속하고, **M0609를 `Home Pose → Scan Pose`(관측 자세)로 전환**한 뒤 RGB-D 카메라 영상을 비전 노드로 갱신·송신 *(구역 이탈 시 `Home Pose` 복귀)*. Scan Pose는 1개이며 7단계 상세 탐지도 이 자세에서 한다(D2). |
| **파일 이름** | `src/strawberry_vision/zone_camera_bridge.py`, `config/zones.yaml` (`dict` 구조: `robot_bounds`, `route_order`, `status`) |
| **데이터 형식** | `sensor_msgs/Image` (RGB: `rgb8`, Depth: `32FC1`), `sensor_msgs/CameraInfo`, `sensor_msgs/PointCloud2`, `std_msgs/Bool` (`/zone/active`) |
| **알고리즘** | **2D AABB 지오펜싱**(`TF2: map → base_link` + `robot_bounds`) + **히스테리시스 마진(`0.05~0.10m`)** + **FSM(`PENDING → ACTIVE → DONE`)** → 진입 시 저속 전환 + **`Scan Pose` 관절 이동** 후 RGB-D 송신 |
| **통신 방법** | ROS 2 Topic Pub-Sub (Best-Effort QoS, `/camera/color/image_raw`, `/camera/depth/image_raw`, `/zone/active`) + Service (`/dsr01/motion/move_joint`) |
| **로봇 인터페이스 양식** | 입력: `/odom` (`Odometry`), `/tf`, `/tf_static` (`TFMessage`)<br>출력: `/camera/color/image_raw` (또는 구성별 `/.../image_raw`), `/camera/depth/image_raw` (`sensor_msgs/Image`), `/zone/active` (`std_msgs/Bool`) *(실제 토픽명은 `ros2 topic list -t`로 확인 후 매핑)* |
| **깊이 토픽 (D3)** | 4단계(태원)는 `/camera/depth/image_raw` **32FC1, m**. 7단계(호태식)는 `/camera/aligned_depth_to_color/image_raw` **16UC1, mm** (컬러 기준 정렬). 같은 손목 카메라의 두 출력이다. |
| **평가 지표** | 프레임 수신률(FPS ≥ 15), 영상 전송 지연시간(Latency < 100ms), Zone 진입/이탈 판정 정확도(%) |
| **DB 컬렉션** | `zone_events` (`session_id`, `zone_id`, `enter_time`, `exit_time`, `frame_count`, `dropped_frames`) |
| **예외 포함** | `E3`: Zone 진입 후 카메라 프레임 타임아웃(>200ms) 또는 RGB-Depth 타임스탬프 불일치 시 프레임 드롭 카운트 기록 및 스트림 재요청 |
| **⚠ 합의 필요** | Scan Pose 이동이 `/dsr01/motion/move_joint`를 직접 호출한다. 4.4의 "명령원 단일화"(`robot_control_adapter.py` 단일 암 실행권)를 거칠지 정해야 한다. |

#### ★ 4단계: 1차 객체 탐지 (딸기 유무 및 완숙 확인, 원거리 모델)

| 항목 | 내용 |
| :--- | :--- |
| **단계 설명** | 저속 주행(`0.2~0.3 m/s`) 중 비전 AI 모델이 영상 프레임 내에서 수확 대상(**완숙 딸기**)을 탐지하고, **Doosan M0609 구동 범위(Workspace: `r_min~r_max`, `z_min~z_max`) 내부 객체만** 유효 대상으로 확정 *(건너편 베드 오탐 차단, 미완숙 시 지나감)*. 존재 판별만 하며 파지점 좌표는 7단계(호태식), 줄기 정렬·절단 확인은 8·10단계(문혁)가 담당한다(D13). |
| **파일 이름** | `src/strawberry_vision/strawberry_detector_node.py`, `models/strawberry_yolo.pt` (또는 `.onnx`), `config/robot_workspace.yaml` |
| **데이터 형식** | 입력: `sensor_msgs/Image`, `sensor_msgs/PointCloud2` / 출력: `std_msgs/Bool` (`/vision/strawberry_detected`) 및 `vision_msgs/Detection2DArray` (`detected`, `ripeness`, `confidence`, `bbox`) |
| **알고리즘** | 경량 객체 탐지(YOLOv8n/s 또는 RT-DETR) + **완숙 여부 분류** + **M0609 구동 범위(Workspace) 필터링** + **K-of-N 연속 프레임 검증(5프레임 중 3회+, `confidence >= 0.75`)** |
| **모델 (D4)** | 원거리 존재 판별 전용. 7단계 상세 탐지 모델(YOLO + Faster R-CNN)과 다른 모델이며 학습·배포도 따로 관리한다(4.5). |
| **통신 방법** | ROS 2 Topic Pub-Sub (`/vision/strawberry_detected`, `/vision/strawberry_1st_det`) |
| **로봇 인터페이스 양식** | 입력: `/camera/color/image_raw`, `/camera/depth/image_raw`<br>출력: `/vision/strawberry_detected` (`std_msgs/Bool`: `True` 시 2단계 Nav2 Goal Cancel 트리거), `/vision/strawberry_1st_det` (`Detection2DArray`) |
| **평가 지표** | Precision, Recall, mAP@0.5, 완숙 분류 정확도(%), 추론 속도(Inference Time < 50ms/frame), 구동 범위 외 오탐 차단율(%) |
| **DB 컬렉션** | `detection_events` (`session_id`, `zone_id`, `timestamp`, `detected`, `is_ripe`, `in_robot_workspace`, `confidence`, `bbox_xywh`, `k_of_n_passed`, `inference_ms`) |
| **예외 포함** | `E4`: 딸기 미감지, M0609 구동 범위 외부 객체, K-of-N 미달, 또는 **미완숙(`is_ripe == False`)**일 경우 정지 트리거를 발행하지 않고 저속 주행 유지(지나감) |

#### 5단계: 매니퓰레이터 정지 및 월드 좌표 인계

| 항목 | 내용 |
| :--- | :--- |
| **단계 설명** | 완숙 딸기가 확정 감지되면 `/vision/strawberry_detected == True`를 통해 Nav2 `CancelGoal`을 실행하고, **2D BBox 중심 정렬 + Depth 기반 M0609 실효 작업 반경(`[r_min, r_safe_max]` — 충돌·수확·안정성 ~80%·앞/뒤 적재 로봇 상자 도달 여유 `loading_clearance`) 검증**으로 정밀 정지 후 6단계에 월드 좌표 전달 |
| **파일 이름** | `src/strawberry_nav/base_stop_align_node.py`, `src/strawberry_nav/nav2_patrol_node.py`, `config/robot_workspace.yaml` |
| **데이터 형식** | 입력: `std_msgs/Bool`, `vision_msgs/Detection2DArray`, `sensor_msgs/Image`(Depth), `nav_msgs/Odometry`<br>출력: `geometry_msgs/Twist`, `geometry_msgs/PoseStamped` (`/robot/world_pose`, `frame_id: "map"`) |
| **알고리즘** | 1) `/vision/strawberry_detected == True` 수신 시 Nav2 `CancelGoal` + BBox 중심 X축 편차 및 4대 기준 실효 작업 반경(`[r_min, r_safe_max]` + `loading_clearance`) 검증<br>2) 감속 정지 후 안정화 확인(`|v| < 0.005 m/s`)<br>3) `/robot/world_pose` (`Transient Local`) 발행으로 6단계 인계 |
| **통신 방법** | ROS 2 Topic Pub-Sub (`/cmd_vel`, `/robot/world_pose` — `Reliable + Transient Local`) |
| **로봇 인터페이스 양식** | Topic 출력: `/cmd_vel` (`Twist`: `0.0`), `/robot/world_pose` (`geometry_msgs/msg/PoseStamped`, `frame_id: "map"`) |
| **구독자 (3장)** | `ros_main_node.py`(문혁, 오케스트레이터), `perception/world_reference.py`(호태식, 기록용) — 둘 다 Reliable + Transient Local |
| **평가 지표** | 정지 위치 정밀도(Position Error ≤ ±20mm), 정지 소요 시간(sec), M0609 작업 반경(Reachability) 만족률(%) |
| **DB 컬렉션** | `stop_pose_logs` (`session_id`, `zone_id`, `timestamp`, `stop_x`, `stop_y`, `stop_yaw`, `target_depth_m`, `stop_error_mm`, `is_reachable`, `status`) |
| **예외 포함** | `E5`: 제동 슬립으로 작업 반경 이탈 시 미세 전/후진 보정(최대 2회, 실패 시 스킵 후 주행 재개) |

#### 4.1.1 액션 상태 및 에러 코드 (`매니퓰레이터(nova)` 기준)

| 상태 / 에러 코드 | 발생 조건 | 후속 동작 |
| :--- | :--- | :--- |
| `NAV_MOVING` | `NavigateThroughPoses` 수락 후 통로 주행 중 | 카메라 활성화(3단계) 및 1차 딸기 탐지(4단계) 병렬 가동 |
| `NAV_STOPPED_BY_TARGET` | `/vision/strawberry_detected == True` 수신 | Nav2 Goal Cancel + `/cmd_vel` 0 발행 후 5·6단계(정지 및 `/robot/world_pose` 송신)로 전이 |
| `NAV_ROW_COMPLETED` | 통로 끝 최종 Waypoint 도달(`SUCCEEDED`) | 다음 고설 베드 열(Row)로 전환하거나 대기 상태(`IDLE`) 복귀 |
| `ERR_NAV_BLOCKED (301)` | Costmap 경로 차단 및 Nav2 Recovery 실패(`ABORTED`) | 주행 중단, `/cmd_vel` 0 고정 및 관리자 알람 발행 |
| `ERR_TF_OR_SENSOR_TIMEOUT (302)` | `/tf` 변환 불가 또는 `/odom`·`/scan` 200ms 이상 미수신 | 주행 시작 차단(`Abort`) 또는 즉시 감속 정지 |

#### 4.1.2 설계 근거 (원문 5장)

- **이동 중 객체 탐지 (4단계):** 기존 12단계 흐름(3단계 Zone 진입 시 영상 갱신 → 4단계 탐지 → 5단계 정지)과 맞물린다. 매 구역마다 먼저 정지해 스캔하면 가감속이 반복되어 수확 사이클이 길어진다. 주행 중 단일 프레임만 쓰면 모션 블러나 잎 가림으로 잘못 정지할 수 있어, 저속 상태에서 5프레임 중 3회 이상(`confidence >= 0.75`) 검증한다. 노션 분배 메모(`완숙이 x 지나가`)에 따라 미완숙 객체는 정지 트리거를 내지 않는다.
- **최적의 작업 위치 (5단계):** M0609 최대 반경에 딱 맞춰 정지하면 베드와 충돌하거나(충돌 방지), 팔이 끝까지 뻗어 기체 밸런스가 흔들리고(기체 안정성), 적재 로봇·상자 진입 여유가 없어 11~12단계 적재가 막힐 수 있다(적재 가능). 그래서 최대 반경의 ~80% 이내 유효 범위(`[r_min, r_safe_max]`)와 적재 로봇 접근 여유(`loading_clearance`)를 모두 만족할 때만 정지한다. 3단계에서 이미 RGB-D를 송신하므로 Depth 기반 거리 검증만으로 빠르게 구현할 수 있다.
- **6단계 인계 (`/robot/world_pose` Topic 단일):** 노션 `매니퓰레이터(nova)` 인터페이스 표의 공식 채널(`geometry_msgs/msg/PoseStamped`, `frame_id: "map"`)을 그대로 쓴다. 구독 노드가 늦게 떠도 정지 직후 좌표를 놓치지 않도록 `Reliable + Transient Local` QoS를 적용하며, 구독자 쪽도 같은 QoS를 쓴다.
- **구역 진입 판정 (3단계):** 2D AABB(`robot_bounds` 사각형 안에 로봇 `(x, y)`가 있는지), 히스테리시스 마진(`0.05~0.10m`, 경계에서 판정이 깜빡이지 않도록), FSM(`PENDING → ACTIVE → DONE`, 지나간 구역 재실행 방지).

### 4.2 6~7단계 — 월드 좌표 수신·기록, 상세 탐지 (호태식)

원문: `perception_part_spec_hoteasik.md`. D1·D2·D5·D6·**D13** 결정을 적용했다(변경 목록은 10장). D13에 따라 출력은 **파지점 x, y, z** 하나이며, 줄기 절단점 검출과 절단 자세 생성은 하지 않는다.

#### 4.2.1 담당 범위

| 구분 | 내용 |
|---|---|
| **포함** | 월드 좌표 수신과 `T_world_base` 기록(6단계), `GetGraspPoint` 서버, RGB-D와 촬영 자세 동기 획득(H3), 촬영 시점 카메라 pose 계산(H4), 상세 딸기 탐지(H11~H14), 파지점 픽셀 선택과 깊이 검증(H21~H22), 3D 좌표 계산과 베이스 변환(H23~H26), 응답 생성(H28), 월드 좌표 기록(H29), 탐지·좌표 DB 저장(H30) |
| **제외 (다른 파트)** | 주행·정지와 Scan Pose 이동(태원), Hand-eye 계산(공통), **파지점 → 접근 자세(quaternion) 생성과 접근 방향 재시도(문혁 `tf_route_node.py`, D13)**, **줄기 정렬·절단 확인(문혁 `stem_tracker.py`, D7)**, 경로 생성·IK·충돌 검사와 로봇 명령(문혁), 모델 학습(공통) |
| **출력의 의미** | `m0609_base` 기준 **파지점** `geometry_msgs/PointStamped` (x, y, z, m). 파지점 = 딸기 열매 중심 (⚠ 문혁 합의: 열매 중심 / 표면점). 자세·mm 변환은 하지 않는다(문혁 `tf_route_node.py`, `robot_control_adapter.py`). |

#### 4.2.2 경계 인터페이스

카메라는 시뮬레이션 씬 `isaacpjt/M0609/scenes/pick_place_cube_ros.usd`의 손목 D455 컬러 카메라(`/World/m0609_rg2_d455/angle_bracket/realsence_d455/RSD455/Camera_OmniVision_OV9782_Color`)다. 씬의 `camera_graph`가 아래 토픽을 발행한다.

| 항목 | 값 (씬에서 확인) |
|---|---|
| 해상도 | 640 × 640 (모델 입력과 같아 letterbox 불필요) |
| 화각 | focal 1.93 mm, 가로 aperture 3.896 mm → 약 90°, fx ≈ fy ≈ 317 px (추정, `/camera_info`로 확인) |
| frame_id | `sim_camera` (⚠ 광학 프레임 축 규칙 z-전방 여부 확인, URDF의 `camera_color_optical_frame`과 연결 필요) |
| 깊이 | 컬러 카메라와 같은 render product → 이미 정렬됨, 32FC1 m |
| 미비 | 씬 그래프에 TF·`joint_states` 발행 노드가 없음 → H4용 `ROS2PublishTransformTree` / `ROS2PublishJointState` 추가 또는 두산 드라이버 사용 ⚠ |

받는 것

| 데이터 | 보내는 파트 | 인터페이스 | 형식 | 비고 |
|---|---|---|---|---|
| 정지 위치 (월드 좌표) | 태원 | Topic `/robot/world_pose` | `geometry_msgs/msg/PoseStamped` (map, AMR `base_link`) | Reliable + Transient Local. 기록용 |
| 상세 탐지 요청 | 문혁 `ros_main_node.py` | Service `/vision/get_grasp_point` (서버) | `strawberry_msgs/srv/GetGraspPoint` | `scan_trigger=true`가 촬영 시작 |
| 컬러 영상 | Isaac Sim `camera_graph` | Topic `/rgb` | `sensor_msgs/Image` rgb8, 640×640 | 실기 D455는 `/camera/color/image_raw` |
| 깊이 | Isaac Sim `camera_graph` | Topic `/depth` | `sensor_msgs/Image` 32FC1 (m) | 컬러와 정렬됨. 실기는 `/camera/aligned_depth_to_color/image_raw` 16UC1 mm |
| 카메라 내부 파라미터 | Isaac Sim `camera_graph` | Topic `/camera_info` | `sensor_msgs/CameraInfo` | 실기는 `/camera/color/camera_info` |
| 관절 상태 | 로봇 드라이버 | Topic `/dsr01/joint_states`, `/tf` | `sensor_msgs/JointState`, TF | 촬영 시점 FK. 시뮬레이션 씬에는 아직 없음 ⚠ |
| Hand-eye | 캘리브레이션 (4.5) | `/tf_static` (`m0609_tcp` → `camera_color_optical_frame`) | TF | CP1 통과본만 사용. 시뮬레이션은 USD 장착 변환값을 그대로 써도 됨 |
| AMR–팔 장착 변환 | URDF | `/tf_static` (`base_link` → `m0609_base`) | TF `T_amr_m0609` | ⚠ 값 확정 필요 |
| 구역 정의 | 태원 | 파일 `config/zones.yaml` | `robot_bounds` | `zone_id` 조회용 |
| 배포 모델 | 학습 (4.5) | MongoDB `model_registry` + GridFS | ONNX | 상세 탐지 모델(`DETAIL`) |

토픽 이름은 노드 파라미터로 받아 시뮬레이션·실기를 launch에서 바꾼다.

보내는 것

| 데이터 | 받는 파트 | 인터페이스 | 형식 | 비고 |
|---|---|---|---|---|
| **파지점 목록** | 문혁 | `GetGraspPoint` 응답 | `grasp_points` (`PointStamped`, `m0609_base`, m), `berry_ids`, `ripeness_scores`, `confidences`, `sigma_mm` | confidence 내림차순 ⚠ |
| 진단 상태 | 전체 | Topic `/perception/status` | `diagnostic_msgs/DiagnosticArray` | 모델 강등, 동기 실패 등 |
| 탐지·좌표 기록 | DB | MongoDB 드라이버 | 도큐먼트 + GridFS | 4.2.5 |

#### 4.2.3 처리 흐름도

점선 테두리 노드는 다른 파트이며 경계만 보여 준다. 옛 H15~H17(줄기)·H27(자세 생성)·재계산 서버는 D13으로 삭제했다. H17은 "대상 보류" 노드로 남는다.

```mermaid
flowchart TD
  subgraph HEXT_IN["다른 파트 → 호태식"]
    HX1["[태원] /robot/world_pose<br/>map, AMR base_link"]
    HX0["[문혁] /vision/get_grasp_point<br/>scan_trigger=true"]
    HX2["[Isaac Sim camera_graph] /rgb · /depth · /camera_info<br/>640×640, frame sim_camera"]
    HX3["[로봇 드라이버] /dsr01/joint_states, /tf<br/>⚠ 시뮬레이션 씬에 발행 노드 추가 필요"]
    HX4["[캘리브레이션] /tf_static m0609_tcp → camera<br/>CP1 통과본 (시뮬레이션: USD 장착값)"]
    HX6["[학습] 배포 모델 (model_registry, DETAIL)"]
  end

  subgraph HS0["6단계. 월드 좌표 기록"]
    H0["월드 기준 계산 (기록용)<br/>────────────<br/>파일: perception/world_reference.py<br/>입력: /robot/world_pose, T_amr_m0609 (tf_static), zones.yaml<br/>형식: TransformStamped map → m0609_base<br/>알고리즘: T_world_base = T_map_amr · T_amr_m0609, robot_bounds로 zone_id 조회<br/>통신: Topic 구독 (Reliable + Transient Local) + tf2<br/>평가지표: 명목-실측 차이(mm, deg)<br/>DB: zone_id, T_world_base, rosbag_uri, bag_time_ns<br/>예외: world_pose 미수신 → world 칸 비우고 기록<br/>※ 파지점 계산에는 사용하지 않음"]
  end

  subgraph HS1["A. 촬영 및 카메라 pose"]
    H3["RGB-D + 촬영 자세 동기 획득<br/>────────────<br/>파일: perception/capture_synced.py<br/>입력: scan_trigger, /rgb, /depth, /camera_info, joint_states<br/>형식: Image rgb8 / 32FC1 (m), CameraInfo, JointState<br/>알고리즘: message_filters ApproximateTime (slop 20 ms), 요청 이후 프레임만, 같은 자세에서 연속 N 프레임<br/>통신: ROS 2 Topic<br/>평가지표: 동기 성공률, 시간차(ms), 유효 프레임률<br/>DB: capture_id, zone_id, image_file_id, depth_file_id (GridFS), joint_state, stamp<br/>예외: 동기 실패 또는 프레임 누락 → 재촬영"]
    H4["촬영 시점 카메라 pose (병행)<br/>────────────<br/>파일: perception/camera_pose_at_capture.py<br/>입력: q_capture, T_tcp_cam<br/>형식: TransformStamped m0609_base → camera 광학 프레임<br/>알고리즘: T_base_cam = FK(q_capture) · T_tcp_cam, tf2 결과와 /dsr01/motion/fkin 결과(robot_control_adapter.py 변환 함수로 m·quaternion) 비교<br/>통신: tf2 lookup_transform(capture stamp) + ROS 2 Service<br/>평가지표: 두 FK 결과 차이(mm)<br/>DB: capture_id, T_base_cam<br/>예외: 차이 1 mm 초과 또는 TF extrapolation → 재촬영"]
    H4D{"⭐ CP-A 카메라 pose 유효?<br/>────────────<br/>파일: perception/camera_pose_at_capture.py<br/>입력: FK 차이, TF 시간차<br/>형식: float (mm, ms)<br/>알고리즘: FK 차이 ≤ 1 mm, TF 시간차 ≤ 20 ms (제안값)<br/>통신: 내부 함수<br/>평가지표: 통과율<br/>DB: capture_id, pose_valid<br/>예외: 실패 → 재촬영"}
    H5["재촬영<br/>────────────<br/>파일: perception/recapture.py<br/>입력: 실패 코드, capture_id<br/>형식: error_code + retry_count<br/>알고리즘: 최대 3회, 실패 시 응답 message=CAPTURE_FAILED<br/>통신: /perception/status<br/>평가지표: 재촬영 성공률<br/>DB: capture_id, error_code, retry_count<br/>예외: 연속 실패 → 카메라 점검 알림"]
  end

  subgraph HS2["B. 상세 딸기 탐지"]
    H11["전처리<br/>────────────<br/>파일: perception/image_preprocess.py<br/>입력: RGB 프레임 (640×640)<br/>형식: OpenCV ndarray uint8 → model tensor<br/>알고리즘: normalize, color conversion (입력이 640×640이라 resize 없음, depth는 원본 유지)<br/>통신: 프로세스 내부<br/>평가지표: 전처리 지연(ms), 유효 프레임률<br/>DB: camera_id, resolution, encoding, preprocess_version<br/>예외: encoding 또는 해상도 불일치 → 프레임 거부"]
    H12["딸기 상세 탐지 (병행)<br/>────────────<br/>파일: perception/detect_objects.py<br/>입력: model tensor, 배포 모델 (4단계 원거리 모델과 별개, D4)<br/>형식: vision_msgs/Detection2DArray<br/>알고리즘: YOLO + Faster R-CNN 병행 → WBF 융합, 숙도 판정(클래스 + HSV 적색 비율 보조)<br/>통신: ROS 2 Topic /perception/detections<br/>평가지표: mAP@0.5:.95, precision, recall, FPS, latency, 모델 간 일치율<br/>DB: capture_id, model_versions, bbox, class, confidence, ripeness<br/>예외: 추론 실패 또는 OOM → YOLO 단독 모드로 강등 + 경고"]
    H13["후처리<br/>────────────<br/>파일: perception/postprocess.py<br/>입력: 융합 bbox, class, confidence<br/>형식: Nx7 배열 (bbox 4, class, conf, ripeness)<br/>알고리즘: confidence threshold + class-aware NMS + 크기·ROI 규칙<br/>통신: 프로세스 내부<br/>평가지표: 중복 박스율, 오탐률<br/>DB: threshold, nms_iou, kept_count, rejected_count<br/>예외: 탐지 0건 → 미탐 로그"]
    H14{"⭐ CP3 수확 대상 딸기 있음?<br/>────────────<br/>파일: perception/validate_detection.py<br/>입력: 후처리 결과<br/>형식: Detection 목록<br/>알고리즘: 익음 AND confidence ≥ 0.5 (제안값)<br/>통신: 내부 함수<br/>평가지표: 유효 판정률<br/>DB: detection_id, valid, reject_reason<br/>예외: 없음 → 응답 message=NO_TARGET"}
  end

  subgraph HS4["C. 파지점 3D 좌표 (카메라 → m0609_base)"]
    H21["파지점 픽셀·깊이 추출 (병행)<br/>────────────<br/>파일: perception/grasp_depth.py<br/>입력: /depth (32FC1, m), 딸기 bbox<br/>형식: depth ndarray + CameraInfo<br/>알고리즘: 파지점 픽셀 (u, v) = bbox 중심. 깊이 = bbox 가운데 50% 영역 유효 깊이의 median + MAD 이상치 제거 (테두리의 잎·배경 깊이 배제)<br/>통신: 프로세스 내부<br/>평가지표: 유효 깊이 비율, ROI 깊이 분산(mm)<br/>DB: grasp_uv, depth_median, valid_ratio<br/>예외: 깊이 0·NaN·inf → 대상 보류"]
    H22{"유효 깊이?<br/>────────────<br/>파일: perception/grasp_depth.py<br/>입력: valid_ratio, depth<br/>형식: float<br/>알고리즘: valid_ratio ≥ 0.5, 0.15 m ≤ depth ≤ 1.0 m (제안값)<br/>통신: 내부 함수<br/>평가지표: 통과율<br/>DB: depth_valid, reject_reason<br/>예외: 실패 → 대상 보류"}
    H17["대상 보류<br/>────────────<br/>파일: perception/recovery.py<br/>입력: berry_id, 실패 원인<br/>형식: error_code<br/>알고리즘: 관측 자세가 1개이므로(D2) 재관측 없이 SKIPPED 기록, 응답에서 제외<br/>통신: /perception/status<br/>평가지표: 보류 비율, 원인별 분포<br/>DB: berry_id, status=SKIPPED, error_code<br/>예외: 없음"]
    H23["3D 역투영 + 열매 중심 보정<br/>────────────<br/>파일: perception/project_3d.py<br/>입력: grasp uv, depth, intrinsics, bbox 폭<br/>형식: PointStamped frame_id=카메라 광학 프레임 (m)<br/>알고리즘: p_surf = d · K⁻¹ · [u, v, 1], 반지름 r = 0.5 · bbox_w · d / fx (없으면 15 mm), p_cam = p_surf + r · (p_surf / ‖p_surf‖) — 시선 방향으로 열매 중심까지 밀어 넣음 (⚠ 파지점 정의 합의)<br/>통신: 프로세스 내부<br/>평가지표: 3D 위치 오차(mm)<br/>DB: grasp_xyz_cam, radius_m<br/>예외: intrinsics 누락 → 출력 금지"]
    H24["카메라 → 베이스 변환<br/>────────────<br/>파일: perception/transform_to_base.py<br/>입력: p_cam, T_base_cam (촬영 시점)<br/>형식: PointStamped frame_id=m0609_base (m)<br/>알고리즘: p_base = T_base_cam · p_cam (world 경유 안 함)<br/>통신: 프로세스 내부<br/>평가지표: 변환 지연(ms), 기준점 검증 오차(mm)<br/>DB: grasp_xyz_base<br/>예외: T_base_cam 없음 또는 무효 → 출력 금지"]
    H25["다중 프레임 융합 (같은 Scan Pose)<br/>────────────<br/>파일: perception/multiview_fusion.py<br/>입력: 같은 딸기의 프레임별 grasp_xyz_base<br/>형식: PointStamped 목록 + berry_id<br/>알고리즘: base 좌표 거리 기반 연계 (Hungarian, gate 15 mm) → median 융합<br/>통신: 프로세스 내부<br/>평가지표: 프레임 간 σ(mm), 프레임 수<br/>DB: berry_id, n_frames, sigma_mm, fused_xyz_base<br/>예외: 유효 프레임 1개 → 신뢰도 하향 표시"]
    H26{"⭐ CP5 프레임 간 좌표 일치?<br/>────────────<br/>파일: perception/multiview_fusion.py<br/>입력: sigma_mm, n_frames, confidence<br/>형식: float, int<br/>알고리즘: σ ≤ 5 mm, 또는 단일 프레임이면서 conf ≥ 0.8 (제안값)<br/>통신: 내부 함수<br/>평가지표: 통과율<br/>DB: berry_id, fused_valid<br/>예외: 불일치 → 대상 보류"}
  end

  subgraph HS5["D. 응답 및 기록"]
    H28["⭐ CP6 GetGraspPoint 응답 생성<br/>────────────<br/>파일: perception/grasp_point_server.py<br/>입력: 융합 파지점, 신뢰도, sigma_mm, ripeness<br/>형식: strawberry_msgs/srv/GetGraspPoint Response (5장)<br/>알고리즘: 필수 필드·단위(m)·frame_id=m0609_base·배열 길이 일치 검증 후 응답, confidence 내림차순 정렬<br/>통신: ROS 2 Service /vision/get_grasp_point (서버)<br/>평가지표: 요청 → 응답 지연(ms, 목표 ≤ 1 s), 응답 성공률<br/>DB: berry_id, grasp_point, frame_id, stamp<br/>예외: 필드 누락 또는 frame_id ≠ m0609_base → 해당 항목 제외, 처리 3 s 초과 → success=false, CAPTURE_FAILED"]
    H29["베이스 → 월드 변환 (기록용)<br/>────────────<br/>파일: perception/to_world.py<br/>입력: grasp_xyz_base, T_world_base (H0)<br/>형식: PointStamped frame_id=map<br/>알고리즘: p_world = T_world_base · p_base<br/>통신: 프로세스 내부<br/>평가지표: 같은 딸기 재방문 시 위치 편차(mm)<br/>DB: xyz_world<br/>예외: T_world_base 무효 → world 칸 비우고 기록<br/>※ 피킹에는 사용하지 않음"]
    H30["탐지·좌표 DB 저장<br/>────────────<br/>파일: database/save_detection.py<br/>입력: 촬영, 탐지, 좌표(cam / base / world), 이미지<br/>형식: MongoDB 도큐먼트 + GridFS (4.2.5, 6장)<br/>알고리즘: idempotency key = capture_id + detection_id<br/>통신: MongoDB 드라이버<br/>평가지표: 저장 성공률, 쓰기 지연, 누락 건수<br/>DB: capture, detection, strawberry 컬렉션<br/>예외: DB 장애 → 로컬 SQLite outbox 적재 후 재전송"]
  end

  subgraph HEXT_OUT["호태식 → 다른 파트"]
    HY1["[문혁] GetGraspPoint 응답 수신<br/>파지점 → 접근 자세 생성 → 경로 · 파지 · 절단"]
  end

  HX1 --> H0
  HX0 --> H3
  HX2 --> H3
  HX3 --> H3
  H3 -->|동기 프레임| H4
  H3 -->|동기 실패| H5
  HX4 --> H4
  H4 --> H4D
  H4D -->|아니오| H5
  H5 -->|재촬영| H3
  H5 -->|3회 실패| H28
  H4D -->|예: RGB| H11
  H4D -.->|T_base_cam| H24

  H11 --> H12
  HX6 --> H12
  H12 --> H13
  H13 --> H14
  H14 -->|아니오| H28
  H14 -->|예| H21

  H21 --> H22
  H22 -->|아니오| H17
  H22 -->|예| H23
  H23 --> H24
  H24 --> H25
  H25 --> H26
  H26 -->|아니오| H17
  H26 -->|예| H28
  H17 -->|제외 후 다른 딸기 계속| H28

  H28 -->|/vision/get_grasp_point 응답| HY1

  H0 -.->|T_world_base| H29
  H24 -.->|기록용| H29
  H29 --> H30
  H25 -.-> H30
  H28 -.-> H30

  classDef input fill:#D3F9D8,stroke:#2F9E44,stroke-width:2px,color:#123D1E;
  classDef output fill:#E5DBFF,stroke:#7048E8,stroke-width:2px,color:#2B1A66;
  classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
  classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
  classDef exception fill:#FFD8A8,stroke:#E8590C,stroke-width:2px,color:#5C2400;
  classDef cp stroke:#C92A2A,stroke-width:4px;
  classDef ext stroke-dasharray:6 4;

  class HX0,HX1,HX2,HX3,HX4,HX6,H3 input;
  class H28,H30,HY1 output;
  class H0,H4,H11,H12,H13,H21,H23,H24,H25,H29 process;
  class H4D,H14,H22,H26 decision;
  class H5,H17 exception;
  class H4D,H14,H26,H28 cp;
  class HX0,HX1,HX2,HX3,HX4,HX6,HY1 ext;
```

#### 4.2.4 이 파트의 ⭐ CP

| CP | 노드 | 통과 조건 (제안값) | 실패 시 |
|---|---|---|---|
| CP-A | 카메라 pose 유효 | FK 차이 ≤ 1 mm, TF 시간차 ≤ 20 ms | 재촬영 (3회 → `CAPTURE_FAILED`) |
| CP3 | 수확 대상 딸기 | 익음, conf ≥ 0.5 | 응답 `NO_TARGET` |
| ~~CP4~~ | ~~줄기 두 방법 일치~~ | D13으로 삭제 (줄기 확인은 문혁 CP-M1·CP-M2) | — |
| CP5 | 프레임 간 좌표 일치 | σ ≤ 5 mm, 또는 단일 프레임 + conf ≥ 0.8 | 대상 보류 `SKIPPED` |
| CP6 | 응답 생성 | 필수 필드, frame_id = `m0609_base`, 단위 m, 배열 길이 일치 | 해당 항목 제외 |

#### 4.2.5 DB 컬렉션 (이 파트가 쓰는 것, 6장 상세)

| 컬렉션 | 주요 필드 |
|---|---|
| `capture` | capture_id, session_id, zone_id, image_file_id, depth_file_id (GridFS), joint_state, T_base_cam, pose_valid, rosbag_uri, bag_time_ns, stamp |
| `detection` | detection_id, capture_id, model_versions, bbox, class, confidence, ripeness, grasp_uv, depth_median, valid_ratio, reject_reason |
| `strawberry` | berry_id, session_id, zone_id, n_frames, sigma_mm, radius_m, grasp_xyz_cam, grasp_xyz_base, xyz_world, status (CONFIRMED / SKIPPED) |
| `perception_fault` | capture_id, error_code, retry_count, result |
| `world_reference` | session_id, zone_id, T_world_base, world_pose, stamp |

옛 `stem_targets`(자세·재계산 기록)는 D13으로 삭제했다. 문혁이 만든 접근 자세는 `harvest_logs.target_pose_base`에 남는다(4.3.5).

#### 4.2.6 평가지표

| 영역 | 지표 | 목표 (제안값) |
|---|---|---|
| 탐지 | mAP@0.5:.95, precision, recall | 데이터 확보 후 기준 설정 |
| 3D | 파지점 3D RMSE (`m0609_base` 기준, 시뮬레이션 정답 위치 대비) | ≤ 5 mm |
| 프레임 융합 | 프레임 간 σ | ≤ 5 mm |
| 속도 | `GetGraspPoint` 요청 → 응답 지연 | ≤ 1 s |
| 신뢰성 | 응답 필드 오류율 | 0 % |

#### 4.2.7 원문 9장 "다른 파트와 합의할 것"의 처리

| 항목 | 결과 |
|---|---|
| 관측 핸드셰이크 | `/robot/world_pose` 수신 + `GetGraspPoint` 요청·응답으로 확정 (D1, D13) |
| `T_base_cam` 계산 | 호태식 담당 확정 (D5) |
| 자세 생성 | **문혁 `tf_route_node.py`로 이관 (D13)**. 호태식은 파지점 x, y, z만 보냄. 재계산 서비스 폐지 |
| 재관측 요청 | 폐지 (D2) |
| 단위 / 좌표계 | m, `m0609_base` (1장) |
| 카메라 토픽 이름 | 시뮬레이션 `/rgb`, `/depth`, `/camera_info` (씬 확인). 실기 RealSense 이름은 launch 파라미터로 교체 |

### 4.3 8~10단계 — 접근, 파지, 절단 (문혁)

원문: `strawberry_collect_munhyok.md`. D5·D6·D7·D8·**D13**을 적용했다(변경 목록은 10장). D13에 따라 호태식에게서 받는 것은 파지점 x, y, z뿐이고, **접근 자세(quaternion) 생성과 접근 방향 재시도는 이 파트의 `tf_route_node.py`가 맡는다**. 문혁의 `ros_main_node.py`는 6~12단계 전체 오케스트레이터다(3장).

#### 4.3.1 동작 원리와 설계 핵심 (원문 1장)

1. **Look-then-Move & Eye-in-Hand 기반 정밀 접근**
   - 근접 시 발생하는 스테레오 뎁스 노이즈(Min-Z 한계)를 피하려고, 최적 거리(30~50 cm)의 Scan Pose에서 호태식이 확정한 `m0609_base` 기준 **파지점(x, y, z)**을 받는다. `tf_route_node.py`가 파지점으로부터 접근 자세를 만든 뒤 MoveIt `RRTConnect`로 접근하고, 마지막 파지 구간은 직선 보간(`Cartesian Path` / `LIN`)으로 진입한다.
   - **접근 자세 생성 (D13)**: 툴 z축(접근 방향) = `m0609_base` 원점에서 파지점으로 향하는 수평 방향 (제안값, ⚠ 대안: 촬영 시 카메라 시선 방향), 툴 x축 = 그리퍼가 열매를 좌우로 잡는 방향(수평), 회전행렬 → quaternion. Pre-grasp = 파지점에서 접근 방향 반대로 0.10 m (제안값).
   - 이동 완료 후 정지 상태에서 `/vision/check_stem_bbox`(문혁 `stem_tracker.py` 서버, D7)를 호출해 모션 블러 없는 프레임으로 BBox 정렬 및 절단 완료 여부를 동기 검증한다.
2. **예외 복구(Retry) 루프**
   - 경로 생성 실패 시 `PlanApproach.attempt`를 올려 접근 방향을 수직축 기준 ±10°, ±20° 돌린 후보로 딸기당 최대 3회 (제안값) 재시도하고, 소진되면 `ROUTE_FAIL`로 건너뛴다(D6, D13).
   - BBox 중앙 정렬 이탈 시 DB에 백업된 관절 각도(`planned_joints`)로 후진 후 최대 3회 재접근한다.
   - 절단 후 잔여 줄기가 탐지되면 하단 털기 모션(`MODE_SHAKE_ONLY`)을 최대 2회 재시도한다.
3. **종료 경계 (D8)**: `HarvestStem`은 절단에서 끝난다. 파지·TCP를 확인한 뒤 `/harvest/cut_done`을 발행하고, 적재(11~12단계)는 민관 `PlaceBerry`가 맡는다.

#### 4.3.2 흐름도

```mermaid
flowchart LR
  subgraph MLEFT[" "]
    direction TB
    subgraph MS1["1. 상세 탐지 좌표 수신 및 검증 (Main / TF Route Node)"]
      MSTART(["GetGraspPoint 응답 수신 (D13)<br/>• 파일 이름: ros_main_node.py (Client)<br/>• 채널명: /vision/get_grasp_point<br/>• 데이터 형식: strawberry_msgs/srv/GetGraspPoint<br/>• 좌표: m0609_base 파지점 x, y, z (m), 자세 없음<br/>• 여러 개면 confidence 내림차순 ⚠"])
      MTF["파지점 검증 및 접근 자세 생성 (D13)<br/>• 파일 이름: tf_route_node.py<br/>• 알고리즘: frame_id == m0609_base, stamp 신선도 → 툴 z = 베이스→파지점 수평 방향 (attempt별 ±10°/±20° 회전), 툴 x = 수평 파지 방향 → quaternion<br/>• 좌표 변환은 하지 않음 (호태식이 변환 완료, D5)<br/>• 데이터 형식: geometry_msgs/PointStamped → PoseStamped"]
      MPLAN["접근(Pre-grasp) 및 직선 진입 경로 생성<br/>• 파일 이름: tf_route_node.py<br/>• 알고리즘: MoveIt 2 OMPL (RRTConnect) + IK<br/>• 로봇 인터페이스: moveit_msgs/action/MoveGroup<br/>• 데이터 형식: strawberry_msgs/srv/PlanApproach (grasp_point, attempt)"]
    end

    subgraph MS2["2. 경로 검증, 재계산 및 DB 기록 (ROS Main Node)"]
      MROUTE{"경로 생성<br/>성공 유무?"}
      MRECNT{"재계산 횟수 < 3?<br/>(제안값, D6)"}
      MRECOMP["접근 방향 재시도 (D6, D13)<br/>• 파일 이름: ros_main_node.py (berry_id·recompute_count 보유)<br/>• 동작: 같은 grasp_point로 PlanApproach 재요청, attempt += 1<br/>• 대상 status_code: IK_FAIL / JOINT_LIMIT / COLLISION_FAIL / WORKSPACE<br/>• FRAME_INVALID는 재시도하지 않고 바로 ROUTE_FAIL<br/>• 옛 /perception/recompute_approach 폐지"]
      MERRROUTE["[예외 1] 역기구학(IK) 실패 / 충돌 경로 (재계산 소진)<br/>• 파일 이름: exception_handler.py<br/>• 통신 방법: Service Response (success: false)<br/>• 반환 상태: [ROUTE_FAIL] -> 대상 스킵<br/>• DB 기록: fail_reason='PLAN_FAIL', recompute_count"]
      MROUTEOK["경로 생성 성공 & DB 저장<br/>• 파일 이름: ros_main_node.py<br/>• 통신 방법: Service Response [ROUTE_SUCCEED]<br/>• DB 적재: harvest_logs (planned_joints, grasp_point_base, target_pose_base)"]
    end
  end

  subgraph MMID[" "]
    direction TB
    subgraph MS3["3. 2단계 접근 모션 및 BBox 서비스 검증 (Motion Node) — 8단계"]
      MAPPROACH["[1단계] 딸기 전방(Pre-grasp) 원거리 접근<br/>• 파일 이름: strawberry_motion_node.py<br/>• 통신 방법: Action (Server: /motion/approach_target)<br/>• 알고리즘: OMPL RRTConnect 궤적 추종 (Joint Space)<br/>• 로봇 인터페이스: robot_control_adapter.py → dsr_msgs2/srv/MoveJoint"]
      MLIN["[2단계] 줄기 초근접 직선 진입 (Fine Approach)<br/>• 파일 이름: strawberry_motion_node.py<br/>• 통신 방법: Action (Server: /motion/linear_insert)<br/>• 알고리즘: MoveIt Cartesian Path / Pilz (LIN)<br/>• 로봇 인터페이스: robot_control_adapter.py → dsr_msgs2/srv/MoveLine (mm, ZYZ 변환)"]
      MALIGN["⭐ 줄기 BBox 중앙 정렬 서비스 요청<br/>• 파일 이름: stem_tracker.py (서버, 문혁 파트, D7)<br/>• 통신 방법: Service (/vision/check_stem_bbox)<br/>• 알고리즘: YOLO11n (BBox) + ROI OpenCV 중심선 추출 + 다중 프레임 오차(px)<br/>• 데이터 형식: strawberry_msgs/srv/CheckStemBBox (ALIGN)"]
      MBBOX{"줄기 BBox가<br/>중앙 허용오차 내인가?"}
      MERRBBOX["[예외 2] BBox 중앙 이탈 (오차 초과)<br/>• 파일 이름: exception_handler.py<br/>• 동작: 후진 후 DB 저장 Pre-grasp 관절값(rad) 복귀 (최대 3회)<br/>• 로봇 인터페이스: robot_control_adapter.py 변환(rad → deg) → dsr_msgs2/srv/MoveJoint<br/>• DB 기록: reapproach_count 증가"]
    end

    subgraph MS4["4. 파지·절단 및 하단 털기 (End-Effector Node) — 9~10단계"]
      MGRIP["그리퍼 파지·절단 및 하단 털기 모션<br/>• 파일 이름: gripper_cutter_ctrl.py<br/>• 통신 방법: Service (/gripper/cut_and_shake)<br/>• 로봇 인터페이스: dsr_msgs2/srv/SetToolDigitalOutput (index 1 그리퍼, 2 커터)<br/>• 데이터 형식: strawberry_msgs/srv/GripCutShake"]
      MCHKCUT["⭐ 절단 완료(BBox 소실) 서비스 확인<br/>• 파일 이름: stem_tracker.py (서버, 문혁 파트, D7)<br/>• 통신 방법: Service (/vision/check_stem_bbox)<br/>• 데이터 형식: strawberry_msgs/srv/CheckStemBBox (CUT)"]
      MCUT{"딸기 줄기가<br/>잘 절단되었나요?"}
      MERRCUT["[예외 3] 잔여 줄기 탐지 (절단 미흡)<br/>• 파일 이름: exception_handler.py<br/>• 동작: 줄기 털기 모션 재시도 (최대 2회)<br/>• 통신 방법: Service (MODE_SHAKE_ONLY)<br/>• DB 기록: shake_retry_count 증가"]
    end
  end

  subgraph MRIGHT[" "]
    direction TB
    subgraph MS5["5. 절단 완료 인계 (Outbound, D8)"]
      MHOLD{"파지 유지 및 TCP 확인?<br/>• /dsr01/io/get_tool_digital_input<br/>• /dsr01/system/get_current_pose"}
      MCUTDONE["CutDone 발행 → 11단계 (4.4)<br/>• 파일 이름: ros_main_node.py<br/>• 채널명: /harvest/cut_done<br/>• 데이터 형식: strawberry_msgs/msg/CutDone<br/>• cut_confirmed=true, gripper_holding=true, tcp_pose (m0609_base)<br/>• DB 적재: harvest_logs (cut_success=true)"]
      MHOLDFAIL["[예외 4] 파지 미확인 (HOLDING_UNCONFIRMED)<br/>• 파일 이름: exception_handler.py<br/>• 동작: CutDone 미발행, 그리퍼 유지, 안전 정지<br/>• DB 기록: fail_reason='HOLDING_UNCONFIRMED'"]
      MEND(["다음 딸기 또는 주행 재개<br/>(HarvestReady 수신 후, 3장)"])
    end

    subgraph MKPI["평가지표 (KPI)"]
      MKPIBOX["[핵심 평가지표 (Evaluation Metrics)]<br/>• 1. 줄기 탐지 및 파지 정밀도: BBox 중심 오차 <= 5mm, 파지 성공률 >= 90%<br/>• 2. 절단 완결성: 1차 절단 성공률 >= 95% (털기 재시도 포함 98%)<br/>• 3. 수확 사이클 타임: 탐지~적재 완료까지 개체당 <= 12.0초 ⚠ 측정 구간 합의<br/>• 4. 경로 생성 및 복구율: RRTConnect 성공률 >= 98%, 예외 복구율 >= 85%"]
    end
  end

  MSTART --> MTF
  MTF --> MPLAN
  MPLAN --> MROUTE
  MROUTE -- "NO" --> MRECNT
  MRECNT -- "YES" --> MRECOMP
  MRECOMP -. "attempt + 1 (접근 방향 회전)" .-> MTF
  MRECNT -- "NO" --> MERRROUTE
  MERRROUTE --> MEND
  MROUTE -- "YES" --> MROUTEOK

  MROUTEOK --> MAPPROACH
  MAPPROACH --> MLIN
  MLIN --> MALIGN
  MALIGN --> MBBOX
  MBBOX -- "NO" --> MERRBBOX
  MERRBBOX -. "Pre-grasp 관절값 복귀 후 재진입" .-> MAPPROACH
  MBBOX -- "YES" --> MGRIP

  MGRIP --> MCHKCUT
  MCHKCUT --> MCUT
  MCUT -- "NO" --> MERRCUT
  MERRCUT -. "털기 모션 재시도" .-> MGRIP
  MCUT -- "YES" --> MHOLD
  MHOLD -- "YES" --> MCUTDONE
  MHOLD -- "NO" --> MHOLDFAIL
  MCUTDONE --> MEND
  MHOLDFAIL --> MEND

  classDef input fill:#D3F9D8,stroke:#2F9E44,stroke-width:2px,color:#123D1E;
  classDef output fill:#E5DBFF,stroke:#7048E8,stroke-width:2px,color:#2B1A66;
  classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
  classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
  classDef exception fill:#FFD8A8,stroke:#E8590C,stroke-width:2px,color:#5C2400;
  classDef cp stroke:#C92A2A,stroke-width:4px;
  classDef gray fill:#f3f4f6,stroke:#4b5563,stroke-width:1.5px,color:#111827;
  classDef ghost fill:transparent,stroke:transparent,color:transparent;

  class MSTART input;
  class MROUTEOK,MCUTDONE output;
  class MTF,MPLAN,MRECOMP,MAPPROACH,MLIN,MALIGN,MGRIP,MCHKCUT process;
  class MROUTE,MRECNT,MBBOX,MCUT,MHOLD decision;
  class MERRROUTE,MERRBBOX,MERRCUT,MHOLDFAIL exception;
  class MALIGN,MCHKCUT cp;
  class MEND,MKPIBOX gray;
  class MLEFT,MMID,MRIGHT ghost;
```

#### 4.3.3 이 파트의 통신 인터페이스 (원문 3장)

카메라 원본 이미지 토픽(`/camera/color/image_raw`)은 비전 노드 내부에서만 구독하며, 제어 노드 간 통신은 요청-응답 동기화가 보장되는 Service와 장시간 모션 추종을 위한 Action으로 구성한다. 필드 정의는 5장.

| 구분 | 채널명 | 인터페이스 타입 | 통신 방향 (Client → Server) | 호출 시점 및 역할 |
| :--- | :--- | :--- | :--- | :--- |
| **Service** | `/vision/get_grasp_point` | `strawberry_msgs/srv/GetGraspPoint` | `ros_main_node.py` → 호태식 `perception/grasp_point_server.py` | 정지 후 `m0609_base` 기준 파지점 x, y, z 요청 (3장, D13) |
| **Service** | `/tf_route/plan_approach` | `strawberry_msgs/srv/PlanApproach` | `ros_main_node.py` → `tf_route_node.py` | frame 검증 + 파지점 → 접근 자세 생성 + `RRTConnect` 접근 경로 생성. 실패 시 `attempt`를 올려 최대 3회 (제안값) |
| **Service** | `/vision/check_stem_bbox` | `strawberry_msgs/srv/CheckStemBBox` | `strawberry_motion_node.py` → `stem_tracker.py` (문혁) | ① 근접 이동 후 중앙 정렬 확인<br/>② 하단 털기 후 절단 완료 확인 |
| **Service** | `/gripper/cut_and_shake` | `strawberry_msgs/srv/GripCutShake` | `strawberry_motion_node.py` → `gripper_cutter_ctrl.py` | 그리퍼 파지·절단 및 하단 털기 모션 실행 |
| **Action** | `/motion/harvest_stem` | `strawberry_msgs/action/HarvestStem` | `ros_main_node.py` → `strawberry_motion_node.py` | 근접 이동 → BBox 서비스 검사 → 절단 전체 시퀀스. `success`는 절단 결과 |
| **Topic** | `/harvest/cut_done` | `strawberry_msgs/msg/CutDone` | `ros_main_node.py` → 민관 `fleet_manager.py`, `db_node.py` | 절단 성공 및 파지 인계 (D8) |

`/motion/move_to_basket` (`MoveBasket`)는 11단계에서 민관 `place_controller.py`가 호출한다(4.4).

#### 4.3.4 로봇 제어 인터페이스 양식 (두산 M0609 + MoveIt 2)

| 제어 단계 | 인터페이스 유형 | ROS 2 메시지 / 서비스 / 액션 양식 | 주요 필드 (Payload) |
| :--- | :--- | :--- | :--- |
| **원거리 경로 이동** | Action | `moveit_msgs/action/MoveGroup` | `request.workspace_parameters`, `goal_constraints` (목표 Pose, `m0609_base`) |
| **근접 직선 진입** | Service | `dsr_msgs2/srv/MoveLine` (`robot_control_adapter.py` 경유) | `pos[6]` (x, y, z mm, ZYZ deg), `vel[2]`, `acc[2]`, `ref` (`DR_BASE`) |
| **재접근 후진 이동** | Service | `dsr_msgs2/srv/MoveJoint` | `pos[6]` (J1~J6 안전 후퇴 각도, deg), `vel`, `acc` |
| **그리퍼 파지/절단** | Service | `dsr_msgs2/srv/SetToolDigitalOutput` | `index` (1: 그리퍼 닫기, 2: 커터 작동), `value` (`1`/`0`) |
| **파지 상태 확인** | Service | `dsr_msgs2/srv/GetToolDigitalInput` (`/dsr01/io/get_tool_digital_input`) | `index` → `value` |
| **궤적 추종 실행** | Action | `control_msgs/action/FollowJointTrajectory` | `trajectory.joint_names`, `points[].positions`, `velocities` |

#### 4.3.5 DB (`harvest_logs`, 6장 통합 스키마)

문혁 원문 컬럼은 그대로 두고, 민관 확장 필드와 손상률 필드를 더했다(6장). 문혁이 쓰는 필드:

| 필드 | 타입 | 설명 |
| :--- | :--- | :--- |
| `session_id` | string | 수확 작업 세션 고유 ID |
| `berry_id` | string | 개별 딸기 식별자 (키) |
| `grasp_point_cam` | object (x, y, z) | 카메라 광학 좌표계 기준 파지점 (호태식 `strawberry.grasp_xyz_cam` 사본, D13) |
| `grasp_point_base` | object (x, y, z) | `m0609_base` 기준 파지점 (`GetGraspPoint` 응답, D13) |
| `target_pose_base` | object (x, y, z, qx, qy, qz, qw) | `tf_route_node.py`가 만든 `m0609_base` 기준 접근 목표 Pose (`PlanApproach.target_pose_base`, D13) |
| `planned_joints` | double[6] | 경로 생성 성공 시점의 6축 관절 각도(rad, 재접근 복구용 백업) |
| `recompute_count` | int | 접근 방향 재시도 횟수 (`PlanApproach.attempt` − 1, D6·D13) |
| `bbox_offset_px` | double[2] | 근접 이동 후 카메라 중앙 대비 줄기 BBox 픽셀 오차 (Δu, Δv) |
| `reapproach_count` | int | BBox 이탈 재접근 수행 횟수 |
| `shake_retry_count` | int | 잔여 줄기 털기 모션 재시도 횟수 |
| `cut_success` | bool | `HarvestStem` 결과 |
| `status` | string | 최종 수확 결과 (`SUCCESS` / `FAIL`) — **`cut_success`와 `place_success`가 모두 참일 때만 `SUCCESS`** (D8, 민관 `db_manager.py`가 최종 기록) |
| `fail_reason` | string | `PLAN_FAIL` / `BBOX_LOST` / `CUT_FAIL` / `HOLDING_UNCONFIRMED` (+ 민관 적재 오류) |
| `cycle_time_sec` | double | 좌표 수신부터 적재함 투하 완료까지 소요 시간(초) ⚠ 측정 구간 합의 |

#### 4.3.6 핵심 평가지표 (원문 7장)

| 평가 항목 | 측정 지표 정의 | 목표 기준 |
| :--- | :--- | :--- |
| **줄기 탐지 및 파지 정밀도** | 3D 목표 좌표와 실제 그리퍼 TCP 도달 위치 간 오차 및 파지 성공률 | 오차 ≤ 5 mm, 파지 성공률 ≥ 90% |
| **절단 완결성** | 파지 후 1차 절단 및 하단 털기 재시도를 포함한 최종 절단 성공률 | 1차 ≥ 95%, 재시도 포함 ≥ 98% |
| **수확 사이클 타임** | 개체 1개당 좌표 수신 → 접근 → 파지·절단 → 적재함 투하 소요 시간 | 개체당 ≤ 12.0 s (⚠ 11~12단계 포함 구간, 민관 KPI 미정과 합의 필요) |
| **경로 생성 및 예외 복구율** | `RRTConnect` 경로 생성 성공률 및 BBox 이탈/미절단 예외 복구 성공률 | 경로 생성 ≥ 98%, 예외 복구 ≥ 85% |

### 4.4 11~12단계 — 적재, A/B 교대, 상자 교환 (민관)

원문: `strawberry_loading_minkwan.md` 1·2·7장. 3~6장(인터페이스·제어 양식·DB)은 5·6장으로 옮겼다. 좌표계 이름(1장), MongoDB(D11), 색상 팔레트를 적용했고 노드 ID에 `L` 접두어를 붙였다.

#### 4.4.1 시스템 동작 원리 및 설계 핵심

##### 수확 로봇과 전후 A/B 적재 로봇의 역할

1. **수확 로봇**: 10단계 절단 완료 이후 파지 상태를 유지하며 접근 반대 방향으로 후퇴합니다. 11단계에서 예약된 상자 슬롯 위로 이동하고, 12단계에서 하강·그리퍼 개방 후 안전 자세로 복귀합니다.
2. **전방 적재 로봇 A / 후방 적재 로봇 B**: 정지·상자 고정·통신·빈 슬롯 조건을 만족한 로봇만 적재 대상이 됩니다. 한 로봇이 상자를 교환하는 동안 다른 로봇이 조건을 만족하면 수확을 계속합니다. 두 로봇 모두 불가하면 다음 절단을 허가하지 않습니다.
3. **상자 교환**: 로봇암 이탈과 주행 잠금 해제를 확인한 뒤 스테이션으로 이동합니다. 구간·스테이션·빈 상자를 예약하고 도킹한 다음, 찬 상자 배출 → 빈 상자 수령·고정 → 도킹 해제 → 원래 전후 위치 복귀 순서로 수행합니다.
4. **DB 저장**: 제어 노드가 확정한 작업 결과와 상태를 기록합니다. DB 저장 성공이 로봇 이동 허가를 대신하지 않으며, 중복 이벤트를 받아도 적재량을 중복 증가시키지 않습니다.

##### 좌표계 및 이동 방향

| 구분 | 설계안 |
| :--- | :--- |
| 대형 기준 좌표계 | `base_link` (수확 로봇 AMR); 진행 방향을 `+X`, 좌측을 `+Y`, 위를 `+Z`로 정의 |
| 전방 A | `formation_position="FRONT"`, `exit_direction=+1`; 전방 출구로 이탈하고 전방에서 수확 로봇 쪽으로 복귀 |
| 후방 B | `formation_position="REAR"`, `exit_direction=-1`; 후방 출구로 이탈하고 후방에서 수확 로봇 쪽으로 복귀 |
| 전역 주행 목표 | `map` 기준 `geometry_msgs/PoseStamped`; 상대 대형 목표를 최신 TF로 변환 |
| 로봇암 목표 | `m0609_base` 기준 `PoseStamped`; 상자 슬롯 좌표계는 `crate_<crate_id>`로 구분 |
| 단위 | ROS 2 위치 `m`, 각도 `rad`, 시간 `s`, 접촉력 `N`; 두산 드라이버 변환은 1.2·5.3 참조 |

`exit_direction`은 **농로의 출구 선택값**입니다. 이를 그대로 로봇의 `linear.x`에 넣지 않습니다. 실제 복귀·후퇴 방향은 목표 자세와 TF를 기준으로 계산합니다. 전후 출구 연결, 회전 공간, 스테이션 위치, 로봇암의 후방 B 도달 가능성은 **미검증 설계 가정**이며 맵·로봇 모델로 확인해야 합니다.

##### 안전 조건 및 상태 소유권

| 항목 | 소유 노드 / 담당 파일 | 규칙 |
| :--- | :--- | :--- |
| 적재 대상·교대 결정 | `fleet_manager.py` | `READY`이며 최신 상태가 정상인 로봇만 선택; A/B 동시 암 접근 금지 |
| 주행 잠금 | `transport_controller.py` / `SetMotionLock.srv` | 정지 확인 후 잠금 응답; 통신 상실·타임아웃만으로 자동 해제하지 않음 |
| 슬롯 예약·점유 | `slot_manager.py` | 상자별 단일 작성자; `FREE → RESERVED → OCCUPIED` 또는 `QUARANTINED` |
| 로봇암 실행 | `robot_control_adapter.py` | `HarvestStem`, `MoveBasket`와 적재 관련 명령이 하나의 암 실행권을 공유 |
| 이동 구간 | `traffic_manager.py` | A/B가 겹치는 구간을 동시에 점유하지 않도록 예약·갱신·반환 |
| 스테이션·빈 상자 | `station_manager.py` | 도킹 구역과 빈 상자 1개를 함께 예약; 상자 인계 중 권한 강제 회수 금지 |
| 상태 안전 판정 | `safety_monitor.py` | 센서 신선도, 정지, 암 이탈, 고정, 비상 정지, 통신을 지속 검사 |

**주행 잠금·상자 잠금·구간 예약은 서로 다른 자원**입니다. 주행 잠금 해제 전에 암이 적재 구역을 벗어나야 하고, 상자 잠금 해제는 정지·도킹·컨베이어 인계 조건을 만족한 경우에만 허용합니다. 예약 만료는 새 작업 진입을 차단하는 조건이며, 진행 중인 물리 작업의 안전을 자동으로 보장하지 않습니다.

##### 문혁 파트(4.3)의 `HarvestStem.action` / `MoveBasket.action` 연동 경계

| 경계 | 팀 기준 계약 | 본 문서의 연동안 및 제안 |
| :--- | :--- | :--- |
| `/motion/harvest_stem` | `Main Node → Motion Node`; 접근·BBox 확인·파지·절단·털기. `success`는 최종 **절단** 성공 | 절단 성공 후 Main이 파지 상태·TCP를 확인하고 `CutDone.msg` 발행. 이 Action 안에서 적재까지 중복 실행하지 않음 |
| `/motion/move_to_basket` | `Motion Node → Robot Ctrl`; `basket_slot`, `release_gripper`를 받아 이송·개방·홈 복귀 | A/B 선택·상자 ID·슬롯 예약·DB 저장의 책임을 갖지 않음. `success`는 적재 모션 및 복귀 완료이며 물리적 상자 내부 판정은 별도 |
| 신규 `/harvest/place_berry` | 팀 문서에 없음 | **추가 제안**인 `PlaceBerry.action`으로 로봇·상자·슬롯·예약 정보를 전달. 상위 적재 조정기이며 하위 `MoveBasket`을 정확히 1회 실행 |
| 인계 시점 | 문혁 원문 그림에는 절단 후 `MoveBasket`이 이어짐 | `HarvestStem` 종료 → 절단·파지 인계 → 대상 잠금·예약 → `PlaceBerry` → `MoveBasket` 순서로 조정. 기존 코드가 `HarvestStem` 내부에서 `MoveBasket`을 호출하면 해당 호출 책임을 상위 조정기로 옮겨야 함 |
| 최종 DB 기록 | 문혁 파트(4.3)의 `harvest_logs.status='SUCCESS'` | `HarvestStem.success`만으로 기록하지 않음. 절단 성공 + `PlaceResult.success`를 확인한 후 기존 수확 성공 상태를 기록하고, 손상 평가는 별도 컬럼에 기록 |

**기존 Action 파일을 그대로 유지하는 호환안**: `place_controller.py`와 Robot Ctrl 어댑터를 같은 프로세스에 배치하고, 실행권으로 보호된 불변 적재 컨텍스트(`task_id`, `robot_id`, `crate_id`, 슬롯 Pose, 예약 토큰)를 공유합니다. `MoveBasket.basket_slot`은 해당 컨텍스트의 슬롯과 일치해야 하며, `uint8` 범위(0~255)를 벗어나면 거절합니다. 컨텍스트 없는 직접 호출·동시 호출을 허용하지 않고, 기존 Goal의 종료 여부가 불명확하면 새 컨텍스트로 교체하지 않습니다. **파일 형식은 호환되지만 서버 내부 구현 변경이 필요합니다.**

**권장 확장안**: 향후 분산 배치 시 `MoveBasketV2.action`에 `task_id`, `robot_id`, `crate_id`, `reservation_token`, `motion_lock_token`, `slot_pose`, `slot_index`를 명시적으로 전달합니다. 기존 `MoveBasket.action`의 필드를 조용히 추가하거나 같은 채널에서 다른 타입을 섞지 않고, `/motion/move_to_basket_v2`를 별도로 도입합니다. V2 채택 여부는 팀 협의 사항이며 본 문서의 기본 플로우는 기존 Action을 감싼 호환안입니다.

#### 4.4.2 흐름도

**컬러 규칙:** 🟢 입력(Input) | 🟣 출력(Output) | 🔵 처리(Process) | 🟡 판단(Decision) | 🟠 예외(Exception)

세 다이어그램은 **데이터 수신 → 상태 검증 → 처리 → 결과 송신** 형식을 사용합니다. 판단은 마름모, 입출력은 평행사변형으로 표시합니다. 파일명은 구현 배치안이고, 수치·알고리즘은 검증 전 설계값입니다.

##### 11·12단계 수확 및 적재 / A↔B 교대

```mermaid
flowchart TD
    subgraph LP_IN["1. 데이터 수신 및 요청 (Inbound)"]
        LP0(["10단계 절단 완료"])
        LP1[/"절단·파지 인계 수신<br/>파일: ros_main_node.py → fleet_manager.py<br/>Topic: /harvest/cut_done<br/>형식: CutDone.msg; berry_id:string, tcp_pose:PoseStamped"/]
        LP2[/"A/B 로봇·상자·안전 상태 수신<br/>파일: fleet_manager.py<br/>Topic: /robot_a 또는 /robot_b/status, crate_status<br/>형식: RobotStatus.msg, CrateStatus.msg"/]
        LP0 --> LP1 --> LP2
    end
    subgraph LP_VAL["2. 상태 검증 및 통신 예외 (Validation)"]
        LP3{"절단·파지 확인 및 데이터 최신?<br/>파일: safety_monitor.py<br/>bool, stamp, TF 유효성 검사"}
        LP4["그리퍼 유지·안전 정지·제한 대기<br/>파일: exception_handler.py<br/>COMM_TIMEOUT / HOLDING_UNCONFIRMED<br/>기한 초과 시 실패 결과"]
        LP5{"적재 가능한 A/B 존재?<br/>READY·정지·상자 고정·빈 슬롯"}
        LP6["현재 딸기 유지, 다음 절단 금지<br/>파일: fleet_manager.py<br/>NO_AVAILABLE_ROBOT / WAIT_CRATE<br/>대기 제한 초과 시 안전 복구"]
        LP7["대상 선택·주행 잠금·슬롯 예약<br/>파일: fleet_manager.py, slot_manager.py<br/>우선순위 + 원자적 예약<br/>Service: SetMotionLock.srv, ReserveSlot.srv"]
        LP8{"잠금·예약·정지 재확인 성공?"}
        LP9["부분 예약 보상 정리<br/>파일: exception_handler.py<br/>RESERVATION_FAILED<br/>암 접근 중이면 주행 잠금 유지"]
        LP2 --> LP3
        LP3 -- "No" --> LP4
        LP4 -- "복구 및 재검증" --> LP2
        LP3 -- "Yes" --> LP5
        LP5 -- "No" --> LP6
        LP6 -- "기한 내 상태 갱신" --> LP2
        LP5 -- "Yes" --> LP7 --> LP8
        LP8 -- "No" --> LP9 --> LP2
    end
    subgraph LP_PROC["3. 데이터 처리 및 로봇 제어 (Processing)"]
        LP10["절단 접근 반대 방향 0.12 m 후퇴<br/>파일: place_controller.py<br/>Cartesian Path / LIN, 충돌 검사<br/>데이터: PoseStamped; m, rad"]
        LP11["예약 슬롯 좌표를 암 기준으로 변환<br/>파일: slot_manager.py, motion_planner.py<br/>Grid Allocation + TF2 + IK<br/>A 전방 / B 후방 경로 생성"]
        LP12{"TF·IK·충돌·예약 유효?<br/>후퇴와 접근 모두 검사"}
        LP13["그리퍼 유지·안전 복구<br/>파일: exception_handler.py<br/>ARM_IK_FAILED / TF_INVALID<br/>제한 횟수 재계획 또는 종료"]
        LP14[/"적재 요청 및 하위 모션 실행<br/>파일: place_controller.py → robot_control_adapter.py<br/>Action: /harvest/place_berry; PlaceBerry.action<br/>하위: /motion/move_to_basket; MoveBasket.action"/]
        LP15["11단계 상자 위 이동 → 12단계 하강·개방 (index 1 value 0)<br/>파일: robot_control_adapter.py<br/>MoveIt 2 + FollowJointTrajectory<br/>데이터: JointTrajectory; rad, s"]
        LP16[/"상자 내부·낙하 높이·접촉력 확인<br/>파일: damage_monitor.py<br/>Isaac Physics API / 센서 어댑터<br/>bool, drop_height_m:float32, contact_force_n:float32"/]
        LP17{"상자 내부 적재 확인?"}
        LP18["손실 또는 위치 불명 기록<br/>BERRY_DROPPED / PLACEMENT_UNCERTAIN<br/>파일: slot_manager.py<br/>슬롯 재확인 후 해제 또는 격리"]
        LP19["점유 확정 및 품질 기록<br/>파일: slot_manager.py, damage_monitor.py<br/>OCCUPIED; quality=OK / DAMAGED / UNKNOWN<br/>손상 딸기도 슬롯을 점유"]
        LP20["로봇암 안전 자세 복귀<br/>파일: robot_control_adapter.py<br/>실제 TCP·관절 피드백 확인"]
        LP21{"암 이탈·정지 확인?"}
        LP22["안전 정지·주행 잠금 유지<br/>파일: safety_monitor.py<br/>ARM_CLEARANCE_FAILED"]
        LP8 -- "Yes" --> LP10 --> LP11 --> LP12
        LP12 -- "No" --> LP13
        LP13 -- "재시도 허용" --> LP11
        LP12 -- "Yes" --> LP14 --> LP15 --> LP16 --> LP17
        LP17 -- "No 또는 불명" --> LP18 --> LP20
        LP17 -- "Yes" --> LP19 --> LP20 --> LP21
        LP21 -- "No" --> LP22
    end
    subgraph LP_OUT["4. 피드백 및 결과 송신 (Outbound)"]
        LP23[/"최종 적재 결과·영속 이벤트 발행<br/>파일: place_controller.py, event_buffer.py<br/>Action Result + Topic: /harvest/place_result<br/>PlaceResult.msg; success:bool, status:string, error_code:string"/]
        LP24["암 이탈 확인 후 주행 잠금 반환<br/>파일: fleet_manager.py<br/>Service: SetMotionLock.srv"]
        LP32{"암 이탈·안전 복구 확인?<br/>미확인 시 잠금 유지·다음 동작 금지"}
        LP25{"잔여 가용 슬롯 없음?<br/>점유·격리·예약 슬롯 모두 제외"}
        LP26[/"해당 로봇 상자 교환 시작<br/>파일: fleet_manager.py<br/>Action: /robot_a 또는 /robot_b/exchange_crate<br/>ExchangeCrate.action; mission_id:string"/]
        LP27{"다음 수확을 받을 A/B 준비 완료?"}
        LP28["다른 READY 로봇으로 A↔B 전환<br/>파일: fleet_manager.py<br/>없으면 WAIT_CRATE, 제한 대기"]
        LP29[/"다음 수확 준비 상태 송신<br/>파일: fleet_manager.py<br/>Topic: /farm/harvest_ready<br/>HarvestReady.msg; ready:bool, robot_id:string"/]
        LP30(["다음 수확 사이클"])
        LP31(["실패 기록 후 안전 복구 대기"])
        LP33(["다음 수확 차단·운영 복구 대기"])
        LP21 -- "Yes" --> LP23 --> LP32
        LP32 -- "Yes" --> LP24 --> LP25
        LP32 -- "No" --> LP31
        LP22 --> LP23
        LP4 -- "기한 초과, 실패 결과" --> LP23
        LP6 -- "기한 초과, 실패 결과" --> LP23
        LP13 -- "재시도 소진, 실패 결과" --> LP23
        LP25 -- "Yes" --> LP26 --> LP27
        LP25 -- "No" --> LP27
        LP27 -- "No" --> LP28 --> LP27
        LP28 -- "대기 기한 초과" --> LP33
        LP27 -- "Yes, 안전 재검증" --> LP29 --> LP30
    end
    classDef input fill:#D3F9D8,stroke:#2F9E44,stroke-width:2px,color:#123D1E;
    classDef output fill:#E5DBFF,stroke:#7048E8,stroke-width:2px,color:#2B1A66;
    classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
    classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
    classDef exception fill:#FFD8A8,stroke:#E8590C,stroke-width:2px,color:#5C2400;
    style LP_IN fill:#f8fafc,stroke:#94a3b8
    style LP_VAL fill:#f8fafc,stroke:#94a3b8
    style LP_PROC fill:#f8fafc,stroke:#94a3b8
    style LP_OUT fill:#f8fafc,stroke:#94a3b8
    class LP1,LP2,LP16 input
    class LP14,LP23,LP26,LP29 output
    class LP7,LP10,LP11,LP15,LP19,LP20,LP24 process
    class LP3,LP5,LP8,LP12,LP17,LP21,LP25,LP27,LP32 decision
    class LP4,LP6,LP9,LP13,LP18,LP22,LP28,LP31,LP33 exception
```

실행 실패 후에도 결과는 발행하지만 **결과 발행만으로 잠금을 풀지 않습니다**. `LP32`에서 실제 암 이탈과 다음 동작의 안전 복구를 확인해야 잠금을 반환합니다. 파지·슬롯 상태가 불명확하면 안전 복구 대기로 보냅니다. 딸기를 떨어뜨렸거나 적재 여부가 불명확한 경우에도 슬롯을 무조건 `FREE`로 되돌리지 않습니다.

##### 전방 A / 후방 B 상자 교환 및 복귀 / 재도킹

```mermaid
flowchart TD
    subgraph LE_IN["1. 데이터 수신 및 요청 (Inbound)"]
        LE0[/"교환 Goal 수신<br/>파일: transport_controller.py<br/>Action: /robot_a 또는 /robot_b/exchange_crate<br/>ExchangeCrate.action; mission_id, robot_id, crate_id:string"/]
        LE1[/"로봇·암·도킹·컨베이어 상태 수신<br/>파일: safety_monitor.py<br/>RobotStatus.msg, DockingStatus.msg<br/>ConveyorStatus.msg; bool, float32, PoseStamped"/]
        LE0 --> LE1
    end
    subgraph LE_VAL["2. 상태 검증 및 통신 예외 (Validation)"]
        LE2{"상태 최신·암 이탈·주행 잠금 해제?<br/>로봇 정상·상자 고정?"}
        LE3["정지·이동 금지·제한 대기<br/>파일: exception_handler.py<br/>MOTION_LOCKED / COMM_TIMEOUT"]
        LE4["A는 전방 +X, B는 후방 -X 출구 선택<br/>파일: navigation_controller.py<br/>Graph A*; map 기준 PoseStamped"]
        LE5{"이동 구간 예약·갱신 성공?<br/>파일: traffic_manager.py<br/>Service: ReservePath.srv"}
        LE6["안전 위치 대기·재계획<br/>TRAFFIC_CONFLICT / PATH_BLOCKED<br/>기한 초과 시 최종 실패"]
        LE1 --> LE2
        LE2 -- "No" --> LE3
        LE3 -- "복구 후" --> LE1
        LE2 -- "Yes" --> LE4 --> LE5
        LE5 -- "No" --> LE6
        LE6 -- "기한 내 재시도" --> LE4
    end
    subgraph LE_PROC["3. 이동·상자 교환·복귀 (Processing)"]
        LE7["스테이션 대기 위치로 이동<br/>파일: navigation_controller.py<br/>시뮬레이션: Nav2 NavigateToPose.action<br/>실기: MiR 어댑터의 미션 인터페이스"]
        LE8{"스테이션 + 빈 상자 1개 예약 성공?<br/>파일: station_manager.py<br/>ReserveStation.srv / GetInventory.srv"}
        LE9["지정 위치에서 제한 대기<br/>WAIT_STATION / EMPTY_CRATE_NONE<br/>빈 상자 없으면 찬 상자를 먼저 배출하지 않음"]
        LE10["정지·도킹 접근 및 상대 오차 보정<br/>파일: docking_controller.py<br/>TF2 + 피드백 제어"]
        LE11{"오차·정지·인터록 모두 만족?<br/>설계값: X/Y ±0.003 m<br/>yaw ±0.008727 rad"}
        LE12{"재도킹 전제조건 정상?<br/>재시도 3회 미만·로봇/통신 정상<br/>상자 고정·벨트 정지·인계 미시작<br/>측정 최신·비상 정지 해제"}
        LE13{"0.3 m 후퇴 경로 전체 확보?<br/>후퇴 구간 예약 및 센서 확인"}
        LE14["장애물 해소 제한 대기<br/>파일: safety_monitor.py<br/>PATH_BLOCKED<br/>재시도 횟수는 소모하지 않음"]
        LE15["재시도 증가 후 접근 반대로 0.3 m 이동<br/>파일: docking_controller.py<br/>TF2 + 충돌 검사; retry_count:uint8<br/>이동 중에도 안전 조건 지속 검사"]
        LE16["찬 상자 배출 → 빈 상자 수령·고정<br/>파일: conveyor_controller.py<br/>Action: ControlConveyor.action<br/>UNLOAD_FULL → LOAD_EMPTY; 센서 단계 확인"]
        LE17{"각 단계 인계 센서·상자 ID 정상?"}
        LE18{"안전한 잼 복구 가능?<br/>부분 인계 상태 확인·최대 1회"}
        LE19["벨트 정지 후 제한 역회전·재검증<br/>파일: conveyor_controller.py<br/>기존 제안: 최대 1초, 실험 전 기본 비활성"]
        LE20{"빈 상자 존재·잠금·벨트 정지 확인?"}
        LE21["도킹 해제·안전 구역 이탈 후 자원 반환<br/>파일: docking_controller.py, station_manager.py<br/>ReserveStation.srv; RELEASE"]
        LE22[/"수확 로봇 최신 위치·복귀 슬롯 수신<br/>파일: formation_controller.py<br/>Topic: /harvest/odom + TF2<br/>nav_msgs/Odometry → PoseStamped"/]
        LE23["A는 전방에서, B는 후방에서 복귀<br/>파일: formation_controller.py<br/>상대 목표 갱신 + 구간 예약<br/>수확 로봇과 복귀 접근 시간 조정"]
        LE24{"대형 위치·정지·상자 고정·통신 정상?"}
        LE25["제한 횟수 복귀 재계획<br/>RETURN_FAILED / TRAFFIC_CONFLICT"]
        LE5 -- "Yes" --> LE7 --> LE8
        LE8 -- "No" --> LE9
        LE9 -- "기한 내 재확인" --> LE8
        LE8 -- "Yes" --> LE10 --> LE11
        LE11 -- "No" --> LE12
        LE12 -- "Yes" --> LE13
        LE13 -- "No" --> LE14
        LE14 -- "기한 내 전체 재검증" --> LE12
        LE13 -- "Yes" --> LE15 --> LE10
        LE11 -- "Yes" --> LE16 --> LE17
        LE17 -- "No" --> LE18
        LE18 -- "Yes" --> LE19
        LE19 -- "원장 기준 미완료 단계만 계속" --> LE16
        LE17 -- "Yes" --> LE20
        LE20 -- "Yes" --> LE21 --> LE22 --> LE23 --> LE24
        LE24 -- "No" --> LE25
        LE25 -- "허용 횟수 내" --> LE22
    end
    subgraph LE_OUT["4. 피드백 및 결과 송신 (Outbound)"]
        LE26[/"진행 상태·작업 이벤트 발행<br/>파일: transport_controller.py<br/>Action Feedback + /farm/task_status<br/>TaskStatus.msg; current_state:string, progress_ratio:float32"/]
        LE27[/"READY 및 교환 성공 결과<br/>파일: transport_controller.py<br/>Action Result + /farm/exchange_result<br/>ExchangeResult.msg; success=true, new_crate_id:string"/]
        LE28["안전 정지·부분 인계 상태 보존<br/>파일: exception_handler.py<br/>주행·벨트 금지, 필요한 자원 잠금 유지"]
        LE29[/"실패·취소 결과 및 오류 발행<br/>ExchangeResult.msg, ErrorLog.msg<br/>success=false; status, error_code:string<br/>DB 영속 큐로 전달"/]
        LE7 -. "이동 중" .-> LE26
        LE10 -. "도킹 중" .-> LE26
        LE16 -. "인계 중" .-> LE26
        LE23 -. "복귀 중" .-> LE26
        LE24 -- "Yes" --> LE27
        LE12 -- "No" --> LE28
        LE14 -- "대기 기한 초과" --> LE28
        LE18 -- "No 또는 복구 소진" --> LE28
        LE20 -- "No" --> LE28
        LE3 -- "기한 초과" --> LE28
        LE6 -- "기한 초과" --> LE28
        LE9 -- "기한 초과" --> LE28
        LE25 -- "횟수 소진" --> LE28
        LE28 --> LE29
    end
    classDef input fill:#D3F9D8,stroke:#2F9E44,stroke-width:2px,color:#123D1E;
    classDef output fill:#E5DBFF,stroke:#7048E8,stroke-width:2px,color:#2B1A66;
    classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
    classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
    classDef exception fill:#FFD8A8,stroke:#E8590C,stroke-width:2px,color:#5C2400;
    class LE0,LE1,LE22 input
    style LE_IN fill:#f8fafc,stroke:#94a3b8
    style LE_VAL fill:#f8fafc,stroke:#94a3b8
    style LE_PROC fill:#f8fafc,stroke:#94a3b8
    style LE_OUT fill:#f8fafc,stroke:#94a3b8
    class LE26,LE27,LE29 output
    class LE4,LE7,LE10,LE15,LE16,LE21,LE23 process
    class LE2,LE5,LE8,LE11,LE12,LE13,LE17,LE18,LE20,LE24 decision
    class LE3,LE6,LE9,LE14,LE19,LE25,LE28 exception
```

`READY`는 단순히 빈 상자를 받았다는 뜻이 아니라 **복귀·대형·정지·고정까지 완료된 상태**입니다. 상자 교환 중인 로봇과 나머지 로봇의 수확은 병행할 수 있지만, 같은 구간·스테이션·로봇암 실행권은 공유 예약으로 보호합니다.

##### 작업 결과 및 상태의 DB 저장

```mermaid
flowchart TD
    subgraph LD_IN["1. 데이터 수신 및 요청 (Inbound)"]
        LD0[/"생산자가 이벤트를 로컬 디스크에 먼저 기록<br/>파일: event_buffer.py<br/>형식: SQLite outbox; event_id:string + 직렬화 데이터<br/>Topic 송신은 저장 후 수행"/]
        LD1[/"ROS 2 결과·상태·오류 수신<br/>파일: db_node.py<br/>PlaceResult.msg, ExchangeResult.msg, TaskStatus.msg<br/>RobotStatus.msg, CrateStatus.msg, ErrorLog.msg, CutDone.msg"/]
        LD0 --> LD1
    end
    subgraph LD_VAL["2. 데이터 검증 및 통신 예외 (Validation)"]
        LD2["수신 이벤트 영속 inbox 기록·파싱<br/>파일: event_buffer.py, data_validator.py<br/>SQLite + schema_version·ID·범위·상태 검사"]
        LD3{"필수 항목·형식·의미 정상?"}
        LD4["원문을 격리 큐에 보존<br/>파일: event_buffer.py<br/>INVALID_DATA_FORMAT / UNSUPPORTED_SCHEMA<br/>성공 ACK 금지, 오류 재귀 발행 금지"]
        LD1 --> LD2 --> LD3
        LD3 -- "No" --> LD4
    end
    subgraph LD_PROC["3. DB 처리 및 일관성 보장 (Processing)"]
        LD5["MongoDB 트랜잭션 시작 (replica set)<br/>파일: db_manager.py<br/>컬렉션 validator·unique index (6장)"]
        LD6{"event_id가 이미 COMMIT되었나?"}
        LD7["기존 결과·payload_hash 대조<br/>동일 재전송이면 변경하지 않음<br/>서로 다른 내용이면 충돌 격리"]
        LD8{"이벤트 유형?"}
        LD9["수확·적재 / 상자 교환 결과 저장<br/>harvest_results, exchange_missions<br/>관련 상자·슬롯·로봇 스냅샷 적용"]
        LD10["로봇·상자·작업·오류·절단 상태 저장<br/>robots, crates, work_items, error_logs, harvest_logs<br/>버전 확인 후 스냅샷·절단 결과 적용"]
        LD11["제약조건·수량·상태 전이 검사<br/>파일: data_validator.py, db_manager.py<br/>processed_events도 같은 트랜잭션에 기록"]
        LD12{"COMMIT 성공?"}
        LD13["abortTransaction(ROLLBACK) 또는 COMMIT 여부 재조회<br/>파일: db_manager.py<br/>연결·ACK 유실은 결과 불명으로 처리"]
        LD14{"일시적 오류인가?"}
        LD15["로컬 큐 유지·지수 백오프 재시도<br/>파일: event_buffer.py<br/>동일 event_id 사용; 로봇 동작은 재실행하지 않음"]
        LD3 -- "Yes" --> LD5 --> LD6
        LD6 -- "Yes" --> LD7
        LD6 -- "No" --> LD8
        LD8 -- "적재·교환" --> LD9 --> LD11
        LD8 -- "상태·오류·절단" --> LD10 --> LD11
        LD11 --> LD12
        LD12 -- "No 또는 불명" --> LD13 --> LD14
        LD14 -- "Yes" --> LD15 --> LD5
        LD14 -- "No, 의미·제약 오류" --> LD4
        LD7 -- "내용 충돌" --> LD4
    end
    subgraph LD_OUT["4. 피드백 및 결과 송신 (Outbound)"]
        LD16[/"COMMIT 확인 후 저장 완료 ACK<br/>파일: db_node.py<br/>Topic: /db/save_result; SaveResult.msg<br/>event_id:string, saved=true"/]
        LD17["생산자 outbox·수신 inbox 정리<br/>파일: event_buffer.py<br/>중앙 DB COMMIT 확인된 이벤트만 삭제"]
        LD18[/"조회·모니터링 데이터 제공<br/>작업 성공 여부·품질·로봇 상태·상자 수량·오류<br/>조회 결과는 제어 명령으로 사용하지 않음"/]
        LD19[/"격리 결과 ACK / 운영 검토 요청<br/>SaveResult.msg; saved=false, quarantined=true<br/>생산자도 원문을 격리 보존"/]
        LD12 -- "Yes" --> LD16
        LD7 -- "동일 내용" --> LD16
        LD16 --> LD17 --> LD18
        LD4 --> LD19
    end
    classDef input fill:#D3F9D8,stroke:#2F9E44,stroke-width:2px,color:#123D1E;
    classDef output fill:#E5DBFF,stroke:#7048E8,stroke-width:2px,color:#2B1A66;
    classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
    classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
    classDef exception fill:#FFD8A8,stroke:#E8590C,stroke-width:2px,color:#5C2400;
    class LD1 input
    style LD_IN fill:#f8fafc,stroke:#94a3b8
    style LD_VAL fill:#f8fafc,stroke:#94a3b8
    style LD_PROC fill:#f8fafc,stroke:#94a3b8
    style LD_OUT fill:#f8fafc,stroke:#94a3b8
    class LD16,LD18,LD19 output
    class LD0,LD2,LD5,LD9,LD10,LD11,LD17 process
    class LD3,LD6,LD8,LD12,LD14 decision
    class LD4,LD7,LD13,LD15 exception
```

생산자 outbox와 수신 inbox를 모두 두는 이유는 DB 노드가 중단된 동안의 이벤트도 보존하기 위해서입니다. ROS 2의 `Reliable`만으로 프로세스 재시작 후 업무 이벤트 복구를 대체하지 않습니다. ACK가 유실되면 생산자는 **같은 이벤트만 재전송**합니다.

#### 4.4.3 예외 처리 및 복구

##### 재도킹 가능 여부의 판단

재도킹은 **도킹 오차가 허용 범위를 벗어났고 아직 상자 인계를 시작하지 않은 상태**에서만 검사합니다. 아래 조건을 모두 만족해야 합니다.

| 항목 | 조건 | 입력 / 담당 파일 |
| :--- | :--- | :--- |
| 재시도 횟수 | `retry_count < max_redock_retries` | `uint8`; `docking_controller.py` |
| 오차 측정 유효 | `measurement_valid=true`, 오차 유한값, 측정·TF 최신 | `DockingStatus.msg`, TF2 |
| 후퇴 공간 | 이동체 전체의 접근 반대 방향 경로가 비어 있음 | `rear_clear:bool`, LaserScan/Isaac Raycast; `safety_monitor.py` |
| 검사 거리 | `checked_retreat_distance_m >= retreat_distance_m` | `float32`; 센서 유효 범위 부족이면 불허 |
| 후퇴 구간 권한 | 자신의 경로 예약이 유효함 | `retreat_path_reserved:bool`, `ReservePath.srv` |
| 로봇 정상 | 구동·제어·위치 추정 정상, `estop_active=false` | `RobotStatus.msg`, `DockingStatus.msg` |
| 상자 고정 | `crate_locked=true` | 최신 `ConveyorStatus.msg`; 인계 전 찬 상자 기준 |
| 컨베이어 정지 | `stopped=true` | 최신 `ConveyorStatus.msg`; 명령 0만으로 대체하지 않음 |
| 인계 미시작 | `transfer_in_progress=false`, 양측에 걸친 상자 없음 | `transfer_phase`, 위치 센서 조합 |
| 통신 정상 | 센서·제어 응답 정상, 모든 필수 입력의 age가 설정값 이내 | `comm_ok` 및 노드 수신 감시 |
| 이동 허가 | 암 이탈, 해당 로봇의 적재 주행 잠금 해제, 다른 로봇과 충돌 없음 | 최신 안전 상태·주행 인터록 |

```python
def can_redock(s, p):
    # s는 최신 입력을 같은 제어 주기로 검증한 집계 상태이다.
    return (
        s.retry_count < p.max_redock_retries
        and s.measurement_valid
        and s.all_inputs_fresh
        and s.rear_clear
        and s.checked_retreat_distance_m >= p.retreat_distance_m
        and s.retreat_path_reserved
        and s.robot_healthy
        and not s.estop_active
        and s.crate_locked
        and s.conveyor_stopped
        and not s.transfer_started
        and not s.partial_transfer
        and s.comm_ok
        and s.arm_clear
        and not s.motion_locked
    )
```

여기서 `s`는 ROS 원본 메시지 자체가 아니라 `safety_monitor.py`가 만든 내부 집계 구조입니다. `can_redock=true`는 한 시점의 허가이므로 **후퇴 중에도 계속 검사**합니다. 조건이 깨지면 정지하며, 재도킹 검사를 통과했다는 이유로 상자 잠금을 해제하지 않습니다.

**재시도 카운트**: 최초 도킹은 0, 안전 확인 후 실제 후퇴·재접근을 시작할 때 1 증가합니다. 초기 설계값 3은 **최초 도킹 1회 + 재시도 최대 3회 = 총 최대 4회 접근**을 뜻합니다. 장애물 대기는 횟수를 소비하지 않지만 별도 대기 제한이 있습니다. 작업·스테이션별 카운터를 사용하고 프로세스 재시작으로 초기화하지 않습니다.

**일시 장애물과 위험 상태의 구분**: 후퇴 공간만 막힌 경우 정지 후 제한 시간 대기하고 모든 조건을 다시 검사합니다. 비상 정지·상자 고정 불량·센서 유실·부분 인계·재시도 소진이면 재도킹을 수행하지 않습니다. 인계 중 오류는 컨베이어 복구 절차로 보내며, 상자를 끌고 0.3 m 후퇴하지 않습니다.

##### 초기 설계 파라미터와 미확정 항목

| 파라미터 | 기존 대화의 초기값 / 본 문서 처리 | 확정 수준 |
| :--- | :--- | :--- |
| 절단 후 후퇴 거리 | `0.12 m`, 절단 접근 반대 방향 | 설계값; 작업공간·충돌 검증 필요 |
| 도킹 X/Y 오차 | 각각 절댓값 `<= 0.003 m` | 설계값; 센서 분해능·구조물 유격 검증 필요 |
| 도킹 yaw 오차 | 절댓값 `<= 0.5° ≈ 0.008727 rad` | 설계값; 목표 자세와 동일 기준 사용 |
| 재도킹 후퇴 거리 | `0.30 m`, 도킹 접근 반대 방향 | 설계값; 고정적인 차체 후진 명령이 아님 |
| 최대 재도킹 재시도 | `3회` | 설계값; 총 접근 4회 정의를 팀과 확인 |
| 잼 복구 | 기존 대화: 역회전 최대 `1초`, `1회` | 검증 전 기본 비활성; 안전한 부분 인계 조건부터 검증 |
| 정지 속도·각속도·유지시간 | **추후 확정** | `stopped` 판정에 필요 |
| 센서·TF 신선도, 통신 타임아웃 | **추후 확정** | 시간축·발행 주기와 함께 설정 |
| 장애물·스테이션·빈 상자·현재 딸기 대기 제한 | **추후 확정** | 무한 대기 금지; 기한 초과 시 안전 복구 |
| 구간·슬롯·스테이션 예약 기간 및 갱신 주기 | **추후 확정** | 자원 서버 단조 시계로 판정 |
| 적재 재계획 횟수·복귀 재계획 횟수 | **추후 확정** | 재도킹·줄기 재접근 카운터와 분리 |
| 손상 판단 기준·센서 유효 범위 | **추후 확정** | 접촉력·낙하 높이를 수집하되 기준 미확정 시 `UNKNOWN` |
| A/B 대형 오프셋·도킹 속도·컨베이어 속도 | **추후 확정** | 실제 맵·로봇·상자 치수로 검증 |

위 수치는 동작 조건의 초기 제안이며 **평가지표 목표값이 아닙니다**. 미확정 파라미터는 운영 설정에서 필수값으로 취급하고, 설정·검증 전 관련 자동 동작을 활성화하지 않습니다. 최대 재도킹 횟수를 변경할 때에는 DB validator(6장)와 메시지·운영 설정을 함께 변경합니다.

##### 주요 오류 및 대응

| 오류 코드 / 상황 | 즉시 처리 | 복구 및 결과 기록 |
| :--- | :--- | :--- |
| `COMM_TIMEOUT`, `TF_INVALID` | 주행·암 신규 진입 금지, 현재 동작 안전 정지 | 최신 센서·TF·실물 상태를 다시 확인. 오래된 READY 재사용 금지 |
| `HOLDING_UNCONFIRMED` | 절단 딸기 파지 상태 확인, 그리퍼 명령 유지 | 파지 확인 불가 시 적재하지 않음. 제한 대기 후 수동/안전 회수 |
| `NO_AVAILABLE_ROBOT`, `WAIT_CRATE` | 다음 절단 금지, 현재 딸기 안전 유지 | 다른 로봇 READY 수신 시 재평가; 대기 기한 초과 시 작업 실패·회수 |
| `RESERVATION_FAILED` | 암 접근 금지 | 획득한 자원을 보상 정리. 암이 구역 안이면 주행 잠금 해제 금지 |
| `MOTION_LOCKED`, `ARM_CLEARANCE_FAILED` | 해당 적재 로봇 주행 금지 | 암 위치·동작 종료·정지 확인 후 소유자만 해제 |
| `ARM_IK_FAILED` | 딸기 파지 유지, 가능한 안전 자세에서 정지 | 허용 횟수 내 충돌 없는 재계획. 생성 실패를 실행 성공으로 처리하지 않음 |
| `BERRY_DROPPED` | 손실 위치 확인, 위험 구역 접근 금지 | 상자 밖임이 확인되면 손실 기록; 예약 슬롯은 비어 있음 확인 후 해제 |
| `PLACEMENT_UNCERTAIN` | 슬롯·딸기·상자 이동 상태 보존 | 슬롯 `QUARANTINED`, 수량 추정 금지. 재관측·운영 확인으로 해소 |
| `BERRY_DAMAGED` | 물리 점유는 유지 | 손상 수량·품질 이벤트 기록. 손상 딸기를 빈 슬롯처럼 재사용하지 않음 |
| `PATH_BLOCKED`, `TRAFFIC_CONFLICT` | 지정 안전 위치에서 정지 | 구간 권한 갱신·재계획, 제한 대기. 점유 구간을 만료만으로 타 로봇에 양도 금지 |
| `WAIT_STATION`, `EMPTY_CRATE_NONE` | 대기 위치 정지, 찬 상자 배출 전 확인 | 스테이션·빈 상자를 함께 예약하고 재검증 |
| `DOCKING_RETRY_EXCEEDED` | 재도킹 중단·정지 | 접근 횟수·최종 오차·센서 상태 기록, 운영 복구 요청 |
| `DOCKING_UNSAFE` | 후퇴·컨베이어 실행 금지 | 로봇·고정·통신·비상 정지·부분 인계를 확인한 후 복구 |
| `CONVEYOR_JAM`, `CRATE_LOCK_FAILED` | 양측 벨트 정지, 주행 금지, 도킹 유지 | 안전 확인된 경우만 1회 복구. 실패·부분 인계면 권한 보존 후 수동 복구 |
| `RETURN_FAILED` | 로봇 정지, 상태는 READY로 바꾸지 않음 | 최신 수확 로봇 위치로 제한 재계획. 실패 시 빈 상자 보유 상태도 기록 |
| `INVALID_DATA_FORMAT`, `UNSUPPORTED_SCHEMA` | DB 업무 반영 중단 | 원문 격리, 실패 ACK, 형식 수정 후 명시적 재처리 |
| `EVENT_ID_CONFLICT`, `DATA_INCONSISTENCY` | 해당 트랜잭션 ROLLBACK | 충돌 원문·작업·상자·슬롯 확인; 같은 이벤트 무한 재시도 금지 |
| `DB_CONNECTION_FAILED` | 로컬 큐 유지 | 같은 event_id로 백오프 재전송. 투하·컨베이어 동작 재실행 금지 |
| `LOCAL_STORAGE_FAILED`, `EVENT_QUEUE_FULL` | 새 수확·교환 시작 차단 | 진행 중 동작 안전 마무리, 저장 공간 복구 후 영속 이벤트 확인 |
| `ESTOP_ACTIVE`, 취소, 노드 재시작 | 하드웨어/제어 안전 정지, 필요한 잠금 유지 | 실행 단계·상자 ID·부분 인계·암 위치 재조정 후 재개. 단순 재기동으로 READY 금지 |

##### 팀과 합의할 연동 항목

| 우선 합의 대상 | 제안 및 이유 |
| :--- | :--- |
| `HarvestStem`의 종료 경계 | 절단 결과에서 종료하고 적재는 상위 조정기가 호출하여 투하 중복 실행 방지 |
| `MoveBasket` A/B 선택 | 단일 프로세스 컨텍스트 호환안을 우선 검토. 분산 배치 시 별도 V2 Action에 대상·예약·Pose를 명시 |
| 서버 배치·암 실행권 | 문혁 파트(4.3)의 Motion/Robot Ctrl 역할을 실제 노드에 대응시키고, 모든 모션 실행 경로의 배타 실행을 보장 |
| 후방 B 도달 가능성 | M0609 도달 범위·상자 높이·장착 구조·케이블 간섭·충돌 모델로 검증 후 후방 적재 허용 |
| 플랫폼·주행 계약 | A/B가 MiR250인지 확정하고 공급사 API/도킹 기능을 확인. 시뮬레이션 Twist와 실기 미션 제어를 별도 매핑 |
| 적재·수확 성공 정의 | 절단·물리 적재·품질을 따로 저장. 팀 KPI 집계에서 손상·UNKNOWN·취소를 어떻게 다룰지는 추후 확정 |
| DB 최종 작성자 | `harvest_logs` 최종 성공은 적재 결과 이후 한 경로에서 갱신; 기존 로그 필드·복구 관절 정보 보존 |
| 재도킹·잼 복구 수치 | 3 mm·0.5°·0.3 m·3회는 초기값. 센서/구조물/맵 검증 후 승인된 설정으로 관리 |

### 4.5 공통 — 캘리브레이션, 모델 학습, 성능 평가 (⚠ 담당 미정)

원본: 이 파일 v2의 L0(사전 캘리브레이션), L7(학습 데이터 및 모델 관리), L8(성능 평가). 담당 파트가 정해지지 않았다(9장). L7은 MongoDB·GridFS 기준으로 바꾸고(D11·D12), 4단계 원거리 모델과 7단계 상세 모델을 따로 관리한다(D4).

```mermaid
flowchart TD
  subgraph CAL["캘리브레이션 (작업 전 1회)"]
    CAL1["Hand-eye 데이터 수집<br/>────────────<br/>파일: calibration/collect_handeye.py<br/>입력: ChArUco 보드 영상, 촬영 시점 TCP pose<br/>형식: sensor_msgs/Image + 관절각·TCP pose, 15~25쌍<br/>알고리즘: 보드 pose 추정 solvePnP<br/>통신: ROS 2 Image Topic + /dsr01/system/get_current_pose Service<br/>평가지표: 유효 샘플 수, 보드 검출률, 자세 다양성<br/>DB: calib_sample_id, image_file_id (GridFS), tcp_pose, board_pose<br/>예외: 보드 미검출 또는 자세 다양성 부족 → 자세 추가 수집"]
    CAL2["Hand-eye 계산 (병행)<br/>────────────<br/>파일: calibration/solve_handeye.py<br/>입력: T_base_tcp, T_cam_board 쌍<br/>형식: 4x4 matrix YAML → /tf_static (m0609_tcp → camera_color_optical_frame)<br/>알고리즘: AX=XB, Tsai · Park · Daniilidis 병행 → 잔차 최소 방법 채택<br/>통신: 파일 로딩 + tf2 static broadcaster<br/>평가지표: translation RMSE(mm), rotation error(deg), 방법 간 편차(mm)<br/>DB: calibration_id, method, T_tcp_cam, rmse, created_at<br/>예외: 방법 간 편차 3 mm 초과 → 재수집"]
    CAL3{"⭐ CP1 캘리브레이션 검증<br/>────────────<br/>파일: calibration/validate_extrinsics.py<br/>입력: 기준점 실측 위치, 카메라 추정 위치<br/>형식: 4x4 matrix YAML + 기준점 CSV<br/>알고리즘: 기준점 재투영 잔차 계산<br/>통신: 파일 로딩<br/>평가지표: 기준점 오차 ≤ 2 mm (제안값)<br/>DB: calibration_id, residual_mm, valid<br/>예외: 기준 초과 → 재캘리브레이션"}
    CAL4["재캘리브레이션<br/>────────────<br/>파일: calibration/recovery.py<br/>입력: 실패 calibration_id, 잔차<br/>형식: error_code + 잔차 리포트 JSON<br/>알고리즘: 잔차 큰 샘플 제거 후 재계산, 2회 실패 시 재수집<br/>통신: 진단 Topic /calibration/status<br/>평가지표: 복구 성공률<br/>DB: calibration_id, retry_count, recovery_result<br/>예외: 반복 실패 → 작업 시작 금지, 운영자 알림"]
  end

  subgraph TR["학습 데이터 및 모델 관리 (MongoDB + GridFS)"]
    TR0["원천 데이터 연결<br/>────────────<br/>파일: data_pipeline/collect_raw.py<br/>입력: capture · detection 컬렉션, GridFS 이미지, 4단계 detection_events<br/>형식: train_images 도큐먼트 (GridFS file_id 참조, 복사하지 않음)<br/>알고리즘: 저신뢰도·실패·SKIPPED 샘플 우선 수집<br/>통신: MongoDB 드라이버<br/>평가지표: 수집량, 클래스 분포<br/>DB: train_images (sample_id, file_id, capture_id, source, model_target=FAR/DETAIL)<br/>예외: 참조 file_id 없음 → 제외 기록"]
    TR1["데이터 정제<br/>────────────<br/>파일: data_pipeline/clean_dataset.py<br/>입력: train_images + GridFS 파일<br/>형식: 도큐먼트 + 이미지 바이트<br/>알고리즘: sha256 중복 검사, 누락·손상 검사<br/>통신: MongoDB 드라이버<br/>평가지표: 누락률, 중복률, 손상률<br/>DB: train_images.status (OK / DUPLICATE / CORRUPT)<br/>예외: 파일 손상 → status=CORRUPT, 재수집 대상"]
    TR2["라벨링 검증<br/>────────────<br/>파일: annotation/validate_labels.py<br/>입력: annotations 컬렉션<br/>형식: bbox + 줄기 keypoint + mask file_id (COCO 구조와 같은 필드), 내보내기 시 YOLO TXT<br/>알고리즘: bbox 범위, class ID, keypoint 순서 검증<br/>통신: MongoDB 드라이버<br/>평가지표: 라벨 오류율, 클래스 분포<br/>DB: annotations (sample_id, class_id, bbox, keypoints, mask_file_id, annotator, reviewed)<br/>예외: 잘못된 라벨 → reviewed=false, 검수 대기"]
    TR3["데이터셋 분할<br/>────────────<br/>파일: data_pipeline/split_dataset.py<br/>입력: train_images + annotations<br/>형식: dataset_versions 도큐먼트 (split별 sample_id 목록)<br/>알고리즘: 구역·날짜 기준 분리 (누수 방지), 모델별(FAR / DETAIL / STEM) 데이터셋 분리<br/>통신: MongoDB 드라이버<br/>평가지표: 분할 비율, 클래스 편향<br/>DB: dataset_versions (dataset_version, model_target, split, sample_ids)<br/>예외: 표본 부족 → 학습 중단 경고"]
    TR4["모델 학습 (모델별)<br/>────────────<br/>파일: training/train_far_detector.py, training/train_detector.py, training/train_stem.py<br/>입력: dataset_version, config.yaml<br/>형식: PyTorch Dataset (GridFS에서 스트리밍)<br/>알고리즘: 4단계 원거리 모델(YOLOv8n/s 또는 RT-DETR), 7단계 상세 탐지(YOLO · Faster R-CNN), 줄기 keypoint · segmentation 각각 학습<br/>통신: GPU 학습 프로세스<br/>평가지표: loss, mAP@0.5, keypoint error<br/>DB: training_runs (run_id, model_target, epoch, loss, hyperparameters, checkpoint_file_id)<br/>예외: OOM 또는 NaN → batch 축소, 체크포인트 복구"]
    TR5{"모델 평가 기준 통과?<br/>────────────<br/>파일: evaluation/evaluate_detector.py<br/>입력: 검증 split, 정답 라벨, checkpoint<br/>형식: COCO metrics JSON<br/>알고리즘: IoU 매칭, PR curve, confusion matrix, keypoint PCK<br/>통신: 학습 파이프라인 내부 호출<br/>평가지표: mAP, precision, recall, F1, 클래스별 AP, PCK<br/>DB: model_registry.metrics<br/>예외: 기준 미달 → 배포 차단, 재학습"}
    TR6["모델 등록 / 배포<br/>────────────<br/>파일: model_registry/register_model.py<br/>입력: checkpoint + 평가 결과<br/>형식: .pt / .onnx (GridFS) + model_registry 도큐먼트<br/>알고리즘: 성능 기준 확인, 버전 승인, model_target별 활성 버전 1개<br/>통신: MongoDB 드라이버<br/>평가지표: 배포 성공률, 로딩 시간, 모델 크기<br/>DB: model_registry (model_version, model_target, artifact_file_id, sha256, metrics, approved)<br/>예외: 로딩 실패 → 이전 버전 롤백"]
  end

  subgraph EV["성능 평가"]
    EV1["성능 / 로그 평가<br/>────────────<br/>파일: analytics/evaluate_pipeline.py<br/>입력: 탐지 로그, 좌표, 로봇 결과, 적재 결과, timestamps<br/>형식: MongoDB aggregation → JSON/CSV report<br/>알고리즘: 집계, 분포, 추세 분석, 손상률(6.3) 집계<br/>통신: MongoDB 조회 / 배치 분석<br/>평가지표: mAP, 파지점 3D RMSE, 정지 오차, latency, pick success, cycle time, 손상률<br/>DB: metrics (metric_name, metric_value, period, model_version)<br/>예외: 로그 누락 또는 시간 불일치 → 평가 제외, 품질 경고"]
  end

  CAL1 -->|샘플 쌍| CAL2
  CAL2 -->|T_tcp_cam| CAL3
  CAL3 -->|아니오| CAL4
  CAL4 -->|재계산 / 재수집| CAL1
  CAL3 -->|통과: /tf_static| CALOK(["작업 시작 허용 (1단계)"])

  TR0 --> TR1 --> TR2 --> TR3 --> TR4 --> TR5
  TR5 -->|통과| TR6
  TR5 -->|미달: 재학습| TR4
  TR6 -.->|FAR 모델| DEP4(["4단계 strawberry_detector_node.py"])
  TR6 -.->|DETAIL 모델| DEP7(["7단계 호태식 perception"])
  TR6 -.->|STEM 모델 ⚠| DEP8(["8·10단계 문혁 stem_tracker.py"])
  TR6 -.-> EV1

  classDef input fill:#D3F9D8,stroke:#2F9E44,stroke-width:2px,color:#123D1E;
  classDef output fill:#E5DBFF,stroke:#7048E8,stroke-width:2px,color:#2B1A66;
  classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
  classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
  classDef exception fill:#FFD8A8,stroke:#E8590C,stroke-width:2px,color:#5C2400;
  classDef cp stroke:#C92A2A,stroke-width:4px;
  class CAL1,TR0 input;
  class TR6,EV1,CALOK,DEP4,DEP7,DEP8 output;
  class CAL2,TR1,TR2,TR3,TR4 process;
  class CAL3,TR5 decision;
  class CAL4 exception;
  class CAL3 cp;
```

- CP1을 통과한 Hand-eye만 `/tf_static`으로 발행하며, 호태식 H4가 이것을 쓴다.
- `model_target` 값: `FAR`(4단계 원거리), `DETAIL`(7단계 상세 탐지), `STEM`(줄기, D13 이후 문혁 `stem_tracker.py`가 사용 — ⚠ 문혁 YOLO11n을 이 파이프라인으로 학습할지 합의).

---

## 5. 인터페이스 정의 (`strawberry_msgs`)

### 5.1 채널 요약표

`<r>`은 `robot_a` 또는 `robot_b`. Topic 방향은 Publisher → Subscriber, Service·Action 방향은 Client → Server.

| 단계 | 구분 | 채널 | 타입 | 방향 | 담당 |
|---|---|---|---|---|---|
| 1 | Topic | `/sim/ready` | `std_msgs/msg/Bool` | `sim_launch.py` → 전체 | 태원 |
| 2 | Action | `/navigate_through_poses` | `nav2_msgs/action/NavigateThroughPoses` | `nav2_patrol_node.py` → Nav2 | 태원 |
| 2 | Topic | `/cmd_vel`, `/odom`, `/scan`, `/tf` | `Twist`, `Odometry`, `LaserScan`, `TFMessage` | Nav2 ↔ 베이스 | 태원 |
| 2 | Service | `/nav/resume_patrol` ⚠ | `std_srvs/srv/Trigger` | `ros_main_node.py` → `nav2_patrol_node.py` | 태원 서버 / 문혁 호출 |
| 3 | Topic | `/zone/active` | `std_msgs/msg/Bool` | `zone_camera_bridge.py` → 전체 | 태원 |
| 3 | Topic | `/camera/color/image_raw`, `/camera/depth/image_raw` (32FC1) | `sensor_msgs/msg/Image` | 카메라 → 4단계 | 태원 |
| 3 | Service | `/dsr01/motion/move_joint` (Scan Pose) | `dsr_msgs2/srv/MoveJoint` | `zone_camera_bridge.py` → 두산 드라이버 | 태원 ⚠ 실행권 |
| 4 | Topic | `/vision/strawberry_detected` | `std_msgs/msg/Bool` | `strawberry_detector_node.py` → `nav2_patrol_node.py` | 태원 |
| 4 | Topic | `/vision/strawberry_1st_det` | `vision_msgs/msg/Detection2DArray` | `strawberry_detector_node.py` → DB | 태원 |
| 5→6 | Topic | `/robot/world_pose` | `geometry_msgs/msg/PoseStamped` | `nav2_patrol_node.py` → `ros_main_node.py`, `perception/world_reference.py` | 태원 |
| 7 | Topic | `/rgb` (rgb8), `/depth` (32FC1, m), `/camera_info` — 시뮬레이션 씬 (실기: `/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw` 16UC1, `/camera/color/camera_info`) | `Image`, `CameraInfo` | Isaac Sim `camera_graph` → 호태식 | 호태식 |
| 7 | Service | `/vision/get_grasp_point` | `strawberry_msgs/srv/GetGraspPoint` | `ros_main_node.py` → `perception/grasp_point_server.py` | 호태식 서버 |
| 7 | Topic | `/perception/detections`, `/perception/status` | `Detection2DArray`, `DiagnosticArray` | 호태식 내부·진단 | 호태식 |
| 8 | Service | `/tf_route/plan_approach` | `strawberry_msgs/srv/PlanApproach` | `ros_main_node.py` → `tf_route_node.py` | 문혁 |
| 8~10 | Action | `/motion/harvest_stem` | `strawberry_msgs/action/HarvestStem` | `ros_main_node.py` → `strawberry_motion_node.py` | 문혁 |
| 8 | Action | `/motion/approach_target`, `/motion/linear_insert` | 내부 Action | `strawberry_motion_node.py` 내부 | 문혁 |
| 8, 10 | Service | `/vision/check_stem_bbox` | `strawberry_msgs/srv/CheckStemBBox` | `strawberry_motion_node.py` → `stem_tracker.py` | 문혁 |
| 9~10 | Service | `/gripper/cut_and_shake` | `strawberry_msgs/srv/GripCutShake` | `strawberry_motion_node.py` → `gripper_cutter_ctrl.py` | 문혁 |
| 10→11 | Topic | `/harvest/cut_done` | `strawberry_msgs/msg/CutDone` | `ros_main_node.py` → `fleet_manager.py`, `db_node.py` | 문혁 |
| 11 | Action | `/harvest/place_berry` | `strawberry_msgs/action/PlaceBerry` | `fleet_manager.py` → `place_controller.py` | 민관 |
| 11~12 | Action | `/motion/move_to_basket` | `strawberry_msgs/action/MoveBasket` | `place_controller.py` → `robot_control_adapter.py` | 민관 |
| 12 | Action | `/<r>/exchange_crate` | `strawberry_msgs/action/ExchangeCrate` | `fleet_manager.py` → `transport_controller.py` | 민관 |
| 12 | Topic | `/<r>/status` | `strawberry_msgs/msg/RobotStatus` | `transport_controller.py` → `fleet_manager.py`, `safety_monitor.py`, `db_node.py` | 민관 |
| 12 | Topic | `/<r>/crate_status` | `strawberry_msgs/msg/CrateStatus` | `slot_manager.py` → `fleet_manager.py`, `db_node.py` | 민관 |
| 12 | Topic | `/<r>/docking_status` | `strawberry_msgs/msg/DockingStatus` | `docking_controller.py` → `transport_controller.py`, `safety_monitor.py` | 민관 |
| 12 | Topic | `/<r>/conveyor_status` | `strawberry_msgs/msg/ConveyorStatus` | `conveyor_controller.py` → `transport_controller.py`, `docking_controller.py` | 민관 |
| 12 | Topic | `/harvest/place_result` | `strawberry_msgs/msg/PlaceResult` | `place_controller.py` → `fleet_manager.py`, `ros_main_node.py`, `db_node.py` | 민관 |
| 12 | Topic | `/farm/exchange_result` | `strawberry_msgs/msg/ExchangeResult` | `transport_controller.py` → `fleet_manager.py`, `db_node.py` | 민관 |
| 12 | Topic | `/farm/task_status` | `strawberry_msgs/msg/TaskStatus` | 각 작업 조정기 → `db_node.py` | 민관 |
| 12→다음 | Topic | `/farm/harvest_ready` | `strawberry_msgs/msg/HarvestReady` | `fleet_manager.py` → `ros_main_node.py` | 민관 |
| 전체 | Topic | `/farm/errors` | `strawberry_msgs/msg/ErrorLog` | `exception_handler.py` → `fleet_manager.py`, `db_node.py` | 민관 |
| 전체 | Topic | `/db/save_result` | `strawberry_msgs/msg/SaveResult` | `db_node.py` → 각 생산자의 `event_buffer.py` | 민관 |
| 12 | Service | `/<r>/set_motion_lock` | `strawberry_msgs/srv/SetMotionLock` | `fleet_manager.py` → `transport_controller.py` | 민관 |
| 11 | Service | `/farm/reserve_slot` | `strawberry_msgs/srv/ReserveSlot` | `fleet_manager.py`, `place_controller.py` → `slot_manager.py` | 민관 |
| 12 | Service | `/farm/reserve_path` | `strawberry_msgs/srv/ReservePath` | `transport_controller.py` → `traffic_manager.py` | 민관 |
| 12 | Service | `/station/reserve` | `strawberry_msgs/srv/ReserveStation` | `transport_controller.py` → `station_manager.py` | 민관 |
| 12 | Service | `/station/get_inventory` | `strawberry_msgs/srv/GetInventory` | `transport_controller.py` → `station_manager.py` | 민관 |
| 12 | Action | `/<r>/control_conveyor` | `strawberry_msgs/action/ControlConveyor` | `transport_controller.py` → `conveyor_controller.py` | 민관 |
| 12 | Action | `/<r>/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `navigation_controller.py` → Nav2 | 민관 (시뮬레이션) |
| 12 | Topic | `/<r>/cmd_vel`, `/<r>/scan`, `/harvest/odom`, `/<r>/odom` | `Twist`, `LaserScan`, `Odometry` | 주행 브리지 ↔ 민관 노드 | 민관 |

`ReserveStation.operation=RELEASE`로 스테이션 반환을 통합하고(별도 Release 서비스 없음), 상자 인계는 취소·진행 피드백이 필요해 `ControlConveyor.action`으로 둔다(민관 원문).

### 5.2 Message (`.msg`)

파일 위치는 `strawberry_msgs/msg/*.msg`. 의존 패키지는 `builtin_interfaces`, `geometry_msgs`, `moveit_msgs`, `rosidl_default_generators`.

#### ① `EventMeta.msg` — 공통 이벤트 식별자

```text
uint16 schema_version
string event_id
string session_id
string source_id
uint64 source_seq
builtin_interfaces/Time stamp
bool simulated_time
string task_id
string mission_id
```

`schema_version=1`, `event_id=UUID 문자열`을 사용합니다. 같은 이벤트를 재발행할 때 ID와 본문을 변경하지 않습니다. `source_seq`는 생산자별 디스크에 보존하는 증가 번호입니다. `stamp`는 ROS 시간이며 시뮬레이션에서는 UTC 시각으로 해석하지 않습니다. DB 수신 UTC 시각은 별도 저장합니다. 해당하지 않는 `task_id`·`mission_id`는 빈 문자열로 전송하고 DB에서는 NULL로 정규화합니다.

#### ② `CutDone.msg` — 절단 완료 인계

```text
strawberry_msgs/EventMeta meta
string berry_id
geometry_msgs/PoseStamped tcp_pose
bool cut_confirmed
bool gripper_holding
```

`cut_confirmed && gripper_holding`일 때만 적재 진입을 허용합니다. `tcp_pose`는 측정 시각과 `frame_id`가 필요합니다. `HarvestStem.Result`에 파지 센서나 TCP가 없으므로 Main이 로봇 상태를 조회·확인하여 보완합니다. 확인할 수 없으면 성공으로 추정하지 않습니다.

#### ③ `RobotStatus.msg` — 로봇 상태

```text
strawberry_msgs/EventMeta meta
string robot_id
string robot_type
string formation_position
string state
geometry_msgs/PoseStamped pose
geometry_msgs/Twist twist
bool stopped
bool motion_locked
string lock_owner
bool arm_clear
bool healthy
bool comm_ok
string active_crate_id
uint64 state_version
```

`robot_id`는 `robot_a` / `robot_b`, `formation_position`은 `FRONT` / `REAR`입니다. `stopped`는 속도 명령 0이 아니라 실제 속도·정지 유지시간으로 판정합니다. `arm_clear`는 검증된 암 구역 판정을 집계한 값이며, 오래된 `true`는 사용할 수 없습니다. `state_version`은 로봇별 영속 증가값입니다.

| `state` | 의미 | 적재 가능 |
| :--- | :--- | :--- |
| `READY` | 대형 복귀·정지·상자 고정 완료 | 추가 안전 조건 만족 시 가능 |
| `FOLLOW` | 수확 로봇과 대형 유지 주행 | 불가 |
| `LOADING` | 예약된 딸기 적재 중 | 다른 적재 진입 불가 |
| `FULL` | 가용 슬롯 없음, 교환 필요 | 불가 |
| `GO_STATION`, `WAIT_STATION` | 스테이션 이동 / 대기 | 불가 |
| `DOCK`, `TRANSFER`, `UNDOCK` | 도킹 / 상자 인계 / 도킹 해제 | 불가 |
| `RETURN` | 수확 로봇으로 복귀 중 | 불가 |
| `ERROR` | 안전 정지 또는 복구 필요 | 불가 |

#### ④ `CrateStatus.msg` — 상자 상태 및 슬롯 수량

```text
strawberry_msgs/EventMeta meta
string crate_id
string robot_id
string status
uint16 capacity
uint16 loaded_count
uint16 damaged_count
uint16 reserved_count
uint16 quarantined_count
uint16 remaining_slots
bool is_locked
uint64 state_version
```

`loaded_count`는 상자 내부 점유가 확인된 슬롯 수이며 손상 딸기도 포함합니다. `quarantined_count`는 점유 불명으로 사용 금지한 슬롯 수입니다. 다음 관계를 지킵니다.

```text
remaining_slots = capacity - loaded_count - reserved_count - quarantined_count
0 <= damaged_count <= loaded_count
loaded_count + reserved_count + quarantined_count <= capacity
```

`status`는 `EMPTY`, `ACTIVE`, `FULL`, `AT_STATION`, `QUARANTINED` 중 하나입니다. 수량은 `slot_manager.py`만 변경합니다. 이 메시지를 수신한 DB 노드는 작업 결과에 따라 `loaded_count += 1`을 별도로 실행하지 않습니다.

#### ⑤ `DockingStatus.msg` — 도킹 및 재도킹 판정 입력

```text
strawberry_msgs/EventMeta meta
string robot_id
string station_id
float32 error_x_m
float32 error_y_m
float32 error_yaw_rad
bool measurement_valid
bool rear_clear
float32 checked_retreat_distance_m
bool retreat_path_reserved
bool estop_active
bool docked
```

오차는 도킹 목표 좌표계의 부호 있는 값입니다. `rear_clear`는 접근 반대 방향의 이동체 전체 외곽과 여유 공간을 검사한 결과입니다. 단일 LiDAR 광선이 비었다는 뜻이 아닙니다. `checked_retreat_distance_m`가 요청 후퇴 거리보다 짧으면 후퇴를 허용하지 않습니다.

`error_yaw_rad`는 목표와 현재 자세의 차이를 `[-π, π]`로 정규화한 값이며, 임계값 비교 전 모든 오차의 유한성과 좌표계 일치를 검사합니다.

#### ⑥ `ConveyorStatus.msg` — 상자 인계 센서

```text
strawberry_msgs/EventMeta meta
string robot_id
string station_id
bool stopped
bool transfer_in_progress
bool jam_detected
bool full_crate_on_robot
bool full_crate_received_at_station
bool empty_crate_on_robot
bool crate_locked
string sensed_crate_id
string transfer_phase
```

`transfer_phase`는 `IDLE`, `UNLOADING`, `FULL_RECEIVED`, `LOADING_EMPTY`, `EMPTY_LOCKED`, `FAULT`입니다. 상자가 양쪽에 걸쳐 있거나 센서 조합이 모순되면 인계 완료로 처리하지 않습니다.

#### ⑦ `PlaceResult.msg` — 최종 적재 결과

```text
strawberry_msgs/EventMeta meta
string berry_id
string robot_id
string crate_id
int32 slot_index
bool success
string status
string error_code
bool inside_crate
bool inside_known
string quality_status
bool drop_height_valid
float32 drop_height_m
bool contact_force_valid
float32 contact_force_n
bool arm_clear
string slot_state
float32 duration_sec
bool crate_snapshot_valid
strawberry_msgs/CrateStatus crate_after
```

| 필드 | 의미 및 검증 |
| :--- | :--- |
| `success` | 적재 모션 완료 + `inside_known && inside_crate` + 안전 복귀·`arm_clear` 확인. **손상 여부와 구분** |
| `status` | `SUCCESS`, `FAILED`, `CANCELLED`; ROS Action 종료 상태와 일치 |
| `quality_status` | `OK`, `DAMAGED`, `UNKNOWN`; 손상 기준 미확정·측정 불가이면 `UNKNOWN` |
| `slot_index` | 예약 전 실패는 `-1`; 정상 슬롯은 `0 <= index < capacity` |
| `slot_state` | `FREE`, `OCCUPIED`, `QUARANTINED`, `NOT_RESERVED`; 놓침 확인 후에도 재확인 없이는 `FREE`로 만들지 않음 |
| `crate_after` | 슬롯 처리 완료 후의 권위 있는 상자 스냅샷. 유효한 경우 결과·슬롯·수량을 한 DB 트랜잭션에 반영 |
| 측정 유효성 | 유효 플래그가 false인 수치는 DB NULL. 0을 실제 측정값으로 오인하지 않음 |

`success=true, quality_status="DAMAGED"`는 **물리적 적재 성공·품질 손상**을 뜻합니다. 해당 경우 슬롯 점유와 손상 수량을 기록하고 `BERRY_DAMAGED` 오류/품질 이벤트를 남깁니다. 손상 판정 목표치와 품질을 반영한 종합 수확 성공률의 정의는 추후 확정합니다.

#### ⑧ `ExchangeResult.msg` — 최종 교환 결과

```text
strawberry_msgs/EventMeta meta
string robot_id
string formation_position
int8 exit_direction
string crate_id
string new_crate_id
string station_id
bool success
string status
string error_code
float32 duration_sec
float32 travel_distance_m
uint8 retry_count
bool docking_measurement_valid
float32 docking_error_x_m
float32 docking_error_y_m
float32 docking_error_yaw_rad
string final_transfer_phase
bool robot_snapshot_valid
strawberry_msgs/RobotStatus robot_after
strawberry_msgs/CrateStatus[] crates_after
```

`success=true`는 빈 상자 장착뿐 아니라 복귀·정지·대형 복구까지 성공한 경우입니다. 실패 시 `new_crate_id`가 빈 문자열일 수 있고 `final_transfer_phase`로 부분 인계를 구분합니다. `crates_after`는 구 상자·신 상자 중 확인된 0~2개 스냅샷입니다. 새 상자를 받았어도 복귀에 실패하면 교환 작업은 `FAILED`이며 실물 상자 상태는 그대로 기록합니다.

#### ⑨ `TaskStatus.msg` — 진행·대기·재시도 상태

```text
strawberry_msgs/EventMeta meta
string work_id
string work_type
string robot_id
string status
string current_stage
float32 progress_ratio
uint16 attempt_count
uint64 state_version
string error_code
```

`work_type`은 `PLACE` / `EXCHANGE`, `work_id`는 각각 `task_id` / `mission_id`입니다. `status`는 `PENDING`, `IN_PROGRESS`, `WAITING`, `RETRYING`, `SUCCESS`, `FAILED`, `CANCELLED`입니다. `progress_ratio`는 0.0~1.0의 단계 진행률이며 작업 성공 판정값으로 사용하지 않습니다. 최종 상태 이후 지연 도착한 진행 상태로 되돌리지 않습니다.

#### ⑩ `ErrorLog.msg` — 발생 및 해결 이벤트

```text
strawberry_msgs/EventMeta meta
string error_id
string robot_id
string error_code
string severity
string description
bool resolved
```

`severity`는 `INFO`, `WARN`, `ERROR`, `FATAL`입니다. 같은 오류의 해결 시 `error_id`는 유지하고 **새 event_id**를 발급합니다. 진단 JSON 등의 대용량 원문은 ROS 메시지에 무제한 적재하지 않고 로컬 격리 로그와 연결합니다.

#### ⑪ `HarvestReady.msg` — 다음 수확 준비 상태

```text
strawberry_msgs/EventMeta meta
bool ready
string robot_id
string reason
float32 valid_for_sec
```

수신 시각부터 유효기간을 검사하고, 만료·통신 상실 시 `ready=false`로 취급합니다. Main은 실제 다음 사이클을 시작하기 직전에 상태·실행권을 재확인합니다. **추가 제안**으로 절단 직전까지 슬롯을 미리 예약하면, 절단 후 빈 슬롯을 기다리는 상황을 줄일 수 있습니다.

#### ⑫ `SaveResult.msg` — 업무 저장 ACK

```text
string event_id
bool saved
bool duplicate
bool quarantined
string error_code
builtin_interfaces/Time committed_at
```

`saved=true`는 중앙 DB COMMIT이 확인된 경우만 허용합니다. `duplicate=true`도 본문 동일성과 기존 COMMIT 확인이 필요합니다. `quarantined=true`이면 생산자도 원문을 격리 보존하고 자동 재전송을 중단합니다. DB 노드가 발행하는 이 ACK는 다시 DB 저장 이벤트로 구독하지 않습니다.

#### ⑬ `ResourceGrant.msg` — 예약 권한

```text
string token
string owner_id
string resource_id
float32 lease_remaining_sec
uint64 resource_version
```

토큰은 예약 서버가 생성하며 클라이언트가 임의로 만들지 않습니다. 잔여 시간은 참고값이며 최종 유효성은 서버가 판정합니다. 재시작 후 토큰을 재사용하려면 자원 상태·실물 상태를 먼저 재조정합니다.

### 5.3 Service (`.srv`)

#### ① `GetGraspPoint.srv` — 옛 `GetStemPose.srv` 대체 (D5, D13)

Scan Pose에서 같은 자세 연속 프레임의 median 융합을 거친 `m0609_base` 기준 **파지점 x, y, z**를 반환한다. 자세(quaternion)는 없다. 서버 호태식 `perception/grasp_point_server.py`, 클라이언트 문혁 `ros_main_node.py`. 요청 필드와 응답의 나머지 필드는 옛 `GetStemPose`와 같고, `stem_poses`만 `grasp_points`로 바뀌었다.

```text
# Request
bool scan_trigger                          # true면 촬영·탐지 파이프라인 시작
float32 min_ripeness                       # 최소 숙도 기준 (예: 0.8)
---
# Response
bool success                               # 탐지 성공 여부
string message                             # "OK" | "NO_TARGET" | "CAPTURE_FAILED" | 상세 사유
geometry_msgs/PointStamped[] grasp_points  # m0609_base 기준 파지점 (x, y, z, m), confidence 내림차순
float32[] ripeness_scores                  # 각 개체의 숙도 점수
string[] berry_ids                         # 각 개체의 berry_id
float32[] confidences                      # 탐지 × 깊이 × 융합 신뢰도 0~1
float32[] sigma_mm                         # 프레임 간 좌표 표준편차 (mm, 기록·진단용)
```

모든 배열의 길이는 같다. `success=false`이면 배열은 비어 있다. 파지점 = 열매 중심 (⚠ 문혁 합의).

#### ② `PlanApproach.srv` — 문혁 원문, 요청 필드 변경 (D13)

`m0609_base` 기준 파지점을 검증하고, 파지점으로부터 접근 자세를 만든 뒤 MoveIt 2(`RRTConnect`)로 접근 경로를 생성하고 DB 적재용 백업 데이터를 반환한다. 카메라 좌표 변환은 하지 않는다(D5). 경로 실패 시 클라이언트가 `attempt`를 올려 다시 부른다(D6).

```text
# Request
geometry_msgs/PointStamped grasp_point     # m0609_base 기준 파지점 (GetGraspPoint 결과, m)
uint8 attempt                              # 1~3. 1 = 기본 접근 방향, 2·3 = 수직축 기준 ±10°/±20° 회전 후보 (제안값)
---
# Response
bool success                               # 경로 생성 성공 여부 ([ROUTE_SUCCEED] / [ROUTE_FAIL])
string status_code                         # "ROUTE_SUCCEED" | "IK_FAIL" | "JOINT_LIMIT" | "COLLISION_FAIL" | "WORKSPACE" | "FRAME_INVALID"
geometry_msgs/PoseStamped target_pose_base # 생성·검증된 m0609_base 기준 접근 목표 자세 (m, quaternion, DB 저장용)
float64[] planned_joints                   # 목표 지점 6축 관절 각도 J1~J6 (rad, 재접근 백업용)
moveit_msgs/RobotTrajectory trajectory     # 생성된 접근 궤적
```

#### ③ `CheckStemBBox.srv` — 문혁 원문 (서버 `stem_tracker.py`, D7)

근접 이동 직후 파지 정렬 상태와 절단 후 잔여 줄기 소실 여부를 단일 서비스의 모드(`mode`) 분기로 검증한다.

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

#### ④ `GripCutShake.srv` — 문혁 원문

그리퍼·커터 일체형 말단 장치의 파지·절단 및 하단 털기 모션을 순차 실행하거나, 미절단 예외 시 털기 모션만 단독 재시도한다.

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

#### ~~⑤ `RecomputeApproach.srv`~~ — 폐지 (D13)

파지점에는 자세가 없으므로 호태식이 다시 계산할 것이 없다. 접근 방향 재시도는 `PlanApproach.attempt`로 문혁 `tf_route_node.py` 안에서 한다(D6).

#### 민관 서비스 공통 규칙

모든 요청은 `request_id`로 멱등 처리합니다. 같은 ID로 다른 본문을 보내면 거절합니다. 응답 유실 시 같은 요청을 재조회·재시도할 수 있으나, 다른 ID를 발급해 이미 수행된 동작을 반복하지 않습니다.

#### ⑥ `SetMotionLock.srv`

```text
# Request
string request_id
string robot_id
string owner_id
bool lock
string token
---
# Response
bool success
bool motion_locked
string token
string error_code
```

획득은 `lock=true, token=""`, 해제는 `lock=false`와 반환받은 소유 토큰을 사용합니다. 획득 응답은 실제 정지·주행 명령 차단이 완료된 후 반환합니다. 해제 요청은 최신 암 이탈 확인을 다시 검사합니다. 소유자 소실 시에도 자동으로 풀지 않으며 복구 절차가 필요합니다.

#### ⑦ `ReserveSlot.srv`

```text
# Request
uint8 RESERVE=0
uint8 RENEW=1
uint8 COMMIT=2
uint8 RELEASE=3
uint8 operation
string request_id
string task_id
string robot_id
string crate_id
string motion_lock_token
string reservation_token
int32 requested_slot_index
float32 requested_lease_sec
string final_slot_state
string berry_id
string quality_status
---
# Response
bool success
string error_code
strawberry_msgs/ResourceGrant grant
int32 slot_index
geometry_msgs/PoseStamped slot_pose
strawberry_msgs/CrateStatus crate_after
```

`requested_slot_index=-1`은 빈 슬롯 자동 선택입니다. `COMMIT`은 `OCCUPIED` 또는 `QUARANTINED`로 확정하며, 같은 작업·토큰의 반복 확정은 수량을 다시 증가시키지 않습니다. `RELEASE`는 실제 미사용이 확인된 예약 슬롯에만 허용합니다. 개방 후 위치가 불명확하거나 COMMIT 응답이 유실되면 조회·재조정 없이 해제하지 않습니다. `slot_pose`는 상자 좌표계 기준이며 실행 시각의 TF로 변환합니다.

#### ⑧ `ReservePath.srv`

```text
# Request
uint8 RESERVE=0
uint8 RENEW=1
uint8 RELEASE=2
uint8 operation
string request_id
string mission_id
string robot_id
string[] segment_ids
string reservation_token
float32 requested_lease_sec
---
# Response
bool success
string error_code
strawberry_msgs/ResourceGrant grant
```

필요 구간을 정해진 순서로 예약하고, 부분 획득 실패 시 진입하지 않은 구간은 반환합니다. 이미 점유 중인 구간은 로봇 이탈 확인 전 다른 로봇에 재할당하지 않습니다. 예약 불가 시 통로 안을 막지 않는 지정 위치에서 대기합니다.

#### ⑨ `ReserveStation.srv`

```text
# Request
uint8 RESERVE=0
uint8 RENEW=1
uint8 RELEASE=2
uint8 operation
string request_id
string mission_id
string robot_id
string station_id
string reservation_token
bool require_empty_crate
float32 requested_lease_sec
---
# Response
bool success
string error_code
strawberry_msgs/ResourceGrant grant
string reserved_empty_crate_id
```

`RESERVE` 시 스테이션과 빈 상자 1개를 함께 확보합니다. `RELEASE`는 로봇·상자가 인계 경계와 도킹 구역을 벗어난 후 수행합니다. 빈 상자를 실제 수령했는지는 재고 조회가 아니라 인계 센서·ID·고정 상태로 판정합니다.

#### ⑩ `GetInventory.srv`

```text
# Request
string station_id
---
# Response
bool success
uint16 empty_crate_count
uint16 available_empty_crate_count
builtin_interfaces/Time stamp
string error_code
```

`empty_crate_count`는 전체 재고, `available_empty_crate_count`는 다른 작업 예약을 제외한 재고입니다. 조회 성공만으로 상자 소유권을 확보하지 않습니다.

### 5.4 Action (`.action`)

#### ① `HarvestStem.action` — 문혁 원문 유지

`[ROUTE_SUCCEED]` 이후 근접 직선 이동(`LIN`), BBox 서비스 검증, 재접근 루프, 파지·절단·털기까지 수확 모션을 제어한다. 적재는 포함하지 않는다(D8).

```text
# Goal
string berry_id                            # DB 로깅용 개체 ID
geometry_msgs/PoseStamped target_pose_base # m0609_base 기준 목표 좌표
float64[] backup_joints                    # BBox 이탈 재접근 시 복귀할 관절 각도 (rad)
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

`success`는 절단 결과입니다. 이 Result에는 `task_id`, 파지 유지, 적재 위치가 없으므로 Main이 `berry_id`와 현재 실행 컨텍스트를 연결합니다. 실패·취소 시 `CutDone`을 발행하지 않습니다.

#### ② `MoveBasket.action` — 문혁 원문 유지

```text
# Goal
uint8 basket_slot
bool release_gripper
---
# Result
bool success
string message
---
# Feedback
float32 progress_ratio
```

`release_gripper=true`일 때만 실제 투하를 수행합니다. 개방 없이 이동만 성공한 경우 상위 적재 성공으로 처리하지 않습니다. 이 계약만으로는 A/B·상자·Pose·예약을 표현할 수 없으므로 4.4.1 연동 경계의 어댑터가 필요합니다. **같은 Action 이름을 적재 로봇 주행이나 상자 운송에 사용하지 않습니다.**

#### ③ `PlaceBerry.action` — 적재 상위 조정기 제안

```text
# Goal
string session_id
string task_id
string berry_id
string robot_id
string crate_id
int32 slot_index
geometry_msgs/PoseStamped slot_pose
string motion_lock_token
string reservation_token
bool release_gripper
---
# Result
strawberry_msgs/PlaceResult result
---
# Feedback
string current_stage
float32 progress_ratio
geometry_msgs/PoseStamped current_tcp_pose
```

Goal 수락 전에 절단 인계, 잠금·예약 소유권, 상자 ID, 슬롯 범위, TF 및 암 실행권을 검사합니다. `slot_pose`가 예약 서버의 슬롯과 다르면 거절합니다. 단계는 `RETREATING`, `PLANNING`, `ABOVE_CRATE`, `LOWERING`, `RELEASING`, `VERIFYING`, `RETURNING_HOME`입니다. 개방 이후에는 같은 `task_id`로 투하를 재실행하지 않습니다.

#### ④ `ExchangeCrate.action` — A/B 공통 교환 제안

```text
# Goal
string session_id
string mission_id
string robot_id
string crate_id
string lane_id
string station_id
string formation_position
int8 exit_direction
---
# Result
strawberry_msgs/ExchangeResult result
---
# Feedback
string current_state
geometry_msgs/PoseStamped current_pose
float32 progress_ratio
uint8 retry_count
```

A/B의 코드 경로를 복제하지 않고 파라미터로 구분합니다. 서버 설정의 전후 역할과 Goal의 `formation_position`·`exit_direction`이 다르면 거절합니다. 이전 대화의 `progress_percent` 대신 0~1인 `progress_ratio`로 통일한 **명시적 수정 제안**입니다.

#### ⑤ `ControlConveyor.action` — 인계 및 제한 복구 제안

```text
# Goal
uint8 UNLOAD_FULL=0
uint8 LOAD_EMPTY=1
uint8 RECOVER_ONCE=2
uint8 operation
string command_id
string mission_id
string robot_id
string station_id
string station_token
string crate_id
float32 timeout_sec
---
# Result
bool success
string error_code
strawberry_msgs/ConveyorStatus final_status
---
# Feedback
string current_phase
float32 progress_ratio
strawberry_msgs/ConveyorStatus sensors
```

Goal 수락은 벨트 완료가 아닙니다. 상위 조정기는 `UNLOAD_FULL`의 센서 완료 후 `LOAD_EMPTY`를 요청합니다. 서버가 로봇 벨트·스테이션 벨트·상자 잠금을 순서 제어하고, 같은 `command_id`의 이미 완료한 인계 명령을 재실행하지 않습니다. `RECOVER_ONCE`는 안전 조건과 최대 1회 사용 이력을 검사하며 기본 비활성입니다.

#### 공통 Action 종료 및 재시작 규칙

| 상황 | ROS Action 상태 | 결과 데이터 및 후속 동작 |
| :--- | :--- | :--- |
| 진입 조건 불만족 | Goal 거절 | 물리 동작 없음; 별도 오류/작업 상태 기록 |
| 정상 완료 | `SUCCEEDED` | `success=true`, `status="SUCCESS"` |
| 실행 중 최종 실패 | `ABORTED` | `success=false`, `status="FAILED"`, 오류 코드와 실물 상태 보존 |
| 사용자·상위 취소 수락 | 안전 정지 완료 후 `CANCELED` | `success=false`, `status="CANCELLED"`; 투하·부분 인계 후에는 롤백을 가정하지 않음 |
| 결과 응답 유실 | 아직 확정하지 않음 | 기존 Goal 및 작업 원장을 조회; 새 투하·상자 인계를 자동 시작하지 않음 |
| 프로세스 재시작 | 실행 차단 후 재조정 | 영속 작업 원장, 센서, 슬롯·상자 ID, 기존 Goal 상태 확인 후 재개 또는 수동 복구 |

Action Result와 결과 Topic은 **같은 최종 결과 객체 및 event_id**를 사용합니다. DB는 결과 Topic을 한 번만 업무 이벤트로 처리하며, Action 피드백을 별도 경로로 중복 저장하지 않습니다. `TaskStatus`는 상태 전환 시 별도 이벤트로 기록합니다.

### 5.5 장비 인터페이스 매핑

#### 5.5.0 Doosan M0609 서비스 매핑 (`docs/code/interface.md` 5장 기준)

| 용도 | 인터페이스 | 주요 필드 | 사용 단계 |
|---|---|---|---|
| Scan Pose / 홈 / 재접근 후진 / 안전 자세 | `/dsr01/motion/move_joint` | pos[6] (deg), vel, acc, time, mode | 1, 3, 8, 12 |
| 줄기 직선 진입 / 절단 후 후퇴 / 슬롯 하강 | `/dsr01/motion/move_line` | pos[6] (mm, ZYZ deg), vel[2], acc[2], time, ref=BASE, mode=ABS | 8, 11, 12 |
| IK 계산 | `/dsr01/motion/ikin` | pos[6], sol_space → conv_posj[6] | 8 (MoveIt 교차 검증) |
| FK 교차 검증 | `/dsr01/motion/fkin` | pos[6] (deg) → posx | 7 (H4) |
| 현재 pose | `/dsr01/system/get_current_pose` | space_type | 10 (CutDone TCP), 캘리브레이션 |
| 정지 | `/dsr01/motion/move_stop` | stop_mode | 전체 |
| 그리퍼 / 커터 | `/dsr01/io/set_tool_digital_output`, `/dsr01/io/get_tool_digital_input` | index (1 그리퍼, 2 커터), value | 9, 10, 12 |
| 오류 / 연결 | `/dsr01/error`, `/dsr01/robot_disconnection` (Topic) | RobotError, RobotDisconnection | 전체 |

필드명은 설치된 `dsr_msgs2`의 `.srv`로 최종 확인한다. 모든 두산 서비스 호출은 `robot_control_adapter.py`를 거치며, 여기서 m·quaternion ↔ mm·ZYZ(deg), rad ↔ deg 변환과 왕복 검증(≤ 0.1°)을 한다(1.2).

#### 5.5.1 수확 로봇 이동 베이스 (Nova Carter, 태원)

| 용도 | 인터페이스 |
|---|---|
| 통로 순회 | `/navigate_through_poses` (`nav2_msgs/action/NavigateThroughPoses`), 정지 시 `CancelGoal` |
| 속도 명령 | `/cmd_vel` (`geometry_msgs/msg/Twist`) |
| 위치 | `/odom` (`nav_msgs/msg/Odometry`), tf2 `map → odom → base_link` |
| 센서 | `/scan` 또는 `/front_3d_lidar/scan` (`LaserScan`), `/front_3d_lidar/lidar_points` (`PointCloud2`) — bringup 확인 후 `sim_params.yaml` 매핑 |

#### 5.5.2 두산 M0609 + MoveIt 2

| 제어 단계 | 담당 파일 | 인터페이스 유형 / 타입 | 주요 필드 및 확인 사항 |
| :--- | :--- | :--- | :--- |
| 슬롯 접근 경로 생성 | `motion_planner.py` | Action / `moveit_msgs/action/MoveGroup` | 목표 Pose·PlanningScene·상자/로봇 충돌 형상; A/B 각각 IK 확인 |
| 절단 지점 후퇴·마지막 하강 | `robot_control_adapter.py` | MoveIt Cartesian Path 또는 Pilz LIN, 실기 매핑 시 `dsr_msgs2/srv/MoveLine` | `pos[6]`, `vel[2]`, `acc[2]`, `ref`, `mode`; 경로 생성과 실행을 구분 |
| 관절 경로 실행 | `robot_control_adapter.py` | Action / `control_msgs/action/FollowJointTrajectory` | `trajectory.joint_names`, `points[].positions`, `velocities`, `time_from_start` |
| 안전 자세 복귀 | `robot_control_adapter.py` | 동일 궤적 실행기 또는 `dsr_msgs2/srv/MoveJoint` | `pos[6]`, `vel`, `acc`; 측정 관절값·TCP로 완료 확인 |
| 그리퍼 개방 | `gripper_controller.py` | Service / `dsr_msgs2/srv/SetToolDigitalOutput` | 문혁 4.3.4 정의 index 1, value 0 = 개방; 실제 I/O 배선표 대조 필요 |
| 물리 적재·손상 관측 | `damage_monitor.py` | Isaac Physics API 또는 실물 센서 어댑터 | 상자 내부 Pose, 낙하 높이, 접촉력; 측정 유효 플래그 포함 |

**명령원 단일화**: 같은 시점에 MoveIt 궤적과 두산 직접 모션 서비스를 함께 실행하지 않습니다. 설치된 제어 구성에 따라 하나의 실행 경로를 선택하고, `HarvestStem`·`MoveBasket`·안전 복귀 모두 같은 실행권을 거칩니다. 실제 컨트롤러 Action 경로는 설치 설정에서 확인하며 문서의 타입명만으로 고정하지 않습니다.

**단위·회전 변환**: ROS Pose는 `m`와 quaternion, JointTrajectory는 `rad`를 사용합니다. 두산 Jazzy 인터페이스에서 `MoveJoint.pos`는 `degree`, `MoveLine.vel`은 `[mm/s, deg/s]`이므로 드라이버 어댑터에서 변환해야 합니다. [공식 MoveJoint 정의](https://raw.githubusercontent.com/DoosanRobotics/doosan-robot2/jazzy/dsr_msgs2/srv/motion/MoveJoint.srv), [공식 MoveLine 정의](https://github.com/DoosanRobotics/doosan-robot2/blob/jazzy/dsr_msgs2/srv/motion/MoveLine.srv)

`MoveLine.pos`의 3개 자세값은 설치 드라이버가 요구하는 회전 표현으로 변환하며 quaternion의 성분을 그대로 복사하지 않습니다. 문서/브랜치에 따라 필드 표기가 다를 수 있으므로 실기 연결 전 `ros2 interface show`로 설치 타입을 확인합니다. 그리퍼 개방은 문혁 정의(index 1)의 value 0을 쓰며, 실기 극성은 ⚠ 확인 필요입니다. 커터 I/O(index 2)는 적재에서 쓰지 않습니다.

#### 5.5.3 MiR250 및 시뮬레이션 이동 제어

MiR250은 기존 대화의 장비 가정입니다. 문혁·태원 파트는 M0609·Nova Carter를 기준으로 하므로 **A/B 실제 이동 플랫폼과 MiR 소프트웨어 버전은 팀 확인 대상**입니다.

| 환경 / 기능 | 인터페이스 / 담당 파일 | Payload 및 완료 판정 |
| :--- | :--- | :--- |
| Isaac Sim + Nav2 목표 주행 | `nav2_msgs/action/NavigateToPose` / `navigation_controller.py` | `pose:PoseStamped`, `behavior_tree:string`; Goal 도착 결과 + 실제 정지 확인 |
| 시뮬레이션 도킹 속도 보정 | `geometry_msgs/msg/Twist` / `docking_controller.py` | `linear.x`, `angular.z`; 속도 중재기에서 Nav2와 도킹 명령 중 하나만 선택 |
| 실기 MiR 목표 이동 | **장비 버전별 REST/미션 어댑터 제안** / `mir_adapter.py` | 내부 입력 `mission_id`, `goal_pose`, `route_token`; 공급사 지원 명령으로 변환 |
| 실기 상태·정지·취소 | MiR 어댑터 / `mir_adapter.py` | 미션 상태·현재 Pose·오류·정지 확인을 공통 `RobotStatus`로 변환 |
| 대형 복귀 | 공통 목표 주행 어댑터 / `formation_controller.py` | 최신 수확 로봇 Pose와 FRONT/REAR 상대 오프셋으로 목표 재계산 |

`NavigateToPose`의 Goal·Feedback 구조는 [Nav2 Jazzy 공식 Action 정의](https://raw.githubusercontent.com/ros-navigation/navigation2/jazzy/nav2_msgs/action/NavigateToPose.action)를 기준으로 하며, 배포판은 Jazzy로 고정하며 다른 배포판의 필드와 혼용하지 않습니다.

실기 MiR이 이 문서의 `/<r>/cmd_vel`을 기본 지원한다고 가정하지 않습니다. REST URL, 인증 방식, 실제 미션 생성·중지 Payload, 공급사 도킹 기능 지원 여부는 **미확정**입니다. 공급사 API 버전을 확보한 뒤 어댑터만 확정하며, 확인 전 이 표를 실행 가능한 MiR API 계약으로 사용하지 않습니다.

#### 5.5.4 듀얼 컨베이어·잠금 제어

| 단계 | 로봇 측 / 스테이션 측 | 필수 인터록 / 센서 |
| :--- | :--- | :--- |
| 도킹 완료 | 벨트 정지 / 벨트 정지 | 오차 이내, 정지, 도킹 권한·상대 정렬, 암 이탈, 상자 고정 |
| 찬 상자 배출 | OUT / IN | 인계 지지·가이드 준비 확인 후 상자 잠금 해제, 양측 벨트 동기화 |
| 찬 상자 수신 확인 | 정지 / 정지 | 로봇 측 부재 + 스테이션 측 수신 + 상자 ID 일치 |
| 빈 상자 수령 | IN / OUT | 예약된 빈 상자 ID, 이송 경계 안전, 앞 단계 완료 |
| 고정·종료 | 정지·상자 고정 / 정지 | 빈 상자 존재, 잠금 센서, ID 일치, 인계 영역 비움 |

I/O 번호·모터 속도·센서 종류·PLC/드라이버 프로토콜은 **추후 확정**입니다. 하드웨어 신호는 `conveyor_controller.py`가 `ConveyorStatus.msg`로 정규화하며, 상위 노드는 제조사별 비트 주소를 직접 다루지 않습니다.

---

## 6. DB (MongoDB)

중앙 DB는 **MongoDB**(D11)다. 민관 원문의 관계형 DB DDL을 컬렉션 validator(`$jsonSchema`)와 인덱스로 옮겼고, 각 파트의 테이블 이름·필드 이름은 그대로 컬렉션 이름·필드 이름이 되었다.

- 배포: replica set (단일 서버도 1-member replica set). 민관의 "한 번에 COMMIT" 규칙은 멀티 도큐먼트 트랜잭션(`session.with_transaction`)으로 지킨다.
- validator: `validationLevel: "strict"`, `validationAction: "error"`.
- FK: MongoDB는 참조 무결성을 강제하지 않는다. 참조 필드는 `data_validator.py`가 트랜잭션 안에서 존재 여부를 검사한다.
- 시간: ROS 시각은 `*_stamp_ns` (int64), 서버 수신 시각은 `received_at` (UTC `date`).
- 생산자 로컬 outbox: SQLite(로봇 쪽 장애 대비 버퍼). 중앙 DB가 아니다.

### 6.1 컬렉션 목록

| 파트 | 단계 | 컬렉션 | 키 | 주요 필드 |
|---|---|---|---|---|
| 태원 | 1 | `sim_sessions` | `session_id` | world_file, start_time, init_duration_ms, status, error_code |
| 태원 | 2 | `nav_logs` | (session_id, timestamp) | robot_x, robot_y, yaw, linear_vel, cte_m, nav_state_code |
| 태원 | 3 | `zone_events` | (session_id, zone_id, enter_time) | exit_time, frame_count, dropped_frames |
| 태원 | 4 | `detection_events` | (session_id, timestamp) | zone_id, detected, is_ripe, in_robot_workspace, confidence, bbox_xywh, k_of_n_passed, inference_ms |
| 태원 | 5 | `stop_pose_logs` | (session_id, timestamp) | zone_id, stop_x, stop_y, stop_yaw, target_depth_m, stop_error_mm, is_reachable, status |
| 호태식 | 6 | `world_reference` | (session_id, zone_id, stamp) | T_world_base, world_pose |
| 호태식 | 7 | `capture` | `capture_id` | session_id, zone_id, image_file_id, depth_file_id, joint_state, T_base_cam, pose_valid, rosbag_uri, bag_time_ns, stamp |
| 호태식 | 7 | `detection` | `detection_id` | capture_id, model_versions, bbox, class, confidence, ripeness, grasp_uv, depth_median, valid_ratio, reject_reason |
| 호태식 | 7 | `strawberry` | `berry_id` | session_id, zone_id, n_frames, sigma_mm, radius_m, grasp_xyz_cam, grasp_xyz_base, xyz_world, status |
| 호태식 | 7 | `perception_fault` | (capture_id, error_code) | retry_count, result |
| 문혁+민관 | 8~12 | `harvest_logs` | `berry_id` | 4.3.5 필드 + cut_success, place_success, 손상 필드(6.3) |
| 민관 | 전체 | `processed_events` | `event_id` | 모든 영속 이벤트의 중복 방지·원문 |
| 민관 | 11~12 | `robots` | `robot_id` | RobotStatus 사본 |
| 민관 | 11~12 | `crates` | `crate_id` | 수량, 고정, 장착 로봇 |
| 민관 | 11~12 | `work_items` | `work_id` | PLACE / EXCHANGE 진행·최종 상태 |
| 민관 | 12 | `harvest_results` | `task_id` | PlaceResult, 손상 필드(6.3) |
| 민관 | 12 | `crate_slots` | (crate_id, slot_index) | slot_state, task_id, berry_id, quality_status |
| 민관 | 12 | `exchange_missions` | `mission_id` | ExchangeResult |
| 민관 | 전체 | `error_logs` | `error_id` | ErrorLog 발생·해결 이력 |
| 공통 | 캘리브레이션 | `calibration` | `calibration_id` | method, T_tcp_cam, rmse_mm, residual_mm, valid, created_at |
| 공통 | 학습 | `train_images` | `sample_id` | file_id, capture_id, source, model_target, sha256, status |
| 공통 | 학습 | `annotations` | (sample_id, annotation_id) | class_id, bbox, keypoints, mask_file_id, annotator, reviewed |
| 공통 | 학습 | `dataset_versions` | (dataset_version, model_target) | split, sample_ids |
| 공통 | 학습 | `training_runs` | `run_id` | model_target, epoch, loss, hyperparameters, checkpoint_file_id |
| 공통 | 학습 | `model_registry` | `model_version` | model_target, artifact_file_id, sha256, metrics, approved |
| 공통 | 평가 | `metrics` | (metric_name, period, model_version) | metric_value |
| 공통 | 이미지 | GridFS `images` (`images.files`, `images.chunks`) | `_id` (file_id) | metadata (6.4) |

### 6.2 민관 컬렉션 validator와 인덱스

민관 원문 SQL(`schema.sql`)의 모든 CHECK를 옮겼다. 정수 필드는 `["int","long"]`, 실수 필드는 `["double","int"]`를 허용한다 — PyMongo는 Python `int`를 크기에 따라 32비트 `int` 또는 `long`으로, `0` 같은 정수 실수값을 `int`로 저장하기 때문이다. `$jsonSchema`로 표현할 수 없는 조건은 `// 앱 검증`으로 표시했고 `data_validator.py`가 트랜잭션 안에서 검사한다.

```javascript
db.createCollection("processed_events", { validator: { $jsonSchema: {
  bsonType: "object",
  required: ["event_id","schema_version","event_type","session_id","source_id","source_seq",
             "event_stamp_ns","simulated_time","payload_hash","payload","received_at","processed_at"],
  properties: {
    event_id: { bsonType: "string", maxLength: 64 },
    schema_version: { enum: [1] },
    event_type: { bsonType: "string", maxLength: 64 },
    session_id: { bsonType: "string", maxLength: 64 },
    source_id: { bsonType: "string", maxLength: 128 },
    source_seq: { bsonType: ["int","long"], minimum: 0 },
    event_stamp_ns: { bsonType: ["int","long"] },
    simulated_time: { bsonType: "bool" },
    task_id: { bsonType: ["string","null"], maxLength: 64 },
    mission_id: { bsonType: ["string","null"], maxLength: 64 },
    payload_hash: { bsonType: "string", minLength: 64, maxLength: 64 },
    payload: { bsonType: "object" },
    received_at: { bsonType: "date" }, processed_at: { bsonType: "date" } } } } });
db.processed_events.createIndex({ event_id: 1 }, { unique: true });
db.processed_events.createIndex({ source_id: 1, source_seq: 1 }, { unique: true });

db.createCollection("robots", { validator: { $jsonSchema: {
  bsonType: "object",
  required: ["robot_id","state","stopped","motion_locked","arm_clear","healthy","comm_ok","state_version","updated_at"],
  properties: {
    robot_id: { bsonType: "string", maxLength: 64 },
    robot_type: { bsonType: ["string","null"] },
    formation_position: { enum: ["FRONT","REAR",null] },
    state: { enum: ["READY","FOLLOW","LOADING","FULL","GO_STATION","WAIT_STATION","DOCK","TRANSFER","UNDOCK","RETURN","ERROR"] }, // 기본값 ERROR (앱)
    pose: { bsonType: ["object","null"] }, twist: { bsonType: ["object","null"] },
    stopped: { bsonType: "bool" },          // 기본 false
    motion_locked: { bsonType: "bool" },    // 기본 true
    lock_owner: { bsonType: ["string","null"] },
    arm_clear: { bsonType: "bool" }, healthy: { bsonType: "bool" }, comm_ok: { bsonType: "bool" }, // 기본 false
    active_crate_id: { bsonType: ["string","null"] },   // crates.crate_id 참조 (앱 검증)
    state_version: { bsonType: ["int","long"], minimum: -1 },   // 초기 -1
    updated_at: { bsonType: "date" } } } } });
db.robots.createIndex({ robot_id: 1 }, { unique: true });

db.createCollection("crates", { validator: { $and: [ { $jsonSchema: {
  bsonType: "object",
  required: ["crate_id","status","capacity","loaded_count","damaged_count","reserved_count","quarantined_count","remaining_slots","is_locked","state_version"],
  properties: {
    crate_id: { bsonType: "string", maxLength: 64 },
    robot_id: { bsonType: ["string","null"] },          // robots.robot_id 참조 (앱 검증)
    status: { enum: ["EMPTY","ACTIVE","FULL","AT_STATION","QUARANTINED"] },
    capacity: { bsonType: "int", minimum: 1, maximum: 65535 },
    loaded_count: { bsonType: "int", minimum: 0 },
    damaged_count: { bsonType: "int", minimum: 0 },
    reserved_count: { bsonType: "int", minimum: 0 },
    quarantined_count: { bsonType: "int", minimum: 0 },
    remaining_slots: { bsonType: "int", minimum: 0 },
    is_locked: { bsonType: "bool" },
    state_version: { bsonType: ["int","long"], minimum: -1 } } } },
  { $expr: { $lte: ["$damaged_count", "$loaded_count"] } },
  { $expr: { $eq: [ { $add: ["$loaded_count","$reserved_count","$quarantined_count","$remaining_slots"] }, "$capacity" ] } } ] } });
db.crates.createIndex({ crate_id: 1 }, { unique: true });
db.crates.createIndex({ robot_id: 1 }, { unique: true, partialFilterExpression: { robot_id: { $type: "string" } } }); // 로봇당 상자 1개

db.createCollection("work_items", { validator: { $and: [ { $jsonSchema: {
  bsonType: "object",
  required: ["work_id","work_type","session_id","status","attempt_count","state_version","updated_at"],
  properties: {
    work_id: { bsonType: "string", maxLength: 64 },
    work_type: { enum: ["PLACE","EXCHANGE"] },
    session_id: { bsonType: "string" },
    robot_id: { bsonType: ["string","null"] },
    status: { enum: ["PENDING","IN_PROGRESS","WAITING","RETRYING","SUCCESS","FAILED","CANCELLED"] },
    success: { bsonType: ["bool","null"] },
    current_stage: { bsonType: ["string","null"] },
    progress_ratio: { bsonType: ["double","int","null"], minimum: 0, maximum: 1 },
    attempt_count: { bsonType: "int", minimum: 0 },
    error_code: { bsonType: ["string","null"] },
    state_version: { bsonType: ["int","long"], minimum: -1 } } } },
  { $or: [ { status: "SUCCESS", success: true }, { status: "FAILED", success: false },
           { status: { $in: ["PENDING","IN_PROGRESS","WAITING","RETRYING","CANCELLED"] }, success: null } ] } ] } });
db.work_items.createIndex({ work_id: 1 }, { unique: true });

db.createCollection("harvest_logs", { validator: { $jsonSchema: {
  bsonType: "object",
  required: ["session_id","berry_id","reapproach_count","shake_retry_count","recompute_count","quality_status"],
  properties: {
    session_id: { bsonType: "string" }, berry_id: { bsonType: "string", maxLength: 64 },
    grasp_point_cam: { bsonType: ["object","null"] }, grasp_point_base: { bsonType: ["object","null"] }, target_pose_base: { bsonType: ["object","null"] },
    planned_joints: { bsonType: ["array","null"], minItems: 6, maxItems: 6, items: { bsonType: ["double","int"] } },
    bbox_offset_px: { bsonType: ["array","null"], minItems: 2, maxItems: 2, items: { bsonType: ["double","int"] } },
    reapproach_count: { bsonType: "int", minimum: 0 },
    shake_retry_count: { bsonType: "int", minimum: 0 },
    recompute_count: { bsonType: "int", minimum: 0, maximum: 3 },
    status: { enum: ["SUCCESS","FAIL",null] },
    fail_reason: { bsonType: ["string","null"] },
    cycle_time_sec: { bsonType: ["double","int","null"], minimum: 0 },
    cut_success: { bsonType: ["bool","null"] }, place_success: { bsonType: ["bool","null"] },
    quality_status: { enum: ["OK","DAMAGED","UNKNOWN"] },   // 기본 UNKNOWN
    damage_type: { enum: ["BRUISE","CRUSH","CUT_MARK","DROP","NONE","UNKNOWN",null] },
    damage_source: { enum: ["GRIP","CUT","PLACE","UNKNOWN",null] },
    grip_force_n: { bsonType: ["double","int","null"], minimum: 0 }, grip_force_valid: { bsonType: ["bool","null"] },
    damage_label_by: { enum: ["SENSOR","VISION","HUMAN",null] } } } } });
db.harvest_logs.createIndex({ berry_id: 1 }, { unique: true });
// 앱 검증: status == "SUCCESS" 이면 cut_success && place_success (D8)

db.createCollection("harvest_results", { validator: { $and: [ { $jsonSchema: {
  bsonType: "object",
  required: ["task_id","event_id","berry_id","success","status","quality_status","arm_clear","slot_state","duration_sec","completed_stamp_ns"],
  properties: {
    task_id: { bsonType: "string" },        // work_items.work_id 참조 (앱 검증)
    event_id: { bsonType: "string" },       // processed_events.event_id 참조 (앱 검증)
    berry_id: { bsonType: "string" },       // harvest_logs.berry_id 참조 (앱 검증)
    robot_id: { bsonType: ["string","null"] }, crate_id: { bsonType: ["string","null"] },
    slot_index: { bsonType: ["int","null"], minimum: 0 },   // < crates.capacity (앱 검증)
    success: { bsonType: "bool" },
    status: { enum: ["SUCCESS","FAILED","CANCELLED"] },
    error_code: { bsonType: ["string","null"] },
    inside_crate: { bsonType: ["bool","null"] },
    quality_status: { enum: ["OK","DAMAGED","UNKNOWN"] },
    damage_type: { enum: ["BRUISE","CRUSH","CUT_MARK","DROP","NONE","UNKNOWN",null] },
    damage_source: { enum: ["GRIP","CUT","PLACE","UNKNOWN",null] },
    drop_height_m: { bsonType: ["double","int","null"], minimum: 0 },
    contact_force_n: { bsonType: ["double","int","null"], minimum: 0 },
    grip_force_n: { bsonType: ["double","int","null"], minimum: 0 },
    drop_height_valid: { bsonType: "bool" }, contact_force_valid: { bsonType: "bool" }, grip_force_valid: { bsonType: "bool" },
    damage_label_by: { enum: ["SENSOR","VISION","HUMAN",null] },
    post_place_image_ref: { bsonType: ["objectId","null"] },   // GridFS images._id
    arm_clear: { bsonType: "bool" },
    slot_state: { enum: ["FREE","OCCUPIED","QUARANTINED","NOT_RESERVED"] },
    duration_sec: { bsonType: ["double","int"], minimum: 0 },
    completed_stamp_ns: { bsonType: ["int","long"] } } } },
  { $or: [ { success: true, status: "SUCCESS" }, { success: false, status: { $ne: "SUCCESS" } } ] },
  { $or: [ { success: false }, { inside_crate: true, arm_clear: true } ] },
  { $or: [ { slot_index: null }, { slot_index: { $exists: false } }, { crate_id: { $type: "string" } } ] } ] } });
db.harvest_results.createIndex({ task_id: 1 }, { unique: true });
db.harvest_results.createIndex({ event_id: 1 }, { unique: true });
db.harvest_results.createIndex({ berry_id: 1 }, { unique: true, partialFilterExpression: { inside_crate: true } }); // 딸기는 상자에 한 번만

db.createCollection("crate_slots", { validator: { $jsonSchema: {
  bsonType: "object",
  required: ["crate_id","slot_index","slot_state","quality_status","updated_at"],
  properties: {
    crate_id: { bsonType: "string" }, slot_index: { bsonType: "int", minimum: 0 },
    slot_state: { enum: ["FREE","OCCUPIED","QUARANTINED"] },
    task_id: { bsonType: ["string","null"] }, berry_id: { bsonType: ["string","null"] },
    quality_status: { enum: ["OK","DAMAGED","UNKNOWN"] }, updated_at: { bsonType: "date" } } } } });
db.crate_slots.createIndex({ crate_id: 1, slot_index: 1 }, { unique: true });

db.createCollection("exchange_missions", { validator: { $and: [ { $jsonSchema: {
  bsonType: "object",
  required: ["mission_id","event_id","robot_id","crate_id","station_id","formation_position","exit_direction","success","status",
             "retry_count","duration_sec","travel_distance_m","final_transfer_phase","completed_stamp_ns"],
  properties: {
    mission_id: { bsonType: "string" }, event_id: { bsonType: "string" },
    robot_id: { bsonType: "string" }, crate_id: { bsonType: "string" },
    new_crate_id: { bsonType: ["string","null"] }, station_id: { bsonType: "string" },
    formation_position: { enum: ["FRONT","REAR"] }, exit_direction: { enum: [-1, 1] },
    success: { bsonType: "bool" }, status: { enum: ["SUCCESS","FAILED","CANCELLED"] },
    error_code: { bsonType: ["string","null"] },
    retry_count: { bsonType: "int", minimum: 0, maximum: 3 },
    duration_sec: { bsonType: ["double","int"], minimum: 0 }, travel_distance_m: { bsonType: ["double","int"], minimum: 0 },
    docking_error_x_m: { bsonType: ["double","int","null"] }, docking_error_y_m: { bsonType: ["double","int","null"] },
    docking_error_yaw_rad: { bsonType: ["double","int","null"] },
    final_transfer_phase: { enum: ["IDLE","UNLOADING","FULL_RECEIVED","LOADING_EMPTY","EMPTY_LOCKED","FAULT"] },
    completed_stamp_ns: { bsonType: ["int","long"] } } } },
  { $or: [ { success: true, status: "SUCCESS" }, { success: false, status: { $ne: "SUCCESS" } } ] },
  { $or: [ { success: false }, { new_crate_id: { $type: "string" } } ] },
  { $expr: { $ne: ["$new_crate_id", "$crate_id"] } },
  { $or: [ { formation_position: "FRONT", exit_direction: 1 }, { formation_position: "REAR", exit_direction: -1 } ] } ] } });
db.exchange_missions.createIndex({ mission_id: 1 }, { unique: true });
db.exchange_missions.createIndex({ event_id: 1 }, { unique: true });

db.createCollection("error_logs", { validator: { $jsonSchema: {
  bsonType: "object",
  required: ["error_id","last_event_id","session_id","error_code","severity","description","resolved","first_stamp_ns","last_stamp_ns","last_source_seq","updated_at"],
  properties: {
    error_id: { bsonType: "string" }, last_event_id: { bsonType: "string" }, session_id: { bsonType: "string" },
    robot_id: { bsonType: ["string","null"] }, task_id: { bsonType: ["string","null"] }, mission_id: { bsonType: ["string","null"] },
    error_code: { bsonType: "string" }, severity: { enum: ["INFO","WARN","ERROR","FATAL"] },
    description: { bsonType: "string" }, resolved: { bsonType: "bool" },
    first_stamp_ns: { bsonType: ["int","long"] }, last_stamp_ns: { bsonType: ["int","long"] },
    last_source_seq: { bsonType: ["int","long"], minimum: 0 }, updated_at: { bsonType: "date" } } } } });
db.error_logs.createIndex({ error_id: 1 }, { unique: true });
db.error_logs.createIndex({ robot_id: 1, error_code: 1 }, { partialFilterExpression: { resolved: false } });
```

태원·호태식·공통 컬렉션은 6.1 표의 필드로 `$jsonSchema`를 만들고, 키 열은 unique index로 둔다(`berry_id`, `capture_id`, `detection_id`, `sample_id`, `model_version`, `calibration_id`, `run_id`, `session_id`).

### 6.3 손상률 변수

나중에 딸기 손상률을 집계하려고 지금부터 필드를 둔다. 손상 판정 기준값은 추후 확정(민관 원문)이며, 기준이 없거나 측정이 무효면 `UNKNOWN`/`null`로 남긴다(정상으로 추정하지 않음).

| 필드 | 위치 | 값 | 의미 |
|---|---|---|---|
| `quality_status` | `harvest_logs`, `harvest_results`, `crate_slots` | OK / DAMAGED / UNKNOWN | 최종 품질 |
| `damage_type` | `harvest_logs`, `harvest_results` | BRUISE / CRUSH / CUT_MARK / DROP / NONE / UNKNOWN | 손상 종류 |
| `damage_source` | `harvest_logs`, `harvest_results` | GRIP / CUT / PLACE / UNKNOWN | 손상이 생긴 단계 (9 / 10 / 12) |
| `grip_force_n`, `grip_force_valid` | `harvest_logs`, `harvest_results` | N, bool | 파지력 (9단계) |
| `contact_force_n`, `contact_force_valid` | `harvest_results` | N, bool | 적재 시 접촉력 (12단계, 민관 `PlaceResult`) |
| `drop_height_m`, `drop_height_valid` | `harvest_results` | m, bool | 낙하 높이 (12단계, 민관 `PlaceResult`) |
| `damage_label_by` | `harvest_logs`, `harvest_results` | SENSOR / VISION / HUMAN | 판정 주체 |
| `post_place_image_ref` | `harvest_results` | GridFS `images._id` | 적재 후 이미지 (`kind=POST_PLACE`) |
| `loaded_count`, `damaged_count` | `crates` | int | 상자 수량 (민관 원문) |

손상률 = `damaged_count / loaded_count`. 집계 단위는 상자(`crates`), 세션·구역(`harvest_results` → `harvest_logs.session_id`, `strawberry.zone_id`), 원인(`damage_source`)별.

```javascript
// 세션·원인별 손상률
db.harvest_results.aggregate([
  { $match: { inside_crate: true } },
  { $lookup: { from: "harvest_logs", localField: "berry_id", foreignField: "berry_id", as: "h" } },
  { $unwind: "$h" },
  { $group: { _id: { session: "$h.session_id", source: "$damage_source" },
              loaded: { $sum: 1 },
              damaged: { $sum: { $cond: [ { $eq: ["$quality_status","DAMAGED"] }, 1, 0 ] } },
              unknown: { $sum: { $cond: [ { $eq: ["$quality_status","UNKNOWN"] }, 1, 0 ] } } } },
  { $project: { loaded: 1, damaged: 1, unknown: 1, damage_rate: { $divide: ["$damaged", "$loaded"] } } } ]);
```

`UNKNOWN`을 손상률 분모에 넣을지는 KPI 확정 시 정한다(9장).

### 6.4 이미지(GridFS)와 rosbag

- GridFS 버킷 `images`. 원문의 `image_uri`·`depth_uri`·`mask` 경로·모델 파일 경로는 모두 GridFS `_id`(`*_file_id`, ObjectId)로 바꿨다.
- `images.files.metadata`:

| 필드 | 값 |
|---|---|
| `session_id`, `capture_id`, `berry_id` | 연결 키 (없으면 null) |
| `kind` | RGB / DEPTH / MASK / POST_PLACE / TRAIN / CALIB / MODEL |
| `sha256` | 내용 해시 (중복 검사) |
| `encoding`, `width`, `height` | 영상 형식 (rgb8, 16UC1 등) |
| `stamp_ns` | 촬영 시각 |

- rosbag 원본은 드라이브에 저장하고 DB에는 `rosbag_uri`(드라이브 경로)와 `bag_time_ns`(bag 안 시각)만 기록한다(`capture`, `world_reference` 등).

### 6.5 입력 검증, 상태 구분, 영속 큐 (민관 원문 6.3~6.5)

#### 입력 검증 및 DB 반영 규칙

| 항목 | 규칙 |
| :--- | :--- |
| 타입 변환 | ROS `string → string`, `bool → bool`, `uint16/int32 → int`, `float32 → double`(정수값이 와도 허용), `uint64/int64 → int 또는 long`(validator가 둘 다 허용; 범위 확인은 앱); `PoseStamped → object`에 frame·stamp·position·quaternion 보존 |
| 64비트 범위 | ROS `uint64`인 순번·버전은 MongoDB `long` 범위인 `0~2^63-1`로 운용; 초과 거절. 스냅샷 미수신 초기 DB 버전은 `-1` |
| 미확인 값 | `inside_known=false → inside_crate=NULL`, 측정 유효성 false → 관련 수치 NULL, 예약 전 `slot_index=-1 → NULL`, 빈 식별자 → NULL |
| 수치 검증 | NaN·Inf·음수 시간/거리/힘·허용되지 않은 enum·잘못된 quaternion·누락 frame 거절. 도킹 오차는 부호 허용 |
| 팀 기존 데이터 | 카메라 좌표는 위치 3개, base Pose는 위치 3개+quaternion 4개, 관절 6개(rad) 저장. `backup_joints`와 배열 축 순서를 일치시킴 |
| 최초 ID 및 참조 | 로봇 등록·상자 capacity 확보 후 참조 생성. 이벤트가 먼저 도착하면 선행 스냅샷을 요청하고 제한 대기; capacity·상자 ID를 임의 생성하지 않음 |
| 중복 방지 | 트랜잭션 안에서 `processed_events`의 UNIQUE 키 삽입으로 처리권 획득. 충돌 시 기존 SHA-256 본문 해시 비교; 동일이면 재처리 없이 ACK |
| 이벤트 내용 충돌 | 같은 `event_id` 또는 `(source_id, source_seq)`에 다른 본문이면 `EVENT_ID_CONFLICT`; 성공 ACK 없이 격리 |
| 작업 중복 | `task_id`·`mission_id` 최종 결과도 유일. 다른 event_id로 같은 결과가 오면 의미 동등성 확인 후 무변경 처리; 충돌 결과는 격리 |
| 역순 상태 | 로봇·상자·작업은 `incoming.state_version > stored.state_version`일 때만 갱신. 동일 버전의 다른 내용은 오류; 이전 버전은 원문 이력만 저장 |
| 상자 관계 | 구 상자의 `robot_id`를 해제한 후 새 상자를 연결하고 `robots.active_crate_id`를 갱신. 두 방향 관계가 일치하는지 같은 트랜잭션에서 검사 |
| 수량·슬롯 | 유효한 `crate_after`로 절대 수량을 적용. 슬롯·상자 capacity·작업 ID를 검증하고 점유 슬롯을 다른 작업이 덮어쓰지 못하게 함 |
| 원자성 | 결과 행·확인된 슬롯·관련 스냅샷·최종 작업 상태·처리 이벤트를 한 번에 COMMIT. 하나라도 실패하면 전부 ROLLBACK |
| 일시적 불일치 | 선행 상태 미도착은 제한 대기·재조회 후 처리. 실제 슬롯/상자 충돌·불법 전이는 무한 재시도하지 않고 격리 |
| 오류 해결 역순 | 동일 `error_id`의 늦은 발생 이벤트로 해결 상태를 되돌리지 않도록 소유 생산자의 `source_seq` 비교 |

validator만으로 잡을 수 없는 슬롯 상한(`slot_index < capacity`), 로봇↔상자 양방향 일치, 허용 상태 전이, 스냅샷 버전, 쿼터니언 검사는 `data_validator.py`와 트랜잭션 내부 검사로 보완합니다. COMMIT 직후 ACK가 유실돼도 이벤트 유일 키로 저장 여부를 다시 확인합니다.

#### 성공 여부·진행 상태·품질의 구분

| `work_items.status` | DB `success` | 의미 |
| :--- | :--- | :--- |
| `PENDING` | NULL | 작업 시작 전 |
| `IN_PROGRESS` | NULL | 실행 중 |
| `WAITING` | NULL | 자원·장애물·상자 대기 |
| `RETRYING` | NULL | 제한 복구 중 |
| `SUCCESS` | TRUE | 물리적 작업 및 안전 복귀 완료 |
| `FAILED` | FALSE | 최종 실패 |
| `CANCELLED` | NULL | 취소 종료; 성공/실패 평가 집계는 추후 확정 |

ROS 최종 결과의 `bool success`에는 NULL이 없으므로 취소 Result는 `success=false, status="CANCELLED"`로 보내고, `work_items.success`는 NULL로 저장합니다. 결과 원문·`harvest_results`·`exchange_missions`의 bool은 수신값을 보존합니다.

문혁 원문 `harvest_logs.status`의 `SUCCESS` / `FAIL` 표기는 유지하며 신규 작업 상태의 `FAILED`와 어댑터에서 변환합니다. `cut_success`와 `place_success`가 모두 참인 경우만 기존 수확 성공으로 갱신합니다. 품질은 `quality_status`로 별도 기록하고, 품질 UNKNOWN을 정상으로 추정하지 않습니다. 기존 `db_logger_node.py`와 신규 `db_node.py`가 최종 상태를 서로 덮어쓰지 않도록 최종 갱신 책임을 `db_manager.py`로 통합하는 것을 제안합니다.

`PlaceResult.duration_sec`는 적재 구간, `ExchangeResult.duration_sec`는 교환 구간입니다. `harvest_logs.cycle_time_sec`는 문혁 원문 정의의 **좌표 수신부터 적재 완료까지**이며 적재 시간으로 대체하지 않습니다. 전체 사이클 시작 시각은 기존 Main/DB 로깅과 연결하여 계산합니다.

#### 영속 큐 및 DB 장애

생산자 outbox에는 `(event_id PK, topic, interface_type, payload, payload_hash, retry_count, next_attempt, state)`를, DB 노드 inbox/격리 큐에는 수신 원문·검증 오류·수신 UTC 시각을 보존합니다. 이 SQLite 큐는 중앙 MongoDB의 `processed_events`와 별개입니다.

중앙 DB 장애 시 물리 작업을 되돌리지 않고 미저장 이벤트를 재전송합니다. 재시도 간격·상한·최대 큐 크기는 추후 확정합니다. 로컬 디스크 기록 자체가 실패하거나 큐 상한에 도달하면 새 작업 시작을 차단하고 진행 중 동작을 안전하게 마무리합니다. 영속 기록이 없는 상태로 계속 수확하여 데이터를 잃는 정책은 사용하지 않습니다.

---

## 7. CP 목록과 평가지표

### 7.1 ⭐ CP 목록

CP는 다음 단계로 넘어가기 전에 반드시 통과해야 하는 검증 지점이다.

| CP | 단계 | 파트 | 노드 | 통과 조건 (제안값) | 실패 시 |
|---|---|---|---|---|---|
| CP1 | 작업 전 | 공통 | CAL3 캘리브레이션 검증 | 기준점 오차 ≤ 2 mm | 재캘리브레이션, 작업 시작 금지 |
| CP-T | 4 | 태원 | 완숙 딸기 확정 | K-of-N 5프레임 중 3회+, conf ≥ 0.75, 실효 범위 안, 완숙 | 지나감 (주행 유지) |
| CP-A | 7 | 호태식 | H4D 카메라 pose 유효 | FK 차이 ≤ 1 mm, TF 시간차 ≤ 20 ms | 재촬영 3회 → `CAPTURE_FAILED` |
| CP3 | 7 | 호태식 | H14 수확 대상 딸기 | 익음, conf ≥ 0.5 | `NO_TARGET` |
| CP5 | 7 | 호태식 | H26 프레임 간 좌표 일치 | σ ≤ 5 mm, 또는 단일 프레임 + conf ≥ 0.8 | `SKIPPED` |
| CP6 | 7 | 호태식 | H28 응답 생성 | 필수 필드, frame_id = `m0609_base`, 단위 m | 항목 제외 |
| CP-M1 | 8 | 문혁 | MALIGN BBox 중앙 정렬 | 오차 ≤ `tolerance_px` (예: 25 px) | 재접근 최대 3회 → `BBOX_LOST` |
| CP-M2 | 10 | 문혁 | MCHKCUT 절단 확인 | 줄기 BBox 소실 | 털기 최대 2회 → `CUT_FAIL` |
| CP-L1 | 11 | 민관 | LP3 절단·파지 확인 및 데이터 최신 | `cut_confirmed && gripper_holding`, stamp·TF 유효 | 그리퍼 유지·안전 정지 |
| CP-L2 | 11 | 민관 | LP8 잠금·예약·정지 재확인 | 주행 잠금·슬롯 예약 성공, 정지 | 부분 예약 보상 정리 |
| CP-L3 | 12 | 민관 | LP17 상자 내부 적재 확인 | `inside_known && inside_crate` | `BERRY_DROPPED` / `PLACEMENT_UNCERTAIN` |
| CP-L4 | 12 | 민관 | LP21·LP32 암 이탈·안전 복구 | 실제 TCP·관절 피드백으로 이탈 확인 | 주행 잠금 유지 |
| CP-L5 | 교환 | 민관 | LE11 도킹 오차 | X/Y ±0.003 m, yaw ±0.008727 rad | 재도킹 조건 검사 (최대 3회) |

### 7.2 평가지표

파트별 원문 지표와 목표를 그대로 둔다.

| 파트 | 지표 | 목표 | 본문 |
|---|---|---|---|
| 태원 1 | 초기화 시간, 노드 기동 성공률, RTF | RTF ≥ 0.8 | 4.1 |
| 태원 2 | CTE(cm), 속도 안정성, 충돌 횟수 | 충돌 0회 | 4.1 |
| 태원 3 | FPS, 전송 지연, Zone 판정 정확도 | FPS ≥ 15, < 100 ms | 4.1 |
| 태원 4 | Precision, Recall, mAP@0.5, 완숙 분류 정확도, 추론 시간, 범위 외 오탐 차단율 | < 50 ms/frame | 4.1 |
| 태원 5 | 정지 위치 정밀도, 정지 시간, Reachability 만족률 | ±20 mm | 4.1 |
| 호태식 7 | mAP, 파지점 3D RMSE, 프레임 간 σ, 응답 지연, 필드 오류율 | ≤ 5 mm, ≤ 5 mm, ≤ 1 s, 0 % | 4.2.6 |
| 문혁 8~10 | 파지 정밀도·성공률, 절단 완결성, 사이클 타임, 경로 생성·복구율 | ≤ 5 mm·≥ 90 %, ≥ 95 %(98 %), ≤ 12 s ⚠, ≥ 98 %·≥ 85 % | 4.3.6 |
| 민관 11~12 | 추후 확정 | 추후 확정 | 4.4 |
| 공통 | 손상률 (6.3) | 추후 확정 | 6.3 |

---

## 8. 오류 코드 통합표

코드 체계가 파트마다 다르므로 원래 표기를 그대로 두고 한 표에 모았다. 상세 처리는 각 본문.

| 코드 | 파트 | 단계 | 발생 조건 | 처리 |
|---|---|---|---|---|
| `E1` | 태원 | 1 | USD 로드 실패, Physics 초기화 >30 s, 필수 노드 미응답 | 최대 3회 재시도 후 안전 중단 |
| `ERR_TF_OR_SENSOR_TIMEOUT (302)` | 태원 | 2 | `/tf` 변환 불가, `/odom`·`/scan` 200 ms 이상 미수신 | 주행 Abort, 감속 정지 |
| `ERR_NAV_BLOCKED (301)` | 태원 | 2, 5 | Costmap 차단 + Recovery 실패 | `/cmd_vel` 0, 관리자 알람 |
| `E3` | 태원 | 3 | 프레임 타임아웃 >200 ms, RGB-Depth stamp 불일치 | 드롭 기록, 스트림 재요청 |
| `E4` | 태원 | 4 | 미감지·범위 밖·K-of-N 미달·미완숙 | 정지 안 함, 저속 주행 유지 |
| `E5` | 태원 | 5 | 제동 슬립으로 작업 반경 이탈 | 미세 보정 최대 2회, 실패 시 스킵 |
| `CAPTURE_FAILED` | 호태식 | 7 | 동기 실패·카메라 pose 무효 3회, 처리 3 s 초과 | `GetGraspPoint` `success=false` |
| `NO_TARGET` | 호태식 | 7 | CP3 불통과 | `success=false`, 주행 재개 |
| `SKIPPED` | 호태식 | 7 | CP5 불통과, 깊이 무효 | 해당 딸기 응답에서 제외 |
| `ROUTE_FAIL` / `PLAN_FAIL` | 문혁 | 8 | IK 실패·충돌 경로, 접근 방향 재시도 3회 소진 | 대상 스킵 |
| `BBOX_LOST` | 문혁 | 8 | BBox 중앙 이탈, 재접근 3회 소진 | 대상 실패 |
| `CUT_FAIL` | 문혁 | 10 | 잔여 줄기, 털기 2회 소진 | 대상 실패 |
| `HOLDING_UNCONFIRMED` | 문혁·민관 | 10~11 | 파지 확인 불가 | `CutDone` 미발행, 그리퍼 유지 |
| `COMM_TIMEOUT`, `TF_INVALID` | 민관 | 11~12 | 통신·TF 무효 | 4.4.3 주요 오류 표 |
| `NO_AVAILABLE_ROBOT`, `WAIT_CRATE` | 민관 | 11 | 적재 가능한 A/B 없음 | 다음 절단 금지 |
| `RESERVATION_FAILED` | 민관 | 11 | 잠금·예약 실패 | 보상 정리 |
| `MOTION_LOCKED`, `ARM_CLEARANCE_FAILED` | 민관 | 11~12 | 주행 잠금·암 이탈 미확인 | 소유자만 해제 |
| `ARM_IK_FAILED` | 민관 | 11 | 슬롯 경로 IK 실패 | 제한 횟수 재계획 |
| `BERRY_DROPPED`, `PLACEMENT_UNCERTAIN`, `BERRY_DAMAGED` | 민관 | 12 | 낙하·위치 불명·손상 | 슬롯 해제/격리/점유 유지 |
| `PATH_BLOCKED`, `TRAFFIC_CONFLICT`, `WAIT_STATION`, `EMPTY_CRATE_NONE` | 민관 | 교환 | 경로·스테이션·빈 상자 | 제한 대기 |
| `DOCKING_RETRY_EXCEEDED`, `DOCKING_UNSAFE` | 민관 | 교환 | 재도킹 소진·불안전 | 정지, 운영 복구 |
| `CONVEYOR_JAM`, `CRATE_LOCK_FAILED`, `RETURN_FAILED` | 민관 | 교환 | 인계·고정·복귀 실패 | 4.4.3 |
| `INVALID_DATA_FORMAT`, `UNSUPPORTED_SCHEMA`, `EVENT_ID_CONFLICT`, `DATA_INCONSISTENCY` | 민관 | DB | 형식·내용 충돌 | 격리, 실패 ACK |
| `DB_CONNECTION_FAILED`, `LOCAL_STORAGE_FAILED`, `EVENT_QUEUE_FULL` | 민관 | DB | 저장 장애 | 로컬 큐 / 새 작업 차단 |
| `ESTOP_ACTIVE` | 민관 | 전체 | 비상 정지, 취소, 노드 재시작 | 안전 정지, 잠금 유지 |

---

## 9. 남은 합의 항목

| # | 항목 | 관련 파트 | 현재 문서의 가정 |
|---|---|---|---|
| 1 | 1단계(시뮬레이션 시작) 담당자 | 태원, 전체 | 태원 원문 그대로 사용 |
| 2 | 캘리브레이션·학습·평가 담당자 | 전체 | 4.5, 담당 미정 |
| 3 | 주행 재개 인터페이스 `/nav/resume_patrol` (`std_srvs/srv/Trigger`) 채택 | 태원, 문혁 | 신규 제안 (3장) |
| 4 | 3단계 Scan Pose 이동(`/dsr01/motion/move_joint` 직접 호출)을 `robot_control_adapter.py` 단일 암 실행권으로 거칠지 | 태원, 민관 | 미정 |
| 5 | 한 정지 위치에서 딸기 여러 개일 때 처리 순서 | 호태식, 문혁 | confidence 내림차순 |
| 6 | 사이클 타임 KPI 측정 구간 (문혁 ≤ 12 s는 11~12단계 포함, 민관 KPI 미정) | 문혁, 민관 | 문혁 원문 유지 |
| 7 | 접근 방향 재시도(`PlanApproach.attempt`) 딸기당 최대 횟수와 회전 후보 | 문혁 | 3회, ±10°/±20° (제안값, D13) |
| 8 | `T_amr_m0609` (AMR `base_link` → `m0609_base`) 값 | 태원, 호태식 | URDF 또는 실측 |
| 9 | 그리퍼 개방 I/O 극성 (index 1, value 0) 실기 확인 | 문혁, 민관 | 문혁 정의 사용 |
| 10 | 손상률 분모에 `UNKNOWN` 포함 여부, 손상 판정 기준값 | 민관, 전체 | 추후 확정 |
| 11 | 민관 원문 7.4의 연동 항목 (B 후방 도달성, MiR 플랫폼·API, 재도킹 수치 등) | 민관, 전체 | 4.4.3 표 |
| 12 | `/robot/world_pose` 유효 판정 (stamp 경과 2 s, `/odom` 정지 확인) | 태원, 문혁 | 제안값 (3.1) |
| 13 | `GetGraspPoint` `CAPTURE_FAILED` 시 재요청 1회, 서비스 무응답 5 s | 호태식, 문혁 | 제안값 (3.1) |
| 14 | `robot_control_adapter.py` 변환 함수 이름·제공 방식 (라이브러리 / 노드) | 전체 | `to_dsr_posj`, `from_dsr_posx`, `to_dsr_posx` 제안 |
| 15 | D13 채택: 7→8 인계를 파지점 x, y, z(`GetGraspPoint`)로 바꾸고 자세 생성을 문혁으로 이관 | 호태식, 문혁 | 이 문서의 가정 (2026-12-11) |
| 16 | 파지점 정의 (열매 중심 / 카메라 쪽 표면점), 열매 반지름 추정 방식 | 호태식, 문혁 | 열매 중심, r = bbox 폭 기반 (기본 15 mm) |
| 17 | 기본 접근 방향 (베이스→파지점 수평 / 촬영 시 카메라 시선) | 문혁 | 베이스→파지점 수평 |
| 18 | 시뮬레이션 카메라 토픽(`/rgb`, `/depth`, `/camera_info`)을 4단계(태원)도 같이 쓸지, frame `sim_camera` ↔ `camera_color_optical_frame` 연결 | 태원, 호태식 | 7단계만 시뮬레이션 토픽 사용 |
| 19 | 시뮬레이션 씬에 TF·`joint_states` 발행 노드 추가 (H4 FK용) | 호태식, 태원 | 미정 |

---

## 10. 통합 시 변경 이력

원문 대비 통합본에서 바뀐 것. 이 장에는 폐지된 옛 이름이 그대로 적혀 있다.

| 원문 | 원문 내용 | 통합본 | 근거 |
|---|---|---|---|
| 전체 | 메시지 패키지 `cobot3_msgs`(메인 v2, 호태식) / `strawberry_msgs`(문혁, 민관) | `strawberry_msgs` 단일 | D9 |
| 전체 | 딸기 ID `strawberry_id`(호태식) / `berry_id` | `berry_id` | D10 |
| 전체 | 팔 베이스 `base_link`(문혁), `arm_base_link`(민관), `m0609_base`(메인, 호태식) | `m0609_base`. `base_link`는 AMR 전용 | D10 |
| 전체 | 대형 기준 `harvest_base_link`(민관) | `base_link` | D10 |
| 전체 | 툴 `tcp`(메인 v2) | `m0609_tcp` | D10 |
| 전체 | ROS 2 Humble 링크(민관) | Jazzy | 1.3 |
| 전체 | DB PostgreSQL + SQL DDL(민관), 테이블(전원) | MongoDB 컬렉션 + `$jsonSchema` validator + 인덱스 | D11 |
| 전체 | `image_uri`, `depth_uri`, 파일 경로 | GridFS `*_file_id` | D12 |
| 메인 v2 | L1 구역 중앙 이동·정렬(Z1~Z6, CP2) | 삭제. 태원 1~5단계로 대체 | 담당 배정 |
| 메인 v2 | L2~L4 관측·탐지·좌표(C1~C5, D1~D7, P1~P10), 다중 관측 자세 순회 | 호태식 6~7단계로 대체, 관측 자세 1개 | D2 |
| 메인 v2 | L5 작업 가능성 검증(V1~V4), L6 로봇 명령(R1~R10) | 문혁 8~10단계 + 재계산 루프, 민관 11~12단계로 대체 | 담당 배정 |
| 메인 v2 | 컬렉션 `zone_alignment`, `harvest_job`, `robot_command`, `fault_log` | 삭제 (태원·문혁·민관 컬렉션으로 대체) | 4.4 |
| 메인 v2 | L7 학습 파일 manifest, JSONL | MongoDB `train_images`, `annotations`, `dataset_versions`, `training_runs`, `model_registry` | D11, D12 |
| 태원 | `/robot/world_pose` 구독자 미지정 | `ros_main_node.py`, `perception/world_reference.py` | D1 |
| 태원 | 정지 후 주행 재개 방법 없음 | `/nav/resume_patrol` 서버 (⚠ 제안) | 3장 |
| 태원 | 깊이 토픽 1개 | 4단계 32FC1 / 7단계 aligned 16UC1 병기 | D3 |
| 태원 | DB "테이블" | 컬렉션 | D11 |
| 호태식 | 입력 `/robot/scan_ready` (`ScanReady`), `/zone/world_reference` | `/robot/world_pose` + `GetStemPose` 요청 | D1, D5 |
| 호태식 | 출력 `/strawberry/cut_target` (`CutTarget`, posx mm·ZYZ deg) | `GetStemPose` 응답 (`PoseStamped`, m·quaternion) | D5 |
| 호태식 | `/perception/scan_result` (`ScanResult`) | `GetStemPose` 응답 `success`/`message` | D5 |
| 호태식 | `/perception/request_view` (`RequestView`), D7 재관측 | 폐지. 대상 보류 `SKIPPED` | D2 |
| 호태식 | P5 다중 시점 융합, CP5 시점 간 σ | 같은 자세 다중 프레임 융합, 프레임 간 σ | D2 |
| 호태식 | P7 ZYZ 변환·왕복 검증 | quaternion 자세 생성. ZYZ 변환은 `robot_control_adapter.py` | D5 |
| 호태식 | `RecomputeApproach` 요청 `target_id`, 응답 `CutTarget target` | 요청 `berry_id`, 응답 `PoseStamped target_pose` | D5, D6 |
| 호태식 | 파일 `localization/world_reference.py`, `planning/pose_to_posx.py`, `localization/to_world.py` | `perception/world_reference.py`, `perception/pose_to_target.py`, `perception/to_world.py`, 신규 `perception/stem_pose_server.py` | 정리 |
| 호태식 | DB `cut_target` 테이블 | `stem_targets` 컬렉션, 신규 `world_reference` 컬렉션 | D5 |
| 호태식 | 노드 ID C3~P10 | H0~H30 | 정리 |
| 문혁 | `GetStemPose` 응답 `camera_color_optical_frame` 기준 | `m0609_base` 기준, `berry_ids`·`confidences`·`sigma_mm` 추가 | D5 |
| 문혁 | `tf_route_node.py` TF2 변환 (camera → base_link) | frame·stamp 검증만 | D5 |
| 문혁 | `PlanApproach` 요청 `target_pose_cam` | `target_pose`, `status_code`에 `FRAME_INVALID` 추가 | D5 |
| 문혁 | 경로 실패 시 즉시 스킵 | `RecomputeApproach` 최대 3회 후 스킵 | D6 |
| 문혁 | (없음) | `RecomputeApproach` 클라이언트는 `ros_main_node.py`. `reject_reason` ← `PlanApproach.status_code`, `FRAME_INVALID`은 재계산 안 함 | D6, 최종 검토 |
| 문혁 | `/robot/world_pose` 수신 = 정지 | stamp 신선도·`/odom` 정지 확인 후에만 처리 | 최종 검토 |
| 호태식·문혁 | `GetStemPose` 실패 응답 처리 없음 | `NO_TARGET`(전부 SKIPPED 포함) → 주행 재개, `CAPTURE_FAILED` → 1회 재요청 후 주행 재개 | 최종 검토 |
| 민관 | validator 정수 `long`, 실수 `double` 단일 타입 | `["int","long"]`, `["double","int"]` 허용 (PyMongo 호환) | 최종 검토 |
| 문혁 | `/vision/check_stem_bbox` 서버 "Vision Node" | 문혁 `stem_tracker.py` | D7 |
| 호태식·문혁 | `/vision/get_stem_pose` (`GetStemPose`), 응답 `stem_poses` (`PoseStamped`, 줄기 절단 자세) | `/vision/get_grasp_point` (`GetGraspPoint`), 응답 `grasp_points` (`PointStamped`, 파지점 x·y·z) | D13 |
| 호태식 | H15~H17 줄기 절단점 검출, CP4, H27 절단 자세 생성, `perception/stem_pose.py`, `perception/pose_to_target.py` | 삭제. H21을 파지점 깊이 추출(`perception/grasp_depth.py`)로, 서버를 `perception/grasp_point_server.py`로 | D13 |
| 호태식·문혁 | `/perception/recompute_approach` (`RecomputeApproach`, 호태식 서버) | 폐지. `PlanApproach.attempt`로 문혁 `tf_route_node.py` 내부 재시도 | D6, D13 |
| 문혁 | `PlanApproach` 요청 `target_pose` (`PoseStamped`) | 요청 `grasp_point` (`PointStamped`) + `attempt`, 자세는 `tf_route_node.py`가 생성 | D13 |
| 호태식·문혁 | DB `stem_targets`, `detection.cut_uv_A/B·stem_valid`, `harvest_logs.stem_pose_cam/base` | `stem_targets` 삭제, `detection.grasp_uv`, `harvest_logs.grasp_point_cam/base`·`target_pose_base` | D13 |
| 호태식 | 카메라 `/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw` (16UC1) | 시뮬레이션 `/rgb`, `/depth` (32FC1), `/camera_info` (`pick_place_cube_ros.usd`) | D3, D13 |
| 문혁 | 절단 후 `MoveBasket`, `DB_FINAL status=SUCCESS` | 파지·TCP 확인 → `CutDone` 발행. 적재는 민관, 최종 성공은 적재 후 | D8 |
| 문혁 | `harvest_logs` | `recompute_count`, `cut_success`, 손상 필드 추가 | D6, D11 |
| 문혁 | 두산 서비스 직접 호출 | `robot_control_adapter.py` 경유 | 1.2 |
| 민관 | `harvest_base_link`, `arm_base_link` | `base_link`, `m0609_base` | D10 |
| 민관 | PostgreSQL SQL (6.2) | MongoDB validator (6.2) | D11 |
| 민관 | 그리퍼 개방 I/O 추후 확정 | 문혁 정의 index 1, value 0 (⚠ 극성 확인) | 4.4 |
| 민관 | 노드 ID P*, E*, D* | LP*, LE*, LD* | 정리 |
| 민관 | 색상 classDef (inputGreen 등) | 통합 팔레트 (1.6) | 정리 |
