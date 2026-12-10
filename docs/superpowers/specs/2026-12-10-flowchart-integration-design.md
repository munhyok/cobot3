# 딸기 수확 로봇 플로우차트 통합 설계

- 작성일: 2026-12-10
- 대상 파일: `docs/flowchart/strawberry_robot_flowchart_main_1.md` (통합 결과를 이 파일에 덮어씀)
- 원본: `start_flowchart_taewon.md`, `perception_part_spec_hoteasik.md`, `strawberry_collect_munhyok.md`, `strawberry_loading_minkwan.md`

## 1. 목적

팀원들이 코드를 구현할 때 기준으로 삼을 **단일 문서**를 만든다. 12단계 정상 수확 흐름을 4개 파트 문서 기준으로 이어 붙이고, 파트 경계에서 충돌하던 인터페이스·이름·단위를 하나로 확정한다.

### 목표
- 12단계 각 단계의 담당 파트, 입력·출력, 노드·파일, 인터페이스, DB, 예외가 한 파일 안에 있다.
- 파트 사이 인계(5→6, 7→8, 10→11, 12→다음 주행)가 송신 측과 수신 측 모두 같은 이름·타입·단위로 적혀 있다.
- 원문 대비 무엇이 바뀌었는지 파트별로 추적할 수 있다.

### 비목표
- 실제 코드, launch, `.msg` 파일 생성은 하지 않는다.
- 파트 내부 알고리즘·수치는 새로 설계하지 않는다(담당 문서 내용 유지).
- KPI 목표치를 새로 정하지 않는다.

### 실패로 보는 것
- 같은 대상을 두 이름으로 부르는 것(`base_link` 이중 의미, `strawberry_id`/`berry_id` 혼용 등).
- 결정 사항과 다른 원문 내용이 수정 없이 남는 것.
- 담당 파트 원문의 세부 내용(예외, DB 컬럼, 메시지 필드)이 통합 과정에서 빠지는 것.

## 2. 단계별 담당

| 단계 | 내용 | 담당 | 기준 문서 |
|---|---|---|---|
| 1 | 시뮬레이션 시작 | 태원 (원문에 포함되어 있어 그대로 사용, 담당 확인 필요) | taewon |
| 2~5 | 통로 주행, 구역 진입·카메라, 1차 탐지, 정지 | 태원 | taewon |
| 6~7 | 월드 좌표 수신·기록, 상세 탐지·줄기 좌표 | 호태식 | hoteasik |
| 8~10 | 접근, 파지, 절단 (정렬·절단 확인 포함) | 문혁 | munhyok |
| 11~12 | 적재 이동, 적재, A/B 교대·상자 교환, 적재 DB | 민관 | minkwan |
| 공통 | 캘리브레이션, 모델 학습, 성능 평가 | 담당 미정 | main_1 (기존 L0·L7·L8) |

## 3. 확정된 결정 (사용자 결정)

| # | 결정 |
|---|---|
| D1 | 5→6 인계는 태원 기준 `/robot/world_pose` (`geometry_msgs/msg/PoseStamped`, `frame_id=map`, Reliable + Transient Local). 호태식의 `ScanReady`, `/zone/world_reference` 입력은 폐지. |
| D2 | Scan Pose 전환은 태원 3단계에서 1회. 다중 관측 자세 순회와 `RequestView`는 폐지. |
| D3 | 카메라 깊이 토픽은 두 가지 모두 기재: 태원 `/camera/depth/image_raw` (32FC1, m), 호태식 `/camera/aligned_depth_to_color/image_raw` (16UC1, mm). |
| D4 | 4단계(원거리 존재 판별, 태원)와 7단계(상세 탐지, 호태식)는 별개 탐지이며 서로 다른 모델을 쓴다. |
| D5 | 7→8 인계는 Service. 문혁의 기존 `/vision/get_stem_pose` (`GetStemPose`)를 사용한다. |
| D5-A | 응답 좌표는 **`m0609_base` 기준 `PoseStamped` (m, quaternion)**. 카메라→베이스 변환은 호태식 담당. ZYZ(deg)·mm 변환은 두산 서비스 호출 직전 어댑터에서만 한다. |
| D6 | 경로 생성 실패 시 문혁이 `RecomputeApproach`로 접근 방향 재계산을 요청한다. 횟수 상한 제안값 3회, 소진 시 `ROUTE_FAIL` 건너뜀. |
| D7 | `/vision/check_stem_bbox` (정렬 확인·절단 확인) 서버는 문혁 파트. |
| D8 | 10→11 경계는 민관 기준: `HarvestStem`은 절단에서 끝나고 `CutDone` 발행 → `PlaceBerry`가 `MoveBasket`을 감싼다. 최종 성공 기록은 `PlaceResult` 이후. |
| D9 | 메시지 패키지는 기존 정의 우선: `strawberry_msgs` 단일. `cobot3_msgs`는 사용하지 않는다. |
| D10 | 이름은 혼동 없게 작성자가 정한다(4장). |
| D11 | 중앙 DB는 MongoDB. rosbag 원본은 드라이브, 학습 데이터와 작업 로그는 MongoDB. 손상률 집계용 변수를 둔다. |
| D12 | 이미지(촬영·학습·적재 후)는 MongoDB GridFS에 저장한다. |

## 4. 작성자가 정한 사항 (검토 대상)

### 4.1 이름 규칙

| 대상 | 통일 이름 | 원문의 다른 이름 |
|---|---|---|
| 수확 로봇 AMR 본체 | `base_link` | minkwan `harvest_base_link` |
| M0609 팔 베이스 | `m0609_base` | munhyok `base_link`, minkwan `arm_base_link` |
| M0609 툴 끝 | `m0609_tcp` | main `tcp` |
| 카메라 광학 프레임 | `camera_color_optical_frame` | 동일 |
| 적재 로봇 | `robot_a/base_link`, `robot_b/base_link` | 동일 |
| 상자 | `crate_<crate_id>` | 동일 |
| 딸기 ID | `berry_id` | hoteasik `strawberry_id` |
| 기타 ID | `session_id`, `zone_id`, `capture_id`, `detection_id`, `task_id`, `mission_id` | |
| 두산 namespace | `dsr01` | |
| ROS 2 배포판 | Jazzy (`docs/code/interface.md`, 저장소 코드 양식 기준) | minkwan의 Humble 링크는 Jazzy로 교체 |

### 4.2 단위
- ROS 인터페이스(토픽·서비스·액션·TF): m, rad, quaternion, s.
- 두산 `MoveJoint`(deg), `MoveLine`(mm, ZYZ deg) 변환은 `robot_control_adapter.py` 한 곳에서만.
- 호태식 P7 "ZYZ 변환"은 "절단 자세(quaternion) 생성"으로 바뀌고, ZYZ 왕복 검증은 어댑터로 이동.

### 4.3 인터페이스 변경
- `GetStemPose.srv`: 요청은 그대로. 응답 `stem_poses`의 frame을 `m0609_base`로 바꾸고, 뒤에 `string[] berry_ids`, `float32[] confidences`, `float32[] sigma_mm`를 추가(기존 필드 순서 유지). `scan_trigger=true` 요청이 촬영·탐지 파이프라인을 시작시킨다. 처리 제한 3 s.
- 호태식 `ScanResult` 토픽은 폐지하고 `GetStemPose` 응답의 `success`·`message`가 대신한다 (`OK` / `NO_TARGET` / `CAPTURE_FAILED`).
- `PlanApproach.srv`: 요청 필드 `target_pose_cam` → `target_pose` (frame `m0609_base`). 응답의 `target_pose_base` 유지. `tf_route_node`는 변환 대신 frame·stamp 검증만.
- `RecomputeApproach.srv`: `strawberry_msgs`로 이동, 서비스명 `/perception/recompute_approach` 유지. 응답 `CutTarget target` → `geometry_msgs/PoseStamped target_pose`. 호출자는 문혁 `tf_route_node.py`.
- `CutTarget.msg`: 폐지(내용은 `GetStemPose` 응답으로 흡수). 호태식 DB `cut_target` 테이블은 `stem_targets`로 이름 변경.
- 호태식 `T_world_base` 기록값: `/robot/world_pose` × 고정 `T_amr_m0609`(URDF)로 직접 계산. `zone_id`는 같은 `zones.yaml`의 `robot_bounds`로 조회.
- 12단계 후 주행 재개: 원문 어디에도 없음. **신규 제안** `/nav/resume_patrol` (`std_srvs/srv/Trigger`, 서버 `nav2_patrol_node.py`, 호출자 `ros_main_node.py`). 정지 위치의 모든 딸기 처리 후 호출. 팀 확인 필요로 표시.
- 호태식 다중 시점 융합(P5, CP5): 관측 자세가 1개이므로 **같은 자세에서 연속 프레임 여러 장의 median 융합**으로 바꾼다(문혁 `GetStemPose` 원문의 "다중 프레임 중앙값"과 일치). CP5 조건 σ ≤ 5 mm는 프레임 간 σ로 적용.
- 가림·두 방법 불일치(CP4)·깊이 무효: `RequestView`가 없으므로 해당 딸기는 `SKIPPED`로 기록하고 응답에서 제외.
- `ros_main_node.py`(문혁 Main Node)가 6~12단계를 이어 주는 오케스트레이터다: `world_pose` 수신 → `GetStemPose` → `PlanApproach` → `HarvestStem` → `CutDone` → `HarvestReady` 수신 → 다음 딸기 또는 `/nav/resume_patrol`.
- 그리퍼 I/O: 문혁 정의(index 1 그리퍼, 2 커터)를 우선 사용. 민관의 개방은 index 1 value 0.

### 4.4 DB (사용자 결정: MongoDB)
- **중앙 DB는 MongoDB** (D11). 작업 로그와 **학습 데이터**를 함께 넣는다. rosbag 원본은 드라이브에 두고 DB에는 위치만 기록한다.
- 원문의 "테이블"은 MongoDB **컬렉션**으로 옮긴다. 파트별 이름·필드는 유지: 태원 5개, 호태식 `capture`·`detection`·`strawberry`(키 `berry_id`)·`stem_targets`·`perception_fault`, 문혁+민관 `harvest_logs`(민관 확장판) 외 민관 컬렉션.
- 민관 PostgreSQL DDL(6.2) → 컬렉션별 `$jsonSchema` validator + 인덱스로 변환. FK는 참조 필드 + 애플리케이션 검증(`data_validator.py`), CHECK는 validator, UNIQUE는 unique index(`processed_events.event_id`, `(source_id, source_seq)`, `harvest_results.berry_id` partial 등).
- 원자성: 민관의 "한 트랜잭션 COMMIT" 규칙은 MongoDB 멀티 도큐먼트 트랜잭션으로 유지 → **replica set 구성 필요**(단일 노드도 1-member replica set).
- 생산자 로컬 outbox(SQLite)는 중앙 DB가 아니라 장애 대비 로컬 버퍼이므로 유지(작성자 판단).
- 메인 v2의 `zone_alignment`, `harvest_job`, `robot_command`, `fault_log`는 삭제. `calibration`, `model_registry` 유지.
- 공통 연결 키: `session_id`, `zone_id`, `berry_id`. rosbag 참조: `rosbag_uri`(드라이브 경로)와 `bag_time_ns`(bag 안 시각).
- **이미지 저장 (D12, 사용자 결정): MongoDB GridFS.** 촬영 RGB·depth, 학습용 이미지, 적재 후 이미지를 GridFS(`images` 버킷)에 저장하고, 원문의 `image_uri`·`depth_uri`·`post_place_image_ref`는 GridFS `file_id`(ObjectId)로 바꾼다. GridFS 파일 metadata에 `session_id`, `capture_id`, `berry_id`, `kind`(RGB/DEPTH/POST_PLACE/TRAIN), `sha256`을 둔다.
- **학습 데이터 컬렉션** (메인 v2 L7의 파일 기반 manifest를 대체): `train_images`(GridFS `file_id`, 출처 `capture_id`, `sha256`, 상태), `annotations`(bbox·줄기 keypoint·mask `file_id`·class·annotator·reviewed), `dataset_versions`(split별 sample_id 목록, 구역·날짜 기준 분할), `model_registry`. 저신뢰·실패 샘플을 `capture`에서 `train_images`로 복사가 아니라 참조로 연결한다.
- **손상률 변수** (나중에 집계하기 위해 지금 필드를 둔다):
  - `harvest_logs` / `harvest_results`: `quality_status`(OK/DAMAGED/UNKNOWN), `damage_type`(BRUISE/CRUSH/CUT_MARK/DROP/NONE/UNKNOWN), `damage_source`(GRIP/CUT/PLACE/UNKNOWN), `grip_force_n`, `contact_force_n`, `drop_height_m`, 각 수치의 `*_valid`, `damage_label_by`(SENSOR/VISION/HUMAN), `post_place_image_ref`.
  - `crates`: `loaded_count`, `damaged_count` (민관 원문).
  - 손상률 = `damaged_count / loaded_count` (상자·세션·구역별 집계). 손상 판정 기준값은 추후 확정(민관 원문 유지).

### 4.5 메인 v2 내용 처리
- L0 캘리브레이션, L7 학습, L8 평가: 유지, "담당 미정" 표시.
- L1 구역 정렬: 태원 1~5로 대체.
- L2~L4: 호태식 6~7로 대체(D1·D2·D5-A 적용).
- L5~L6: 문혁 8~10 + 재계산 루프로 대체.
- R1의 적재 부분: 민관 11~12로 대체.

## 5. 접근 방식

| 안 | 내용 | 결과 |
|---|---|---|
| A (선택) | `main_1.md` 한 파일에 전부 통합, 파트 문서 상단에 "최신 기준은 main_1" 안내 | 사용자 선택. 기준이 한 곳이라 어긋남이 없음 |
| B | `main_1.md`는 허브(전체 흐름·경계·규약), 상세는 파트 문서에 두고 결정 사항을 각 파트 문서에 반영 | 규약이 두 곳에 있어 어긋날 위험 |

## 6. 통합 문서 목차

0. 문서 정보, 단계별 담당표, 원본 문서 목록
1. 공통 규약 (4.1~4.2, 패키지, QoS, DB 엔진, 배포판, 색상 규칙)
2. 전체 흐름도 — 12단계 개요 Mermaid (파트별 subgraph, 경계 인터페이스를 화살표 라벨로)
3. 파트 경계 계약 표 (5→6, 6/7→8, 8↔7 재계산, 10→11, 12→2 주행 재개)
4. 단계별 상세 — 각 파트 원문 흐름도와 단계 명세를 결정 사항에 맞게 수정해 수록
   - 4.1 1~5단계 (태원)
   - 4.2 6~7단계 (호태식)
   - 4.3 8~10단계 (문혁)
   - 4.4 11~12단계 + A/B 상자 교환 + 적재 DB 흐름 (민관)
   - 4.5 공통: 캘리브레이션·학습·평가 (메인 v2)
5. 인터페이스 정의 — `strawberry_msgs` 전체 msg/srv/action, 토픽·서비스·액션 요약표, 두산·Nav2·MiR 매핑
6. DB 스키마 — MongoDB 컬렉션 목록, 필드, validator·인덱스, 손상률 변수, 학습 데이터 컬렉션
7. CP 목록과 평가지표 (파트별 원문 수치 유지, 출처 표시)
8. 오류 코드 통합표 (태원 숫자 코드, 문혁 fail_reason, 민관 문자열 코드 병기)
9. 남은 합의 항목
10. 통합 시 변경 이력 — 파트별 "원문 대비 바뀐 것" 목록

Mermaid 색상은 메인 v2의 classDef(입력·출력·처리·판단·예외·CP)로 통일한다. 흐름도는 GitHub에서 렌더링되는 문법만 쓴다.

## 7. 남은 합의 항목 (문서 9장에 그대로 기재)

1. 1단계 담당자 확정.
2. 캘리브레이션·학습·평가 담당자.
3. 주행 재개 인터페이스 `/nav/resume_patrol` 채택 여부.
4. 태원 3단계의 Scan Pose 이동(`/dsr01/motion/move_joint` 직접 호출)을 민관의 단일 암 실행권(`robot_control_adapter.py`)으로 거칠지.
5. 한 정지 위치에서 딸기 여러 개일 때 처리 순서(응답 배열 순서 = confidence 내림차순 제안).
6. 사이클 타임 KPI: 문혁 "좌표 수신~적재 ≤ 12 s"는 민관 구간을 포함하는데 민관은 KPI 미정 — 측정 구간 합의.
7. `RecomputeApproach` 상한 3회 확정.
8. `T_amr_m0609` 값(URDF 또는 실측).
9. 그리퍼 개방 I/O 극성 실기 확인.

## 8. 구현자에게 맡기는 것
- 원문 문장 다듬기, 표 배치, 흐름도 노드 ID 재부여(파트 접두어 태원 `T`, 호태식 `H`, 문혁 `M`, 민관 `L`, 공통 `CAL`·`TR`·`EV` 제안).
- 원문 간 표현 차이 중 의미가 같은 것의 통일.
