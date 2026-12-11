흐름별 기능 구현 확인란

- 기준 문서: `strawberry_robot_flowchart_main_1.md` (통합 기술 명세 v3)
- 순서: 2장 전체 흐름도 순서 (0 → 1~12단계 → 상자 교환·DB·학습)
- 표기: ⭐ = 필수 검증 지점(CP), ⚠ = 합의 필요 항목, 괄호 = 담당 파일·노드 / 본문 절

---

## 0. 작업 전 준비 — 캘리브레이션 (공통, ⚠ 담당 미정, 4.5)

- [ ] Hand-eye 데이터 수집 — ChArUco 보드 영상 + TCP pose 15~25쌍 (`calibration/collect_handeye.py`)
- [ ] Hand-eye 계산 — Tsai·Park·Daniilidis 병행, 잔차 최소 방법 채택 (`calibration/solve_handeye.py`)
- [ ] ⭐ CP1 캘리브레이션 검증 — 기준점 오차 ≤ 2 mm (`calibration/validate_extrinsics.py`)
- [ ] 재캘리브레이션 — 실패 시 재계산·재수집, 반복 실패 시 작업 시작 금지 (`calibration/recovery.py`)
- [ ] `/tf_static` 발행 — `m0609_tcp → camera_color_optical_frame` (CP1 통과본만)

## 1단계. 시뮬레이션 시작 (태원, 4.1)

- [ ] Isaac Sim 온실 씬 로드 (`launch/sim_launch.py`, `worlds/strawberry_greenhouse.usd`)
- [ ] 고정 위치 스폰 + M0609 홈 포즈 고정 (`/dsr01/motion/move_joint`)
- [ ] ROS 2 브리지 기동 + 센서/Costmap 안정화 대기 후 `/sim/ready` 발행
- [ ] 예외 E1 — USD 로드 실패·Physics 타임아웃(>30 s)·노드 미응답 시 재시도 3회 후 안전 중단

## 2단계. 통로 주행 (태원, 4.1)

- [ ] 주행 목표·센서 데이터 수신 — `/navigate_through_poses`, `/odom`, `/scan`, `/tf` (`nav2_patrol_node.py`)
- [ ] 경로 좌표·Nav2 서버·TF/센서(200 ms) 정상 여부 검증
- [ ] Nav2 전역·지역 경로 계획 및 주행 (NAV_MOVING) — 한쪽 열 훑기 → 회차 → 반대편 훑기
- [ ] 통로 끝 Waypoint 도달 시 NAV_ROW_COMPLETED (다음 열 전환 또는 IDLE)
- [ ] 예외 302 `ERR_TF_OR_SENSOR_TIMEOUT` / 301 `ERR_NAV_BLOCKED` — `/cmd_vel` 0, 안전 정지 (`nav_exception_handler.py`)
- [ ] ⚠ `/nav/resume_patrol` 서비스 서버 (`std_srvs/Trigger`) — 주행 재개

## 3단계. 수확 구역 진입 · 카메라 이미지 송신 (태원, 4.1)

- [ ] Zone 진입 판정 — 2D AABB + 히스테리시스 + FSM `PENDING → ACTIVE → DONE` (`zone_camera_bridge.py`, `zones.yaml`)
- [ ] 진입 시 감속 (0.2~0.3 m/s)
- [ ] M0609 `Home Pose → Scan Pose` 전환 (⚠ `robot_control_adapter.py` 실행권 경유 여부 합의)
- [ ] RGB-D 송신 — `/camera/color/image_raw`, `/camera/depth/image_raw`, `/zone/active`
- [ ] 예외 E3 — 프레임 타임아웃(>200 ms)·RGB-Depth 시간 불일치 시 드롭 기록 및 스트림 재요청

## 4단계. 1차 객체 탐지 — 원거리 모델 (태원, 4.1)

- [ ] 원거리 탐지 모델 추론 — YOLOv8n/s 또는 RT-DETR (`strawberry_detector_node.py`)
- [ ] 완숙 여부 분류
- [ ] M0609 실효 작업 범위 필터 — 4대 기준 (`robot_workspace.yaml`)
- [ ] ⭐ CP-T K-of-N 검증 — 5프레임 중 3회+, conf ≥ 0.75, 범위 안, 완숙
- [ ] `/vision/strawberry_detected` (Bool), `/vision/strawberry_1st_det` (Detection2DArray) 발행
- [ ] 예외 E4 — 미감지·범위 밖·미완숙이면 지나감 (주행 유지)

## 5단계. 매니퓰레이터 정지 · 월드 좌표 송신 (태원, 4.1)

- [ ] 탐지 확정 시 Nav2 `CancelGoal` + `/cmd_vel` 0 (`base_stop_align_node.py`)
- [ ] BBox X중심 정렬 + Depth 기반 작업 반경 `[r_min, r_safe_max]` + `loading_clearance` 검증
- [ ] 정지 안정화 확인 (`|v| < 0.005 m/s`)
- [ ] `/robot/world_pose` 발행 — `PoseStamped`, `frame_id=map`, Reliable + Transient Local
- [ ] 예외 E5 — 슬립 시 미세 전/후진 보정 2회, 실패 시 스킵 후 주행 재개

## 6단계. 월드 좌표 수신 · 기록 (호태식, 4.2)

- [ ] `/robot/world_pose` 구독 (Reliable + Transient Local) (`perception/world_reference.py`)
- [ ] `T_world_base = T_map_amr · T_amr_m0609` 계산, `robot_bounds`로 `zone_id` 조회
- [ ] `world_reference` 컬렉션 기록 (파지점 계산에는 사용하지 않음)
- [ ] 예외 — world_pose 미수신 시 world 칸 비우고 기록

## 7단계. 상세 탐지 · 파지점 x, y, z (호태식, 4.2)

- [ ] `GetGraspPoint` 서비스 서버 — `/vision/get_grasp_point`, 처리 제한 3 s (`perception/grasp_point_server.py`)
- [ ] RGB-D + 촬영 자세 동기 획득 — ApproximateTime slop 20 ms, 연속 N 프레임 (`perception/capture_synced.py`)
- [ ] 촬영 시점 카메라 pose 계산 (`T_base_cam`)
- [ ] ⭐ CP-A 카메라 pose 유효 — FK 차이 ≤ 1 mm, TF 시간차 ≤ 20 ms / 실패 시 재촬영 3회 → `CAPTURE_FAILED`
- [ ] 전처리 → 상세 딸기 탐지 (DETAIL 모델, YOLO · Faster R-CNN) → 후처리
- [ ] ⭐ CP3 수확 대상 딸기 — 익음, conf ≥ 0.5 / 0개면 `NO_TARGET`
- [ ] 파지점 픽셀 선택 + 깊이 추출·검증 (aligned depth 16UC1 mm)
- [ ] 3D 역투영 + 열매 중심 보정 (⚠ 열매 중심 / 표면점 합의)
- [ ] 카메라 → `m0609_base` 변환
- [ ] 다중 프레임 융합 — ⭐ CP5 σ ≤ 5 mm 또는 단일 프레임 + conf ≥ 0.8 / 실패 시 `SKIPPED`
- [ ] ⭐ CP6 응답 생성 — `PointStamped` 목록, frame_id `m0609_base`, 단위 m, confidence 내림차순(⚠)
- [ ] 베이스 → 월드 변환 (기록용)
- [ ] DB 저장 — `capture`, `detection`, `strawberry`, `perception_fault` + GridFS 이미지

## 오케스트레이터 (문혁, 3장)

- [ ] `/robot/world_pose` 수신 후 정지 완료 3조건 확인 — 새 stamp, 2 s 이내, `|v| < 0.005 m/s` (`ros_main_node.py`)
- [ ] 처리한 stamp 로컬 outbox 기록 (재시작 대비)
- [ ] `GetGraspPoint` 요청 및 응답 분기 — `OK` → 8단계 / `NO_TARGET` → `/nav/resume_patrol` / `CAPTURE_FAILED` → 1회 재요청 후 ErrorLog + 주행 재개
- [ ] 딸기 1개씩 8~12단계 순차 처리, 남은 딸기 없으면 Home/Scan Pose 복귀 후 `/nav/resume_patrol`

## 8단계. 그리퍼를 딸기 앞으로 이동 (문혁, 4.3)

- [ ] 파지점 검증 및 접근 자세 생성 — 툴 z축 = 수평 접근 방향, quaternion (`tf_route_node.py`)
- [ ] Pre-grasp(접근 반대 0.10 m) + 직선 진입 경로 생성 — `PlanApproach` 서비스, MoveIt `RRTConnect`
- [ ] 접근 방향 재시도 — ±10°, ±20° 후보, 최대 3회 / `FRAME_INVALID` 재시도 없음 / 소진 시 `ROUTE_FAIL`
- [ ] 경로 DB 저장 (`planned_joints`)
- [ ] Pre-grasp 원거리 접근 → 줄기 초근접 직선 진입 (LIN) (`strawberry_motion_node.py`)
- [ ] ⭐ CP-M1 줄기 BBox 중앙 정렬 — `CheckStemBBox` 서비스, 오차 ≤ `tolerance_px` (`stem_tracker.py`)
- [ ] 예외 — BBox 이탈 시 `planned_joints`로 후진 후 재접근 3회 → `BBOX_LOST`

## 9단계. 그리퍼로 딸기 파지 (문혁, 4.3)

- [ ] 그리퍼 파지 — `GripCutShake` 서비스 (`gripper_cutter_ctrl.py`)

## 10단계. 줄기 절단 (문혁, 4.3)

- [ ] 절단 + 하단 털기 모션
- [ ] ⭐ CP-M2 절단 완료 확인 — 줄기 BBox 소실 / 잔여 시 털기(`MODE_SHAKE_ONLY`) 최대 2회 → `CUT_FAIL`
- [ ] 파지 유지·TCP 확인 — `/dsr01/io/get_tool_digital_input`, `/dsr01/system/get_current_pose` (mm·ZYZ → m·quaternion)
- [ ] 예외 — 파지 미확인 `HOLDING_UNCONFIRMED`
- [ ] `/harvest/cut_done` 발행 — `cut_confirmed && gripper_holding`일 때만, Reliable + outbox
- [ ] `harvest_logs` DB 기록
- [ ] `HarvestStem.action` 서버 (절단에서 종료, D8)

## 11단계. 적재 공간으로 이동 (민관, 4.4)

- [ ] 절단·파지 인계 수신 + A/B 로봇·상자·안전 상태 수신 (`fleet_manager.py`)
- [ ] ⭐ CP-L1 절단·파지 확인 및 데이터 최신 — stamp·TF 유효 / 실패 시 그리퍼 유지·안전 정지
- [ ] 적재 가능한 A/B 선택 (없으면 현재 딸기 유지, 다음 절단 금지)
- [ ] 주행 잠금 + 슬롯 예약 — `SetMotionLock`, `ReserveSlot`
- [ ] ⭐ CP-L2 잠금·예약·정지 재확인 / 실패 시 부분 예약 보상 정리
- [ ] 절단 접근 반대 방향 0.12 m 후퇴
- [ ] 예약 슬롯 좌표 → 암 기준 변환, TF·IK·충돌·예약 유효 검사
- [ ] `PlaceBerry.action` 요청 및 상자 위 이동 (`place_controller.py`, `robot_control_adapter.py`)

## 12단계. 적재 · A/B 교대 (민관, 4.4)

- [ ] 하강 → 그리퍼 개방 (tool DO index 1 value 0)
- [ ] 상자 내부·낙하 높이·접촉력 확인
- [ ] ⭐ CP-L3 상자 내부 적재 확인 — `inside_known && inside_crate` / 실패 시 `BERRY_DROPPED`·`PLACEMENT_UNCERTAIN`
- [ ] 슬롯 점유 확정 및 품질 기록
- [ ] 로봇암 안전 자세 복귀
- [ ] ⭐ CP-L4 암 이탈·안전 복구 확인 (실제 TCP·관절 피드백) → 주행 잠금 반환
- [ ] `PlaceResult` 발행 (영속 이벤트)
- [ ] 잔여 슬롯 없으면 상자 교환 시작
- [ ] 다른 READY 로봇으로 A↔B 전환
- [ ] `/farm/harvest_ready` 발행 (`valid_for_sec` 이내만 유효)

## 상자 교환 · 복귀 (민관, 4.4, 12단계와 병행)

- [ ] 교환 Goal 수신 — `ExchangeCrate.action` (`transport_controller.py`)
- [ ] 상태 최신·암 이탈·주행 잠금 해제 확인
- [ ] 출구 선택 (A 전방 +X / B 후방 -X) + 이동 구간 예약 — `ReservePath`
- [ ] 스테이션 + 빈 상자 예약 — `ReserveStation`
- [ ] 도킹 접근 및 상대 오차 보정
- [ ] ⭐ CP-L5 도킹 오차 — X/Y ±0.003 m, yaw ±0.008727 rad / 실패 시 재도킹 조건 검사 후 최대 3회 (0.3 m 후퇴)
- [ ] 찬 상자 배출 → 빈 상자 수령·고정 — `ControlConveyor.action`, 인계 센서·상자 ID 확인
- [ ] 잼 복구 — 벨트 정지 후 제한 역회전·재검증
- [ ] 도킹 해제·안전 구역 이탈 후 자원 반환
- [ ] 수확 로봇 최신 위치 기준 복귀 (A 전방 / B 후방), 대형·정지·상자 고정·통신 확인
- [ ] `ExchangeResult` 발행 + READY 복귀 / 실패 시 부분 인계 상태 보존·오류 발행

## DB 저장 (민관 + 전 파트, 4.4 · 6장)

- [ ] 생산자 로컬 outbox 선기록
- [ ] 수신 이벤트 영속 inbox 기록·파싱 (`db_node.py`)
- [ ] 필수 항목·형식·의미 검증 / 실패 시 격리 큐 보존
- [ ] MongoDB 트랜잭션 (replica set) + `event_id` 중복 검사 (`payload_hash` 대조)
- [ ] 이벤트 유형별 저장 — 수확·적재 / 상자 교환 / 로봇·상자·작업·오류·절단 상태
- [ ] 제약조건·수량·상태 전이 검사 → COMMIT / ROLLBACK
- [ ] 일시적 오류 시 로컬 큐 유지·지수 백오프 재시도
- [ ] `SaveResult` ACK 후 outbox·inbox 정리
- [ ] 컬렉션 validator·인덱스 적용 (6.2)
- [ ] 이미지 GridFS · rosbag 저장 (6.4)

## 모델 학습 · 배포 (공통, ⚠ 담당 미정, 4.5)

- [ ] 원천 데이터 연결 — `train_images` (GridFS 참조, `model_target=FAR/DETAIL`) (`data_pipeline/collect_raw.py`)
- [ ] 데이터 정제 — sha256 중복, 누락·손상 검사 (`data_pipeline/clean_dataset.py`)
- [ ] 라벨링 검증 — bbox·class·keypoint (`annotation/validate_labels.py`)
- [ ] 데이터셋 분할 — 구역·날짜 기준, 모델별(FAR / DETAIL / STEM) (`data_pipeline/split_dataset.py`)
- [ ] 모델 학습 — 원거리(FAR), 상세(DETAIL), 줄기(STEM ⚠) 각각 (`training/`)
- [ ] 모델 평가 기준 통과 여부 — mAP, PR, PCK / 미달 시 재학습 (`evaluation/evaluate_detector.py`)
- [ ] 모델 등록·배포 — `model_registry`, target별 활성 버전 1개, 로딩 실패 시 롤백

## 성능 평가 (공통, 7.2)

- [ ] 파이프라인 성능·로그 평가 — MongoDB aggregation → JSON/CSV 리포트 (`analytics/evaluate_pipeline.py`)
- [ ] 태원 지표 — RTF ≥ 0.8, 충돌 0회, FPS ≥ 15 · 지연 < 100 ms, 추론 < 50 ms/frame, 정지 오차 ±20 mm
- [ ] 호태식 지표 — 파지점 3D RMSE ≤ 5 mm, 프레임 간 σ ≤ 5 mm, 응답 ≤ 1 s, 필드 오류율 0 %
- [ ] 문혁 지표 — 파지 정밀도 ≤ 5 mm·성공률 ≥ 90 %, 절단 완결성 ≥ 95 %, 사이클 ≤ 12 s ⚠, 경로 생성 ≥ 98 %·복구 ≥ 85 %
- [ ] 민관 지표 — 추후 확정
- [ ] 손상률 집계 (6.3)
