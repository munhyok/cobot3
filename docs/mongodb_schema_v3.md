# MongoDB 컬렉션 구조 및 활용 가이드 (`integration_v3` 기준)

- **DB 엔진**: MongoDB (1-member Replica Set `rs0`, 멀티 도큐먼트 트랜잭션 지원)
- **데이터베이스명**: `strawberry_robot`
- **파일/이미지 저장소**: GridFS `images` 버킷 (`images.files` + `images.chunks`)
- **백엔드 게이트웨이**: `backend/` (FastAPI `/api/v1/*`, 기동 시 27개 컬렉션 `$jsonSchema` validator + 인덱스 자동 동기화)
- **비동기 ROS 2 연동 노드**: `integration_v3/db_logger_node.py` (제어 루프 무지연 백그라운드 HTTP 전송)

---

## 1. 세션 분리 원칙 (`session_id`)
- 시뮬레이션/런치를 실행할 때마다 고유 **`session_id`** (`v3_YYYYMMDD_HHMMSS_<6hex>`)가 발급됩니다.
- 모든 운영/인식/수확/교환/메트릭 컬렉션에 `session_id`가 기록되어, 시뮬레이션을 여러 번 껐다 켜도 데이터가 섞이지 않고 **세션별 조회·비교**가 가능합니다.
- 물리 상자 ID(`full_0`, `empty_0` 등)에도 `{session_id[-8:]}_` 접두어가 자동 부여되어 재시작 시 상자/슬롯 충돌이 발생하지 않습니다.

---

## 2. 컬렉션 구조 요약 (총 28개 + GridFS)

### A. 주행 · 세션 (Navigation — 6개)
| 컬렉션 | 주요 필드 | 인덱스 / 비고 |
|---|---|---|
| `sim_sessions` | `session_id`, `world_file`, `start_time`, `init_duration_ms`, `status` (`RUNNING`/`STOPPED`), `error_code` | `session_id` (unique). `STOPPED` 전환 시 `metrics` 자동 계산 |
| `nav_logs` | `session_id`, `robot_id` (`harvester`/`loader_front`/`loader_back`), `timestamp`, `robot_x`, `robot_y`, `yaw`, `linear_vel`, `cte_m`, `nav_state_code` | `(session_id, timestamp)`, `(session_id, robot_id, timestamp)`. 3대 로봇 1 Hz 궤적 |
| `zone_events` | `session_id`, `zone_id`, `enter_time`, `exit_time`, `frame_count`, `dropped_frames` | `(session_id, zone_id, enter_time)` (unique) |
| `detection_events` | `session_id`, `zone_id`, `timestamp`, `detected`, `is_ripe`, `in_robot_workspace`, `confidence`, `bbox_xywh`, `k_of_n_passed`, `inference_ms` | `(session_id, timestamp)` |
| `stop_pose_logs` | `session_id`, `zone_id`, `timestamp`, `stop_x`, `stop_y`, `stop_yaw`, `target_depth_m`, `stop_error_mm`, `is_reachable`, `status` | `(session_id, timestamp)` |
| `arm_logs` | `session_id`, `robot_id` (`m0609`), `timestamp`, `joint_names`, `joint_positions` (6축), `joint_velocities`, `gripper_rad`, `zone_id` | `(session_id, timestamp)`. 2 Hz 로봇팔 관절 궤적 |

---

### B. 인식 (Perception — 6개)
| 컬렉션 | 주요 필드 | 인덱스 / 비고 |
|---|---|---|
| `world_reference` | `session_id`, `zone_id`, `stamp`, `T_world_base`, `world_pose`, `rosbag_uri`, `bag_time_ns` | `(session_id, zone_id, stamp)` (unique) |
| `capture` | `capture_id`, `session_id`, `zone_id`, `image_file_id` (GridFS ObjectId), `depth_file_id`, `joint_state`, `T_base_cam`, `pose_valid`, `stamp` | `capture_id` (unique), `(session_id, stamp)` |
| `detection` | `detection_id`, `capture_id`, `session_id`, `model_versions`, `bbox`, `class`, `confidence`, `ripeness` (7단계 점수 `0.20~0.95` 또는 문자열), `cut_uv_A`, `cut_uv_B`, `stem_valid`, `mask_file_id`, `reject_reason` | `detection_id` (unique), `capture_id`, `session_id` |
| `strawberry` | `berry_id`, `session_id`, `zone_id`, `detection_id`, `capture_id`, `n_frames`, `sigma_mm`, `xyz_cam`, `xyz_base`, `xyz_world`, `status` | `berry_id` (unique), `(session_id, zone_id)`, `(session_id, detection_id)` |
| `stem_targets` | `berry_id`, `session_id`, `attempt`, `target_pose`, `confidence`, `stamp` | `(berry_id, attempt)` (unique), `session_id` |
| `perception_fault` | `capture_id`, `session_id`, `error_code`, `retry_count`, `result` | `(capture_id, error_code)` (unique), `session_id` |

---

### C. 수확 · 적재 · 교환 · 장애 (Harvest & Fleet — 9개)
| 컬렉션 | 주요 필드 | 인덱스 / 비고 |
|---|---|---|
| `processed_events` | `event_id`, `schema_version`, `event_type`, `session_id`, `source_id`, `source_seq`, `event_stamp_ns`, `payload_hash`, `payload`, `received_at`, `processed_at` | `event_id` (unique), `(source_id, source_seq)` (unique). 멱등성 보장 |
| `robots` | `robot_id`, `session_id`, `robot_type`, `formation_position` (`FRONT`/`REAR`), `assigned_slot` (`front`/`back`), `state` (`FOLLOW`/`GO_STATION`/`WAIT_STATION`/`DOCK`/`TRANSFER`/`RETURN` 등), `pose`, `stopped`, `motion_locked`, `active_crate_id`, `state_version`, `updated_at` | `robot_id` (unique), `(session_id, robot_id)`. 실시간 상태 스냅샷 |
| `crates` | `crate_id`, `session_id`, `robot_id`, `status` (`EMPTY`/`ACTIVE`/`FULL`/`AT_STATION`/`QUARANTINED`), `capacity`, `loaded_count`, `damaged_count`, `reserved_count`, `quarantined_count`, `remaining_slots`, `is_locked`, `state_version` | `crate_id` (unique), `(session_id, status)`, `robot_id` (unique partial) |
| `crate_slots` | `crate_id`, `session_id`, `slot_index` (`0~8`), `slot_state` (`FREE`/`OCCUPIED`/`QUARANTINED`), `task_id`, `berry_id`, `quality_status`, `updated_at` | `(crate_id, slot_index)` (unique), `(session_id, crate_id)` |
| `work_items` | `work_id`, `work_type` (`PLACE`/`EXCHANGE`), `session_id`, `robot_id`, `status`, `success`, `current_stage`, `progress_ratio`, `attempt_count`, `error_code`, `state_version`, `updated_at` | `work_id` (unique) |
| `harvest_logs` | `session_id`, `berry_id`, `zone_id`, `ripeness`, `confidence`, `bbox` (`[x1,y1,x2,y2]`), `target_image_ref` (GridFS ObjectId — 수확 대상 1개만 BBox 표시), `stem_pose_base`, `reapproach_count`, `status` (`SUCCESS`/`FAIL`/null), `fail_reason`, `cycle_time_sec`, `cut_success`, `place_success`, `quality_status`, `damage_type`, `damage_source`, `approach_mode`, `cut_retry_count`, `in_transit_dropped`, `loader_slot`, `place_surface_z_m`, `bed_wall_y_m` | `berry_id` (unique) |
| `harvest_results` | `task_id`, `event_id`, `session_id`, `berry_id`, `robot_id`, `crate_id`, `slot_index`, `success`, `status`, `error_code`, `inside_crate`, `quality_status`, `damage_type`, `damage_source`, `post_place_image_ref` (GridFS ObjectId), `arm_clear`, `slot_state`, `duration_sec`, `completed_stamp_ns` | `task_id` (unique), `event_id` (unique), `(session_id, status)`, `berry_id` (unique partial `inside_crate=true`) |
| `exchange_missions` | `mission_id`, `event_id`, `session_id`, `robot_id`, `crate_id`, `new_crate_id`, `station_id`, `formation_position`, `departed_slot`, `assigned_slot`, `exit_direction` (`-1`/`1`), `success`, `status`, `retry_count`, `duration_sec`, `travel_distance_m`, `docking_error_x_m`, `docking_error_y_m`, `docking_error_yaw_rad`, `final_transfer_phase`, `completed_stamp_ns` | `mission_id` (unique), `event_id` (unique), `(session_id, robot_id)` |
| `error_logs` | `error_id`, `last_event_id`, `session_id`, `robot_id`, `task_id`, `mission_id`, `error_code`, `severity`, `description`, `resolved`, `first_stamp_ns`, `last_stamp_ns`, `last_source_seq`, `updated_at` | `error_id` (unique), `(robot_id, error_code)` (partial `resolved=false`) |

---

### D. MLOps · 캘리브레이션 · 메트릭 (7개)
| 컬렉션 | 주요 필드 | 인덱스 / 비고 |
|---|---|---|
| `calibration` | `calibration_id`, `method`, `T_tcp_cam`, `rmse_mm`, `residual_mm`, `valid`, `created_at` | `calibration_id` (unique) |
| `train_images` | `sample_id`, `file_id`, `capture_id`, `source`, `model_target` (`FAR`/`DETAIL`/`STEM`), `sha256`, `status` (`OK`/`DUPLICATE`/`CORRUPT`) | `sample_id` (unique), `sha256` |
| `annotations` | `sample_id`, `annotation_id`, `class_id`, `bbox`, `keypoints`, `mask_file_id`, `annotator`, `reviewed` | `(sample_id, annotation_id)` (unique) |
| `dataset_versions` | `dataset_version`, `model_target`, `split`, `sample_ids` | `(dataset_version, model_target)` (unique) |
| `training_runs` | `run_id`, `model_target`, `epoch`, `loss`, `hyperparameters`, `checkpoint_file_id` | `run_id` (unique) |
| `model_registry` | `model_version`, `model_target`, `artifact_file_id`, `sha256`, `metrics`, `approved`, `active` | `model_version` (unique) |
| `metrics` | `session_id`, `metric_name`, `period`, `model_version`, `metric_value`, `numerator`, `denominator`, `unit`, `computed_at` | `(session_id, metric_name, period, model_version)` (unique) |

---

### E. GridFS 이미지 저장소 (`images.files` + `images.chunks`)
| 저장 시점 | `kind` | 연결 필드 | 내용 |
|---|---|---|---|
| 구역 스캔 완료 | `RGB` | `capture.image_file_id` | 탐지 시점 전체 ROI 이미지 |
| **수확 대상 확정 직전** | `RGB` | `harvest_logs.target_image_ref` | **잡다한 박스 제거 후 지금 수확하는 딸기 1개 BBox만 그린 이미지** |
| 상자 적재 완료 | `POST_PLACE` | `harvest_results.post_place_image_ref` | 상자 내 딸기 적재 후 디버그 이미지 |

---

## 3. 이 DB 구조로 할 수 있는 것들 (프론트엔드 · 분석 · MLOps)

### 1) 실시간 관제 대시보드 (`frontend/`)
- **수확 타겟 라이브 화면**: `GET /api/v1/hmi/harvest_order.mjpeg` → 지금 로봇이 수확하러 가는 딸기 1개만 BBox가 그려진 실시간 영상 표시.
- **로봇 상태 & 3D 오버뷰**: `WS /api/v1/hmi/ws/telemetry` + `/api/v1/hmi/overview.mjpeg` + `/api/v1/robots`로 수확기·적재카트(`WAIT_STATION` 노란 구역 대기 포함) 상태 모니터링.

### 2) 세션별 KPI 그래프 & A/B 테스트 비교
- **세션 요약**: `GET /api/v1/analytics/sessions/{session_id}/summary`
- **세부 분석(구역·숙성도·실패원인·접근방식)**: `GET /api/v1/analytics/sessions/{session_id}/breakdown`
- **세션 비교 차트**: `GET /api/v1/analytics/sessions/compare?limit=10`
- 자동 집계되는 9종 KPI (`metrics` 컬렉션):
  - `cut_success_rate` (컷팅 성공률), `place_success_rate` (적재 성공률), `harvest_success_rate` (최종 수확률)
  - `drop_rate` (이송 중 탈락률), `damage_rate` (적재 손상률), `cut_retry_rate` (재시도율)
  - `avg_cycle_time_sec` (딸기 1개당 평균 수확 시간)
  - `exchange_success_rate` (상자 교환 성공률), `avg_exchange_duration_sec` (평균 교환 시간)
- 파라미터(`grasp_z_offset_m`, `approach_mode`, `min_ripeness`, ROI 등) 변경 전후의 성능을 정량 그래프로 바로 비교할 수 있습니다.

### 3) 상자 → 딸기 → 베드 원산지 & 숙성도 역추적
- **상자별 추적 API**: `GET /api/v1/analytics/sessions/{session_id}/crates` (`detection_id`, `capture_id` 포함)
- **딸기 단건 역추적 API**: `GET /api/v1/analytics/berries/{berry_id}/trace` (`strawberry` → `detection` → `capture` → `harvest_logs`/`harvest_results` 일괄 조회)
- **가능한 화면**:
  - 상자(`crate_id`)별 3×3 슬롯(`0~8`) 현황을 그리드로 표시.
  - 특정 슬롯을 클릭하면 **들어간 딸기(`berry_id`), 수확 베드/구역(`zone_id`), 숙성도(`ripeness`, 예: `0.95 = c90`), 수확 타겟 사진(`target_image_ref`), 적재 후 사진(`post_place_image_ref`)**을 `GET /api/v1/images/{file_id}`로 한 번에 조회.

### 4) 3대 로봇 주행 궤적 & 3D 디지털 트윈 좌표 표시/리플레이
- **조회 API**: `GET /api/v1/sessions/{session_id}/nav-logs`
- **2D 탑뷰**: `robot_id` (`harvester`, `loader_front`, `loader_back`)별 1 Hz `(robot_x, robot_y, yaw, nav_state_code)`를 4베드 온실 맵 위에 그려 **충돌/대기 구간·교환 루프 동선**을 사후 분석할 수 있습니다.
- **3D 좌표 시각화 (Three.js / React Three Fiber 등)**:
  - `nav_logs`의 `(robot_x, robot_y, yaw)`를 바닥면(`z = 0`) 기준 3D 로봇 모델의 위치·방향으로 배치하고 타임라인 슬라이더로 리플레이할 수 있습니다.
  - 여기에 `strawberry.xyz_world` (`[x, y, z]` 3D 월드 좌표), `stem_targets.target_pose` (줄기 파지 목표 3D 포즈), `world_reference` (`T_world_base`, `world_pose`)를 함께 겹쳐 그리면 **온실 3D 공간 안에서 로봇 동선과 실제 딸기·파지점의 3D 높이(`z`)까지 한 화면에 표시**할 수 있습니다.

### 5) 실패 샘플 자동 수집 & 모델 재학습(MLOps)
- `harvest_logs`에서 `status: "FAIL"` 또는 `in_transit_dropped: true`, `confidence < 0.5`인 케이스만 골라 연결된 `target_image_ref` / `capture.image_file_id` 이미지를 GridFS에서 추출 → `train_images` → `annotations` → `dataset_versions`로 바로 재학습 파이프라인을 돌릴 수 있습니다.
