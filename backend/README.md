# Strawberry Robot DB Gateway (`backend`)

[strawberry_robot_flowchart_main_1.md](../docs/flowchart/strawberry_robot_flowchart_main_1.md)의 6장(DB - MongoDB) 명세를 기반으로 구현한 **FastAPI + PyMongo (`AsyncMongoClient` / `AsyncGridFSBucket`)** API 게이트웨이입니다.

- **비동기 드라이버**: Motor(EOL) 대신 PyMongo 네이티브 `AsyncMongoClient`와 `AsyncGridFSBucket` 사용
- **트랜잭션**: 단일 MongoDB 컨테이너를 `1-member replica set` (`rs0`)으로 구성하여 멀티 도큐먼트 트랜잭션(`with_transaction`) 지원
- **자동 초기화**: 서버 기동(`lifespan`) 시 29개 컬렉션의 `$jsonSchema` validator(`strict` / `error`)와 인덱스를 자동 생성·갱신

---

## 1. 폴더 구조

```text
backend/
├── app/
│   ├── main.py                  # FastAPI 앱, lifespan(DB 연결·컬렉션/인덱스 초기화)
│   ├── core/
│   │   ├── config.py            # 환경 변수 설정 (MONGO_URI, MONGO_DB_NAME 등)
│   │   ├── database.py          # AsyncMongoClient, AsyncGridFSBucket, 트랜잭션 헬퍼
│   │   └── exceptions.py        # EVENT_ID_CONFLICT(409), VALIDATION_ERROR(422) 등
│   ├── model/                   # Enum 및 29개 컬렉션 $jsonSchema + 인덱스 정의
│   │   ├── enums.py
│   │   ├── navigation.py        # sim_sessions, session_memos, nav_logs, zone_events, detection_events, stop_pose_logs
│   │   ├── perception.py        # world_reference, capture, detection, strawberry, stem_targets, perception_fault
│   │   ├── harvest.py           # processed_events, robots, crates, work_items, harvest_logs, harvest_results, crate_slots, exchange_missions, error_logs
│   │   └── mlops.py             # calibration, train_images, annotations, dataset_versions, training_runs, model_registry, metrics
│   ├── schema/                  # FastAPI Request / Response Pydantic DTO
│   │   ├── common.py
│   │   ├── navigation.py
│   │   ├── perception.py
│   │   ├── harvest.py
│   │   ├── mlops.py
│   │   ├── analytics.py
│   │   └── hmi.py               # HMI 제어 명령·텔레메트리 스키마
│   ├── repository/              # MongoDB CRUD, Aggregation, GridFS 입출력
│   │   ├── navigation_repo.py
│   │   ├── perception_repo.py
│   │   ├── harvest_repo.py
│   │   ├── mlops_repo.py
│   │   ├── image_repo.py
│   │   └── analytics_repo.py
│   ├── service/                 # 트랜잭션, 멱등성, 앱 레벨 데이터 검증, ROS 2 브리지
│   │   ├── data_validator.py
│   │   ├── navigation_service.py
│   │   ├── perception_service.py
│   │   ├── harvest_service.py
│   │   ├── mlops_service.py
│   │   ├── image_service.py
│   │   └── ros_bridge.py        # ROS 2 UiBridgeNode + 스레드 안전 TelemetryStore + 온디맨드 JPEG 인코딩
│   └── route/                   # FastAPI APIRouter (/api/v1)
│       ├── health.py
│       ├── images.py
│       ├── navigation.py
│       ├── perception.py
│       ├── harvest.py
│       ├── mlops.py
│       ├── analytics.py
│       └── hmi.py               # /api/v1/hmi/* (제어, MJPEG 스트림, WS 텔레메트리)
└── requirements.txt
```

---

## 2. 실행 방법

### 1) MongoDB (1-member Replica Set) 실행
프로젝트 루트(`/home/ubuntu/cobot3`)의 `docker-compose.yml`로 실행합니다.
```bash
docker compose up -d
```

> 다른 컨테이너를 중지해야 할 경우:
> ```bash
> docker ps
> docker stop <컨테이너_이름_또는_ID>
> ```

### 2) Python 환경 및 FastAPI 서버 실행
```bash
cd backend
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

uvicorn app.main:app --reload --host 0.0.0.0 --port 8000
```

> **주의**: ROS 2 브리지(`UiBridgeNode`)와 인메모리 텔레메트리가 프로세스 내부에서 동작하므로 단일 워커(`--workers 1`, 기본값)로 실행하세요.

- 관제 HMI 대시보드: `http://localhost:8000/`
- Swagger UI: `http://localhost:8000/docs`
- 헬스체크: `GET http://localhost:8000/api/v1/health`

### 환경 변수 (`.env` 선택 사항)
| 변수명 | 기본값 | 설명 |
|---|---|---|
| `MONGO_URI` | `mongodb://localhost:27017/?replicaSet=rs0` | MongoDB Replica Set 접속 URI |
| `MONGO_DB_NAME` | `strawberry_robot` | 데이터베이스 이름 |
| `GRIDFS_BUCKET_NAME` | `images` | GridFS 버킷 이름 |
| `INIT_COLLECTIONS_ON_STARTUP` | `true` | 기동 시 컬렉션 validator/인덱스 자동 동기화 여부 |
| `REQUIRE_MONGO_ON_STARTUP` | `false` | `false`이면 MongoDB 미기동 시에도 degraded 모드(HMI/ROS 활성, DB API 503)로 기동 |
| `MONGO_CONNECT_TIMEOUT_MS` | `2000` | 기동 시 MongoDB 연결 확인 타임아웃(ms) |
| `ENABLE_ROS_BRIDGE` | `true` | ROS 2 `ui_bridge_node` 백그라운드 브리지 활성화 여부 |
| `ENABLE_FRONTEND_SERVING` | `true` | `/` 경로에서 `frontend/` 정적 HMI 서빙 여부 |
| `FRONTEND_DIR` | `<repo>/frontend` | 정적 프론트엔드 디렉터리 경로 |

---

## 3. API 명세 (`/api/v1`)

### 공통 규칙
- **멱등성 (`processed_events`)**: 로봇 이벤트 요청(`/events/*`)은 `event_id`와 `payload_hash`(SHA-256)를 검사합니다.
  - 동일 `event_id` + 동일 `payload_hash` → 재처리 없이 `200 OK` (`duplicate: true`)
  - 동일 `event_id` + 다른 `payload_hash` → `409 Conflict` (`EVENT_ID_CONFLICT`)
- **좌표/단위**: `m`, `rad`, `quaternion`, `s`, `N`, ROS 시각은 `*_stamp_ns` (`int64`) 기준.

### A. Health & Images (GridFS `images`)
| Method | Endpoint | 설명 | 대상 컬렉션 |
|---|---|---|---|
| `GET` | `/api/v1/health` | API 및 MongoDB 연결 상태 확인 | - |
| `POST` | `/api/v1/images` | `multipart/form-data` 이미지·마스크·모델 업로드 (`file_id`, `sha256` 반환) | GridFS `images` |
| `GET` | `/api/v1/images/{file_id}` | `file_id` 기준 파일 스트리밍 다운로드 | GridFS `images` |

### B. Navigation & Simulation (태원 1~5단계)
| Method | Endpoint | 설명 | 대상 컬렉션 |
|---|---|---|---|
| `POST` | `/api/v1/sessions` | 시뮬레이션 세션 시작 기록 | `sim_sessions` |
| `PATCH` | `/api/v1/sessions/{session_id}` | 세션 상태·초기화 시간·오류 코드 갱신 | `sim_sessions` |
| `GET` | `/api/v1/sessions/{session_id}` | 세션 상세 조회 | `sim_sessions` |
| `POST` | `/api/v1/nav-logs` | 주행 로그 단건/배치(`list`) 적재 | `nav_logs` |
| `GET` | `/api/v1/sessions/{session_id}/nav-logs` | 세션별 주행 로그 조회 | `nav_logs` |
| `POST` | `/api/v1/zone-events` | 구역 진입/이탈·프레임 통계 기록 | `zone_events` |
| `POST` | `/api/v1/detection-events` | 4단계 원거리 1차 탐지 이벤트 기록 | `detection_events` |
| `POST` | `/api/v1/stop-pose-logs` | 5단계 정지 위치·오차·도달 가능 여부 기록 | `stop_pose_logs` |

### C. Perception (호태식 6~7단계)
| Method | Endpoint | 설명 | 대상 컬렉션 |
|---|---|---|---|
| `POST` | `/api/v1/world-references` | `T_world_base`, `world_pose` 기록 | `world_reference` |
| `POST` | `/api/v1/perception/bundle` | **트랜잭션**: `capture` + `detection[]` + `strawberry[]` + `stem_targets[]` 일괄 저장 | `capture`, `detection`, `strawberry`, `stem_targets` |
| `GET` | `/api/v1/captures/{capture_id}` | 촬영 메타·탐지 결과 조회 | `capture`, `detection` |
| `PATCH` | `/api/v1/strawberries/{berry_id}` | 딸기 상태(`status`) 갱신 | `strawberry` |
| `POST` | `/api/v1/stem-targets` | 재계산(`recompute_approach`) 시 새 `attempt` 타겟 자세 추가 | `stem_targets` |
| `POST` | `/api/v1/perception-faults` | 상세 탐지 오류·재시도 결과 기록 | `perception_fault` |

### D. Harvest & Fleet / Loading (문혁+민관 8~12단계)
| Method | Endpoint | 설명 | 대상 컬렉션 |
|---|---|---|---|
| `POST` | `/api/v1/harvest-logs` | 수확 사이클 로그 저장/갱신 | `harvest_logs` |
| `GET` | `/api/v1/harvest-logs/{berry_id}` | 딸기별 수확 이력 조회 | `harvest_logs` |
| `PUT` | `/api/v1/robots/{robot_id}/status` | 적재 로봇 상태 스냅샷 갱신 (`state_version` 단조 증가 검증) | `robots` |
| `GET` | `/api/v1/robots` | 전체 적재 로봇(A/B) 상태 목록 | `robots` |
| `POST` | `/api/v1/crates` | **트랜잭션**: 상자 등록 + `capacity`만큼 `crate_slots`(`FREE`) 생성 | `crates`, `crate_slots` |
| `GET` | `/api/v1/crates/{crate_id}` | 상자 수량·잠금 상태 및 슬롯 현황 조회 | `crates`, `crate_slots` |
| `POST` | `/api/v1/work-items` | `PLACE` / `EXCHANGE` 작업 상태 저장 | `work_items` |
| `POST` | `/api/v1/events/cut-done` | **트랜잭션**: `processed_events` + `harvest_logs.cut_success` 갱신 | `processed_events`, `harvest_logs` |
| `POST` | `/api/v1/events/place-result` | **트랜잭션**: `processed_events` + `harvest_results` + `crate_slots` + `crates` + `harvest_logs` 일괄 COMMIT | `processed_events`, `harvest_results`, `crate_slots`, `crates`, `harvest_logs` |
| `POST` | `/api/v1/events/exchange-result` | **트랜잭션**: `processed_events` + `exchange_missions` + 구/신 상자·로봇 양방향 갱신 | `processed_events`, `exchange_missions`, `crates`, `robots` |
| `POST` | `/api/v1/errors` | 오류 이벤트 기록 | `error_logs` |
| `PATCH` | `/api/v1/errors/{error_id}/resolve` | 오류 해결 처리 (`source_seq` 역순 방지) | `error_logs` |

### E. Calibration & MLOps (공통)
| Method | Endpoint | 설명 | 대상 컬렉션 |
|---|---|---|---|
| `POST` | `/api/v1/calibrations` | Hand-eye 캘리브레이션 결과 저장 | `calibration` |
| `GET` | `/api/v1/calibrations/latest` | 최신 유효(`valid=true`) 캘리브레이션 조회 | `calibration` |
| `POST` | `/api/v1/train-images` | 학습 원천 이미지 메타 등록 | `train_images` |
| `PATCH` | `/api/v1/train-images/{sample_id}/status` | 정제 상태(`OK` / `DUPLICATE` / `CORRUPT`) 갱신 | `train_images` |
| `POST` | `/api/v1/annotations` | 라벨(bbox, keypoints, `mask_file_id`) 저장 | `annotations` |
| `POST` | `/api/v1/dataset-versions` | 데이터셋 버전 스냅샷 생성 | `dataset_versions` |
| `POST` | `/api/v1/training-runs` | 학습 실행 로그 기록 | `training_runs` |
| `POST` | `/api/v1/models` | 모델 아티팩트 메타 등록 | `model_registry` |
| `PATCH` | `/api/v1/models/{model_version}/approve` | 모델 승인 및 `model_target`별 활성 버전 전환 | `model_registry` |
| `GET` | `/api/v1/models/active` | `model_target`별 현재 활성 모델 조회 | `model_registry` |
| `POST` | `/api/v1/metrics` | 평가 지표 기록 | `metrics` |
| `GET` | `/api/v1/metrics` | 모델 버전별 평가 지표 조회 | `metrics` |

### F. Analytics
| Method | Endpoint | 설명 | 대상 컬렉션 |
|---|---|---|---|
| `GET` | `/api/v1/analytics/damage-rate` | 세션·원인(`damage_source`)별 손상률 집계 | `harvest_results`, `harvest_logs` |

### G. HMI & Real-time ROS 2 Bridge
| Method | Endpoint | 설명 |
|---|---|---|
| `GET` | `/` | 딸기농장 관제 HMI 정적 웹 UI (`frontend/index.html`) |
| `POST` | `/api/v1/hmi/command` | 수동 조그/E-STOP/주행 재개/팔 프리셋/그리퍼/3D 뷰 제어 명령 발행 |
| `GET` | `/api/v1/hmi/camera.mjpeg` | 로봇 RGB 카메라 실시간 MJPEG 스트림 (온디맨드 JPEG 인코딩) |
| `GET` | `/api/v1/hmi/overview.mjpeg` | Isaac Sim 3D 오버뷰 실시간 MJPEG 스트림 (온디맨드 JPEG 인코딩) |
| `WS` | `/api/v1/hmi/ws/telemetry` | 실시간 포즈·관절각·예외코드·카메라/MongoDB 상태 WebSocket 푸시 |

### H. UI (세션 관리)
| Method | Endpoint | 설명 | 대상 컬렉션 |
|---|---|---|---|
| `GET` | `/api/v1/ui/sessions` | 세션 목록 (`memo` 포함, 메모를 적은 적이 없으면 `null`) | `sim_sessions`, `nav_logs`, `harvest_logs`, `session_memos` |
| `PATCH` | `/api/v1/ui/sessions/{session_id}` | 세션 메모 저장 (`{"memo": "..."}`, 최대 200자, 빈 글자면 비움) | `session_memos` |
| `DELETE` | `/api/v1/ui/sessions/{session_id}` | 세션과 메모 등 관련 기록 전체 삭제 (진행 중이면 `409`) | 세션 관련 컬렉션 전체 |
