# 객체 탐지 · 위치정보 전송 파트 기술 명세

> 최신 기준 문서는 [strawberry_robot_flowchart_main_1.md](strawberry_robot_flowchart_main_1.md)입니다. 이 문서는 통합 전 원문으로 보존합니다.

- 담당: 객체 탐지 + 위치정보(절단 목표) 전송
- 상위 문서: `docs/flowchart/strawberry_robot_flowchart.md` (전체 v2). 노드 ID(C3, D2, P8 등)는 전체 문서와 같다.
- 참고: `docs/code/interface.md`
- 작성일: 2026-12-10

## 1. 담당 범위

| 구분 | 내용 |
|---|---|
| **포함** | RGB-D와 촬영 자세 동기 획득(C3), 촬영 시점 카메라 pose 계산(C4), 딸기 탐지(D1~D4), 줄기 절단점 검출(D5~D7), 3D 좌표 계산과 베이스 변환(P1~P6), ZYZ 자세 생성(P7), `CutTarget` 발행(P8), 월드 좌표 기록(P9), 탐지·좌표 DB 저장(P10) |
| **제외 (다른 파트)** | 구역 이동·정렬, 관측 자세로 팔 이동, Hand-eye 캘리브레이션 계산, IK·충돌 검사, 로봇 명령 실행, 모델 학습 |
| **출력의 의미** | M0609 베이스 좌표계 기준 줄기 절단점 `posx = [x, y, z (mm), A, B, C (deg, ZYZ)]`. IK는 로봇 파트에서 푼다. |

## 2. 경계 인터페이스

### 2.1 받는 것

| 데이터 | 보내는 파트 | 인터페이스 | 형식 | 비고 |
|---|---|---|---|---|
| 관측 준비 완료 | 로봇 | Topic `/robot/scan_ready` | `cobot3_msgs/msg/ScanReady` (scan_pose_id, zone_id, stamp) | 팔이 정지·안정화된 뒤 발행 |
| 컬러 영상 | 카메라 드라이버 | Topic `.../color/image_raw` | `sensor_msgs/Image` rgb8 | |
| 정렬된 깊이 | 카메라 드라이버 | Topic `.../aligned_depth_to_color/image_raw` | `sensor_msgs/Image` 16UC1 (mm) | 컬러 기준으로 정렬된 깊이 |
| 카메라 내부 파라미터 | 카메라 드라이버 | Topic `.../color/camera_info` | `sensor_msgs/CameraInfo` | |
| 관절 상태 | 로봇 드라이버 | Topic `/dsr01/joint_states`, `/tf` | `sensor_msgs/JointState`, TF | 촬영 시점 FK |
| Hand-eye | 캘리브레이션 | `/tf_static` (tcp → camera_color_optical_frame) | TF | 검증 통과본(CP1)만 사용 |
| 월드 기준 (기록용) | 이동 베이스 | Topic `/zone/world_reference` | `geometry_msgs/TransformStamped` map → m0609_base | 피킹에는 사용하지 않음 |
| 접근 방향 재계산 요청 | 작업 가능성 검증 | Service `/perception/recompute_approach` | `cobot3_msgs/srv/RecomputeApproach` | V4 → P7 |
| 배포 모델 | 학습 | 파일 `models/<version>/*.onnx` + metadata.json | ONNX | |

### 2.2 보내는 것

| 데이터 | 받는 파트 | 인터페이스 | 형식 | 비고 |
|---|---|---|---|---|
| **절단 목표** | 로봇 / 검증 | Topic `/strawberry/cut_target` | `cobot3_msgs/msg/CutTarget` | QoS reliable, depth 10 |
| 관측 처리 결과 | 로봇 | Topic `/perception/scan_result` | `cobot3_msgs/msg/ScanResult` | 다음 관측 자세로 이동해도 된다는 신호 |
| 재관측 요청 | 로봇 | Service `/perception/request_view` (로봇 파트 서버) | `cobot3_msgs/srv/RequestView` | 가림·불일치일 때 |
| 진단 상태 | 전체 | Topic `/perception/status` | `diagnostic_msgs/DiagnosticArray` | 모델 강등, 동기 실패 등 |
| 탐지·좌표 기록 | DB | DB driver | 관계형 row | 7장 스키마 |

## 3. 관측 1회 시퀀스

```mermaid
sequenceDiagram
  participant R as 로봇 파트
  participant P as 탐지 파트
  participant V as 검증 파트
  participant DB as DB
  R->>P: /robot/scan_ready (scan_pose_id)
  P->>P: RGB-D + joint_states 동기 획득, T_base_cam 계산
  P->>P: 탐지 → 줄기 → 3D → 베이스 변환 → 다중 시점 융합
  alt 확정된 절단 목표 있음
    P->>V: /strawberry/cut_target (CutTarget × n)
  end
  P->>R: /perception/scan_result (status, n_targets, need_view)
  opt 가림 / 불일치
    P->>R: /perception/request_view (strawberry_id, 권장 시점)
  end
  P-->>DB: capture, detection, strawberry 기록
  opt IK·충돌 실패
    V->>P: /perception/recompute_approach (target_id, attempt)
    P->>V: 새 CutTarget
  end
```

## 4. 파트 플로우차트

점선 테두리 노드는 다른 파트이고, 이 파트와의 경계만 보여 준다.

```mermaid
flowchart TD
  subgraph EXT_IN["다른 파트 → 탐지 파트"]
    X1["[로봇] 관측 준비 완료<br/>/robot/scan_ready<br/>scan_pose_id, zone_id"]
    X2["[카메라] color / aligned depth / camera_info"]
    X3["[로봇 드라이버] /dsr01/joint_states, /tf"]
    X4["[캘리브레이션] /tf_static tcp → camera<br/>CP1 통과본"]
    X5["[이동 베이스] /zone/world_reference<br/>T_world_base (기록용)"]
    X6["[학습] 배포 모델 .onnx + metadata.json"]
    X7["[검증] 접근 방향 재계산 요청<br/>/perception/recompute_approach"]
  end

  subgraph S1["A. 촬영 및 카메라 pose"]
    C3["RGB-D + 촬영 자세 동기 획득<br/>────────────<br/>파일: perception/capture_synced.py<br/>입력: scan_ready, color, aligned depth, camera_info, joint_states<br/>형식: Image rgb8 / 16UC1, CameraInfo, JointState<br/>알고리즘: message_filters ApproximateTime (slop 20 ms), scan_ready 이후 프레임만 사용<br/>통신: ROS 2 Topic<br/>평가지표: 동기 성공률, 시간차(ms), 유효 프레임률<br/>DB: capture_id, zone_id, scan_pose_id, image_uri, depth_uri, joint_state, stamp<br/>예외: 동기 실패 또는 프레임 누락 → 재촬영"]
    C4["촬영 시점 카메라 pose (병행)<br/>────────────<br/>파일: perception/camera_pose_at_capture.py<br/>입력: q_capture, T_tcp_cam<br/>형식: TransformStamped m0609_base → camera_color_optical_frame<br/>알고리즘: T_base_cam = FK(q_capture) · T_tcp_cam, tf2 결과와 /dsr01/motion/fkin 결과 비교<br/>통신: tf2 lookup_transform(capture stamp) + ROS 2 Service<br/>평가지표: 두 FK 결과 차이(mm)<br/>DB: capture_id, T_base_cam<br/>예외: 차이 1 mm 초과 또는 TF extrapolation → 재촬영"]
    C4D{"⭐ CP-A 카메라 pose 유효?<br/>────────────<br/>파일: perception/camera_pose_at_capture.py<br/>입력: FK 차이, TF 시간차<br/>형식: float (mm, ms)<br/>알고리즘: FK 차이 ≤ 1 mm, TF 시간차 ≤ 20 ms (제안값)<br/>통신: 내부 함수<br/>평가지표: 통과율<br/>DB: capture_id, pose_valid<br/>예외: 실패 → 재촬영"}
    C5["재촬영<br/>────────────<br/>파일: perception/recapture.py<br/>입력: 실패 코드, capture_id<br/>형식: error_code + retry_count<br/>알고리즘: 최대 3회, 실패 시 scan_result=CAPTURE_FAILED<br/>통신: /perception/status<br/>평가지표: 재촬영 성공률<br/>DB: capture_id, error_code, retry_count<br/>예외: 연속 실패 → 카메라 점검 알림"]
  end

  subgraph S2["B. 딸기 탐지"]
    D1["전처리<br/>────────────<br/>파일: perception/image_preprocess.py<br/>입력: RGB 프레임<br/>형식: OpenCV ndarray uint8 → model tensor<br/>알고리즘: letterbox resize, normalize, color conversion (depth는 원본 유지)<br/>통신: 프로세스 내부<br/>평가지표: 전처리 지연(ms), 유효 프레임률<br/>DB: camera_id, resolution, encoding, preprocess_version<br/>예외: encoding 또는 해상도 불일치 → 프레임 거부"]
    D2["딸기 탐지 (병행)<br/>────────────<br/>파일: perception/detect_objects.py<br/>입력: model tensor, 배포 모델<br/>형식: vision_msgs/Detection2DArray<br/>알고리즘: YOLO + Faster R-CNN 병행 → WBF 융합, 숙도 판정(클래스 + HSV 적색 비율 보조)<br/>통신: ROS 2 Topic /perception/detections<br/>평가지표: mAP@0.5:.95, precision, recall, FPS, latency, 모델 간 일치율<br/>DB: capture_id, model_versions, bbox, class, confidence, ripeness<br/>예외: 추론 실패 또는 OOM → YOLO 단독 모드로 강등 + 경고"]
    D3["후처리<br/>────────────<br/>파일: perception/postprocess.py<br/>입력: 융합 bbox, class, confidence<br/>형식: Nx7 배열 (bbox 4, class, conf, ripeness)<br/>알고리즘: confidence threshold + class-aware NMS + 크기·ROI 규칙<br/>통신: 프로세스 내부<br/>평가지표: 중복 박스율, 오탐률<br/>DB: threshold, nms_iou, kept_count, rejected_count<br/>예외: 탐지 0건 → 미탐 로그"]
    D4{"⭐ CP3 수확 대상 딸기 있음?<br/>────────────<br/>파일: perception/validate_detection.py<br/>입력: 후처리 결과<br/>형식: Detection 목록<br/>알고리즘: 익음 AND confidence ≥ 0.5 (제안값)<br/>통신: 내부 함수<br/>평가지표: 유효 판정률<br/>DB: detection_id, valid, reject_reason<br/>예외: 없음 → scan_result=NO_TARGET"}
  end

  subgraph S3["C. 줄기 절단점"]
    D5["줄기 / 절단점 검출 (병행)<br/>────────────<br/>파일: perception/stem_pose.py<br/>입력: 딸기 ROI (bbox 위쪽 확장), RGB<br/>형식: keypoints JSON (calyx, cut_point, stem_top) + mask PNG<br/>알고리즘: A) keypoint 모델(YOLO-pose)  B) 줄기 segmentation → skeleton → 꽃받침 위 L mm 지점, A·B 비교<br/>통신: ROS 2 Topic /perception/stem_keypoints<br/>평가지표: keypoint error(px, mm), 절단점 성공률, 방법 간 일치율<br/>DB: detection_id, cut_uv_A, cut_uv_B, stem_dir_uv, agreement<br/>예외: 한 방법만 검출 → 신뢰도 하향"]
    D6{"⭐ CP4 줄기 검출 및 두 방법 일치?<br/>────────────<br/>파일: perception/validate_stem.py<br/>입력: cut_uv_A, cut_uv_B<br/>형식: 픽셀 좌표<br/>알고리즘: 두 결과 거리 ≤ 10 px (제안값)<br/>통신: 내부 함수<br/>평가지표: 일치율<br/>DB: detection_id, stem_valid, reject_reason<br/>예외: 불일치 또는 가림 → 재관측 요청"}
    D7["재관측 요청 / 대상 보류<br/>────────────<br/>파일: perception/recovery.py<br/>입력: strawberry_id, 실패 원인, 가림 방향<br/>형식: cobot3_msgs/srv/RequestView<br/>알고리즘: 가림 반대 방향 권장 시점 계산, 딸기별 최대 N회<br/>통신: ROS 2 Service /perception/request_view<br/>평가지표: 재관측 성공률, 평균 재시도 횟수<br/>DB: strawberry_id, error_code, retry_count, result<br/>예외: N회 실패 → 해당 딸기 SKIPPED 기록"]
  end

  subgraph S4["D. 3D 좌표 (카메라 → M0609 베이스)"]
    P1["절단점 깊이 검증 (병행)<br/>────────────<br/>파일: perception/depth_filter.py<br/>입력: aligned depth, 절단점 uv, 줄기 마스크<br/>형식: depth 16UC1 + CameraInfo<br/>알고리즘: A) 7x7 ROI 유효 깊이 median + MAD 이상치 제거  B) 줄기 마스크 3D 직선 fitting 깊이<br/>통신: 프로세스 내부<br/>평가지표: 유효 깊이 비율, A·B 차이(mm)<br/>DB: depth_median, valid_ratio, depth_fit<br/>예외: 깊이 0 또는 NaN → 재관측"]
    P2{"유효 깊이?<br/>────────────<br/>파일: perception/depth_filter.py<br/>입력: valid_ratio, depth<br/>형식: float<br/>알고리즘: valid_ratio ≥ 0.5, 0.15 m ≤ depth ≤ 1.0 m (제안값)<br/>통신: 내부 함수<br/>평가지표: 통과율<br/>DB: depth_valid, reject_reason<br/>예외: 실패 → 재관측"}
    P3["3D 역투영<br/>────────────<br/>파일: perception/project_3d.py<br/>입력: cut uv, depth, intrinsics, stem keypoints<br/>형식: PointStamped frame_id=camera_color_optical_frame (m)<br/>알고리즘: p = depth · K⁻¹ · [u, v, 1], 줄기 방향 = stem_top − calyx, 접근 벡터 = 줄기에 수직인 카메라 시선 성분<br/>통신: 프로세스 내부<br/>평가지표: 3D 위치 오차(mm)<br/>DB: cut_xyz_cam, stem_dir_cam, approach_cam<br/>예외: intrinsics 누락 → 출력 금지"]
    P4["카메라 → 베이스 변환<br/>────────────<br/>파일: perception/transform_to_base.py<br/>입력: p_cam, 방향 벡터, T_base_cam (촬영 시점)<br/>형식: PoseStamped frame_id=m0609_base (m)<br/>알고리즘: p_base = T_base_cam · p_cam (world 경유 안 함)<br/>통신: 프로세스 내부<br/>평가지표: 변환 지연(ms), 기준점 검증 오차(mm)<br/>DB: cut_xyz_base, approach_base<br/>예외: T_base_cam 없음 또는 무효 → 출력 금지"]
    P5["다중 시점 융합<br/>────────────<br/>파일: perception/multiview_fusion.py<br/>입력: 같은 딸기의 시점별 cut_xyz_base<br/>형식: PoseArray + strawberry_id<br/>알고리즘: base 좌표 거리 기반 연계 (Hungarian, gate 15 mm) → median 융합<br/>통신: 프로세스 내부<br/>평가지표: 관측 간 σ(mm), 관측 수<br/>DB: strawberry_id, n_views, sigma_mm, fused_xyz_base<br/>예외: 관측 1개 → 신뢰도 하향 표시"]
    P6{"⭐ CP5 시점 간 좌표 일치?<br/>────────────<br/>파일: perception/multiview_fusion.py<br/>입력: sigma_mm, n_views, confidence<br/>형식: float, int<br/>알고리즘: σ ≤ 5 mm, 또는 단일 관측이면서 conf ≥ 0.8 (제안값)<br/>통신: 내부 함수<br/>평가지표: 통과율<br/>DB: strawberry_id, fused_valid<br/>예외: 불일치 → 재관측 요청"}
  end

  subgraph S5["E. 위치정보 생성 및 전송"]
    P7["자세 생성 + ZYZ 변환<br/>────────────<br/>파일: perception/pose_to_posx.py<br/>입력: fused xyz_base (m), 접근 벡터, 줄기 방향, (재계산 시) attempt<br/>형식: posx [x, y, z (mm), A, B, C (deg, ZYZ)]<br/>알고리즘: 툴 z축 = 접근 벡터, 툴 x축 = 커터 날이 줄기를 가로지르는 방향 → R → as_euler ZYZ (intrinsic), m → mm, B ≈ 0°/180°면 C=0 정규화, 재계산 요청 시 줄기 축 기준 ±10°/±20° 회전, 왕복 검증<br/>통신: 프로세스 내부 + Service /perception/recompute_approach 서버<br/>평가지표: 왕복 변환 오차 ≤ 0.1°<br/>DB: target_posx, euler_convention=ZYZ, attempt<br/>예외: 왕복 오차 초과 → 출력 금지, 재계산 후보 소진 → NO_SOLUTION 응답"]
    P8["⭐ CP6 절단 목표 출력<br/>────────────<br/>파일: perception/publish_cut_target.py<br/>입력: posx, pre-approach posx, 신뢰도<br/>형식: cobot3_msgs/msg/CutTarget (5장)<br/>알고리즘: 필수 필드·단위·frame_id 검증 후 발행<br/>통신: ROS 2 Topic /strawberry/cut_target (QoS reliable, depth 10)<br/>평가지표: 촬영 → 출력 지연(ms), 출력률<br/>DB: target_id, strawberry_id, posx, frame_id, stamp<br/>예외: 필드 누락 또는 frame_id ≠ m0609_base → 발행 차단"]
    O1["관측 처리 결과 보고<br/>────────────<br/>파일: perception/publish_scan_result.py<br/>입력: scan_pose_id, 처리 결과<br/>형식: cobot3_msgs/msg/ScanResult (5장)<br/>알고리즘: 상태 집계 OK / NO_TARGET / NEED_VIEW / CAPTURE_FAILED<br/>통신: ROS 2 Topic /perception/scan_result<br/>평가지표: scan_ready → scan_result 지연(ms)<br/>DB: capture_id, status, n_targets<br/>예외: 처리 timeout (제안 3 s) → CAPTURE_FAILED로 보고"]
    P9["베이스 → 월드 변환 (기록용)<br/>────────────<br/>파일: perception/to_world.py<br/>입력: cut_xyz_base, T_world_base<br/>형식: PointStamped frame_id=map<br/>알고리즘: p_world = T_world_base · p_base<br/>통신: 프로세스 내부<br/>평가지표: 같은 딸기 재방문 시 위치 편차(mm)<br/>DB: xyz_world<br/>예외: T_world_base 무효 → world 칸 비우고 기록<br/>※ 피킹에는 사용하지 않음"]
    P10["탐지·좌표 DB 저장<br/>────────────<br/>파일: database/save_detection.py<br/>입력: 촬영, 탐지, 줄기, 좌표(cam / base / world)<br/>형식: 관계형 row (7장)<br/>알고리즘: idempotency key = capture_id + detection_id<br/>통신: DB driver<br/>평가지표: 저장 성공률, 쓰기 지연, 누락 건수<br/>DB: capture, detection, strawberry, cut_target 테이블<br/>예외: DB 장애 → 로컬 SQLite 큐 적재 후 재전송"]
  end

  subgraph EXT_OUT["탐지 파트 → 다른 파트"]
    Y1["[검증 / 로봇] CutTarget 수신<br/>IK · 충돌 검사 → 수확 동작"]
    Y2["[로봇] 다음 관측 자세로 이동"]
    Y3["[로봇] 재관측 자세로 이동"]
  end

  subgraph LG["범례"]
    G1["입력 Input"]
    G2["출력 Output"]
    G3["처리 Process"]
    G4{"판단 Decision"}
    G5["예외 Exception"]
    G6["⭐ CP = 필수 검증 지점"]
    G7["점선 = 다른 파트"]
  end

  X1 --> C3
  X2 --> C3
  X3 --> C3
  C3 -->|동기 프레임| C4
  C3 -->|동기 실패| C5
  X4 --> C4
  C4 --> C4D
  C4D -->|아니오| C5
  C5 -->|재촬영| C3
  C5 -->|3회 실패| O1
  C4D -->|예: RGB| D1
  C4D -.->|T_base_cam| P4

  D1 --> D2
  X6 --> D2
  D2 --> D3
  D3 --> D4
  D4 -->|아니오| O1
  D4 -->|예| D5
  D5 --> D6
  D6 -->|아니오| D7
  D6 -->|예| P1

  P1 --> P2
  P2 -->|아니오| D7
  P2 -->|예| P3
  P3 --> P4
  P4 --> P5
  P5 --> P6
  P6 -->|아니오| D7
  P6 -->|예| P7
  P7 --> P8
  X7 -->|target_id, attempt| P7

  P8 -->|/strawberry/cut_target| Y1
  P8 --> O1
  D7 -->|/perception/request_view| Y3
  D7 -->|NEED_VIEW| O1
  O1 -->|/perception/scan_result| Y2

  P4 -.->|기록용| P9
  X5 -.-> P9
  P9 --> P10
  P5 -.-> P10
  P8 -.-> P10

  classDef input fill:#D3F9D8,stroke:#2F9E44,stroke-width:2px,color:#123D1E;
  classDef output fill:#E5DBFF,stroke:#7048E8,stroke-width:2px,color:#2B1A66;
  classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
  classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
  classDef exception fill:#FFD8A8,stroke:#E8590C,stroke-width:2px,color:#5C2400;
  classDef cp stroke:#C92A2A,stroke-width:4px;
  classDef ext stroke-dasharray:6 4;

  class X1,X2,X3,X4,X5,X6,X7,C3,G1 input;
  class P8,O1,P10,Y1,Y2,Y3,G2 output;
  class C4,D1,D2,D3,D5,P1,P3,P4,P5,P7,P9,G3 process;
  class C4D,D4,D6,P2,P6,G4 decision;
  class C5,D7,G5 exception;
  class C4D,D4,D6,P6,P8,G6 cp;
  class X1,X2,X3,X4,X5,X6,X7,Y1,Y2,Y3,G7 ext;
```

## 5. 메시지 정의 (신규, `cobot3_msgs`)

### `msg/CutTarget.msg` — 위치정보 본체

```text
std_msgs/Header header          # frame_id = "m0609_base", stamp = 촬영 시각
string   target_id              # strawberry_id + attempt
string   strawberry_id
string   zone_id
uint8    attempt                # 0 = 최초, 1~ = 접근 방향 재계산
float64[6] posx                 # 절단점 [x, y, z (mm), A, B, C (deg, ZYZ intrinsic)]
float64[6] pre_approach_posx    # 접근 반대 방향 50 mm 오프셋
float32  confidence             # 탐지 × 줄기 × 융합 신뢰도 (0~1)
float32  sigma_mm               # 다중 시점 좌표 표준편차
uint8    n_views
```

### `msg/ScanResult.msg`

```text
std_msgs/Header header
string scan_pose_id
uint8  OK=0
uint8  NO_TARGET=1
uint8  NEED_VIEW=2
uint8  CAPTURE_FAILED=3
uint8  status
uint16 n_targets                # 이번 관측에서 발행한 CutTarget 수
string[] pending_strawberry_ids # 재관측이 필요한 딸기
```

### `srv/RequestView.srv` (서버: 로봇 파트)

```text
string   strawberry_id
float64[3] target_xyz_base      # mm
float64[3] suggested_view_dir   # base 기준 단위 벡터 (가림 반대 방향)
---
bool     accepted
string   scan_pose_id           # 이동할 관측 자세 (불가 시 빈 문자열)
```

### `srv/RecomputeApproach.srv` (서버: 탐지 파트)

```text
string target_id
uint8  attempt
string reject_reason            # IK_FAIL / JOINT_LIMIT / COLLISION / WORKSPACE
---
uint8  OK=0
uint8  NO_SOLUTION=1
uint8  status
CutTarget target
```

## 6. ⭐ 이 파트의 CP

| CP | 노드 | 통과 조건 (제안값) | 실패 시 |
|---|---|---|---|
| CP-A | 카메라 pose 유효 | FK 차이 ≤ 1 mm, TF 시간차 ≤ 20 ms | 재촬영 |
| CP3 | 수확 대상 딸기 | 익음, conf ≥ 0.5 | `NO_TARGET` 보고 |
| CP4 | 줄기 두 방법 일치 | 절단점 차이 ≤ 10 px | 재관측 요청 |
| CP5 | 시점 간 좌표 일치 | σ ≤ 5 mm | 재관측 요청 |
| CP6 | 절단 목표 출력 | 필수 필드, frame_id = m0609_base, 단위 mm/deg | 발행 차단 |

## 7. DB (이 파트가 쓰는 테이블)

| 테이블 | 주요 컬럼 |
|---|---|
| capture | capture_id, zone_id, scan_pose_id, image_uri, depth_uri, joint_state, T_base_cam, pose_valid, stamp |
| detection | detection_id, capture_id, model_versions, bbox, class, confidence, ripeness, cut_uv_A, cut_uv_B, stem_valid, reject_reason |
| strawberry | strawberry_id, zone_id, n_views, sigma_mm, xyz_cam, xyz_base, xyz_world, status (CONFIRMED / NEED_VIEW / SKIPPED) |
| cut_target | target_id, strawberry_id, attempt, posx, pre_approach_posx, confidence, stamp |
| perception_fault | capture_id, error_code, retry_count, result |

## 8. 평가지표

| 영역 | 지표 | 목표 (제안값) |
|---|---|---|
| 탐지 | mAP@0.5:.95, precision, recall | 데이터 확보 후 기준 설정 |
| 줄기 | 절단점 keypoint error | ≤ 5 mm |
| 3D | 절단점 3D RMSE (base 기준, 실측 대비) | ≤ 5 mm |
| 다중 시점 | 관측 간 σ | ≤ 5 mm |
| 속도 | scan_ready → scan_result 지연 | ≤ 1 s |
| 신뢰성 | CutTarget 필드 오류율 | 0 % |

## 9. 다른 파트와 합의할 것

| 항목 | 이 문서의 가정 | 상대 파트 |
|---|---|---|
| 관측 핸드셰이크 | 로봇이 `scan_ready`를 보내고, 탐지가 `scan_result`로 답한다 | 로봇 |
| `T_base_cam` 계산 | 탐지 파트가 계산한다 (Hand-eye는 캘리브레이션 파트에서 받음) | 로봇, 캘리브레이션 |
| ZYZ 자세 생성 (P7) | 탐지 파트 담당, 재계산 요청 서비스도 탐지 파트가 서버 | 검증 |
| 재관측 요청 | 로봇 파트가 `RequestView` 서버를 연다 | 로봇 |
| 단위 / 좌표계 | posx는 mm, deg, ZYZ intrinsic, frame_id = m0609_base | 로봇, 검증 |
| 카메라 토픽 이름 | RealSense 계열 이름을 예시로 적음 | 카메라 드라이버 설정 |
