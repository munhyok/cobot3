# 딸기 수확 로봇 기술 명세 플로우차트 (v2)

- 기준 문서: `Strawberry_Robot_Flowchart_Technical_Spec_Mermaid.md` (v1), `docs/code/interface.md`
- 작성일: 2026-12-10

## 이번 버전에서 바뀐 점

| 항목    | 결정 내용                                                                                                        |
| ----- | ------------------------------------------------------------------------------------------------------------ |
| 카메라   | 손목 장착(eye-in-hand). 촬영할 때마다 그 순간의 관절각으로 `m0609_base → camera` 변환을 계산한다.                                      |
| 탐지 출력 | 딸기 중심이 아니라 **줄기 절단점**. **M0609 베이스 좌표계** 기준 `posx = [x, y, z (mm), A, B, C (deg, ZYZ)]`로 출력하고 IK는 로봇 쪽에서 푼다. |
| 구역 이동 | 로봇 정중앙(AMR `base_link`)을 구역 정중앙에 맞춘 뒤, **실측 정지 위치**로 `world(map) → m0609_base`를 확정한다.                        |
| 월드 좌표 | `base → world`로 따로 계산하며 **DB와 지도 기록용으로만** 쓴다. 피킹 좌표 계산 경로에는 들어가지 않는다.                                        |
| 자세 표현 | Doosan `posx` 규약에 맞춰 ZYZ 오일러각(내재 회전, deg)을 쓴다.                                                               |
| 알고리즘  | 여러 방식을 **병행**하고 결과가 일치하는지 검증한다(탐지 2모델, 줄기 2방식, Hand-eye 3방식, FK 2방식, IK 2방식, 다중 시점).                         |
| ⭐ CP  | 다음 단계로 넘어가기 전에 반드시 통과해야 하는 검증 지점(Check Point). 라벨 앞에 ⭐를 붙였다.                                                 |

## 좌표계 체인

```text
[피킹 경로]  camera_color_optical_frame ──(T_tcp_cam: hand-eye)──▶ tcp ──(FK(q_capture))──▶ m0609_base  ⇒ CutTarget(posx)
[기록 경로]  m0609_base ──(T_amr_m0609: 고정 장착)──▶ amr base_link ──(실측 T_map_amr)──▶ map(world)  ⇒ DB / 지도
```

- 피킹 경로에 AMR 위치추정 오차가 들어가지 않는다. 예: yaw가 2°만 틀어져도 0.6 m 떨어진 지점에서는 약 21 mm 오차가 생긴다.
- 월드 좌표는 구역 중앙의 명목값이 아니라 **정렬 후 실측한 pose**로 계산한다. 정렬 허용 오차(±30 mm)만큼의 차이가 기록에 남지 않게 하기 위해서다.

## 플로우차트

```mermaid
flowchart TD
  S0(["작업 시작<br/>────────────<br/>입력: 운영자 시작 명령, 작업 대상 구역 목록<br/>통신: ROS 2 Service /harvest/start"])

  subgraph L0["0. 사전 캘리브레이션 (작업 전 1회)"]
    K1["Hand-eye 데이터 수집<br/>────────────<br/>파일: calibration/collect_handeye.py<br/>입력: ChArUco 보드 영상, 촬영 시점 TCP pose<br/>형식: sensor_msgs/Image + posx[6] (mm, ZYZ deg), 15~25쌍<br/>알고리즘: 보드 pose 추정 solvePnP<br/>통신: ROS 2 Image Topic + /dsr01/system/get_current_pose Service<br/>평가지표: 유효 샘플 수, 보드 검출률, 자세 다양성<br/>DB: calib_sample_id, image_uri, tcp_posx, board_pose<br/>예외: 보드 미검출 또는 자세 다양성 부족 → 자세 추가 수집"]
    K2["Hand-eye 계산 (병행)<br/>────────────<br/>파일: calibration/solve_handeye.py<br/>입력: T_base_tcp, T_cam_board 쌍<br/>형식: 4x4 matrix YAML → /tf_static (tcp → camera)<br/>알고리즘: AX=XB, Tsai · Park · Daniilidis 병행 → 잔차 최소 방법 채택<br/>통신: 파일 로딩 + tf2 static broadcaster<br/>평가지표: translation RMSE(mm), rotation error(deg), 방법 간 편차(mm)<br/>DB: calibration_id, method, T_tcp_cam, rmse, created_at<br/>예외: 방법 간 편차 3 mm 초과 → 재수집"]
    K3{"⭐ CP1 캘리브레이션 검증<br/>────────────<br/>파일: calibration/validate_extrinsics.py<br/>입력: 기준점 실측 위치, 카메라 추정 위치<br/>형식: 4x4 matrix YAML + 기준점 CSV<br/>알고리즘: 기준점 재투영 잔차 계산<br/>통신: 파일 로딩<br/>평가지표: 기준점 오차 ≤ 2 mm (제안값)<br/>DB: calibration_id, residual_mm, valid<br/>예외: 기준 초과 → 재캘리브레이션"}
    K4["재캘리브레이션<br/>────────────<br/>파일: calibration/recovery.py<br/>입력: 실패 calibration_id, 잔차<br/>형식: error_code + 잔차 리포트 JSON<br/>알고리즘: 잔차 큰 샘플 제거 후 재계산, 2회 실패 시 재수집<br/>통신: 진단 Topic /calibration/status<br/>평가지표: 복구 성공률<br/>DB: calibration_id, retry_count, recovery_result<br/>예외: 반복 실패 → 작업 시작 금지, 운영자 알림"]
  end

  subgraph L1["1. 구역 이동 및 정렬 (로봇 정중앙 = 구역 정중앙)"]
    Z1["구역 정보 로드<br/>────────────<br/>파일: mission/zone_loader.py<br/>입력: 구역 정의 파일<br/>형식: zones.yaml (zone_id, center x·y·yaw @map, size, row_direction)<br/>알고리즘: 미완료 구역 순서 결정<br/>통신: 파일 I/O + ROS 2 parameter<br/>평가지표: 로드 성공률<br/>DB: zone_id, center_pose_world, status<br/>예외: 파일 없음 또는 좌표 범위 오류 → 작업 시작 차단"]
    Z2["구역 중앙 이동 명령<br/>────────────<br/>파일: mobile/navigate_to_zone.py<br/>전제: M0609 접힘(stow) 자세 확인 후 이동<br/>입력: 구역 중앙 pose (map)<br/>형식: nav2_msgs/action/NavigateToPose, PoseStamped frame_id=map<br/>알고리즘: Nav2 경로계획, 목표 = AMR base_link가 구역 중앙·구역 방향과 일치<br/>통신: ROS 2 Action /navigate_to_pose (Nova Carter), MiR 사용 시 REST mission<br/>평가지표: 도착 성공률, 이동 시간<br/>DB: nav_goal_id, zone_id, goal_pose, result<br/>예외: 경로 막힘 또는 Action 실패 → 재정렬/이동 실패 처리"]
    Z3["정지 위치 실측<br/>────────────<br/>파일: mobile/measure_alignment.py<br/>입력: TF map → base_link, /odom<br/>형식: geometry_msgs/PoseStamped + nav_msgs/Odometry<br/>알고리즘: 정지 확인 후 1 s 평균 pose, 구역 중앙 대비 dx·dy·dyaw<br/>통신: tf2 + ROS 2 Topic<br/>평가지표: 위치 오차(mm), yaw 오차(deg)<br/>DB: zone_id, measured_pose, dx, dy, dyaw<br/>예외: TF timeout → 재조회"]
    Z4{"⭐ CP2 정렬 허용 오차 이내?<br/>────────────<br/>파일: mobile/check_alignment.py<br/>입력: dx, dy, dyaw<br/>형식: float (mm, deg)<br/>알고리즘: abs(dx), abs(dy) ≤ 30 mm, abs(dyaw) ≤ 2° (제안값)<br/>통신: 내부 함수<br/>평가지표: 1회 정렬 성공률<br/>DB: zone_id, aligned, attempt<br/>예외: 초과 → 재정렬"}
    Z5["재정렬 / 이동 실패 처리<br/>────────────<br/>파일: mobile/realign.py<br/>입력: dx, dy, dyaw, attempt<br/>형식: geometry_msgs/Twist 저속 보정 명령<br/>알고리즘: 저속 미세 보정, 최대 3회<br/>통신: /cmd_vel Topic<br/>평가지표: 재정렬 성공률, 소요 시간<br/>DB: zone_id, attempt, result<br/>예외: 3회 실패 → 구역 건너뜀 + 운영자 알림"]
    Z6["월드 기준 확정 (기록용)<br/>────────────<br/>파일: localization/world_reference.py<br/>입력: 실측 T_map_amr, 고정 T_amr_m0609 (URDF / tf_static)<br/>형식: TransformStamped map → m0609_base<br/>알고리즘: T_world_base = T_map_amr · T_amr_m0609, 명목값이 아니라 실측값 사용<br/>통신: tf2 + 기록용 Topic /zone/world_reference<br/>평가지표: 명목-실측 차이(mm, deg)<br/>DB: zone_id, T_world_base, alignment_error, timestamp<br/>예외: 구역 작업 중 AMR 이동 감지 → 무효화 후 재실측<br/>※ 피킹 좌표 계산에는 사용하지 않음"]
  end

  subgraph L2["2. 관측 및 촬영 (손목 카메라)"]
    C1["관측 자세 이동<br/>────────────<br/>파일: robot_interface/move_to_scan_pose.py<br/>입력: 구역별 관측 자세 목록 scan_poses.yaml<br/>형식: posj[6] (deg)<br/>알고리즘: 같은 딸기가 2개 이상 시점에 잡히도록 시야가 겹치는 N개 자세 순회<br/>통신: /dsr01/motion/move_joint Service (dsr_msgs2/srv/MoveJoint)<br/>로봇 인터페이스: pos[6] deg, vel, acc, time, mode=ABS<br/>평가지표: 도달 성공률, 이동 시간<br/>DB: scan_pose_id, posj, result<br/>예외: 서비스 실패 또는 알람 → 오류 분류"]
    C2{"정지 및 안정화?<br/>────────────<br/>파일: robot_interface/wait_settled.py<br/>입력: /dsr01/joint_states<br/>형식: sensor_msgs/JointState<br/>알고리즘: 관절 속도 ≈ 0 상태 200 ms 유지<br/>통신: ROS 2 Topic<br/>평가지표: 안정화 대기 시간<br/>DB: scan_pose_id, settle_ms<br/>예외: 2 s 초과 → 재촬영 처리"}
    C3["RGB-D + 촬영 자세 동기 획득<br/>────────────<br/>파일: perception/capture_synced.py<br/>입력: color, aligned depth, camera_info, joint_states<br/>형식: Image rgb8 / 16UC1, CameraInfo, JointState<br/>알고리즘: message_filters ApproximateTime (slop 20 ms)<br/>통신: ROS 2 Topic<br/>평가지표: 동기 성공률, 시간차(ms), 유효 프레임률<br/>DB: capture_id, zone_id, scan_pose_id, image_uri, depth_uri, joint_state, stamp<br/>예외: 동기 실패 또는 프레임 누락 → 재촬영"]
    C4["촬영 시점 카메라 pose 계산 (병행)<br/>────────────<br/>파일: calibration/camera_pose_at_capture.py<br/>입력: q_capture, T_tcp_cam<br/>형식: TransformStamped m0609_base → camera_color_optical_frame<br/>알고리즘: T_base_cam = FK(q_capture) · T_tcp_cam, FK는 tf2(robot_state_publisher)와 /dsr01/motion/fkin 결과 비교<br/>통신: tf2 lookup_transform(capture stamp) + Service<br/>평가지표: 두 FK 결과 차이(mm)<br/>DB: capture_id, T_base_cam<br/>예외: 차이 1 mm 초과 또는 TF extrapolation → 재촬영"]
    C5["재촬영<br/>────────────<br/>파일: perception/recapture.py<br/>입력: 실패 코드, capture_id<br/>형식: error_code + retry_count<br/>알고리즘: 최대 3회 재촬영, 실패 시 다음 관측 자세<br/>통신: 상태 Topic /perception/status<br/>평가지표: 재촬영 성공률<br/>DB: capture_id, error_code, retry_count<br/>예외: 연속 실패 → 카메라 점검 알림"]
  end

  subgraph L3["3. 딸기 및 줄기 탐지"]
    D1["전처리<br/>────────────<br/>파일: perception/image_preprocess.py<br/>입력: RGB 프레임<br/>형식: OpenCV ndarray uint8 → model tensor<br/>알고리즘: letterbox resize, normalize, color conversion (depth는 원본 유지)<br/>통신: 프로세스 내부<br/>평가지표: 전처리 지연, 유효 프레임률<br/>DB: camera_id, resolution, encoding, preprocess_version<br/>예외: encoding 또는 해상도 불일치 → 프레임 거부"]
    D2["딸기 탐지 (병행)<br/>────────────<br/>파일: perception/detect_objects.py<br/>입력: model tensor, 배포 모델<br/>형식: vision_msgs/Detection2DArray<br/>알고리즘: YOLO + Faster R-CNN 병행 → WBF 융합, 숙도 판정(클래스 + HSV 적색 비율 보조)<br/>통신: ROS 2 Topic /perception/detections<br/>평가지표: mAP@0.5:.95, precision, recall, FPS, latency, 모델 간 일치율<br/>DB: capture_id, model_versions, bbox, class, confidence, ripeness<br/>예외: 추론 실패 또는 OOM → YOLO 단독 모드로 강등 + 경고"]
    D3["후처리<br/>────────────<br/>파일: perception/postprocess.py<br/>입력: 융합 bbox, class, confidence<br/>형식: Nx7 배열 (bbox 4, class, conf, ripeness)<br/>알고리즘: confidence threshold + class-aware NMS + 크기·ROI 규칙<br/>통신: 프로세스 내부<br/>평가지표: 중복 박스율, 오탐률<br/>DB: threshold, nms_iou, kept_count, rejected_count<br/>예외: 탐지 0건 → 미탐 로그"]
    D4{"⭐ CP3 수확 대상 딸기 있음?<br/>────────────<br/>파일: perception/validate_detection.py<br/>입력: 후처리 결과<br/>형식: Detection 목록<br/>알고리즘: 익음 AND confidence ≥ 0.5 (제안값)<br/>통신: 내부 함수<br/>평가지표: 유효 판정률<br/>DB: detection_id, valid, reject_reason<br/>예외: 없음 → 다음 관측 자세 또는 구역 종료"}
    D5["줄기 / 절단점 검출 (병행)<br/>────────────<br/>파일: perception/stem_pose.py<br/>입력: 딸기 ROI (bbox 위쪽 확장), RGB<br/>형식: keypoints JSON (calyx, cut_point, stem_top) + mask PNG<br/>알고리즘: A) keypoint 모델(YOLO-pose)  B) 줄기 segmentation → skeleton → 꽃받침 위 L mm 지점, A·B 비교<br/>통신: ROS 2 Topic /perception/stem_keypoints<br/>평가지표: keypoint error(px, mm), 절단점 성공률, 방법 간 일치율<br/>DB: detection_id, cut_uv_A, cut_uv_B, stem_dir_uv, agreement<br/>예외: 한 방법만 검출 → 신뢰도 하향"]
    D6{"⭐ CP4 줄기 검출 및 두 방법 일치?<br/>────────────<br/>파일: perception/validate_stem.py<br/>입력: cut_uv_A, cut_uv_B<br/>형식: 픽셀 좌표<br/>알고리즘: 두 결과 거리 ≤ 10 px (제안값)<br/>통신: 내부 함수<br/>평가지표: 일치율<br/>DB: detection_id, stem_valid, reject_reason<br/>예외: 불일치 또는 가림 → 재관측"}
    D7["재관측 / 대상 보류<br/>────────────<br/>파일: perception/recovery.py<br/>입력: strawberry_id, 실패 원인<br/>형식: error_code, retry_count<br/>알고리즘: 가림 방향 반대쪽 관측 자세 요청, 최대 N회<br/>통신: 재관측 Service /perception/request_view<br/>평가지표: 재관측 성공률, 평균 재시도 횟수<br/>DB: strawberry_id, error_code, retry_count, result<br/>예외: N회 실패 → 해당 딸기 건너뜀 + 기록"]
  end

  subgraph L4["4. 3D 좌표 계산 (카메라 → M0609 베이스)"]
    P1["절단점 깊이 검증 (병행)<br/>────────────<br/>파일: perception/depth_filter.py<br/>입력: aligned depth, 절단점 uv, 줄기 마스크<br/>형식: depth 16UC1 + CameraInfo<br/>알고리즘: A) 7x7 ROI 유효 깊이 median + MAD 이상치 제거  B) 줄기 마스크 픽셀 3D 직선 fitting 깊이<br/>통신: ROS 2 Image / CameraInfo Topic<br/>평가지표: 유효 깊이 비율, A·B 차이(mm)<br/>DB: depth_median, valid_ratio, depth_fit<br/>예외: 깊이 0 또는 NaN → 재관측"]
    P2{"유효 깊이?<br/>────────────<br/>파일: perception/depth_filter.py<br/>입력: valid_ratio, depth<br/>형식: float<br/>알고리즘: valid_ratio ≥ 0.5, 0.15 m ≤ depth ≤ 1.0 m (제안값)<br/>통신: 내부 함수<br/>평가지표: 통과율<br/>DB: depth_valid, reject_reason<br/>예외: 실패 → 재관측"}
    P3["3D 역투영<br/>────────────<br/>파일: perception/project_3d.py<br/>입력: cut uv, depth, intrinsics, stem keypoints<br/>형식: PointStamped frame_id=camera_color_optical_frame (m)<br/>알고리즘: p = depth · K⁻¹ · [u, v, 1], 줄기 방향 = stem_top − calyx, 접근 벡터 = 줄기에 수직인 카메라 시선 성분<br/>통신: 프로세스 내부<br/>평가지표: 3D 위치 오차(mm)<br/>DB: cut_xyz_cam, stem_dir_cam, approach_cam<br/>예외: intrinsics 누락 → 출력 금지"]
    P4["카메라 → 베이스 변환<br/>────────────<br/>파일: calibration/transform_to_base.py<br/>입력: p_cam, 방향 벡터, T_base_cam (촬영 시점)<br/>형식: PoseStamped frame_id=m0609_base (m)<br/>알고리즘: p_base = T_base_cam · p_cam (world 경유 안 함)<br/>통신: tf2 / 프로세스 내부<br/>평가지표: 변환 지연(ms), 기준점 검증 오차(mm)<br/>DB: cut_xyz_base, approach_base<br/>예외: T_base_cam 없음 또는 오래됨 → 출력 금지"]
    P5["다중 시점 융합<br/>────────────<br/>파일: perception/multiview_fusion.py<br/>입력: 같은 딸기의 시점별 cut_xyz_base<br/>형식: PoseArray + strawberry_id<br/>알고리즘: base 좌표 거리 기반 연계 (Hungarian, gate 15 mm) → median 융합<br/>통신: 프로세스 내부<br/>평가지표: 관측 간 σ(mm), 관측 수<br/>DB: strawberry_id, n_views, sigma_mm, fused_xyz_base<br/>예외: 관측 1개 → 신뢰도 하향 표시"]
    P6{"⭐ CP5 시점 간 좌표 일치?<br/>────────────<br/>파일: perception/multiview_fusion.py<br/>입력: sigma_mm, n_views, confidence<br/>형식: float, int<br/>알고리즘: σ ≤ 5 mm, 또는 단일 관측이면서 conf ≥ 0.8 (제안값)<br/>통신: 내부 함수<br/>평가지표: 통과율<br/>DB: strawberry_id, fused_valid<br/>예외: 불일치 → 재관측"}
    P7["자세 생성 + ZYZ 변환<br/>────────────<br/>파일: planning/pose_to_posx.py<br/>입력: fused xyz_base (m), 접근 벡터, 줄기 방향<br/>형식: posx [x, y, z (mm), A, B, C (deg, ZYZ)]<br/>알고리즘: 툴 z축 = 접근 벡터, 툴 x축 = 커터 날이 줄기를 가로지르는 방향 → R → as_euler ZYZ (intrinsic), m → mm, B ≈ 0°/180° 특이점이면 C=0으로 정규화, 왕복 검증<br/>통신: 프로세스 내부<br/>평가지표: 왕복 변환 오차 ≤ 0.1°<br/>DB: target_posx, euler_convention=ZYZ<br/>예외: 왕복 오차 초과 → 출력 금지"]
    P8["⭐ CP6 절단 목표 출력 (탐지 → 로봇)<br/>────────────<br/>파일: perception/publish_cut_target.py<br/>입력: posx, pre-approach posx, 신뢰도<br/>형식: cobot3_msgs/msg/CutTarget (아래 정의 참고)<br/>알고리즘: 필수 필드·단위·frame_id 검증 후 발행<br/>통신: ROS 2 Topic /strawberry/cut_target (QoS reliable, depth 10)<br/>평가지표: 촬영 → 출력 지연(ms), 출력률<br/>DB: target_id, strawberry_id, posx, frame_id, stamp<br/>예외: 필드 누락 또는 frame_id ≠ m0609_base → 발행 차단"]
    P9["베이스 → 월드 변환 (기록용)<br/>────────────<br/>파일: localization/to_world.py<br/>입력: cut_xyz_base, T_world_base (구역별)<br/>형식: PointStamped frame_id=map<br/>알고리즘: p_world = T_world_base · p_base<br/>통신: 프로세스 내부<br/>평가지표: 같은 딸기 재방문 시 위치 편차(mm)<br/>DB: xyz_world<br/>예외: T_world_base 무효 → world 칸 비우고 기록<br/>※ 피킹 좌표 계산에는 사용하지 않음"]
    P10["탐지·좌표 DB 저장<br/>────────────<br/>파일: database/save_detection.py<br/>입력: 탐지, 줄기, 좌표(cam / base / world)<br/>형식: 관계형 row (아래 스키마 참고)<br/>알고리즘: idempotency key = capture_id + detection_id<br/>통신: DB driver<br/>평가지표: 저장 성공률, 쓰기 지연, 누락 건수<br/>DB: strawberry 테이블, detection 테이블<br/>예외: DB 장애 → 로컬 SQLite 큐 적재 후 재전송"]
  end

  subgraph L5["5. 작업 가능성 검증"]
    V1["작업공간 검사<br/>────────────<br/>파일: planning/check_workspace.py<br/>입력: posx, workspace limits<br/>형식: posx[6] + limits YAML<br/>알고리즘: M0609 도달 반경(900 mm) 여유, 금지 영역(선반·AMR 몸체) 검사<br/>통신: 프로세스 내부<br/>평가지표: 통과율, 경계 여유(mm)<br/>DB: target_id, workspace_valid, reject_reason<br/>예외: 범위 밖 → 접근 방향 재샘플링"]
    V2["IK 계산 (병행)<br/>────────────<br/>파일: planning/solve_ik.py<br/>입력: posx, 현재 posj<br/>형식: dsr_msgs2/srv/Ikin (pos[6], sol_space) → conv_posj[6]<br/>알고리즘: A) /dsr01/motion/ikin  B) KDL 자체 IK, 결과 비교. sol_space 중 현재 자세 대비 관절 이동량 최소 해 선택<br/>통신: ROS 2 Service<br/>평가지표: IK 성공률, 두 IK 차이(deg), 계산 시간<br/>DB: target_id, sol_space, posj_solution, ik_diff<br/>예외: 해 없음 → 접근 방향 재샘플링"]
    V3{"⭐ CP7 실행 가능?<br/>────────────<br/>파일: planning/check_feasibility.py<br/>입력: IK 해, 관절 한계, 충돌 모델<br/>형식: posj[6] + collision objects<br/>알고리즘: IK 해 존재, 관절 한계 여유 ≥ 5°, pre-approach → 절단점 경로 충돌 없음<br/>통신: MoveIt 2 planning scene 사용 시 Service, 아니면 내부 함수<br/>평가지표: 실행 가능 비율, 최소 clearance(mm)<br/>DB: target_id, feasible, min_clearance, reject_reason<br/>예외: 불가 → 접근 방향 재샘플링"}
    V4["접근 방향 재샘플링<br/>────────────<br/>파일: planning/resample_approach.py<br/>입력: 실패 target, 실패 원인<br/>형식: 접근 벡터 후보 목록<br/>알고리즘: 줄기 축 기준 ±10°, ±20° 회전 후보 → 자세 재생성<br/>통신: 프로세스 내부<br/>평가지표: 재샘플링 성공률<br/>DB: target_id, attempt, approach_angle<br/>예외: 3회 실패 → 해당 딸기 건너뜀 + 기록"]
  end

  subgraph L6["6. 로봇 명령 및 실행"]
    R1["수확 동작 명령<br/>────────────<br/>파일: robot_interface/harvest_motion.py<br/>입력: CutTarget, IK 해<br/>형식: dsr_msgs2/srv/MoveJoint, MoveLine<br/>알고리즘: ① move_joint → pre-approach (접근 반대 방향 50 mm) ② move_line → 절단점 (50 mm/s) ③ 파지 + 커터 동작 (tool DO) ④ move_line 후퇴 ⑤ move_joint 적재 위치 → 그리퍼 열기<br/>로봇 인터페이스: MoveLine pos[6] (mm, ZYZ deg), vel[2], acc[2], time, ref=BASE, mode=ABS<br/>통신: /dsr01/motion/move_joint, /dsr01/motion/move_line, /dsr01/io/set_tool_digital_output<br/>평가지표: 명령 수락률, 위치 추종 오차(mm), cycle time<br/>DB: command_id, target_id, step, request, sent_at<br/>예외: 응답 없음 → 응답 확인 단계에서 처리"]
    R2{"⭐ CP8 응답 success & timeout 이내?<br/>────────────<br/>파일: robot_interface/ack_handler.py<br/>입력: 서비스 응답, 경과 시간<br/>형식: srv response success (bool)<br/>알고리즘: 단계별 timeout (예: 이동 시간 예측값 × 2)<br/>통신: ROS 2 Service 응답<br/>평가지표: 성공률, RTT(ms), timeout률<br/>DB: command_id, success, latency_ms<br/>예외: 실패 → 오류 분류"}
    R3["실행 상태 모니터링<br/>────────────<br/>파일: robot_interface/monitor_state.py<br/>입력: /dsr01/joint_states, /dsr01/error, /dsr01/robot_disconnection, get_robot_state<br/>형식: JointState, dsr_msgs2/msg/RobotError, RobotDisconnection<br/>알고리즘: 상태 머신 IDLE → APPROACH → CUT → RETREAT → PLACE → DONE / ERROR<br/>통신: ROS 2 Topic + Service<br/>평가지표: 정지 횟수, 단계별 소요 시간<br/>DB: job_id, state, joint_state, timestamp<br/>예외: 보호정지 · E-stop · 연결 끊김 → 즉시 명령 차단"]
    R4{"⭐ CP9 수확 성공? (병행 판정)<br/>────────────<br/>파일: robot_interface/check_completion.py<br/>입력: 그리퍼 파지 신호, 후퇴 후 재촬영 영상<br/>형식: tool DI + Detection2DArray<br/>알고리즘: A) 파지 신호  B) 절단 위치 딸기 소실 확인, 둘 다 만족해야 성공<br/>통신: /dsr01/io/get_tool_digital_input + Topic<br/>평가지표: picking success rate, false-complete rate<br/>DB: job_id, result, completion_time, failure_reason<br/>예외: 결과 불명확 → 성공 처리 금지"}
    R5["오류 분류 / 안전 정지<br/>────────────<br/>파일: safety/recovery_manager.py<br/>입력: fault code, robot state, retry_count<br/>형식: dsr_msgs2/msg/RobotError + 내부 fault enum<br/>알고리즘: 통신 timeout → 재전송, 동작 실패 → 대상 건너뜀, 보호정지 · E-stop · 연결 끊김 → /dsr01/motion/move_stop + 명령 차단<br/>통신: ROS 2 Service + 안전 I/O (제조사 안전 매뉴얼 준수)<br/>평가지표: 정지 응답시간, 복구율, 재발률<br/>DB: fault_code, severity, stop_time, recovery_action<br/>예외: 분류 불가 오류 → 가장 높은 등급으로 처리"]
    R6{"자동 재개 가능?<br/>────────────<br/>파일: safety/recovery_manager.py<br/>입력: severity, retry_count<br/>형식: enum, int<br/>알고리즘: 경미 등급 AND retry_count < 2<br/>통신: 내부 함수<br/>평가지표: 자동 복구율<br/>DB: fault_code, auto_resume<br/>예외: 아니오 → 수동 확인 대기"}
    R9["수동 확인 대기<br/>────────────<br/>파일: safety/operator_confirm.py<br/>입력: 운영자 확인 입력<br/>형식: std_srvs/srv/Trigger<br/>알고리즘: E-stop · 보호정지 후 자동 재시작 금지, 확인 후 관측부터 다시 시작<br/>통신: ROS 2 Service /harvest/operator_confirm + 알림<br/>평가지표: 복구 소요 시간<br/>DB: fault_id, operator, confirmed_at<br/>예외: 미확인 상태 유지 → 정지 유지"]
    R7["작업 이력 저장<br/>────────────<br/>파일: database/save_job_record.py<br/>입력: 명령, 실행, 결과, 오류 이벤트<br/>형식: 관계형 row (아래 스키마 참고)<br/>알고리즘: 트랜잭션 + idempotency key (job_id)<br/>통신: DB driver<br/>평가지표: 저장 성공률, 쓰기 지연, 누락 건수<br/>DB: harvest_job, robot_command, fault_log 테이블<br/>예외: DB 장애 → 로컬 큐 적재 후 재전송"]
    R8{"구역 내 남은 대상?<br/>────────────<br/>파일: mission/zone_progress.py<br/>입력: 남은 관측 자세, 미수확 딸기 목록<br/>형식: queue<br/>알고리즘: 수확 후 식물이 흔들리므로 다음 대상은 재관측 후 처리<br/>통신: 내부 함수<br/>평가지표: 구역 처리율<br/>DB: zone_id, remaining_count<br/>예외: 없음"}
    R10{"남은 구역?<br/>────────────<br/>파일: mission/zone_progress.py<br/>입력: 구역 상태 목록<br/>형식: zones status<br/>알고리즘: 미완료 구역 존재 여부<br/>통신: 내부 함수<br/>평가지표: 전체 진행률<br/>DB: zone_id, status=done<br/>예외: 없음"}
  end

  E0(["작업 종료<br/>────────────<br/>출력: 작업 요약 리포트, M0609 stow, AMR 복귀<br/>DB: session_id, harvested_count, skipped_count, duration"])

  subgraph L7["7. 학습 데이터 및 모델 관리"]
    T0["원천 데이터<br/>────────────<br/>파일: data_pipeline/collect_raw.py<br/>입력: 촬영 이미지, 탐지 로그<br/>형식: JPG/PNG + JSONL 메타<br/>알고리즘: 저신뢰도·실패 샘플 우선 수집<br/>통신: 파일 I/O<br/>평가지표: 수집량, 클래스 분포<br/>DB: image_uri, capture_id, source<br/>예외: 저장 실패 → 재시도"]
    T1["데이터 정제<br/>────────────<br/>파일: data_pipeline/clean_dataset.py<br/>입력: raw/*.json, *.jpg, *.png<br/>형식: JSONL 메타 + 이미지 파일<br/>알고리즘: 중복 해시, 누락·손상 검사<br/>통신: 파일 I/O<br/>평가지표: 누락률, 중복률, 손상률<br/>DB: dataset_id, file_path, checksum, status<br/>예외: 파일 손상 → 격리 폴더, 재수집 큐"]
    T2["라벨링 검증<br/>────────────<br/>파일: annotation/validate_labels.py<br/>입력: 라벨 파일<br/>형식: COCO JSON (bbox + 줄기 keypoint + mask) / YOLO TXT<br/>알고리즘: bbox 범위, class ID, keypoint 순서 검증<br/>통신: 파일 I/O<br/>평가지표: 라벨 오류율, 클래스 분포<br/>DB: image_id, class_id, bbox, keypoints, annotator, reviewed<br/>예외: 잘못된 라벨 → 검수 대기"]
    T3["데이터셋 분할<br/>────────────<br/>파일: data_pipeline/split_dataset.py<br/>입력: 이미지 + 라벨 인덱스<br/>형식: train/val/test manifest (JSON/CSV)<br/>알고리즘: 구역·날짜 기준 분리 (누수 방지)<br/>통신: 파일 I/O<br/>평가지표: 분할 비율, 클래스 편향<br/>DB: dataset_version, split, sample_id<br/>예외: 표본 부족 → 학습 중단 경고"]
    T4["모델 학습 (병행)<br/>────────────<br/>파일: training/train_detector.py, training/train_stem.py<br/>입력: 이미지, 라벨, config.yaml<br/>형식: PyTorch Dataset<br/>알고리즘: 탐지 YOLO · Faster R-CNN, 줄기 keypoint · segmentation 각각 학습<br/>통신: GPU 학습 프로세스<br/>평가지표: loss, mAP@0.5, keypoint error<br/>DB: run_id, epoch, loss, hyperparameters, checkpoint<br/>예외: OOM 또는 NaN → batch 축소, 체크포인트 복구"]
    T5{"모델 평가 기준 통과?<br/>────────────<br/>파일: evaluation/evaluate_detector.py<br/>입력: 검증 이미지, 정답 라벨, checkpoint<br/>형식: COCO metrics JSON/CSV<br/>알고리즘: IoU 매칭, PR curve, confusion matrix, keypoint PCK<br/>통신: 학습 파이프라인 내부 호출<br/>평가지표: mAP, precision, recall, F1, 클래스별 AP, PCK<br/>DB: model_version, metric_name, metric_value<br/>예외: 기준 미달 → 배포 차단, 재학습"}
    T6["모델 등록 / 배포<br/>────────────<br/>파일: model_registry/register_model.py<br/>입력: checkpoint + 평가 결과<br/>형식: .pt / .onnx + metadata.json<br/>알고리즘: 성능 기준 확인, 버전 승인<br/>통신: 모델 저장소<br/>평가지표: 배포 성공률, 로딩 시간, 모델 크기<br/>DB: model_version, artifact_uri, checksum, approved<br/>예외: 로딩 실패 → 이전 버전 롤백"]
  end

  subgraph L8["8. 성능 평가"]
    A1["성능 / 로그 평가<br/>────────────<br/>파일: analytics/evaluate_pipeline.py<br/>입력: 탐지 로그, 좌표, 로봇 결과, timestamps<br/>형식: Parquet/CSV + JSON report<br/>알고리즘: 집계, 분포, 추세 분석<br/>통신: DB 조회 / 배치 분석<br/>평가지표: mAP, 절단점 3D RMSE, 정렬 오차, latency, pick success, cycle time<br/>DB: metric_name, metric_value, period, model_version<br/>예외: 로그 누락 또는 시간 불일치 → 평가 제외, 품질 경고"]
  end

  subgraph LG["범례"]
    G1["입력 Input"]
    G2["출력 Output"]
    G3["처리 Process"]
    G4{"판단 Decision"}
    G5["예외 Exception"]
    G6["⭐ CP = 필수 검증 지점"]
  end

  %% 0. 캘리브레이션
  S0 --> K1
  K1 -->|샘플 쌍| K2
  K2 -->|T_tcp_cam| K3
  K3 -->|통과| Z1
  K3 -->|아니오| K4
  K4 -->|재계산 / 재수집| K1

  %% 1. 구역 이동
  Z1 -->|다음 구역| Z2
  Z2 -->|도착| Z3
  Z2 -->|이동 실패| Z5
  Z3 -->|dx, dy, dyaw| Z4
  Z4 -->|예| Z6
  Z4 -->|아니오| Z5
  Z5 -->|재정렬 후 재측정| Z3
  Z5 -->|3회 실패: 구역 건너뜀| R10
  Z6 -->|T_world_base 기록| C1

  %% 2. 촬영
  C1 -->|도달| C2
  C1 -->|실패| R5
  C2 -->|예| C3
  C2 -->|timeout| C5
  C3 -->|동기 프레임| C4
  C3 -->|동기 실패| C5
  C4 -->|FK 불일치| C5
  C5 -->|재촬영| C2
  C5 -->|3회 실패: 다음 자세| R8
  C4 -->|RGB + T_base_cam| D1

  %% 3. 탐지
  D1 --> D2
  T6 -->|배포 모델| D2
  D2 --> D3
  D3 --> D4
  D4 -->|예| D5
  D4 -->|아니오| R8
  D5 --> D6
  D6 -->|예| P1
  D6 -->|아니오| D7
  D7 -->|다른 관측 자세| C1
  D7 -->|N회 실패: 건너뜀| R8

  %% 4. 좌표
  P1 --> P2
  P2 -->|예| P3
  P2 -->|아니오| D7
  P3 --> P4
  P4 -->|시점별 base 좌표| P5
  P5 --> P6
  P6 -->|아니오| D7
  P6 -->|예| P7
  P7 --> P8
  P4 -.->|기록용| P9
  P9 --> P10
  P5 -.->|융합 결과| P10

  %% 5. 검증
  P8 -->|CutTarget| V1
  V1 --> V2
  V1 -->|범위 밖| V4
  V2 --> V3
  V3 -->|아니오| V4
  V4 -->|새 접근 방향| P7
  V4 -->|3회 실패: 건너뜀| R8
  V3 -->|예| R1

  %% 6. 실행
  R1 --> R2
  R2 -->|예| R3
  R2 -->|아니오| R5
  R3 -->|DONE| R4
  R3 -->|ERROR / 정지| R5
  R4 -->|예| R7
  R4 -->|아니오| R5
  R5 --> R6
  R6 -->|예: 재전송| R1
  R6 -->|아니오| R9
  R9 -->|확인 후 재관측| C1
  R5 -.->|오류 이력| R7
  R7 --> R8
  R8 -->|예: 재관측| C1
  R8 -->|아니오| R10
  R10 -->|예| Z1
  R10 -->|아니오| E0

  %% 7·8. 학습 / 평가
  P10 -.->|실패·저신뢰 샘플| T0
  T0 --> T1
  T1 --> T2
  T2 --> T3
  T3 --> T4
  T4 --> T5
  T5 -->|통과| T6
  T5 -->|미달: 재학습| T4
  R7 -.-> A1
  P10 -.-> A1

  classDef input fill:#D3F9D8,stroke:#2F9E44,stroke-width:2px,color:#123D1E;
  classDef output fill:#E5DBFF,stroke:#7048E8,stroke-width:2px,color:#2B1A66;
  classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
  classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
  classDef exception fill:#FFD8A8,stroke:#E8590C,stroke-width:2px,color:#5C2400;
  classDef cp stroke:#C92A2A,stroke-width:4px;

  class S0,K1,Z1,Z3,C3,R3,T0,G1 input;
  class Z2,C1,P8,P10,R1,R7,E0,T6,A1,G2 output;
  class K2,Z6,C4,D1,D2,D3,D5,P1,P3,P4,P5,P7,P9,V1,V2,T1,T2,T3,T4,G3 process;
  class K3,Z4,C2,D4,D6,P2,P6,V3,R2,R4,R6,R8,R10,T5,G4 decision;
  class K4,Z5,C5,D7,V4,R5,R9,G5 exception;
  class K3,Z4,D4,D6,P6,P8,V3,R2,R4,G6 cp;
```

## ⭐ CP 목록

CP 노드는 라벨 앞에 ⭐가 있고 빨간 굵은 테두리로 표시된다. 바탕색은 원래 분류(판단/출력) 색을 유지한다.

| CP | 노드 | 통과 조건 (제안값) | 실패 시 |
|---|---|---|---|
| CP1 | 캘리브레이션 검증 | 기준점 오차 ≤ 2 mm | 재캘리브레이션, 작업 시작 금지 |
| CP2 | 정렬 허용 오차 | ±30 mm, ±2° | 재정렬 3회 → 구역 건너뜀 |
| CP3 | 수확 대상 딸기 | 익음, conf ≥ 0.5 | 다음 관측 자세 / 구역 종료 |
| CP4 | 줄기 두 방법 일치 | 절단점 차이 ≤ 10 px | 재관측 |
| CP5 | 시점 간 좌표 일치 | σ ≤ 5 mm | 재관측 |
| CP6 | 절단 목표 출력 | 필수 필드, frame_id = m0609_base, 단위 mm/deg | 발행 차단 |
| CP7 | 실행 가능 | IK 해 있음, 관절 여유 ≥ 5°, 충돌 없음 | 접근 방향 재샘플링 |
| CP8 | 명령 응답 | success, timeout 이내 | 오류 분류 |
| CP9 | 수확 성공 | 파지 신호 AND 재촬영에서 딸기 소실 | 오류 분류 |

## 로봇 인터페이스 양식

### 탐지 → 로봇: `cobot3_msgs/msg/CutTarget` (신규 정의)

```text
std_msgs/Header header          # frame_id = "m0609_base", stamp = 촬영 시각
string   strawberry_id
string   zone_id
float64[6] posx                 # 절단점 [x, y, z (mm), A, B, C (deg, ZYZ intrinsic)]
float64[6] pre_approach_posx    # 접근 반대 방향 50 mm 오프셋
float32  confidence             # 탐지 × 줄기 × 융합 신뢰도
float32  sigma_mm               # 다중 시점 좌표 표준편차
uint8    n_views
```

### Doosan M0609 서비스 매핑 (`docs/code/interface.md` 5장 기준)

| 용도 | 인터페이스 | 주요 필드 |
|---|---|---|
| 관측 자세 / pre-approach / 적재 이동 | `/dsr01/motion/move_joint` | pos[6] (deg), vel, acc, time, mode |
| 절단점 접근 / 후퇴 | `/dsr01/motion/move_line` | pos[6] (mm, ZYZ deg), vel[2], acc[2], time, ref=BASE, mode=ABS |
| IK 계산 | `/dsr01/motion/ikin` | pos[6], sol_space → conv_posj[6] |
| FK 교차 검증 | `/dsr01/motion/fkin` | pos[6] (deg) → posx |
| 현재 pose | `/dsr01/system/get_current_pose` | space_type |
| 정지 | `/dsr01/motion/move_stop` | stop_mode |
| 그리퍼 / 커터 | `/dsr01/io/set_tool_digital_output`, `get_tool_digital_input` | index, value |
| 오류 / 연결 | `/dsr01/error`, `/dsr01/robot_disconnection` (Topic) | RobotError, RobotDisconnection |

필드명은 설치된 `dsr_msgs2`의 `.srv`로 최종 확인한다. namespace `dsr01`은 launch 인자 값이다.

### 이동 베이스

| 용도 | 인터페이스 |
|---|---|
| 구역 중앙 이동 | `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`), MiR 사용 시 REST mission |
| 정지 위치 실측 | tf2 `map → base_link`, `/odom` |
| 미세 재정렬 | `/cmd_vel` (`geometry_msgs/msg/Twist`) |

## DB 스키마 (제안)

| 테이블 | 주요 컬럼 |
|---|---|
| calibration | calibration_id, method, T_tcp_cam, rmse_mm, residual_mm, valid, created_at |
| zone_alignment | zone_id, session_id, goal_pose_world, measured_pose_world, dx, dy, dyaw, attempt, T_world_base |
| capture | capture_id, zone_id, scan_pose_id, image_uri, depth_uri, joint_state, T_base_cam, stamp |
| detection | detection_id, capture_id, model_versions, bbox, class, confidence, ripeness, cut_uv_A, cut_uv_B, valid, reject_reason |
| strawberry | strawberry_id, zone_id, n_views, sigma_mm, xyz_cam, xyz_base, xyz_world, target_posx, status |
| harvest_job | job_id, strawberry_id, sol_space, posj_solution, result, cycle_time, failure_reason |
| robot_command | command_id, job_id, step, service, request, success, latency_ms |
| fault_log | fault_id, job_id, fault_code, severity, recovery_action, operator, confirmed_at |
| model_registry | model_version, artifact_uri, checksum, metrics, approved |

## 색상 규칙 적용표

| 분류 | 색 | 적용 노드 |
|---|---|---|
| 입력 | 🟢 연두 `#D3F9D8` | 작업 시작, Hand-eye 데이터 수집, 구역 정보 로드, 정지 위치 실측, RGB-D 동기 획득, 실행 상태 모니터링, 원천 데이터 |
| 출력 | 🟣 보라 `#E5DBFF` | 구역 이동 명령, 관측 자세 이동, 절단 목표 출력, DB 저장(탐지/작업), 수확 동작 명령, 모델 배포, 성능 평가, 작업 종료 |
| 처리 | 🔵 파랑 `#D0EBFF` | 계산·변환·탐지·융합·IK 노드 |
| 판단 | 🟡 노랑 `#FFF3BF` (마름모) | 분기가 있는 모든 노드 |
| 예외 | 🟠 주황 `#FFD8A8` | 재캘리브레이션, 재정렬, 재촬영, 재관측, 접근 방향 재샘플링, 오류 분류/안전 정지, 수동 확인 대기 |

## 남은 확인 사항

- 이동 베이스가 Nova Carter인지 MiR인지에 따라 `Z2`의 통신 방식이 달라진다.
- `(제안값)`으로 표시한 허용 오차는 실측해서 조정해야 한다.
- `T_amr_m0609`(AMR 위 M0609 장착 위치)는 URDF나 실측으로 정해야 한다.
