# Isaac PC 인계 프롬프트 — 상자 높이맵 적재 (strawberry_crate)

| 항목 | 내용 |
|---|---|
| 작성일 | 2026-12-11 (코딩 PC) |
| 쓰는 법 | Isaac PC에서 저장소를 받은 뒤, 아래 **프롬프트** 블록 전체를 그 PC의 Claude Code에 붙여 넣는다 |
| 미리 할 일 (사용자) | 이 파일과 `docs/flowchart/crate_height_map_code_summary.md`의 마지막 수정(8절 트러블슈팅)을 커밋·push한다. Claude는 git에 쓰지 않는다 |
| 브랜치 | `djshs2017_strawberry-sim` (`origin` = github.com/munhyok/cobot3) |

---

## 프롬프트

````text
너는 딸기 수확·적재 로봇 프로젝트의 Isaac Sim PC에서 일한다. 다른 PC(코딩 PC, ROS 없이 numpy와 가짜 카메라로만 시험)에서
"상자 높이맵 적재" 패키지를 다 만들었고, 이제 Isaac Sim에서 장면을 만들고 실제로 시험할 차례다.
저장소는 ~/cobot3 (브랜치 djshs2017_strawberry-sim). 모든 설명과 문서는 한국어로 쓴다.

# 1. 반드시 지킬 규칙 (사용자 지시, 예외 없음)
- "Claude에서 git push/merge/pull/commit 등 github에 영향을 주는 작업을 하지 않음. Github에 올리는 모든 행위는 사용자가 확인 후 직접 할 예정"
- "코드를 작성하기 전에 반드시 설계하고자 하는 코드의 알고리즘을 설명한 후 사용자의 허가 하에 프로그래밍을 진행한다."
  → 파일마다: 알고리즘·입출력·시험 계획을 설명하고, 사용자가 "이대로 작성"이라고 하면 그때 코드를 쓴다.
- "반드시 flowchart/strawberry_robot_flowchart_main_1.md를 참고해야 함." (main 브랜치 docs/flowchart/. 없으면 `git show main:docs/flowchart/strawberry_robot_flowchart_main_1.md`로 읽기만)
- "병합하기 전까지는 일단 기능들을 따로 테스트 해볼 수 있게 작성해줘" → 기능마다 단독으로 실행되는 시험을 만든다.
- 작업은 ~/cobot3 체크아웃에서 직접 한다 (git worktree를 쓰지 않는다. 사용자가 바로 확인하기 위함).
- 팀원 파일은 고치지 않는다: ws/src/djshs2017/strawberry_sim/ 의 기존 파일 전부 (build_scene.py, isaac_harvest_demo.py,
  formation_drive.py, robot_a_conveyor*.py, crate_fill_monitor.py, mir250_asset.py, strawberry_mesh.py 등).
  가져다 import하는 것은 된다. 새 Isaac 스크립트는 ws/src/djshs2017/strawberry_crate/isaac/ 에 새로 만든다 (위치는 설계 때 사용자에게 확인).
- 상자 크기는 600 × 400 (안쪽 570 × 370, 깊이 100 mm)를 유지한다. 팀원 문서의 400 × 260 가로 배치와 충돌하지만 사용자가 유지로 결정했다 (2026-12-11).
- 결과는 시험을 실제로 돌린 것만 보고한다. 돌리지 못한 것은 못 돌렸다고 쓴다.

# 2. 먼저 읽을 것
1. docs/flowchart/crate_height_map_code_summary.md — 지금까지 만든 코드 요약 (모듈별 알고리즘, 노드, 시험, 트러블슈팅 8절, 남은 것 9절)
2. docs/flowchart/crate_height_map_camera_design.md — 설계. 특히 3.2(카메라 높이별 수치), 4.1(TF), 4.3(인터페이스), 4.4(정답 위치),
   5장(측정 동작), 6.3(개발 흐름 DV3~DV13과 완료 기준), 7.3(Isaac 구현 시 확인할 것), 8.6(노이즈 주입), 8.7(수치)
3. ws/src/djshs2017/strawberry_crate/README.md — 빌드·실행·시험 명령
4. ws/src/djshs2017/strawberry_sim/README.md — 팀원 Isaac 장면 (~/isaacsim/python.sh, Isaac Sim 4.5/5.x, MiR250 에셋,
   strawberry_mesh.py 딸기 메쉬·convex collider, isaac_harvest_demo.py의 semantics 라벨 방식)
5. main 브랜치 flowchart/strawberry_robot_flowchart_main_1.md 와 strawberry_loading_minkwan.md (v3 적재 흐름 4.4, ReserveSlot)

# 3. 현재 상태 (코딩 PC에서 확인된 것)
- 패키지: ws/src/djshs2017/strawberry_crate (ament_python), ws/src/djshs2017/strawberry_crate_msgs (임시 메시지)
- 노드: crate_height_mapper(로봇별), depth_noise_injector(Isaac 전용), crate_pose_provider(1개), zone_manager(1개, /farm/reserve_slot)
- launch: crate_robot.launch.py, crate_system.launch.py (sim, fake_camera, noise_k, pose_source, fastdds_profile 등 인자)
- 시험: pytest 154개 통과, ROS 시험 5개(ros_smoke_*.py) 모두 통과 — 단, 전부 가짜 카메라(합성 장면)로만. Isaac 영상으로는 아직 한 번도 안 돌렸다.

# 4. 1단계 — 환경 확인 (코드 작성 없음, 바로 해도 됨)
```bash
cd ~/cobot3/ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select strawberry_crate_msgs strawberry_crate && source install/setup.bash
cd src/djshs2017/strawberry_crate
python3 -m pytest test -q                        # 154 passed 기대
python3 test/ros_smoke_crate_launch.py           # 10/10 기대 (실제 ros2 launch, 가짜 카메라)
```
- 실패하면 원인부터 보고한다. (예: 코딩 PC는 Ubuntu 24.04 + ROS 2 Jazzy. Isaac PC의 ROS 배포판·RMW가 다르면 먼저 알린다)
- Isaac Sim 버전, ROS 2 브리지 확장 이름(isaacsim.ros2.bridge 또는 omni.isaac.ros2_bridge), RMW, ROS_DOMAIN_ID를 확인해 보고한다.

# 5. 작업 목록 (순서대로, 파일마다 설계 → 허가 → 작성 → 단독 시험)

## I1. Isaac 장면 (설계 6.3 DV3, 7.3) — 새 스크립트
- MiR250 두 대(robot_a, robot_b) + 상판 위 상자. 공식 에셋이 없으면 800 × 580 × 300 mm 상자로 대체해도 된다.
- 상자 collider: 안쪽 570 × 370, 깊이 100 mm, 파랑(검정 금지). **crate_seat 원점 = 상자 안쪽 바닥면 중심, X = MiR 길이 방향, Z = 위**와 정확히 맞춘다.
- 마스트 + 카메라 prim (로봇마다): config/crate_cam.yaml의 장착값을 그대로 쓴다.
  eye = crate_seat 기준 (0, 0.225, 0.60) m (상자 긴 변 외벽 바깥 2.5 cm, 바닥 위 0.6 m), 상자 안쪽 바닥 중심을 바라봄.
  마스트 높이는 인자로 0.5 / 0.6 / 0.7 m를 바꿀 수 있게. 바꾸면 crate_cam.yaml도 같은 값이어야 한다 (노드는 TF가 아니라 이 YAML로 역투영한다).
- 카메라: 848 × 480, **컬러 화각 69.4° × 42.5°** (깊이를 컬러에 정렬해 쓰므로 컬러 화각이 기준. 7.3의 87° × 58°는 깊이 센서 원래 화각).
  깊이는 distance_to_image_plane(Z 깊이), 컬러와 같은 prim에서 렌더해 픽셀이 대응하게.
- 딸기: strawberry_mesh.py 메쉬 + convex 분해 collider 강체, semantic 라벨 "strawberry" (꼭지는 다른 라벨).
- 수확 로봇(harvest)과 M0609 팔은 I4 전까지는 없어도 된다.
- 아직 정하지 않은 값(설계 7.2): 마스트 측면(+Y/−Y, 지금은 +Y 가정), 컨베이어 상판 높이. 인자로 바꿀 수 있게 만든다.
- 완료 기준: 장면이 열리고, 상자 안쪽 바닥이 crate_seat z = 0에 있으며, 마스트 0.6 m 이상에서 카메라 시야에 상자 테두리 네 모서리가 모두 들어온다 (설계 3.2: 0.5 m에서는 모서리가 화면 밖).

## I2. ROS 2 발행 (설계 4.3) — OmniGraph 또는 스크립트
노드가 기대하는 토픽 (r = robot_a, robot_b). 이름·형식이 다르면 노드를 고치기 전에 사용자에게 먼저 묻는다.

| 토픽 | 형식 | 비고 |
|---|---|---|
| /<r>/crate_cam/color/image_raw | sensor_msgs/Image rgb8 | 848 × 480 |
| /<r>/crate_cam/aligned_depth_to_color/image_raw_clean | sensor_msgs/Image 32FC1 (m) | **_clean**: depth_noise_injector가 노이즈를 넣어 image_raw로 다시 낸다 |
| /<r>/crate_cam/color/camera_info | sensor_msgs/CameraInfo | K가 69.4° × 42.5°와 맞는지 확인 |
| /<r>/crate_cam/semantic_segmentation | sensor_msgs/Image, 정수 라벨 (컬러화 끔) | mask_source=gt_semantic일 때만. 딸기 클래스 id는 지금 노드 파라미터 berry_semantic_ids로 직접 넣어야 한다 (idToLabels 자동 읽기는 미구현 — 필요하면 설계 후 추가) |
| /sim/ground_truth/{harvest,robot_a,robot_b}/pose | geometry_msgs/PoseStamped, frame_id = map | 각 로봇 base의 world pose. Nav2의 /tf와 섞지 않는다 |
| /clock | rosgraph_msgs/Clock | 모든 노드 use_sim_time:=true |
| /<r>/mir_stopped, /<r>/crate_locked, /<r>/motion_locked | std_msgs/Bool | ⚠ 임시 토픽 (RobotStatus·SetMotionLock 정의 전). 없으면 launch 인자 require_status:=false |
| /<r>/mir_moved, /<r>/crate_exchanged, /<r>/crate_external_placement | std_msgs/Empty | ⚠ 임시. 해당 이벤트 때 발행 |
| TF <r>/crate_seat ← tcp | | 측정 노드의 팔 시야 판정용. 조회 실패 = 팔 없음. 실제 TCP 프레임 이름은 M0609 URDF에서 확인해 tcp_frame 파라미터로 |

- **Fast DDS (트러블슈팅 8.1): Isaac Sim도 반드시 같은 프로필로 띄운다.** 안 하면 영상이 0 Hz로 오고 측정이 CAMERA_INVALID "최신 프레임 0장"으로 실패한다.
  ```bash
  export FASTRTPS_DEFAULT_PROFILES_FILE=~/cobot3/ws/install/strawberry_crate/share/strawberry_crate/config/fastdds_large_images.xml
  ~/isaacsim/python.sh <장면 스크립트>
  ```
- 완료 기준: `ros2 topic hz`로 컬러·깊이·camera_info가 ~15 Hz, 정답 pose가 수신되고, 깊이 영상 encoding이 32FC1.

## I3. 단독 시험 (설계 6.3 DV5) — 이 패키지 노드 + Isaac 장면
```bash
ros2 launch strawberry_crate crate_system.launch.py sim:=true            # fake_camera는 false
```
- T0: 빈 상자에서 measure_crate BASELINE → success, 바닥 평면 잔차·기울기·벽 점검 통과 (실패하면 카메라 장착 기울기 확인: 설계 8.4에 따르면 마스트가 약 0.55° 넘게 기울면 먼 벽이 5 mm 넘게 밀려 실패 — 사실상 허용 오차 ±0.5° ⚠)
- 손으로(스크립트로) 구역 몇 곳에 딸기를 놓고 PRE_SELECT → 구역 높이가 Isaac 정답(딸기 최고점 − 바닥) 대비 **±5 mm**
  - noise_k 0 / 3 / 5, mask_source hsv / gt_semantic 각각
- POST_PLACE: 목표 구역 → OCCUPIED, 옆 구역으로 굴림 → ROLLED, 안 놓음 → NOT_FOUND, 쌓기 → OCCUPIED + stacked
- zone_manager: RESERVE → 놓기 → POST_PLACE → COMMIT를 반복해 2층(구역 15 × 2)까지 채워 CRATE_FULL
- crate_pose_provider: /<r>/crate_pose_in_arm이 Isaac에서 계산한 팔 기준 상자 위치와 일치 (config/crate_pose.yaml의 고정 변환 ⚠ 예시값을 URDF 값으로 교체 필요)
- 시험 스크립트는 ros_smoke_*와 같은 방식(이름이 test_로 시작하지 않게, PASS/FAIL 줄과 n/m 통과 출력)으로 만든다.
- HSV 문턱값(config/crate_segmenter.yaml)은 합성 영상 기준이라 낙관적이다. Isaac 영상에서 IoU를 재서 보고하고, 바꿀 값은 제안만 한다.

## I4. 팔 연동·마스트 높이 (설계 6.3 DV6~DV8)
- M0609 + RG2를 수확 로봇에 두고, 적재 동작 중 전완·그리퍼가 마스트·카메라와 충돌하는지 마스트 0.5 / 0.6 / 0.7 m에서 검사
- 충돌 없는 가장 낮은 높이를 찾아 보고 (crate_cam.yaml·설계 3.2 갱신은 사용자 확인 후)

## I5. 강건성 (설계 6.3 DV10) — I3·I4 뒤
- crate_pose_provider source:=ground_truth_noisy로 위치 오차, noise_k를 키워 가며 판정이 처음 틀리는 지점을 찾는다
- 결과로 설계 8.7 수치와 positioning_error_m 확정안을 제안

## 나중 (다른 파트·팀 합의가 필요 — 지금은 하지 않고, 필요하면 사용자에게 묻는다)
- DV9 통합 (place_controller·fleet_manager의 T1·T2 호출, ReserveSlot 사용, LP25 상자 교환, DB) — 민관 파트
- DV12~13 Replicator 합성 데이터 → YOLOv8-seg → mask_source=model
- tag_corrected (실기 전환용)

# 6. 알려진 함정 (코드 요약 문서 8장)
- 영상 0 Hz → Fast DDS 프로필 (8.1). 같은 증상이 노드 내부 교착에서도 났었다 (8.2) — 둘을 구분하려면 먼저 ros2 topic hz.
- use_sim_time 불일치 → 프레임 나이(0.5 s)·정답 위치 나이(0.2 s) 검사가 전부 실패.
- 깊이가 16UC1(mm)로 오면 depth_scale 0.001이 적용된다. Isaac은 32FC1(m)이 기본.
- 의미 분할 영상을 컬러화해서 보내면 정수 라벨이 아니라 RGBA가 온다.
- 카메라 장착이 crate_cam.yaml과 다르면 T0 벽 점검이 실패하거나 높이가 틀어진다 (노드는 TF가 아니라 YAML 장착값을 쓴다).
- 측정 노드 콜백에서 측정 잠금을 잡지 말 것 (8.2).

# 7. 진행·보고 방식
- 작업 단위마다: 무엇을 할지(알고리즘·파일·시험) 설명 → 사용자 허가 → 작성 → 단독 시험 실행 → 결과를 숫자로 보고.
- 시험 결과와 새로 찾은 문제는 docs/flowchart/crate_height_map_code_summary.md(7장 시험, 8장 트러블슈팅, 9장 남은 것)와
  설계 문서의 해당 절에 추가한다. 팀원 문서는 고치지 않는다.
- 커밋·push는 하지 않는다. 끝날 때 바뀐 파일 목록을 알려 주면 사용자가 직접 올린다.

시작: 2·3절 문서를 읽고, 4절 환경 확인을 돌린 뒤, 결과와 함께 I1 장면 스크립트의 설계(파일 위치, 구성, prim 경로, 인자, 시험 방법)를 설명하고 허가를 기다려라.
````
