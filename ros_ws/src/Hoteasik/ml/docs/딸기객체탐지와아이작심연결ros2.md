딸기 수확 로봇 7단계(상세 탐지 → 파지점 xyz)를 Isaac Sim과 ROS 2 Jazzy로 연결하려 한다.
  /superpowers:brainstorming 으로 시작해 줘.

  ## 작업 원칙 (반드시 지킬 것)
  - 코드 실행 명령(테스트, 빌드, Isaac Sim 실행, ros2 명령 포함)은 내가 직접 친다. 너는 코드를 쓰고 실행할 명령과 로그 저장 경로(logs/)를
  알려준다.
  - cobot3 저장소에서는 git commit·push·PR을 하지 않는다.
  - 요청받지 않은 파일 생성이나 동작은 하지 않는다. 모호하면 추측하지 말고 먼저 물어본다.
  - USD 씬 파일은 직접 수정하기 전에 무엇을 왜 바꾸는지 먼저 묻는다.

  ## 사용할 것
  - 로봇팔 씬: /home/rokey/cobot3_ws/isaacpjt/M0609/scenes/pick_place_cube_ros.usd (두산 M0609 + RG2 + 손목 D455)
  - 통신: ROS 2 Jazzy (/opt/ros/jazzy)
  - 통신 양식: /home/rokey/Desktop/cobot3/docs/flowchart/strawberry_robot_flowchart_main_1.md 를 따른다.
    - 꼭 읽을 곳: 0.2 확정된 결정(D1, D3, D5, D13), 1.1~1.4 공통 규약(좌표계·단위·ID·QoS),
      3장 파트 경계, 4.2 6~7단계(내 파트, 특히 4.2.2 경계 인터페이스와 4.2.3 처리 흐름도), 5장 strawberry_msgs(GetGraspPoint.srv)
  - 내 파트: 6단계(/robot/world_pose 수신·기록), 7단계 GetGraspPoint 서버
    - 서비스: /vision/get_grasp_point, strawberry_msgs/srv/GetGraspPoint
    - 응답: grasp_points = geometry_msgs/PointStamped[], frame_id=m0609_base, 단위 m, confidence 내림차순, 처리 제한 3 s
    - 입력 토픽 (시뮬레이션): /rgb (rgb8 640×640), /depth (32FC1 m, 컬러와 정렬됨), /camera_info. 토픽 이름은 노드 파라미터로 받아 실기와 바꿀
  수 있게 한다.

  ## 이미 만든 것 (~/strawberry_ml, git 아님)
  - 포즈 모델: 박스 + ripe/unripe + 키포인트 3개(0 줄기 점, 1 꼭지, 2 끝점). Ultralytics 8.4.233.
    - 학습 중: runs/train/E0_S2_seed0/weights/best.pt (끝나면 evaluation/export.py로 ONNX)
  - 파지점 계산: ~/strawberry_ml/inference/grasp.py
    - grasp2d, depth_at(창 중앙값), backproject(P = z·K⁻¹[u,v,1]ᵀ), grasp3d, detections(Ultralytics 결과 → 딸기별 dict)
    - 3D 파지점 G = C + 0.01·(C − T)/‖C − T‖. C, T = 꼭지·끝점의 카메라 좌표, m
    - 키포인트 신뢰도는 쓰지 않고 좌표만 쓴다 (결정)
  - 시각화: ~/strawberry_ml/evaluation/visualize.py
  - 관련 문서
    - 설계: ~/Desktop/cobot3/docs/superpowers/specs/2026-12-11-strawberry-pose-keypoint-design.md
    - 학습 계획: ~/Desktop/cobot3/docs/perception/2026-12-11-lsnet-hwd-dataset-training-plan.md
    - 학습 기법: ~/Desktop/딸기_ML_학습기법_근거_2026-12-11.md

  ## 알려진 문제 (먼저 확인하고 나에게 물어볼 것)
  1. 파지점 정의 충돌: 흐름도 4.2.1·5장은 "파지점 = 열매 중심(⚠ 문혁 합의)"이라고 적혀 있다.
     새 정의는 "끝점→꼭지 축을 꼭지에서 1 cm 연장한 점"이다(결정). 흐름도 파일은 고치지 말고, 코드는 새 정의로 하되 정의를 바꿀 수 있게 한다.
  2. strawberry_msgs 패키지가 아직 없다. ~/Desktop/cobot3/ros_ws/src/Hoteasik 도 비어 있다.
     패키지를 어디에 어떤 이름으로 만들지 먼저 물어본다 (메시지는 팀 공용, D9).
  3. 씬에 TF·joint_states 발행이 없다 (흐름도 4.2.2 "미비").
     - 카메라 frame_id는 sim_camera이고, 광학 프레임 축 규칙(z 전방)인지 확인해야 한다.
     - camera → m0609_base 변환을 어떻게 얻을지(ROS2PublishTransformTree 추가, 또는 USD 장착값 고정) 선택지를 제시한다.
  4. 씬 이름이 pick_place_cube라 딸기 모델이 있는지 모른다. 먼저 씬 구성을 확인하는 방법(읽기만)을 알려준다.
     팀의 절차적 딸기 생성기(ros_ws/src/djshs2017/strawberry_sim)는 쓰지 않기로 결정했다.
  5. 학습 모델은 공개 데이터(실사)로 학습했다. 시뮬레이션 딸기 렌더와의 도메인 차이를 평가할 방법이 필요하다.
     (Isaac Sim에서 정답 파지점을 알 수 있으면 3D 파지점 오차 mm를 잴 수 있다)

  ## 원하는 순서 (제안, 브레인스토밍에서 조정)
  1. 씬·토픽 확인: Isaac Sim에서 씬을 열고 ros2 topic list / echo로 /rgb, /depth, /camera_info, TF를 확인하는 명령
  2. 메시지 패키지 (strawberry_msgs, GetGraspPoint.srv 등 5장 양식)
  3. GetGraspPoint 서버 노드 (rclpy)
     - RGB-D 동기 획득 → 모델 추론(처음엔 best.pt, 이후 ONNX) → inference/grasp.py로 카메라 좌표 파지점 → TF로 m0609_base 변환 → 응답
  4. 테스트용 클라이언트와 RViz로 파지점 표시해 눈으로 확인
  5. 시뮬레이션 정답으로 3D 파지점 오차(mm)와 지연(ms, 목표 ≤ 1 s) 측정

