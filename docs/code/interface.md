# 로봇 장비 인터페이스 조사서
- 조사 기준일: 2026-12-10
- 조사 범위: **MiR 이동로봇, OLI Robot Dual Tote Conveyor, Segway/NVIDIA Nova Carter, Doosan M0609**
- 목적: 각 장비의 외부 통신 및 제어 인터페이스를 확인하고, ROS 2 연동에 필요한 인터페이스 정보를 한 문서에 정리
- 제외 범위: 시스템 아키텍처, 작업 시퀀스, 제어 알고리즘, 최적화 및 성능 개선 제안

## 표기 기준

| 표기 | 의미 |
|---|---|
| 공식 문서 확인 | 제조사 또는 프로젝트 공식 문서에서 인터페이스/항목을 확인 |
| 설정 의존 | 장비 소프트웨어, 드라이버, launch, namespace, 센서 구성에 따라 달라짐 |
| 공개 자료 미확인 | 공개 제품 자료만으로 통신 방식이나 데이터 타입을 확정할 수 없음 |
| 실물 확인 필요 | 실제 장비의 펌웨어, 배선, 옵션 및 실행 상태에서 확인해야 함 |
| ROS 2 설계 예시 | 장비 제조사가 제공한다고 확인된 인터페이스가 아니라, ROS 2 측에서 사용할 수 있는 이름/형식의 예시 |

---

# 1. 인터페이스 요약

| 장비 | 장비 역할 | 주요 외부 인터페이스 | ROS 2 연동 관련 핵심 |
|---|---|---|---|
| MiR100 / MiR200 / MiR250 | 자율 이동 로봇(AMR) | REST API(HTTP/JSON), 디지털 I/O, Ethernet, Wi-Fi, 안전 I/O(모델별 확인) | MiR REST API를 호출하는 별도 ROS 2 연동 노드가 필요 |
| OLI Robot Dual Tote Conveyor | 토트/카톤 이송용 2단 컨베이어 상부 모듈 | 공개 자료에서 모터 제어, PLC, 통신 프로토콜, 센서 I/O 미확인 | 제조사 전기 도면 및 제어 사양 확보 전에는 ROS 2 인터페이스 타입 확정 불가 |
| Nova Carter | 자율 이동 베이스/개발 플랫폼 | ROS 2 DDS Topic, Nav2 Action, 센서 Topic, TF | ROS 2 기반 인터페이스 사용. 실제 토픽은 bringup 및 센서 구성에 따라 확인 |
| Doosan M0609 | 6축 산업용 협동로봇 매니퓰레이터 | ROS 2 Topic/Service/Action, ros2_control, DRFL 기반 컨트롤러 통신 | Doosan 공식 ROS 2 드라이버 `doosan-robot2` 사용 |

---

# 2. MiR 이동로봇 인터페이스

## 2.1 조사 대상 및 적용 범위

OLI Robot 제품 페이지에서 Dual Tote Conveyor 호환 대상으로 MiR100, MiR200, MiR250을 명시한다. 아래의 REST API 설명은 MiR 로봇 API의 일반적인 접근 방식이며, API 경로·필드·인증 방식은 모델 및 MiR 소프트웨어 버전의 REST API Reference에서 확정해야 한다.

## 2.2 소프트웨어 인터페이스

| 인터페이스 | 통신 방식 | 데이터 형식 | 방향 | 기능 | 확인 상태 |
|---|---|---|---|---|---|
| Robot REST API | HTTP | JSON | 양방향 | 로봇 명령 및 상태 조회 | 공식 문서 안내 확인 |
| Mission API | HTTP REST | JSON | 외부 시스템 → MiR | 미션 조회/실행/관리 | API Reference에서 세부 경로 확인 필요 |
| Mission Queue | HTTP REST | JSON | 외부 시스템 ↔ MiR | 실행 대기 작업 관리 | 버전별 경로 확인 필요 |
| Status API | HTTP REST | JSON | MiR → 외부 시스템 | 로봇 상태 조회 | 세부 응답 필드 확인 필요 |
| I/O API | HTTP REST | JSON | 양방향 | 디지털 I/O 상태 조회 및 제어 | 모델/버전별 확인 필요 |
| Register API | HTTP REST | JSON | 양방향 | 사용자 레지스터 데이터 접근 | 지원 범위 확인 필요 |
| MiR Fleet API | HTTP REST | JSON | Fleet ↔ 외부 시스템 | Fleet 및 다중 로봇 관리 | Fleet 사용 시 별도 확인 |

MiR 공식 문서는 로봇 및 Fleet에 대한 REST API Reference를 제공하며, HTTP 요청으로 로봇을 제어할 수 있다고 안내한다. 실제 API endpoint와 request/response schema는 해당 로봇에 포함된 REST API Reference를 기준으로 확인한다.

## 2.3 하드웨어 I/O 및 통신

MiR250 공개 사양 페이지에서 확인되는 항목:

| 인터페이스 | 수량/사양 | 신호/통신 | 기능 | 확인 상태 |
|---|---:|---|---|---|
| Digital Input | 4개 | 디지털 입력 | 외부 장치 입력 신호 | MiR250 사양 확인 |
| Digital Output | 4개 | 디지털 출력 | 외부 장치 출력 신호 | MiR250 사양 확인 |
| Ethernet | 1개 | Ethernet | 유선 네트워크 연결 | MiR250 사양 확인 |
| Wi-Fi | 2.4 GHz / 5 GHz | 무선 네트워크 | 무선 통신 | MiR250 사양 확인 |
| Auxiliary Emergency Stop | 1개 | 안전 회로 | 외부 비상정지 연계 | MiR250 사양 확인 |

**주의:** 위 수량은 MiR250 공개 사양 기준이다. MiR100 및 MiR200에 그대로 적용하지 않는다. 커넥터 핀 배열, 입력 전압/전류, 출력 부하 한계, 상부 모듈 전원 및 안전 I/O 세부 사항은 해당 모델의 최신 Base Robot Manual/Specification에서 확인해야 한다.

## 2.4 MiR 인터페이스 확인 항목

| 확인 대상 | 확인할 세부 정보 |
|---|---|
| REST API | API 버전, 인증 방식, endpoint, request/response JSON schema |
| Mission | 미션 ID, 실행 요청, 취소, 완료/실패 상태 |
| Status | 이동 상태, 배터리, 위치, 오류, 현재 미션 필드 |
| GPIO | DI/DO 번호, 전기 사양, 상태 읽기 및 제어 방법 |
| Ethernet | 커넥터, IP 설정, 통신 속도 |
| 상부 모듈 전원 | 전압, 최대 전류, 커넥터 및 보호 조건 |
| 안전 인터페이스 | 외부 E-stop, safety input/output 및 연결 조건 |

## 2.5 ROS 2 측 인터페이스

아래는 MiR REST API를 ROS 2에서 사용하기 위한 **프로젝트 설계 예시**이며, MiR 제조사의 ROS 2 Topic으로 확인된 이름은 아니다.

| ROS 2 인터페이스 예시 | ROS 2 타입 | 방향 | 의미 |
|---|---|---|---|
| `/mir/mission/execute` | 프로젝트 Action 권장 | ROS 2 → MiR Bridge | 미션 실행 요청 |
| `/mir/status` | 프로젝트 메시지 권장 | MiR Bridge → ROS 2 | REST API 상태 결과 |
| `/mir/io/input` | 프로젝트 메시지 권장 | MiR Bridge → ROS 2 | 디지털 입력 상태 |
| `/mir/io/output_command` | 프로젝트 메시지 권장 | MiR Bridge → ROS 2 | 디지털 출력 요청 |
| `/mir/robot_pose` | `geometry_msgs/msg/PoseStamped` | MiR Bridge → ROS 2 | 위치 데이터(REST 응답의 좌표 정의 확인 필요) |

---

# 3. OLI Robot Dual Tote Conveyor 인터페이스

## 3.1 제품 확인 정보

| 항목 | 공개 자료에서 확인된 내용 |
|---|---|
| 제조사 | OliRobot |
| 제품명 | OliRobot Dual Tote Conveyor MiR |
| 용도 | Tote Bin, Carton, Cardboard Box 이송 |
| 구성 | Dual Conveyor |
| 이송 방식 | Side Load / Unload |
| 옵션 | 컨베이어 높이 및 폭 변경 가능 |
| 제공 형태 | MiR 장착 완제품 또는 기존 로봇 장착용 Kit |
| 호환 MiR | MiR100 / MiR200 / MiR250 |

출처 제품 페이지에는 컨베이어가 2개인 구성과 Side Load/Unload, 폭·높이 옵션, 호환 MiR 모델이 설명되어 있다.

## 3.2 외부 제어 인터페이스 조사 결과

현재 확인 가능한 공개 제품 페이지에는 아래 세부 전기·통신 사양이 기재되어 있지 않다. 따라서 통신 프로토콜이나 메시지 타입을 추정해 확정하지 않는다.

| 인터페이스 항목 | 통신 방식 | 데이터 형식 | 방향 | 확인 결과 |
|---|---|---|---|---|
| Conveyor 1 구동 | 미확인 | 미확인 | 외부 → 컨베이어 | 공개 자료 미확인 |
| Conveyor 2 구동 | 미확인 | 미확인 | 외부 → 컨베이어 | 공개 자료 미확인 |
| Conveyor 1 상태 | 미확인 | 미확인 | 컨베이어 → 외부 | 공개 자료 미확인 |
| Conveyor 2 상태 | 미확인 | 미확인 | 컨베이어 → 외부 | 공개 자료 미확인 |
| 컨베이어 속도 설정 | 미확인 | 미확인 | 외부 → 컨베이어 | 공개 자료 미확인 |
| Tote/Box 감지 | 미확인 | 미확인 | 센서 → 외부 | 센서 종류 및 출력 미확인 |
| 수동 버튼 | 제품 설명에 Programmable Push Button 언급 | 전기 신호 형식 미확인 | 사용자 → 장치 | 상세 사양 미확인 |
| 전원 입력 | 미확인 | 전압/전류 미확인 | MiR/외부 → 모듈 | 공개 자료 미확인 |
| 비상정지 연동 | 미확인 | 안전 회로 미확인 | 안전 회로 | 회로도 미확인 |

## 3.3 제조사에 확인할 인터페이스 자료

| 요청 자료 | 확인 목적 |
|---|---|
| Electrical Wiring Diagram | 전원, I/O, 모터, 센서 배선 확인 |
| Controller/PLC Model | 제어기 제조사와 모델 확인 |
| Motor Driver Datasheet | 모터 제어 방식 및 전기 사양 확인 |
| Communication Protocol | Ethernet, Modbus TCP, CAN, RS-485 등 실제 지원 방식 확인 |
| I/O Map | 컨베이어별 입력·출력 신호 정의 |
| Sensor Datasheet | 박스 감지 센서 종류, 출력 방식, 전압 |
| Power Specification | 입력 전압, 소비 전류, 커넥터, 보호 조건 |
| Safety Circuit Diagram | 비상정지 및 안전 인터록 연결 확인 |
| Control Manual | 시작/정지/방향/속도/완료 신호 동작 확인 |

**조사 결론:** Dual Tote Conveyor의 기계적 구성과 MiR 호환 모델은 공개 자료에서 확인되지만, ROS 2 연동에 필요한 컨베이어 제어 프로토콜과 I/O 신호는 공개 자료만으로 확정할 수 없다.

---

# 4. Nova Carter 이동 플랫폼 인터페이스

## 4.1 장비 및 ROS 2 지원 범위

Nova Carter는 Segway의 이동 플랫폼이며 NVIDIA Isaac ROS의 `nova_carter` 저장소는 모터/베이스 제어, Mission Dispatcher 통신, Nav2 Navigation, Visual SLAM 및 3D 재구성 관련 패키지를 포함한다.

아래 인터페이스 이름은 NVIDIA ROS 2 패키지, Nav2 표준 인터페이스 및 Isaac Sim 예제를 기준으로 정리했다. 실제 이름과 타입은 사용 중인 bringup, namespace, Isaac Sim Action Graph 및 센서 구성에서 확인해야 한다.

## 4.2 이동 제어 및 상태 Topic

| 구분 | 인터페이스 | 통신 방식 | 메시지 타입 | 방향 | 역할 | 확인 상태 |
|---|---|---|---|---|---|---|
| 속도 명령 | `/cmd_vel` | Topic | `geometry_msgs/msg/Twist` (구성에 따라 stamped 타입 가능) | ROS 2 → 베이스 | 선속도/각속도 명령 | NVIDIA Isaac Sim 예제 확인 |
| 오도메트리 | `/odom` 또는 namespace 포함 경로 | Topic | `nav_msgs/msg/Odometry` | 베이스 → ROS 2 | 위치 및 속도 추정 | 구성 의존 |
| 좌표 변환 | `/tf` | Topic | `tf2_msgs/msg/TFMessage` | TF publisher → ROS 2 | 동적 좌표 변환 | ROS 2 표준 |
| 고정 좌표 변환 | `/tf_static` | Topic | `tf2_msgs/msg/TFMessage` | TF publisher → ROS 2 | 센서/장착물 고정 변환 | ROS 2 표준 |
| 관절 상태 | `/joint_states` | Topic | `sensor_msgs/msg/JointState` | 베이스/시뮬레이터 → ROS 2 | 바퀴 등 관절 상태 | NVIDIA Isaac Sim 예제에서 확인 |
| Navigation 목표 | `/navigate_to_pose` | Action | `nav2_msgs/action/NavigateToPose` | 상위 노드 → Nav2 | 단일 목적지 이동 | Nav2 표준 |
| 다중 경유점 | `/navigate_through_poses` | Action | `nav2_msgs/action/NavigateThroughPoses` | 상위 노드 → Nav2 | 여러 Pose 순차 이동 | Nav2 표준 |

## 4.3 센서 Topic

| 센서/데이터 | 인터페이스 예시 | 메시지 타입 | 방향 | 비고 |
|---|---|---|---|---|
| 3D LiDAR PointCloud | `/front_3d_lidar/lidar_points` 또는 구성별 경로 | `sensor_msgs/msg/PointCloud2` | 센서 → ROS 2 | NVIDIA Navigation 설정에서 PointCloud 경로 사용 |
| 2D LiDAR Scan | `/front_3d_lidar/scan`, `/front_2d_lidar/scan` 등 | `sensor_msgs/msg/LaserScan` | 센서 → ROS 2 | 설정 파일의 실제 scan_topic 확인 |
| 후면 LiDAR | `/back_2d_lidar/scan` 등 | `sensor_msgs/msg/LaserScan` | 센서 → ROS 2 | 센서 구성에 따라 달라짐 |
| 카메라 영상 | 구성별 `/.../image_raw` | `sensor_msgs/msg/Image` | 카메라 → ROS 2 | 카메라별 토픽 확인 |
| 카메라 보정 | 구성별 `/.../camera_info` | `sensor_msgs/msg/CameraInfo` | 카메라 → ROS 2 | 카메라별 토픽 확인 |
| IMU | 구성별 `/.../imu` | `sensor_msgs/msg/Imu` | IMU → ROS 2 | 실제 드라이버 토픽 확인 |

NVIDIA Nova Carter Navigation YAML 예시에는 `odom_frame: odom`, `map_frame: map`, `base_frame: base_link`, `scan_topic: /front_3d_lidar/scan` 및 PointCloud 기반 장애물 레이어 설정이 나타난다. 이 값은 특정 공개 설정 예시이며 모든 Carter 구성에 고정된 토픽명은 아니다.

## 4.4 Nova Carter ROS 2 인터페이스 확인 항목

| 확인 대상 | 확인 명령/자료 |
|---|---|
| 실제 노드 목록 | `ros2 node list` |
| 실제 Topic 목록 | `ros2 topic list -t` |
| 속도 명령 타입 | `ros2 topic info /cmd_vel -v` |
| 오도메트리 타입/발행 주기 | `ros2 topic info <odom_topic> -v`, `ros2 topic hz <odom_topic>` |
| LiDAR 토픽 | `ros2 topic list -t \| grep -E 'scan|points|lidar'` |
| 카메라 토픽 | `ros2 topic list -t \| grep -E 'image|camera_info'` |
| TF 프레임 | `ros2 run tf2_tools view_frames` |
| Nav2 Action | `ros2 action list -t` |

---

# 5. Doosan M0609 매니퓰레이터 인터페이스

## 5.1 ROS 2 드라이버 및 통신 구조

Doosan Robotics의 공식 `doosan-robot2`는 ROS 2 Jazzy 환경의 Doosan 로봇 제어 패키지이며 M0609 모델을 지원하는 패키지 문서 및 모델별 설정을 확인해야 한다. 기본 구조는 ROS 2 사용자 인터페이스에서 `dsr_controller2` 및 `dsr_hardware2`를 거쳐 DRFL 기반으로 로봇 컨트롤러와 통신하는 방식이다.

- ROS 2 통신: Topic / Service / Action / ros2_control
- 하드웨어 통신: Doosan DRFL API 기반
- ROS namespace: 기본 예시 `dsr01`; launch의 `name` 인자에 따라 변경
- 실제 컨트롤러 접속 IP/Port 및 DRCF/DRFL 버전은 장비 설정에서 확인

## 5.2 주요 Topic

아래 이름은 공식 ROS 2 매뉴얼에 설명된 인터페이스를 기준으로 하며, `/<name>/...`의 `<name>`은 launch 설정값이다.

| 구분 | 인터페이스 예시 | 메시지 타입 | 방향 | 기능 |
|---|---|---|---|---|
| 오류 이벤트 | `/dsr01/error` | `dsr_msgs2/msg/RobotError` | Driver → 사용자 | 컨트롤러 알람/로그 |
| 연결 끊김 | `/dsr01/robot_disconnection` | `dsr_msgs2/msg/RobotDisconnection` | Driver → 사용자 | 컨트롤러 연결 단절 통지 |
| 컨트롤 박스 I/O 상태 | `/dsr01/io/ctrl_box_digital_input_state` | `std_msgs/msg/UInt8MultiArray` | Driver → 사용자 | DI/DO 상태 배열 |
| 관절 위치 Stream | `/dsr01/servoj_stream` | `dsr_msgs2/msg/ServojStream` | 사용자 → Driver | 관절 위치 스트리밍 명령 |
| TCP 위치 Stream | `/dsr01/servol_stream` | `dsr_msgs2/msg/ServolStream` | 사용자 → Driver | TCP 위치 스트리밍 명령 |
| 관절 속도 Stream | `/dsr01/speedj_stream` | `dsr_msgs2/msg/SpeedjStream` | 사용자 → Driver | 관절 속도 명령 |
| TCP 속도 Stream | `/dsr01/speedl_stream` | `dsr_msgs2/msg/SpeedlStream` | 사용자 → Driver | TCP 속도 명령 |
| 실시간 관절 위치 | `/dsr01/servoj_rt_stream` | `dsr_msgs2/msg/ServojRtStream` | 사용자 → Driver | 실시간 관절 위치 명령 |
| 실시간 TCP 위치 | `/dsr01/servol_rt_stream` | `dsr_msgs2/msg/ServolRtStream` | 사용자 → Driver | 실시간 TCP 위치 명령 |
| 실시간 관절 속도 | `/dsr01/speedj_rt_stream` | `dsr_msgs2/msg/SpeedjRtStream` | 사용자 → Driver | 실시간 관절 속도 명령 |
| 실시간 TCP 속도 | `/dsr01/speedl_rt_stream` | `dsr_msgs2/msg/SpeedlRtStream` | 사용자 → Driver | 실시간 TCP 속도 명령 |
| 실시간 토크 | `/dsr01/torque_rt_stream` | `dsr_msgs2/msg/TorqueRtStream` | 사용자 → Driver | 실시간 토크 명령 |
| 동작 보정 | `/dsr01/alter_motion_stream` | `dsr_msgs2/msg/AlterMotionStream` | 사용자 → Driver | 동작 보정 Stream |
| Hold-to-Run 유지 | `/dsr01/motion/h2r_keepalive` | `unique_identifier_msgs/msg/UUID` | 사용자 → Driver | Hold-to-Run Action 유지 신호 |

실제 namespace와 활성화된 Topic은 실행 중인 드라이버에서 `ros2 topic list -t`로 확인한다. RT Stream은 컨트롤러/드라이버 버전과 운전 모드에 따라 사용 가능 여부가 달라질 수 있다.

## 5.3 Motion Service

서비스 이름은 기본적으로 `/<name>/<group>/<service_name>` 규칙을 따른다. 기본 namespace가 `dsr01`일 때의 예시다.

| 기능 | 서비스 예시 | 요청 데이터 개요 |
|---|---|---|
| 관절 이동 | `/dsr01/motion/move_joint` | 6축 목표 관절각, 속도, 가속도, 시간 등 |
| TCP 직선 이동 | `/dsr01/motion/move_line` | TCP Pose, 선속도/각속도, 가속도 등 |
| TCP 목표 관절 이동 | `/dsr01/motion/move_jointx` | TCP Pose, 속도, 가속도, solution space |
| 원호 이동 | `/dsr01/motion/move_circle` | 중간점/종점, 속도, 가속도 |
| 관절 스플라인 | `/dsr01/motion/move_spline_joint` | 관절 Waypoint 배열 |
| TCP 스플라인 | `/dsr01/motion/move_spline_task` | TCP Waypoint 배열 |
| 일시 정지 | `/dsr01/motion/move_pause` | 요청 없음 또는 서비스 정의에 따름 |
| 재개 | `/dsr01/motion/move_resume` | 요청 없음 또는 서비스 정의에 따름 |
| 정지 | `/dsr01/motion/move_stop` | 정지 모드 |
| 역기구학 | `/dsr01/motion/ikin` | TCP Pose 및 solution space |
| 순기구학 | `/dsr01/motion/fkin` | 관절각 |

서비스의 정확한 필드와 타입은 설치된 `dsr_msgs2`의 `.srv` 정의 및 공식 매뉴얼을 확인한다.

## 5.4 Action

| Action | 예시 이름 | 기능 |
|---|---|---|
| Jog Hold-to-Run | `/dsr01/motion/jog_h2r` | 유지 입력이 있는 동안 Jog |
| 관절 이동 Hold-to-Run | `/dsr01/motion/movej_h2r` | Hold-to-Run 방식 관절 이동 |
| TCP 이동 Hold-to-Run | `/dsr01/motion/movel_h2r` | Hold-to-Run 방식 TCP 이동 |

Hold-to-Run Action은 Goal UUID를 `h2r_keepalive` Topic으로 주기적으로 보내는 유지 절차가 필요하다. 공식 매뉴얼의 주기 및 timeout 조건은 사용 중인 버전의 Hold-to-Run 문서를 기준으로 확인한다.

## 5.5 Force / Compliance Service

| 기능         | 서비스 예시                                 | 기능 설명              |
| ---------- | -------------------------------------- | ------------------ |
| 목표 힘 설정    | `/dsr01/force/set_desired_force`       | 목표 힘/토크 및 제어 방향 설정 |
| 작업공간 강성 설정 | `/dsr01/force/set_stiffnessx`          | 작업공간 강성 설정         |
| 컴플라이언스 활성화 | `/dsr01/force/task_compliance_ctrl`    | 컴플라이언스 제어 활성화      |
| 컴플라이언스 해제  | `/dsr01/force/release_compliance_ctrl` | 컴플라이언스 제어 해제       |
| 힘 제어 해제    | `/dsr01/force/release_force`           | 설정된 힘 제어 해제        |
| 힘 조건 확인    | `/dsr01/force/check_force_condition`   | 설정한 힘 조건 확인        |
| 좌표 계산      | `/dsr01/force/calc_coord`              | 기준 좌표계 계산          |
| 좌표 변환      | `/dsr01/force/coord_transform`         | 좌표 변환              |


서비스 제공 여부, 필드, 실제 F/T 센서 데이터 접근 및 제어 가능 조건은 모델·컨트롤러 펌웨어·드라이버 버전에서 확인해야 한다.

## 5.6 I/O Service

| 기능           | 서비스 예시                                  | 역할             |
| ------------ | --------------------------------------- | -------------- |
| 컨트롤 박스 DO 설정 | `/dsr01/io/set_ctrl_box_digital_output` | 디지털 출력 설정      |
| 컨트롤 박스 DO 읽기 | `/dsr01/io/get_ctrl_box_digital_output` | 디지털 출력 상태 조회   |
| 컨트롤 박스 DI 읽기 | `/dsr01/io/get_ctrl_box_digital_input`  | 디지털 입력 상태 조회   |
| 툴 DO 설정      | `/dsr01/io/set_tool_digital_output`     | 툴/플랜지 디지털 출력   |
| 툴 DI 읽기      | `/dsr01/io/get_tool_digital_input`      | 툴/플랜지 디지털 입력   |
| 아날로그 출력      | `/dsr01/io/set_ctrl_box_analog_output`  | 컨트롤 박스 아날로그 출력 |
| 아날로그 입력      | `/dsr01/io/get_ctrl_box_analog_input`   | 컨트롤 박스 아날로그 입력 |

포트 수, 전압/전류 한계, 핀 배치 및 툴 I/O 지원 범위는 M0609 컨트롤러 및 툴 구성의 하드웨어 매뉴얼에서 별도로 확인한다.

## 5.7 System / 상태 Service

| 기능 | 서비스 예시 | 역할 |
|---|---|---|
| 로봇 모드 조회 | `/dsr01/system/get_robot_mode` | 로봇 운전 모드 조회 |
| 로봇 모드 설정 | `/dsr01/system/set_robot_mode` | 운전 모드 변경 요청 |
| 로봇 시스템 조회 | `/dsr01/system/get_robot_system` | 실제/가상 시스템 구분 |
| 속도 모드 조회 | `/dsr01/system/get_robot_speed_mode` | 속도 모드 조회 |
| 현재 Pose 조회 | `/dsr01/system/get_current_pose` | 관절 또는 TCP 위치 조회 |
| 최근 알람 조회 | `/dsr01/system/get_last_alarm` | 최근 알람 조회 |
| 로봇 상태 조회 | `/dsr01/system/get_robot_state` | 로봇 상태 조회 |

## 5.8 ros2_control 인터페이스

Doosan ROS 2 드라이버는 `ros2_control` 구조를 사용한다. `dsr_hardware2`가 하드웨어 인터페이스를 제공하고 Controller Manager가 컨트롤러를 관리한다.

| 구분 | 인터페이스 | 데이터 |
|---|---|---|
| State Interface | Joint Position | 현재 관절 위치 |
| State Interface | Joint Velocity | 현재 관절 속도 |
| Command Interface | Joint Position | 목표 관절 위치 |
| Command Interface | Joint Velocity | 목표 관절 속도(컨트롤러 구성에 따름) |
| Controller 관리 | Controller Manager Service | 컨트롤러 load/activate/deactivate/switch |

실제 활성 인터페이스는 M0609용 URDF/Xacro, ros2_control 설정 및 실행된 controller 목록으로 확정한다.

---

# 6. 인터페이스 확인 명령

## 6.1 공통 ROS 2 확인

```bash
ros2 node list
ros2 topic list -t
ros2 service list -t
ros2 action list -t
ros2 doctor
```

## 6.2 Nova Carter 확인

```bash
ros2 topic info /cmd_vel -v
ros2 topic list -t | grep -E 'odom|tf|scan|points|lidar|camera|imu|joint'
ros2 action list -t
ros2 run tf2_tools view_frames
```

## 6.3 Doosan M0609 확인

```bash
ros2 node list | grep dsr
ros2 topic list -t | grep dsr
ros2 service list -t | grep dsr
ros2 action list -t | grep dsr
ros2 control list_controllers
```

## 6.4 MiR 확인

MiR 로봇의 REST API Reference에서 endpoint와 schema를 확인하고, 로봇과 동일 네트워크에서 API 응답 및 I/O 항목을 확인한다. API 인증 정보는 문서나 코드에 평문으로 저장하지 않는다.

## 6.5 Dual Tote Conveyor 확인

제품과 함께 제공되는 wiring diagram, controller manual, I/O map 및 commissioning 자료를 기준으로 전원·신호·통신 단자를 확인한다. 공개 제품 페이지에 없는 신호명이나 프로토콜을 임의로 가정하지 않는다.

---

# 7. 출처 및 참고 자료

## 7.1 MiR

1. **MiR250 Specifications**  
   https://mir.17fly.com/products/robots/mir250/specifications  
   MiR250의 통신 및 I/O 항목(4 DI, 4 DO, Ethernet, Wi-Fi, Auxiliary E-stop) 확인용. 제3자 미러 페이지이므로 최종 전기 사양은 MiR 공식 Base Robot Manual로 재확인한다.

2. **MiR250 Quick Start Guide**  
   https://d18hjk6wpn1fl5.cloudfront.net/public/187/documents/Current-mir250_quick_start_1_4_en_pdf-187-50848-1.pdf  
   MiR 문서 구성 및 REST API Reference, 사용자 가이드 위치 안내.

3. **Mobile Industrial Robots 공식 홈페이지**  
   https://mobile-industrial-robots.com/  
   제조사 제품 및 매뉴얼 접근 경로.

## 7.2 OLI Robot Dual Tote Conveyor

4. **OliRobot Dual Tote Conveyor MiR – 공식 제품 페이지**  
   https://www.olirobot.com/mobilerobotitems/olirobot-dual-tote-conveyor-mir  
   Dual Conveyor, Side Load/Unload, 폭·높이 옵션 및 MiR100/MiR200/MiR250 호환 정보.

5. **MiRGo – OLI Robot Dual Tote Conveyor**  
   https://mobile-industrial-robots.com/products/mir-go/olirobot-dual-tote-conveyor  
   MiR 생태계의 상부 모듈 제품 정보 확인용.

## 7.3 Nova Carter

6. **NVIDIA Isaac ROS – Nova Carter GitHub**  
   https://github.com/NVIDIA-ISAAC-ROS/nova_carter  
   Nova Carter ROS 2 지원 패키지, bringup, description, docking, navigation 관련 저장소.

7. **NVIDIA – Create ROS Graphs for Nova Carter**  
   https://docs.nvidia.com/learning/physical-ai/going-further-with-robotics/latest/scalable-multi-robot-scene-workflows-using-ros-simulation-interfaces-standard-in-isaac-sim/02-creating-ros-graphs-for-nova-carter.html  
   Isaac Sim에서 Nova Carter의 LiDAR PointCloud, Twist 구독, Odometry 및 Joint State Publisher를 ROS 2와 연결하는 예제.

8. **NVIDIA – Using OmniGraph to Drive a Robot in Isaac Sim**  
   https://docs.nvidia.com/learning/physical-ai/getting-started-with-isaac-sim/latest/developing-robots-with-sil-in-isaac-sim/03-using-omnigraph-to-drive-a-robot-in-isaac-sim.html  
   `/cmd_vel` 및 `geometry_msgs/msg/Twist` 기반 로봇 구동 예제.

9. **Nova Carter Navigation Configuration**  
   https://github.com/NVIDIA-ISAAC-ROS/nova_carter/blob/main/nova_carter_navigation/params/nova_carter_navigation.yaml  
   `map`, `odom`, `base_link`, LiDAR scan 및 PointCloud 토픽 설정 예시.

10. **Segway Nova Carter 공식 제품 페이지**  
    https://robotics.segway.com/nova-carter/  
    Nova Carter 이동 플랫폼의 제조사 제품 정보.

## 7.4 Doosan M0609

11. **Doosan Robotics – doosan-robot2 GitHub**  
    https://github.com/DoosanRobotics/doosan-robot2  
    Doosan 공식 ROS 2 드라이버 저장소 및 지원 모델/패키지.

12. **Doosan Robotics ROS 2 Jazzy Manual**  
    https://doosanrobotics.github.io/doosan-robotics-ros-manual/  
    공식 ROS 2 Jazzy 매뉴얼.

13. **Doosan ROS 2 Topics**  
    https://doosanrobotics.github.io/doosan-robotics-ros-manual/jazzy/topics.html  
    Topic 이름, 메시지 타입 및 데이터 방향.

14. **Doosan ROS 2 Services**  
    https://doosanrobotics.github.io/doosan-robotics-ros-manual/jazzy/services.html  
    Service 이름 규칙 및 서비스 그룹.

15. **Doosan Motion Services**  
    https://doosanrobotics.github.io/doosan-robotics-ros-manual/jazzy/services/motion_services.html  
    MoveJoint, MoveLine 등 Motion Service 정의.

16. **Doosan Force Services**  
    https://doosanrobotics.github.io/doosan-robotics-ros-manual/jazzy/services/force_services.html  
    Force 및 Compliance Service 정의.

17. **Doosan I/O Services**  
    https://doosanrobotics.github.io/doosan-robotics-ros-manual/jazzy/services/io_services.html  
    컨트롤 박스 및 툴 I/O Service 정의.

18. **Doosan System Services**  
    https://doosanrobotics.github.io/doosan-robotics-ros-manual/jazzy/services/system_services.html  
    로봇 모드, 현재 Pose, 알람 및 상태 조회 Service 정의.

---

# 8. 미확정 인터페이스 목록

| 장비                 | 미확정 항목                                | 필요한 자료/확인 방법                                      |
| ------------------ | ------------------------------------- | ------------------------------------------------- |
| MiR100/200/250     | 실제 REST API 버전 및 endpoint             | 장비에 포함된 REST API Reference                        |
| MiR100/200         | DI/DO 수량과 전기 사양                       | 해당 모델 Base Robot Manual                           |
| MiR250             | GPIO 핀 배열/전기 한계/상부 전원 상세              | 최신 공식 Base Robot Manual 및 배선도                     |
| Dual Tote Conveyor | 모터/드라이버 모델                            | 제조사 BOM 및 데이터시트                                   |
| Dual Tote Conveyor | Conveyor 1/2 독립 제어 신호                 | I/O Map 및 제어 매뉴얼                                  |
| Dual Tote Conveyor | Modbus/Ethernet/CAN/RS-485 지원 여부      | 제조사 통신 사양서                                        |
| Dual Tote Conveyor | 박스 감지 센서와 신호 형식                       | 센서 데이터시트 및 배선도                                    |
| Nova Carter        | 실제 Topic 이름, 타입, QoS                  | 실행 환경의 `ros2 topic list -t`, `ros2 topic info -v` |
| Nova Carter        | `/cmd_vel`, `/odom`, TF 실제 namespace  | 사용 중인 bringup 및 Action Graph                      |
| M0609              | 드라이버 버전, namespace, 실제 Service/Action | 설치된 `doosan-robot2` 버전과 ROS 2 CLI                 |
| M0609              | RT 데이터 항목과 발행 주기                      | 공식 RT 문서 및 실제 `ros2 topic hz`                     |
| M0609              | F/T 데이터 제공 여부와 좌표 기준                  | 컨트롤러/센서 옵션 및 RT 데이터 설정                            |
| M0609              | 컨트롤 박스/툴 I/O 전기 사양                    | M0609 컨트롤러 및 툴 매뉴얼                                |

**문서 해석 원칙:** 제품 소개 페이지에 명시된 기능과 실제 외부 제어 인터페이스는 구분한다. 특히 Dual Tote Conveyor의 통신 프로토콜, 센서 신호, 모터 제어 방식은 제조사 기술 자료를 확보하기 전까지 미확정으로 유지한다.