# 🍓 BerryBot — Isaac Sim · ROS 2 기반 무인 딸기 수확 · 물류 자동화 시뮬레이션

이 프로젝트는 **ROS 2 Jazzy**와 **NVIDIA Isaac Sim 5.1** 환경에서 구동되는 **디지털 트윈 기반 다중 로봇 협업 스마트팜 자동화 시스템**입니다.  
기존 스마트팜의 1.3 m 좁은 통로 및 고설 베드 규격을 개조하지 않고, **수확로봇(`MiR250 + M0609 + Outrigger + Gripper`)**과 **적재로봇(`MiR250 + Y-Conveyor`)**이 협업하여 탐지 → 정지 정렬 → 수확(규칙 / 계층형 강화학습) → 상자 적재 · 교환 → 3D 웹 관제까지 전 과정을 자동화합니다.

---

## 📌 주요 기능 (Key Features)

### 1. 통로 자율주행 및 구역 진입 제어 (`Nav2` + Outrigger)
- **통로 주행**: `NavFn` 최단 경로 탐색 및 `Regulated Pure Pursuit(RPP)` 제어기를 적용해 1.3 m 좁은 3통로·33개 구역(`zone_patrol_node`)을 순찰합니다.
- **차체 흔들림 억제**: 정지 후 수확 시 `MiR250` 하부 **4점 전동 아웃리거(Outrigger)**가 `/cmd_vel` 상태에 연동해 자동 전개·수납되어 로봇팔 동작 중 차체 흔들림을 억제합니다.

### 2. AI 비전 인식 및 3D 파지점 추정 (`YOLOv8s-pose`)
- **숙도 분류 및 키포인트 탐지**: 합성 데이터 `3,400장`으로 미세조정한 `YOLOv8s-pose` 모델(별도 Python `venv`)로 7단계 숙도를 판별하고 줄기 절단 파지점을 추정합니다.
- **3D 역투영 및 필터링**: `RealSense D455` RGB-D 프레임 역투영, 작업 반경/숙도 필터링 및 `K-of-N` 후보 확정 로직을 거쳐 `/vision/get_grasp_point`로 인계합니다.

### 3. 정밀 수확 및 계층형 강화학습 (`Option-Critic HRL`)
- **물리 기반 절단 수확**: 조인트 고정 치팅 없이 Isaac Sim 물리 엔진 위에서 커스텀 니퍼 그리퍼로 줄기를 파지·절단합니다.
- **경량 RL 추론 통합**: `HarvestV4Env`에서 학습한 `Option-Critic (HRL v4)` 정책(`2.3 MB .npz`)을 PyTorch/GPU 없이 NumPy만으로 **30 Hz** 추론할 수 있으며, `rl_enabled:=false` 설정 시 규칙 기반 모션(`/motion/harvest_stem`)으로 즉시 전환됩니다.

### 4. 다중 로봇 상자 적재 · 교환 및 3D 웹 관제 (`Y-Station` + `Web HMI`)
- **상자 적재 · 교환**: `crate_manager_node`가 `3×5` 슬롯을 관리하며, 만재 시 적재로봇(`MiR250 + Deck Conveyor`)이 `Y-Station`으로 이동해 빈 상자와 자동 교환합니다.
- **실시간 3D 관제**: `FastAPI + MongoDB + Three.js` 기반 웹 HMI(`map3d.js`, `loader_fleet.js`, `zone_map.js`)를 통해 20 Hz 로봇 포즈, 구역 상태, 수확 이력 및 CCTV를 모니터링합니다.

---

## 🛠️ 시스템 설계 (System Architecture)

### 전체 구조
시스템은 크게 **Perception(인식)**, **Decision & Coordination(판단·통합)**, **Control(제어)**, **Logistics & HMI(물류·관제)** 4계층으로 구성되며, 4-PC 분산 ROS 2 DDS 환경에서도 구동 가능하도록 설계되었습니다.

1. **Perception (`MSI 2`)**: `YOLOv8s-pose` 별도 `venv` 프로세스가 요청 시에만 추론하여 GPU 자원을 Isaac Sim과 공유하고 3D 파지점을 계산합니다.
2. **Decision & Coordination (`MSI 3`)**: `zone_patrol_node`와 `harvest_coordinator_v2_node`가 구역 진입·양면 스캔·수확·적재·상자 교환 상태를 총괄합니다.
3. **Control (`MSI 1 / 3`)**: `robot_control_adapter`가 모든 팔·그리퍼 명령을 단일 `/joint_command` 토픽으로 직렬화해 명령 충돌을 방지합니다.
4. **Logistics & HMI (`HP`)**: `db_logger_node → FastAPI → MongoDB` 비동기 로깅으로 수확 루프 지연 없이 3D 웹 관제 대시보드에 상태를 반영합니다.

---

## 🔄 알고리즘 플로우 차트 (Logic Flow)

```mermaid
flowchart TD
    A[Start / Isaac Sim Ready] --> B[zone_patrol_node: Nav2 통로 주행]
    B --> C{목표 구역 도착 및<br/>정지 속도 확인?}
    C -- No --> B
    C -- Yes --> D[4점 전동 아웃리거 전개 & Arm Ready]
    D --> E[양면 스캔 및 YOLOv8s-pose 1차 탐지]
    E --> F{작업 반경·숙도 조건<br/>수확 대상 존재?}
    F -- No --> G[아웃리거 수납 후 다음 구역 이동]
    G --> B
    F -- Yes --> H{rl_enabled 설정?}
    H -- True --> I[RL Motion: HRL .npz 30Hz 접근]
    H -- False --> J[Rule Motion: 기하 경로 접근]
    I --> K[커스텀 그리퍼 줄기 절단 & 회수]
    J --> K
    K --> L[place_controller: 적재 상자 3x5 슬롯 배치]
    L --> M{상자 만재 여부?}
    M -- No --> E
    M -- Yes --> N[적재로봇 Y-Station 이동 및 빈 상자 교환]
    N --> E
```

---

## 💻 개발 환경 (Environment)

- **OS**: Ubuntu 24.04.5 LTS (Noble Numbat)
- **Middleware**: ROS 2 Jazzy Jalisco (`rmw_fastrtps_cpp`)
- **Simulator**: NVIDIA Isaac Sim 5.1.0 (OpenUSD)
- **Language**: Python 3.11 (Isaac Sim) / Python 3.12 (ROS 2 Jazzy)
- **Key Libraries**: `rclpy`, `nav2`, `ultralytics`, `opencv-python`, `numpy`, `fastapi`, `pymongo`, `Three.js`

---

## ⚙️ 사용 장비 (Hardware Setup)

본 프로젝트는 NVIDIA Isaac Sim 가상 환경에서 실제 농가 규격(1.3 m 통로, 고설 베드)과 아래 로봇 에셋을 기준으로 개발·검증되었습니다.

| Component | Type | Topic / Spec |
| :--- | :--- | :--- |
| **Harvester AMR** | MiR250 + 4점 전동 아웃리거 | `/cmd_vel`, `/odom`, Nav2 RPP 주행 및 정지 안정화 |
| **Manipulator** | Doosan Robotics M0609 | 6-DOF 협동로봇, `/joint_command` (단일 관절 출구) |
| **End-Effector** | Custom Strawberry Cutter Gripper | `/gripper/cut_and_shake`, 줄기 파지 및 절단 |
| **Vision** | Intel RealSense D455 (Sim) | RGB-D 역투영, `/vision/get_grasp_point` |
| **Loader AMR** | MiR250 + Deck Conveyor | Y-Station 연동 수확 상자 적재 및 교환 |
| **Sim State** | Isaac Sim ROS 2 Bridge | `/sim/state`, `/sim/cut_event`, `/sim/exchange_cmd` |

---

## 📦 의존성 설치 (Installation)

### 1. Python 필수 라이브러리 (`backend/requirements.txt` 및 비전/RL)
```bash
# 백엔드 (FastAPI + MongoDB)
pip install -r backend/requirements.txt

# AI 비전(별도 venv 권장) 및 경량 RL 추론용
pip install ultralytics opencv-python numpy
```

### 2. ROS 2 Jazzy 패키지 설치
```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-cv-bridge \
  ros-jazzy-rmw-fastrtps-cpp
```

---

## 🚀 실행 순서 (How to Run)

> Isaac Sim(`Python 3.11`)과 ROS 2(`Python 3.12`) 환경 충돌 방지를 위해 **시뮬레이터와 ROS 2 스택을 별도 터미널**에서 실행합니다.

### 1. Isaac Sim 시뮬레이션 실행 (터미널 1)
ROS 환경을 `source` 하지 않은 깨끗한 터미널에서 시뮬레이션 월드를 실행합니다. (`ISAAC_SIM_DIR` 경로가 기본값과 다르면 환경변수로 지정)
```bash
cd ~/cobot3/ros_ws/src/integration/integration_v4/tools
./run_3x5_sim.sh
# 화면 없이 실행하려면: ./run_3x5_sim.sh --headless
```

### 2. ROS 2 패키지 빌드 및 통합 스택 실행 (터미널 2)
시뮬레이터 로그에 `"실행 중"`이 표시된 후 아래 스크립트로 빌드 및 풀 사이클 노드를 기동합니다.
```bash
cd ~/cobot3/ros_ws/src/integration/integration_v4/tools
./run_3x5_ros.sh --build
```
*(또는 수동으로 `colcon build` 후 아래 런치 파일로 직접 실행할 수 있습니다.)*
```bash
source /opt/ros/jazzy/setup.bash
source ~/cobot3_run_3x5/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# 규칙 기반 풀 사이클 실행
ros2 launch integration_v4 full_cycle_mir250.launch.py place_method:=3x5 enable_db_logger:=false

# RL 정책 연동 버전 실행 시
ros2 launch RL full_cycle_mir250.launch.py
```

### 3. 백엔드 및 3D 웹 관제 실행 (선택)
```bash
cd ~/cobot3/backend
uvicorn app.main:app --host 0.0.0.0 --port 8000
```

---

## 📊 검증 결과 및 팀 구성 (A그룹 4조)

### 검증 요약 (Isaac Sim 가상 검증 기준)
- **HRL v4 수확 성능 (`final_test_v4`, 200 Episodes)**: 전체 수확률 **76.0%** (`152/200`, 초기 기준선 `11.0%` 대비 `+65%p`), 가림 등급 0 **88.9%**, 절단 후 회수 안정성 **98.7%** (`152/154`), 경량 추론 **30 Hz** (`2.3 MB .npz`)
- **단위 및 린트 테스트**: `pytest` 7개 스위트 **17 passed (`4.55 s`)**, `ament_flake8` 18 files **No problems found**
- **향후 과제**: 최종 HRL 정책의 `Approach(100%)` 편중 개선(강체 → 변형체 줄기 모델링으로 `Push` 옵션 유도) 및 `.npz` 정책의 ROS 2 풀 사이클 연속 완주·실물(Sim-to-Real) 검증

### 팀 구성 및 R&R
- **강문혁**: 커스텀 그리퍼 설계, 딸기 파지·절단 제어, FastAPI/MongoDB 백엔드, 통합 코디네이터
- **김태호**: 실측 기반 딸기·줄기 모델링, 3D 파지점 계산, 수확 손상 평가, 계층형 강화학습(HRL)
- **장태원**: `Nav2` 통로 주행, 33개 구역 제어(`zone_patrol`), 아웃리거 안정화, ROS 2 연동 및 HRL 학습
- **지민관**: 적재로봇·`Y-Station` 상자 적재/교환 제어, `Three.js` 3D 실시간 관제 웹 HMI
- **손미란 (멘토)**: 프로젝트 기술 자문 및 피드백