# Nav2 맵 연동 & Isaac Sim ROS 2 브리지 노드 구현 일지 (2026-12-12)

- **작업 브랜치**: `taewon_nav-vision` (`0d3908e`, 원격 `origin/taewon_nav-vision`과 동기화 완료, `main` 미수정)
- **워크스페이스**: `~/cobot3-taewon`

---

## 1. 오늘 추가로 구현·수정한 내역

### 1) `sim_scene_1m.usd` Nav2 연동 보정 (`ros_ws/src/taewon/sim_scene_1m.usd`)
- **`map -> odom` 스폰 오프셋 적용**: `PublishMapTF` `translation`을 `(-0.6, -2.6, 0.0)`으로 설정해 `world1.yaml` 지도(`y = -4.975 ~ -0.975`) 내부 통로 시작점에 로봇 `base_link`가 위치하도록 보정.
- **시스템 시간 동기화**: 기존 `ReadSimTime` 노드를 제거하고 `IsaacReadSystemTime` (`ReadSysTime`)을 `PublishOdometry`, `PublishOdomTF`, `PublishMapTF`에 연결해 Nav2(`use_sim_time: false`)와의 타임스탬프 불일치(`Transform data too old`) 해결.

### 2) `nav2_patrol.launch.py` 수동 주행 테스트 옵션 추가 (`ros_ws/src/taewon/taewon_nav_vision/launch/nav2_patrol.launch.py`)
- `use_patrol_node` 런치 인자(기본값 `true`) 및 `IfCondition` 추가.
- RViz `Nav2 Goal` 수동 테스트 시 `use_patrol_node:=false`로 실행해 `nav2_patrol_node`의 `/cmd_vel = 0.0` 덮어쓰기 충돌을 방지.
- `ament_flake8 launch/nav2_patrol.launch.py`: **No problems found**
- `pytest -v`: **13 passed in 1.98s**

### 3) Isaac Sim Python Standalone ROS 2 브리지 노드 구현 (`isaac_ws/isaacpjt/taewon/sim_bridge_node.py`)
- `docs/code/code-style-prompt.md` (Type A) 및 `isaac_sim_ros_node_guide.md` 기준으로 구현.
- 주요 기능:
  1. `sim_scene_1m.usd` 자동 로드 및 `World` 초기화
  2. `60` 스텝 안정화 동안 `M0609` 홈 포즈(`[0.0, 0.0, 90.0, 0.0, 90.0, 0.0]` deg) 적용 (`Articulation.set_joint_position_targets`)
  3. 안정화 완료 후 `/sim/ready` (`std_msgs/msg/Bool`, `RELIABLE` + `TRANSIENT_LOCAL`) 발행
  4. `world.step()` + `rclpy.spin_once(node, timeout_sec=0.0)` 병행 루프 (씬 내부 `/World/ROS2_Bridge`와 함께 동작)
- **실시간 검증 결과** (`--headless` + `ROS_DOMAIN_ID=123`):
  - `ros2 topic echo /sim/ready std_msgs/msg/Bool ... --once` → `data: true` 확인
  - `ros2 node list` → `/sim_bridge_node` 등록 확인
  - `ros2 topic info /odom` → `Publisher count: 1` 확인

---

## 2. 트러블슈팅 요약

1. **`world1.yaml` 이미지 경로 오류 (`sim_scene_1m.png` 없음)** → `image: farm_navigation.png`로 수정.
2. **RViz `Nav2 Goal` 시 `Feedback: aborted` (맵 밖 위치)** → `PublishMapTF`에 `(-0.6, -2.6, 0.0)` 오프셋 반영.
3. **RViz `Nav2 Goal` 시 `/cmd_vel = 0.0` 덮어쓰기 충돌** → `nav2_patrol.launch.py`에 `use_patrol_node:=false` 옵션 추가.
4. **Nav2 `Transform data too old` (52s vs 시스템 시각)** → `ReadSimTime` 제거 및 `IsaacReadSystemTime` 연결.
5. **Isaac Sim 5.1 `Articulation.apply_action` 속성 오류** → `art.set_joint_position_targets(..., joint_indices=...)`로 수정.

---

## 3. 실행 방법 (Isaac Sim 브리지 노드 + Nav2 + RViz2)

### 터미널 1 — Isaac Sim 브리지 노드 (`ROS` 미소스 상태)
```bash
export ROS_DOMAIN_ID=123
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/rokey/.ros/fastdds_whitelist.xml
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/home/rokey/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib
~/isaacsim/python.sh ~/cobot3-taewon/isaac_ws/isaacpjt/taewon/sim_bridge_node.py
```

### 터미널 2 — Nav2 & 비전/주행 (`taewon_nav_vision`)
```bash
source /opt/ros/jazzy/setup.bash
source ~/cobot3-taewon/ros_ws/install/setup.bash
# RViz 수동 Nav2 Goal 테스트 시 use_patrol_node:=false 추가
ros2 launch taewon_nav_vision nav2_patrol.launch.py
```

### 터미널 3 — RViz2 시각화
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup rviz_launch.py
```

---

## 4. 남긴 녹화 영상 (`~/Videos/Screencasts/`)
- `MAP_NAV2 연동 주행 테스트.webm` (`5초 ~ 25초` 편집본, `19.99초`, `1.8 MB`)
- `map_Nav2_연동_편집.webm` (`10~15초` + `29초~끝` 편집본, `6.69초`, `546 KB`)
