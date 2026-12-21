# 트러블슈팅: Nav2 + 2D 맵 연동 및 Isaac Sim 1단계 브리지 구축 (2026-12-12)

> **문서 구분**: 트러블슈팅 (`troubleshooting`)  
> **발생·해결일**: 2026-12-12  
> **관련 개발기록**: [개발기록 02](../dev_log/02_2026-12-12_dev_log.md)

- 작성자: taewon
- 관련 파일: `world/1m_test.usd`, `isaac_ws/isaacpjt/taewon/sim_bridge_node.py`, `ros_ws/src/taewon/taewon_nav_vision/maps/world1.yaml`, `ros_ws/src/taewon/taewon_nav_vision/launch/nav2_patrol.launch.py`

---

## 1. Nav2 `Transform data too old` 오류 (시뮬레이션 시간 vs 시스템 시각 불일치)

**문제**
Isaac Sim과 Nav2를 함께 실행했을 때, Nav2가 TF를 조회하면서 `Transform data too old` 경고(약 `52 s` 차이)를 발생시키며 경로 계획 및 주행 제어를 수행하지 못했다.

**원인**
`world/1m_test.usd` 내부 OmniGraph(`/World/ROS2_Bridge`)가 시뮬레이션 경과 시간(`ReadSimTime`)을 타임스탬프로 발행한 반면, Nav2 및 외부 ROS 2 노드는 시스템 월클락(`use_sim_time:=false`)을 기준으로 TF 유효 시간을 검사해 타임스탬프가 어긋났다.

**해결**
- OmniGraph에서 `ReadSimTime` 노드를 제거하고 `IsaacReadSystemTime` 노드를 연결해 모든 `/tf` 및 `/odom` 메시지가 시스템 시각을 사용하도록 통일했다.

**확인**
Nav2 실행 후 `Transform data too old` 경고 없이 `map → odom → base_link` TF 조회가 정상 통과함을 확인했다.

---

## 2. RViz `Nav2 Goal` 실행 시 `Feedback: aborted` (로봇이 맵 밖으로 인식됨)

**문제**
RViz2에서 `Nav2 Goal`을 찍어 이동을 명령하면 즉시 `Feedback: aborted`로 실패하며 주행하지 않았다.

**원인**
2D 맵(`world1.yaml`, `farm_navigation.png`)의 원점(`origin`) 좌표와 Isaac Sim 내부 `PublishMapTF`가 발행하는 `map → odom` 변환 좌표가 맞지 않아, RViz 상에서 로봇 위치가 맵 영역 바깥으로 투영되었다.

**해결**
- `PublishMapTF`에 `(-0.6, -2.6, 0.0)` 오프셋을 반영해 시뮬레이션 내 로봇 시작 위치와 2D 점유 격자 맵(`world1.yaml`)의 통로 중앙 좌표를 일치시켰다.

**확인**
RViz2 지도 위에서 로봇 모델과 `TF`가 온실 통로 중앙에 정확히 겹쳐 표시되고, `Nav2 Goal` 주행이 정상 동작함을 확인했다.

---

## 3. RViz `Nav2 Goal` 수동 주행 시 `/cmd_vel = 0.0` 덮어쓰기 충돌

**문제**
RViz2에서 `Nav2 Goal`로 수동 주행을 테스트할 때, Nav2 `controller_server`가 속도 명령을 내보내도 로봇이 전진하지 않고 멈춰 있거나 끊겼다.

**원인**
`nav2_patrol.launch.py`로 함께 실행된 `nav2_patrol_node`가 대기/정지 상태에서 `/cmd_vel`에 `0.0`을 주기적으로 퍼블리시하면서 Nav2의 `/cmd_vel` 출력을 덮어썼다.

**해결**
- `nav2_patrol.launch.py`에 `use_patrol_node` 런치 인자를 추가해, RViz 수동 `Nav2 Goal` 단독 검증 시 `use_patrol_node:=false`로 `nav2_patrol_node`를 분리 실행할 수 있도록 구성했다.

**확인**
`use_patrol_node:=false` 옵션으로 실행 시 `Nav2 Goal` 명령에 따라 Isaac Sim 내 `NovaCarter`가 정상 주행함을 확인했다.

---

## 4. Isaac Sim 5.1 `Articulation.apply_action` API 속성 오류

**문제**
1단계 Standalone 브리지(`sim_bridge_node.py`)에서 M0609 로봇 팔을 홈 포즈(`[0, 0, 90, 0, 90, 0] deg`)로 고정하기 위해 `art.apply_action(...)`을 호출하자 `AttributeError`가 발생했다.

**원인**
Isaac Sim 5.1의 `isaacsim.core.prims.Articulation` 클래스에서는 기존 `apply_action` 방식 대신 `set_joint_position_targets` API를 사용한다.

**해결**
- `art.dof_names`에서 `joint_1 ~ joint_6` 인덱스를 추출한 뒤 `art.set_joint_position_targets(home_rad, joint_indices=m0609_indices)`를 호출하도록 수정했다.

**확인**
`sim_bridge_node.py` 실행 시 60스텝 안정화 구간 동안 M0609 팔이 홈 포즈를 유지한 뒤 `/sim/ready` (`True`)가 정상 발행됨을 확인했다.

---

## 5. `world1.yaml` 맵 이미지 경로 오류 (`sim_scene_1m.png` 없음)

**문제**
`nav2_map_server` 실행 시 맵 이미지를 불러오지 못하고 실패했다.

**원인**
`maps/world1.yaml`의 `image` 필드가 실제 존재하지 않는 `sim_scene_1m.png`를 가리키고 있었다.

**해결**
- `maps/world1.yaml`의 `image` 항목을 패키지에 포함된 실제 맵 파일명인 `farm_navigation.png`로 수정하고, `setup.py`에 `maps/*` 설치 경로를 등록했다.

**확인**
`nav2_map_server` + `lifecycle_manager` 실행 시 `80 × 80 @ 0.05 m/cell` 크기의 `/map` 토픽이 정상 발행됨을 확인했다.
