# 개발 진행 로그 #01 — `taewon_nav_vision` 초기 세팅 및 핵심 로직 구현

- **일시**: 2026-12-10
- **패키지 경로**: `/home/jtw/cobot3/ros_ws/src/taewon/taewon_nav_vision/`
- **작업 방식**: 로컬 전용 작업 (Git 커밋/브랜치 생성/푸시 미수행)

## 합의된 작업 원칙 및 결정사항
1. **Git 관리**: Git 커밋/브랜치 생성/푸시는 사용자가 직접 진행하며, 에이전트는 로컬 파일 작업만 수행.
2. **팀 규칙 준수**: `docs/code/code-style-prompt.md`, `docs/code/interface.md`, `docs/git-workflow.md` 준수 (작은따옴표 `'`, 한 줄 최대 99자, SI 단위 `m`/`rad`/`s`, 앞 `/` 없는 상대 토픽명).
3. **토픽 파라미터 분리**: 팀 합의 전인 재개 신호 토픽명은 `config/zones.yaml`에 `resume_topic: 'farm/harvest_ready'`로 분리.
4. **작업 후 검증 필수**: 매 작업 완료 시 `pytest` 및 `ament_flake8` 등 검증을 무조건 실행.

## 현재까지 완료된 항목
- **1단계 (ROS 2 패키지 & config 뼈대)**:
  - `package.xml`, `setup.py`, `setup.cfg`, `resource/taewon_nav_vision`
  - `config/zones.yaml`, `config/robot_workspace.yaml`
- **2단계 (순수 로직 & 단위 테스트)**:
  - `taewon_nav_vision/zone_manager.py` & `test/test_zone_manager.py` (2D AABB + 히스테리시스 `0.08m` + FSM `PENDING → ACTIVE → DONE` + 왕복 yaw 구분)
  - `taewon_nav_vision/workspace_filter.py` & `test/test_workspace_filter.py` (M0609 4대 기준 실효 범위 `r_min=0.35m`, `r_safe_max=0.72m`, `conf >= 0.75`, 완숙 여부, K-of-N 5중 3회 슬라이딩 윈도우)
- **검증 결과**:
  - `pytest`: 6 passed (`test_zone_manager.py` 3건 + `test_workspace_filter.py` 3건)
  - `ament_flake8 (--linelength 99)`: 5 files checked, No problems found

---

## 원본 프롬프트 및 결과 기록

### 1. 개발 시작 요청 및 4단계 로드맵 제안
**사용자**:
> 이제 내 파트의 개발을 시작하자. 어떻게 시작하면 좋겠어?

**어시스턴트**:
> 이미 저장소 `/home/jtw/cobot3/ros_ws/src/taewon/` 폴더와 팀 코드 규칙(`code-style-prompt.md`)이 준비되어 있으니, 아래 4단계 순서로 시작하시는 걸 추천합니다.
>
> **개발 시작 로드맵 (`ros_ws/src/taewon/`)**
> 1. **1단계: ROS 2 패키지 & config 뼈대 생성**
>    - `/home/jtw/cobot3/ros_ws/src/taewon/` 아래에 `ament_python` 패키지 생성
>    - 만들어 둔 `zones.yaml` (`center_pose` + `robot_bounds`)과 `robot_workspace.yaml` 복사
> 2. **2단계: Isaac Sim 없이 돌릴 수 있는 순수 로직 + pytest 먼저 구현 (가장 빠른 검증)**
>    - `zone_manager.py`: 2D AABB + 히스테리시스(0.08m) + FSM(`PENDING → ACTIVE → DONE`)
>    - `workspace_filter.py`: K-of-N(5중 3회) + 완숙 판별 + M0609 4대 기준 실효범위 필터
>    - `db_logger.py`: DB pc IP 설정 가능한 5개 테이블(`sim_sessions`, `nav_logs`, `zone_events`, `detection_events`, `stop_pose_logs`) 로거
>    - 가짜 좌표/탐지 데이터로 단위 테스트(`pytest`)를 먼저 통과시켜 둡니다.
> 3. **3단계: ROS 2 노드 4종 구현 & 더미 토픽 통합 테스트**
>    - `nav_exception_handler.py` (200ms TF/센서 타임아웃 302 감시 + `/cmd_vel = 0`)
>    - `zone_camera_bridge.py` (구역 진입 판정 → Scan Pose 전환 & RGB-D 송신)
>    - `strawberry_detector_node.py` (1차 탐지 → `/vision/strawberry_detected`)
>    - `nav2_patrol_node.py` / `base_stop_align_node.py` (WP0 정렬 → 구역 정중앙 정렬 정지 → `/robot/world_pose` Transient Local 발행)
>    - (팀 코드 규칙: ROS 2 노드는 작은따옴표 `'`, 한 줄 99자, SI 단위 `m/rad/s` 준수)
> 4. **4단계: Isaac Sim 실물 연동 & 단일 딸기 검증**
>    - 환경 구성 pc 실행 후 `ros2 topic list -t`로 실제 LiDAR/카메라 토픽명 매핑
>    - 딸기 1개 씬에서 1~5단계 완주 → `/robot/world_pose` 발행 → DB 저장 검증
>
> 바로 1단계(ROS 2 패키지 뼈대 + config 복사)와 2단계(`zone_manager.py` + `pytest`)부터 시작할까요?

---

### 2. 팀 규칙 확인 및 작업 시작 지시
**사용자**:
> 좋아. 팀에서 정한 내용은 무조건 지키고, 불가피할경우 물어보고 확인받고 실행해. 팀규칙 팀에서 정한 인터페이스 아키텍처 통신방법 코드 등 모든 것을 지킨 상태로 시작해줘

**어시스턴트**:
> 팀 규칙(`git_팀규칙.md`, `code-style-prompt.md`, `interface.md`)을 모두 확인했고, 바로 개발을 시작하기 전에 규칙상 확인이 필요한 2가지만 먼저 여쭤봅니다.
> 1. **Git 브랜치 생성 (`git_팀규칙.md` 관련)**: 현재 저장소에는 `develop` 브랜치가 없고 `main`만 있습니다. `main`에서 `taewon_nav-vision` 브랜치를 생성해서 작업을 시작해도 될까요?
> 2. **ROS 2 패키지명 & 파라미터 처리 (`code-style-prompt.md` 기준)**: `taewon_nav_vision` (`ament_python`) 패키지를 만들고, 규칙대로 작은따옴표(`'`), 한 줄 99자, SI 단위(`m`, `rad`, `s`), 앞에 `/` 없는 상대 토픽명(`'zone/active'`, `'robot/world_pose'` 등)을 적용하려 합니다. 아직 팀 합의 전인 재개 신호 토픽명은 YAML 파라미터(`resume_topic: 'farm/harvest_ready'`)로 빼두어도 괜찮을까요?

**사용자**:
> git에는 올리지마. 깃에 올리는건 내가할거고 브랜치는 내가 후에 생성할게. 우선 로컬에서만 작업을 시작해.
> 패키지 이름도 규칙에 정해진대로 만들어 시작하면 돼.
> 아직 합의 전인 재개 신호 토픽명은 따로 빼두어도 괜찮아

---

### 3. 1단계(패키지 뼈대) & `zone_manager.py` 구현 및 검증
**어시스턴트**:
> 로컬(git 변경·푸시 없음)에 팀 규칙과 코드 양식(`ament_flake8` 99자, 작은따옴표 `'`, SI 단위 `m/rad/s`)을 지켜 패키지 뼈대 및 `zone_manager.py`를 생성하고 검증했습니다.
> - **완료된 항목** (`/home/jtw/cobot3/ros_ws/src/taewon/taewon_nav_vision/`):
>   - 패키지 설정: `package.xml`, `setup.py`, `setup.cfg`
>   - 설정 파일: `zones.yaml` (`resume_topic: 'farm/harvest_ready'` 분리, `center_pose` 포함), `robot_workspace.yaml`
>   - 핵심 모듈 & 테스트: `zone_manager.py`, `test_zone_manager.py`
> - **검증**:
>   - `pytest`: 3 passed (YAML 로드, 2D AABB + 히스테리시스 마진 + DONE 잠금, 왕복 방향 yaw 구분)
>   - `ament_flake8`: 3 files checked, No problems found
>
> 다음으로 `workspace_filter.py` (4단계 K-of-N + 완숙 판별 + M0609 실효범위 필터 + pytest) 또는 `db_logger.py` (5개 테이블 로거) 중 어떤 것부터 이어서 작성할까요?

---

### 4. `workspace_filter.py` 구현 및 검증
**사용자**:
> 뭐부터 하는게 좋아?

**어시스턴트**:
> `workspace_filter.py` (4단계 K-of-N + 완숙 판별 + M0609 실효범위 필터)부터 하시는 걸 추천합니다!
> - 이유: Isaac Sim이나 DB 서버 없이 바로 순수 로직 + pytest 검증이 가능하며, DB pc IP·스키마 조율 여지가 있는 `db_logger.py`는 나중에 연결하는 것이 재작업을 줄입니다.

**사용자**:
> 좋아 작업을 진행하고나면 검증을 무조건 진행하자

**어시스턴트**:
> `workspace_filter.py`와 단위 테스트 `test_workspace_filter.py`를 구현하고 검증까지 완료했습니다.
> - **구현 내용**:
>   - M0609 4대 기준 실효 작업 범위 판정 (`r_min=0.35m` 충돌 방지, `r_safe_max=0.72m` 수확·안정성, `z_min~z_max`, `left` 베드 방향 필터)
>   - `conf >= 0.75`, 완숙 여부(`require_ripe=True`), K-of-N(최근 5프레임 중 3회 이상) 슬라이딩 윈도우 확정 및 `reset_window()`
> - **검증 결과**:
>   - `pytest`: 6 passed (`test_workspace_filter.py` 3건 + `test_zone_manager.py` 3건)
>   - `ament_flake8 (--linelength 99)`: 5 files checked, No problems found
>
> 다음으로 200ms TF/센서 타임아웃(302) 및 301 안전 정지 로직(`nav_exception_handler.py`) 또는 ROS 2 노드(`zone_camera_bridge_node.py`) 중 어떤 것부터 이어서 진행할까요?
