# 딸기 수확 로봇 플로우차트 통합 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 4개 파트 문서를 결정 사항(D1~D12)에 맞게 고쳐 `docs/flowchart/strawberry_robot_flowchart_main_1.md` 한 파일로 통합한다.

**Architecture:** `main_1.md`를 설계 문서 6장의 0~10장 목차로 새로 쓴다. 각 장은 담당 파트 원문을 옮기되 설계 4장의 이름·단위·인터페이스·DB 변경을 적용한다. 원문 파트 문서는 상단 안내 한 줄만 추가하고 내용은 건드리지 않는다.

**Tech Stack:** Markdown, Mermaid(GitHub 렌더링 문법), 검증은 bash `grep` 스크립트 + `@mermaid-js/mermaid-cli`(npx).

**Spec:** `docs/superpowers/specs/2026-12-10-flowchart-integration-design.md`

## Global Constraints

- 작성 언어 한국어. 표·코드 블록·Mermaid 사용.
- 메시지 패키지 `strawberry_msgs` 단일. `cobot3_msgs` 금지.
- 프레임: AMR `base_link`, 팔 `m0609_base`, 툴 `m0609_tcp`, 카메라 `camera_color_optical_frame`, 적재 로봇 `robot_a/base_link`·`robot_b/base_link`, 상자 `crate_<crate_id>`, 전역 `map`.
- 딸기 ID는 `berry_id`. `strawberry_id` 금지(변경 이력 10장 제외).
- 인터페이스 단위 m·rad·quaternion·s. mm·ZYZ deg 변환은 `robot_control_adapter.py`에서만.
- ROS 2 Jazzy, 두산 namespace `dsr01`.
- 중앙 DB MongoDB(replica set), 이미지 GridFS `images` 버킷, rosbag은 드라이브(`rosbag_uri`, `bag_time_ns`), 로컬 outbox는 SQLite.
- 원문 수치(임계값, 재시도 횟수, KPI)는 바꾸지 않는다. 새 제안값에는 `(제안값)`, 합의 필요 항목에는 `⚠ 합의 필요`를 붙인다.
- 노드 ID 접두어: 태원 `T`, 호태식 `H`, 문혁 `M`, 민관 `L`, 공통 `CAL`·`TR`·`EV`.
- Mermaid 색상 classDef는 메인 v2의 `input`·`output`·`process`·`decision`·`exception`·`cp` 6종으로 통일.

## Review Focus

1. 경계 인터페이스가 송신 장과 수신 장에서 다르게 적힘(예: 4.1의 `/robot/world_pose` QoS와 4.2의 구독 QoS) → 3장 경계 계약 표와 완전히 같은 이름·타입·QoS여야 한다. Task 10의 경계 대조 검사.
2. 원문 세부 내용 누락(예외, DB 필드, 메시지 필드) → 파트별 원문의 예외 코드·메시지 정의가 모두 남아 있어야 한다. 각 Task의 "원문 대조" 단계.
3. Mermaid 문법 오류로 GitHub에서 흐름도가 안 보임 → 모든 블록이 mmdc로 렌더링되어야 한다. Task 10.
4. 금지된 옛 이름이 본문에 남음(`arm_base_link`, `target_pose_cam`, `CutTarget`, `ScanReady`, `RequestView`, `PostgreSQL`) → 0~9장에는 없어야 한다. Task 10 검사 스크립트.
5. 폐지된 흐름이 흐름도에 남음(재관측 → 관측 자세 이동, HarvestStem 내부 MoveBasket) → 해당 화살표가 없어야 한다. Task 3·4의 확인 단계.

---

## 검증 스크립트 (Task 1에서 만들고 이후 매 Task 마지막에 실행)

경로: `/tmp/claude-1000/s/966291276749/scratchpad/check_main.sh` (저장소에 넣지 않음)

검사 항목:
- 10장(`## 10.`) 이전 본문에 금지어 0건: `cobot3_msgs|strawberry_id|arm_base_link|harvest_base_link|target_pose_cam|CutTarget|ScanReady|ScanResult|RequestView|PostgreSQL|Humble`
- 이미 작성된 장 제목 목록 출력(`grep -n '^## '`)
- 출력 마지막 줄 `CHECK OK` 또는 `CHECK FAIL: <금지어 목록>`

---

### Task 1: 문서 뼈대, 0~1장, 검증 스크립트

**Files:**
- Modify (전체 재작성): `docs/flowchart/strawberry_robot_flowchart_main_1.md`
- Create: `/tmp/claude-1000/s/966291276749/scratchpad/check_main.sh`

**Interfaces:**
- Produces: 장 제목 `## 0. 문서 정보` … `## 10. 통합 시 변경 이력` (이후 Task가 이 제목 아래를 채움). 1장의 이름·단위 표는 이후 모든 장이 참조.

- [ ] **Step 1:** 기존 `main_1.md` 내용을 `/tmp/claude-1000/s/966291276749/scratchpad/main_1_v2_original.md`로 복사(4.5·6장 작업 원본).
- [ ] **Step 2:** 검증 스크립트 작성 후 빈 상태에서 실행 → 기존 v2 문서에 `CutTarget`가 있으므로 `CHECK FAIL` 확인.
- [ ] **Step 3:** 0장 작성: 제목 `# 딸기 수확 로봇 통합 기술 명세 (v3)`, 작성일 2026-12-10, 원본 문서 4개 목록, 설계 2장 단계별 담당표(1단계 `⚠ 합의 필요`), 설계 3장 결정표 D1~D12.
- [ ] **Step 4:** 1장 작성: 설계 4.1 이름 표, 4.2 단위 규칙, 패키지·배포판, QoS 기본(민관 3.3 표 그대로), 색상 규칙 표, CP 표기 규칙(⭐).
- [ ] **Step 5:** 2~10장 제목만 두고 본문 `(작성 예정)`.
- [ ] **Step 6:** 스크립트 실행 → `CHECK OK`.
- [ ] **Step 7:** Commit `docs: main_1 통합 문서 뼈대와 공통 규약`.

### Task 2: 3장 파트 경계 계약 + 2장 전체 흐름도

**Files:** Modify `docs/flowchart/strawberry_robot_flowchart_main_1.md` (2·3장)

**Interfaces:**
- Produces: 경계 계약 표의 행 6개. 4장 각 절은 이 표와 같은 값을 써야 한다.

| 경계 | 채널 | 타입 | 방향 | QoS/제한 |
|---|---|---|---|---|
| 5→6 | `/robot/world_pose` | `geometry_msgs/msg/PoseStamped` (`frame_id=map`, AMR `base_link` pose) | `nav2_patrol_node.py` → `ros_main_node.py`, `perception` | Reliable + Transient Local |
| 6/7→8 | `/vision/get_stem_pose` | `strawberry_msgs/srv/GetStemPose` | `ros_main_node.py` → 호태식 vision 서버 | 처리 제한 3 s |
| 8→7 재계산 | `/perception/recompute_approach` | `strawberry_msgs/srv/RecomputeApproach` | `tf_route_node.py` → 호태식 | 딸기당 최대 3회 (제안값) |
| 10→11 | `/harvest/cut_done` | `strawberry_msgs/msg/CutDone` | `ros_main_node.py` → `fleet_manager.py`, `db_node.py` | Reliable + Volatile + outbox |
| 12→다음 | `/farm/harvest_ready` | `strawberry_msgs/msg/HarvestReady` | `fleet_manager.py` → `ros_main_node.py` | 유효기간 `valid_for_sec` |
| 다음 딸기 없음→2 | `/nav/resume_patrol` | `std_srvs/srv/Trigger` | `ros_main_node.py` → `nav2_patrol_node.py` | ⚠ 합의 필요 (신규 제안) |

- [ ] **Step 1:** 3장에 위 표 + 각 행 아래 한 줄 설명(무엇을 언제 보내는지). `ros_main_node.py`가 6~12단계 오케스트레이터임을 명시.
- [ ] **Step 2:** 2장에 `flowchart TD` 개요도: subgraph 4개(태원 1~5, 호태식 6~7, 문혁 8~10, 민관 11~12) + 공통(캘리브레이션·학습). 단계 노드 12개, 파트 경계 화살표 라벨은 3장 채널명. 루프: 12 → (같은 정지 위치 남은 딸기) 8 / (없음) 2. 4단계 미감지·미완숙 → 2. 각 단계 노드 라벨은 단계명 + 주 파일 1개만.
- [ ] **Step 3:** 2장 흐름도를 `npx -y @mermaid-js/mermaid-cli -i <추출 파일> -o /tmp/.../t2.svg`로 렌더링 → 오류 없음.
- [ ] **Step 4:** 스크립트 `CHECK OK`. Commit `docs: 파트 경계 계약과 전체 흐름도`.

### Task 3: 4.1 (1~5단계, 태원) + 4.2 (6~7단계, 호태식)

**Files:** Modify `main_1.md` 4.1·4.2절. 원문: `start_flowchart_taewon.md`, `perception_part_spec_hoteasik.md`.

**Interfaces:**
- Consumes: 3장 경계 표 5→6, 6/7→8, 8→7 행.
- Produces: 호태식 노드 `H*` 중 `GetStemPose` 서버 노드, `RecomputeApproach` 서버 노드(4.3이 화살표로 참조).

4.1 변경점(그 외 원문 그대로):
- 흐름도 노드 ID에 `T` 접두어, 색상 classDef 통일.
- 3단계 데이터 형식에 깊이 토픽 두 개 병기(D3): 태원 `/camera/depth/image_raw` 32FC1 m, 호태식 `/camera/aligned_depth_to_color/image_raw` 16UC1 mm.
- 4단계에 "원거리 존재 판별 전용 모델, 7단계 상세 탐지와 별개 모델(D4)" 명시.
- 5단계 Outbound 구독자에 `ros_main_node.py`, 호태식 노드 추가.
- 3단계 Scan Pose 이동에 `⚠ 합의 필요: 단일 암 실행권(robot_control_adapter.py) 경유 여부`.
- 원문 2장 단계별 상세표 5개, 3장 상태·에러 코드, 5장 설계 근거 모두 수록. DB 항목의 "테이블"은 "컬렉션"으로.

4.2 변경점:
- 입력: `ScanReady`·`/zone/world_reference` 삭제 → `/robot/world_pose` 구독 + `GetStemPose` 요청(`scan_trigger=true`)이 촬영 트리거.
- `T_world_base = T_map_amr(world_pose) · T_amr_m0609(URDF)`를 호태식이 계산, `zone_id`는 `zones.yaml` `robot_bounds`로 조회.
- C1(다중 관측 자세 순회)·D7 재관측·`RequestView` 삭제. D7은 "대상 보류: `SKIPPED` 기록, 응답에서 제외"로.
- P5: "같은 자세 연속 프레임 median 융합", CP5 σ ≤ 5 mm는 프레임 간 σ.
- P7: "절단 자세 생성 (m0609_base, quaternion)". ZYZ 왕복 검증 문구 삭제하고 "mm·ZYZ 변환은 robot_control_adapter.py" 주석.
- P8 CP6: `CutTarget` 발행 → `GetStemPose` 응답 생성(필수 필드·frame_id=`m0609_base`·단위 m 검증).
- O1 `ScanResult` → 응답 `success`/`message` (`OK`/`NO_TARGET`/`CAPTURE_FAILED`).
- 재계산 서버: 응답이 `geometry_msgs/PoseStamped target_pose`.
- 시퀀스 다이어그램 갱신: 참가자 `ros_main_node`, `호태식 vision`, `tf_route_node`, `DB`.
- DB: `image_uri`·`depth_uri` → GridFS `file_id`, `cut_target` → `stem_targets`, `strawberry_id` → `berry_id`.

- [ ] **Step 1:** 4.1 작성 후 원문 대조: 태원 원문의 예외 `E1`·`E3`·`E4`·`E5`·`301`·`302`, 컬렉션 5개(`sim_sessions`, `nav_logs`, `zone_events`, `detection_events`, `stop_pose_logs`)가 4.1에 모두 있는지 `grep -c`로 확인(각 ≥1).
- [ ] **Step 2:** 4.2 작성 후 원문 대조: 호태식 CP-A·CP3·CP4·CP5·CP6, 평가지표 6행, 컬렉션 5개(`capture`, `detection`, `strawberry`, `stem_targets`, `perception_fault`) 존재 확인.
- [ ] **Step 3:** 4.2 흐름도에 `C1`·관측 자세로 돌아가는 화살표가 없는지 확인(Review Focus 5).
- [ ] **Step 4:** 두 절의 Mermaid 블록 mmdc 렌더링 성공. 스크립트 `CHECK OK`.
- [ ] **Step 5:** Commit `docs: 1~7단계 상세 통합`.

### Task 4: 4.3 (8~10단계, 문혁)

**Files:** Modify `main_1.md` 4.3절. 원문: `strawberry_collect_munhyok.md`.

**Interfaces:**
- Consumes: 4.2의 `GetStemPose`·`RecomputeApproach` 서버, 3장 10→11 행.
- Produces: `ros_main_node.py`의 `CutDone` 발행 노드(4.4가 시작점으로 참조).

변경점:
- START: `GetStemPose` 응답 수신(`m0609_base`, m, quaternion; `berry_ids`, `confidences`, `sigma_mm`). 여러 개면 confidence 내림차순 처리 `⚠ 합의 필요`.
- TF_CONV 노드: "frame·stamp 검증"으로 바꿈(변환 안 함).
- PlanApproach 요청 필드 `target_pose`.
- ROUTE_CHK NO → 신규 판단 "재계산 횟수 < 3 (제안값)?" → 예: `RecomputeApproach` 호출 → PLAN, 아니오: ERR_ROUTE(`ROUTE_FAIL`) 건너뜀.
- `CHECK_ALIGN`·`CHECK_CUT` 노드에 "서버: 문혁 파트 `stem_tracker.py`(D7)".
- CUT_CHK YES 이후: `BASKET`·`DB_FINAL` 삭제 → 신규 출력 노드 "파지 상태(`/dsr01/io/get_tool_digital_input`)·TCP(`/dsr01/system/get_current_pose`) 확인 후 `CutDone` 발행 → 4.4". 실패·취소 시 `CutDone` 미발행.
- `MoveBasket` 정의와 `/motion/move_to_basket` 행은 4.4로 이동(여기서는 "11단계에서 사용" 한 줄).
- 그리퍼 I/O index 1 그리퍼, 2 커터 유지.
- KPI 표 원문 유지, 사이클 타임 행에 `⚠ 합의 필요: 측정 구간이 11~12단계 포함`.
- DB `harvest_logs`는 6장 통합 스키마 참조로.

- [ ] **Step 1:** 작성.
- [ ] **Step 2:** 원문 대조: 예외 1·2·3, `GetStemPose`·`PlanApproach`·`CheckStemBBox`·`GripCutShake`·`HarvestStem` 정의 존재(5장 또는 4.3), 재접근 3회·털기 2회 수치 존재.
- [ ] **Step 3:** 4.3 흐름도에 `MoveBasket`/`BASKET` 노드가 없는지 확인(Review Focus 5).
- [ ] **Step 4:** mmdc 렌더링 성공, `CHECK OK`. Commit `docs: 8~10단계 상세 통합`.

### Task 5: 4.4 (11~12단계, 민관)

**Files:** Modify `main_1.md` 4.4절. 원문: `strawberry_loading_minkwan.md` 1~2장, 7장.

**Interfaces:**
- Consumes: 4.3의 `CutDone` 노드.
- Produces: `HarvestReady` 발행(2장 루프 연결).

변경점:
- 원문 1장(역할, 좌표계, 안전·상태 소유권, HarvestStem/MoveBasket 경계), 흐름도 3개(2.1 적재·교대, 2.2 상자 교환, 2.3 DB 저장), 7장(재도킹 판단, 파라미터, 오류 표, 합의 항목) 수록.
- 좌표계 표: `harvest_base_link` → `base_link`, `arm_base_link` → `m0609_base`.
- 2.3 DB 흐름도: "중앙 DB Transaction"·`schema.sql`·PostgreSQL → "MongoDB 트랜잭션(replica set)", "COMMIT" 용어 유지, `processed_events` unique index로 중복 판정.
- 그리퍼 개방: index 1 value 0.
- Humble 링크 → Jazzy 문서 링크(같은 경로의 `jazzy` 브랜치).
- 노드 ID `L` 접두어(원문 `P*`·`E*`·`D*` → `LP*`·`LE*`·`LD*`).

- [ ] **Step 1:** 작성.
- [ ] **Step 2:** 원문 대조: 오류 코드 21개(`COMM_TIMEOUT` … `ESTOP_ACTIVE`) 모두 존재, `can_redock` 코드 블록 존재, 파라미터 표 13행 존재.
- [ ] **Step 3:** mmdc 렌더링 3블록 성공, `CHECK OK`. Commit `docs: 11~12단계와 A/B 상자 교환 통합`.

### Task 6: 4.5 공통 (캘리브레이션·학습·평가)

**Files:** Modify `main_1.md` 4.5절. 원본: `main_1_v2_original.md`의 L0·L7·L8.

- [ ] **Step 1:** L0(`CAL1~4`), L8(`EV1`)을 노드 내용 그대로 옮기고 제목에 `⚠ 담당 미정`. `tcp` → `m0609_tcp`.
- [ ] **Step 2:** L7(`TR0~6`): 파일 기반 manifest·JSONL을 MongoDB로 바꿈 — 원천 데이터는 `capture` 참조 + GridFS, 라벨은 `annotations`, 분할은 `dataset_versions`, 등록은 `model_registry`(모델 파일도 GridFS). 4단계 원거리 모델과 7단계 상세 모델을 별도 학습 항목으로(D4).
- [ ] **Step 3:** mmdc 렌더링 성공, `CHECK OK`. Commit `docs: 공통 캘리브레이션·학습·평가`.

### Task 7: 5장 인터페이스 정의

**Files:** Modify `main_1.md` 5장.

**Interfaces:**
- Produces: 모든 `strawberry_msgs` 정의의 단일 출처. 4장 본문은 필드를 반복하지 않고 5장 소절을 가리킨다.

- [ ] **Step 1:** 5.1 토픽·서비스·액션 요약표: 태원 채널 + 3장 경계 + 문혁 3장 표 + 민관 3.1·3.2 표를 하나로(구분·채널·타입·방향·담당 파트·단계).
- [ ] **Step 2:** 5.2 정의 — msg: 민관 ①~⑬. srv: `GetStemPose`(응답 뒤에 `string[] berry_ids`, `float32[] confidences`, `float32[] sigma_mm` 추가, `stem_poses` 주석 `m0609_base 기준`), `PlanApproach`(`target_pose`), `CheckStemBBox`, `GripCutShake`, `RecomputeApproach`(응답 `geometry_msgs/PoseStamped target_pose`, `uint8 OK=0`, `NO_SOLUTION=1`, `status`), 민관 ①~⑤. action: `HarvestStem`, `MoveBasket`, `PlaceBerry`, `ExchangeCrate`, `ControlConveyor` + 민관 4.4 종료 규칙 표.
- [ ] **Step 3:** 5.3 장비 매핑: 메인 v2 두산 표 + 민관 5.1~5.3 표 + 태원 Nav2 표, 단위 변환 규칙(어댑터 한 곳).
- [ ] **Step 4:** 원문 대조: 정의 블록 개수 = msg 13 + srv 10 + action 5. `CHECK OK`. Commit `docs: strawberry_msgs 인터페이스 정의 통합`.

### Task 8: 6장 DB (MongoDB)

**Files:** Modify `main_1.md` 6장.

- [ ] **Step 1:** 6.1 컬렉션 목록 표: 파트·단계·컬렉션·키·주요 필드. 태원 5, 호태식 5, 민관 `processed_events`·`robots`·`crates`·`work_items`·`harvest_logs`·`harvest_results`·`crate_slots`·`exchange_missions`·`error_logs`, 공통 `calibration`·`train_images`·`annotations`·`dataset_versions`·`model_registry`, GridFS `images`.
- [ ] **Step 2:** 6.2 민관 SQL을 컬렉션별 `$jsonSchema` validator(JSON 코드 블록)로 변환. 원문 CHECK 조건은 모두 validator 또는 "앱 검증(`data_validator.py`)" 주석으로 남긴다. unique index 목록: `processed_events.event_id`, `processed_events (source_id, source_seq)`, `harvest_results.berry_id` (partial: `inside_crate: true`), `crates.robot_id` (partial: robot_id 존재), `crate_slots (crate_id, slot_index)`.
- [ ] **Step 3:** 6.3 손상률 변수(설계 4.4 목록 그대로) + 집계식 `damaged_count / loaded_count` + 집계 단위(상자·세션·구역).
- [ ] **Step 4:** 6.4 이미지·rosbag: GridFS metadata 필드(`session_id`, `capture_id`, `berry_id`, `kind`, `sha256`), `rosbag_uri`·`bag_time_ns`.
- [ ] **Step 5:** 6.5 민관 6.3~6.5 규칙(입력 검증, 성공·진행·품질 구분, 영속 큐) 수록, SQL 용어를 MongoDB 용어로.
- [ ] **Step 6:** 원문 대조: 민관 SQL의 테이블 9개가 모두 컬렉션으로 존재. `CHECK OK`. Commit `docs: MongoDB 스키마 통합`.

### Task 9: 7~10장

**Files:** Modify `main_1.md` 7~10장.

- [ ] **Step 1:** 7장 CP 표: 파트별 CP를 출처와 함께(메인 CP1 캘리브레이션, 호태식 CP-A·CP3~CP6, 문혁 BBox 정렬·절단 확인, 민관 판단 노드 중 안전 관련). 평가지표: 태원 단계별, 호태식 8장, 문혁 7장, 민관 "추후 확정" 그대로.
- [ ] **Step 2:** 8장 오류 코드 통합표: 코드·발생 단계·파트·처리. 태원 숫자 코드, 문혁 `PLAN_FAIL`/`BBOX_LOST`/`CUT_FAIL`/`ROUTE_FAIL`, 호태식 `NO_TARGET`/`CAPTURE_FAILED`/`SKIPPED`, 민관 21개.
- [ ] **Step 3:** 9장 남은 합의 항목: 설계 7장 9개 그대로 + 각 항목 관련 파트.
- [ ] **Step 4:** 10장 변경 이력: 파트별(태원·호태식·문혁·민관·메인 v2) "원문 → 통합본" 표. 설계 3·4장의 모든 변경을 한 행씩.
- [ ] **Step 5:** `CHECK OK`. Commit `docs: CP·오류·합의 항목·변경 이력`.

### Task 10: 파트 문서 안내 + 최종 검증

**Files:** Modify 파트 문서 4개 1행 바로 아래.

- [ ] **Step 1:** 4개 파트 문서 제목 다음 줄에 `> 최신 기준 문서는 [strawberry_robot_flowchart_main_1.md](strawberry_robot_flowchart_main_1.md)입니다. 이 문서는 통합 전 원문으로 보존합니다.` 추가.
- [ ] **Step 2:** `main_1.md`의 모든 Mermaid 블록을 추출해 mmdc 렌더링 → 전부 성공.
- [ ] **Step 3:** 경계 대조(Review Focus 1): 3장 표의 채널 6개 각각이 4장에서 같은 타입명과 함께 등장하는지 `grep` 확인.
- [ ] **Step 4:** 스크립트 `CHECK OK`, `(작성 예정)` 0건.
- [ ] **Step 5:** Commit `docs: 파트 문서에 통합본 안내 추가`.
