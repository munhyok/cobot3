# 딸기 수확·적재 및 전후 A/B 적재 로봇 상자 교환 시스템 명세서

> 최신 기준 문서는 [strawberry_robot_flowchart_main_1.md](strawberry_robot_flowchart_main_1.md)입니다. 이 문서는 통합 전 원문으로 보존합니다.

본 문서는 기존 「Flow Chart 변환」 대화의 **11단계 상자 위 이동, 12단계 하강·그리퍼 개방**, 전방 A·후방 B 적재 로봇의 상자 교환 및 복귀, 작업 결과의 DB 저장을 하나의 ROS 2 설계로 정리합니다. 첨부 팀 명세서 「딸기 수확 로봇 시스템 아키텍처 및 ROS 2 인터페이스 명세서」의 목차, 인터페이스 표, 코드 블록 및 색상 규칙을 따릅니다.

| 문서 항목 | 내용 |
| :--- | :--- |
| 파일명 / 형식 | `strawberry_loading_system_spec.md` / UTF-8 Markdown |
| 작성일 / 버전 | 2026-12-10 / v0.1 통합 설계안 |
| 범위 | 절단 완료 인계 → 딸기 적재 → A/B 교대·상자 교환 → DB 저장·예외 복구 |
| 기준 자료 | 기존 대화, 첨부 `붙여넣은 텍스트(1)(1).txt`, `11-12_mermaid_diagram.png`, `image(10).png` |
| 확정 수준 | **팀 기준**: 첨부 문서에 있는 계약. **설계안**: 기존 대화에서 제안된 동작. **추가 제안**: 본 문서에서 보완한 계약. 실제 구현·실험 검증 완료를 뜻하지 않음 |
| 인터페이스 패키지 | `strawberry_msgs` (`ament_cmake`); 기존 제안명 `farm_interfaces`는 사용하지 않음 |
| 핵심 평가지표 | **추후 확정**. 첨부 문서의 KPI 목표 수치는 본 문서에 승계하지 않음 |

---

## 1. 시스템 동작 원리 및 설계 핵심

### 1.1 수확 로봇과 전후 A/B 적재 로봇의 역할

1. **수확 로봇**: 10단계 절단 완료 이후 파지 상태를 유지하며 접근 반대 방향으로 후퇴합니다. 11단계에서 예약된 상자 슬롯 위로 이동하고, 12단계에서 하강·그리퍼 개방 후 안전 자세로 복귀합니다.
2. **전방 적재 로봇 A / 후방 적재 로봇 B**: 정지·상자 고정·통신·빈 슬롯 조건을 만족한 로봇만 적재 대상이 됩니다. 한 로봇이 상자를 교환하는 동안 다른 로봇이 조건을 만족하면 수확을 계속합니다. 두 로봇 모두 불가하면 다음 절단을 허가하지 않습니다.
3. **상자 교환**: 로봇암 이탈과 주행 잠금 해제를 확인한 뒤 스테이션으로 이동합니다. 구간·스테이션·빈 상자를 예약하고 도킹한 다음, 찬 상자 배출 → 빈 상자 수령·고정 → 도킹 해제 → 원래 전후 위치 복귀 순서로 수행합니다.
4. **DB 저장**: 제어 노드가 확정한 작업 결과와 상태를 기록합니다. DB 저장 성공이 로봇 이동 허가를 대신하지 않으며, 중복 이벤트를 받아도 적재량을 중복 증가시키지 않습니다.

### 1.2 좌표계 및 이동 방향

| 구분 | 설계안 |
| :--- | :--- |
| 대형 기준 좌표계 | `harvest_base_link`; 진행 방향을 `+X`, 좌측을 `+Y`, 위를 `+Z`로 정의 |
| 전방 A | `formation_position="FRONT"`, `exit_direction=+1`; 전방 출구로 이탈하고 전방에서 수확 로봇 쪽으로 복귀 |
| 후방 B | `formation_position="REAR"`, `exit_direction=-1`; 후방 출구로 이탈하고 후방에서 수확 로봇 쪽으로 복귀 |
| 전역 주행 목표 | `map` 기준 `geometry_msgs/PoseStamped`; 상대 대형 목표를 최신 TF로 변환 |
| 로봇암 목표 | `arm_base_link` 기준 `PoseStamped`; 상자 슬롯 좌표계는 `crate_<crate_id>`로 구분 |
| 단위 | ROS 2 위치 `m`, 각도 `rad`, 시간 `s`, 접촉력 `N`; 두산 드라이버 변환은 5절 참조 |

`exit_direction`은 **농로의 출구 선택값**입니다. 이를 그대로 로봇의 `linear.x`에 넣지 않습니다. 실제 복귀·후퇴 방향은 목표 자세와 TF를 기준으로 계산합니다. 전후 출구 연결, 회전 공간, 스테이션 위치, 로봇암의 후방 B 도달 가능성은 **미검증 설계 가정**이며 맵·로봇 모델로 확인해야 합니다.

### 1.3 안전 조건 및 상태 소유권

| 항목 | 소유 노드 / 담당 파일 | 규칙 |
| :--- | :--- | :--- |
| 적재 대상·교대 결정 | `fleet_manager.py` | `READY`이며 최신 상태가 정상인 로봇만 선택; A/B 동시 암 접근 금지 |
| 주행 잠금 | `transport_controller.py` / `SetMotionLock.srv` | 정지 확인 후 잠금 응답; 통신 상실·타임아웃만으로 자동 해제하지 않음 |
| 슬롯 예약·점유 | `slot_manager.py` | 상자별 단일 작성자; `FREE → RESERVED → OCCUPIED` 또는 `QUARANTINED` |
| 로봇암 실행 | `robot_control_adapter.py` | `HarvestStem`, `MoveBasket`와 적재 관련 명령이 하나의 암 실행권을 공유 |
| 이동 구간 | `traffic_manager.py` | A/B가 겹치는 구간을 동시에 점유하지 않도록 예약·갱신·반환 |
| 스테이션·빈 상자 | `station_manager.py` | 도킹 구역과 빈 상자 1개를 함께 예약; 상자 인계 중 권한 강제 회수 금지 |
| 상태 안전 판정 | `safety_monitor.py` | 센서 신선도, 정지, 암 이탈, 고정, 비상 정지, 통신을 지속 검사 |

**주행 잠금·상자 잠금·구간 예약은 서로 다른 자원**입니다. 주행 잠금 해제 전에 암이 적재 구역을 벗어나야 하고, 상자 잠금 해제는 정지·도킹·컨베이어 인계 조건을 만족한 경우에만 허용합니다. 예약 만료는 새 작업 진입을 차단하는 조건이며, 진행 중인 물리 작업의 안전을 자동으로 보장하지 않습니다.

### 1.4 팀 문서의 `HarvestStem.action` / `MoveBasket.action` 연동 경계

| 경계 | 팀 기준 계약 | 본 문서의 연동안 및 제안 |
| :--- | :--- | :--- |
| `/motion/harvest_stem` | `Main Node → Motion Node`; 접근·BBox 확인·파지·절단·털기. `success`는 최종 **절단** 성공 | 절단 성공 후 Main이 파지 상태·TCP를 확인하고 `CutDone.msg` 발행. 이 Action 안에서 적재까지 중복 실행하지 않음 |
| `/motion/move_to_basket` | `Motion Node → Robot Ctrl`; `basket_slot`, `release_gripper`를 받아 이송·개방·홈 복귀 | A/B 선택·상자 ID·슬롯 예약·DB 저장의 책임을 갖지 않음. `success`는 적재 모션 및 복귀 완료이며 물리적 상자 내부 판정은 별도 |
| 신규 `/harvest/place_berry` | 팀 문서에 없음 | **추가 제안**인 `PlaceBerry.action`으로 로봇·상자·슬롯·예약 정보를 전달. 상위 적재 조정기이며 하위 `MoveBasket`을 정확히 1회 실행 |
| 인계 시점 | 팀 그림에는 절단 후 `MoveBasket`이 이어짐 | `HarvestStem` 종료 → 절단·파지 인계 → 대상 잠금·예약 → `PlaceBerry` → `MoveBasket` 순서로 조정. 기존 코드가 `HarvestStem` 내부에서 `MoveBasket`을 호출하면 해당 호출 책임을 상위 조정기로 옮겨야 함 |
| 최종 DB 기록 | 팀 문서의 `harvest_logs.status='SUCCESS'` | `HarvestStem.success`만으로 기록하지 않음. 절단 성공 + `PlaceResult.success`를 확인한 후 기존 수확 성공 상태를 기록하고, 손상 평가는 별도 컬럼에 기록 |

**기존 Action 파일을 그대로 유지하는 호환안**: `place_controller.py`와 Robot Ctrl 어댑터를 같은 프로세스에 배치하고, 실행권으로 보호된 불변 적재 컨텍스트(`task_id`, `robot_id`, `crate_id`, 슬롯 Pose, 예약 토큰)를 공유합니다. `MoveBasket.basket_slot`은 해당 컨텍스트의 슬롯과 일치해야 하며, `uint8` 범위(0~255)를 벗어나면 거절합니다. 컨텍스트 없는 직접 호출·동시 호출을 허용하지 않고, 기존 Goal의 종료 여부가 불명확하면 새 컨텍스트로 교체하지 않습니다. **파일 형식은 호환되지만 서버 내부 구현 변경이 필요합니다.**

**권장 확장안**: 향후 분산 배치 시 `MoveBasketV2.action`에 `task_id`, `robot_id`, `crate_id`, `reservation_token`, `motion_lock_token`, `slot_pose`, `slot_index`를 명시적으로 전달합니다. 기존 `MoveBasket.action`의 필드를 조용히 추가하거나 같은 채널에서 다른 타입을 섞지 않고, `/motion/move_to_basket_v2`를 별도로 도입합니다. V2 채택 여부는 팀 협의 사항이며 본 문서의 기본 플로우는 기존 Action을 감싼 호환안입니다.

---

## 2. 전체 시스템 플로우차트 (Mermaid)

**컬러 규칙:** 🟢 입력(Input) | 🟣 출력(Output) | 🔵 처리(Process) | 🟡 판단(Decision) | 🟠 예외(Exception)

세 다이어그램은 **데이터 수신 → 상태 검증 → 처리 → 결과 송신** 형식을 사용합니다. 판단은 마름모, 입출력은 평행사변형으로 표시합니다. 파일명은 구현 배치안이고, 수치·알고리즘은 검증 전 설계값입니다.

### 2.1 11·12단계 수확 및 적재 / A↔B 교대

```mermaid
flowchart TD
    subgraph P_IN["1. 데이터 수신 및 요청 (Inbound)"]
        P0(["10단계 절단 완료"])
        P1[/"절단·파지 인계 수신<br/>파일: ros_main_node.py → fleet_manager.py<br/>Topic: /harvest/cut_done<br/>형식: CutDone.msg; berry_id:string, tcp_pose:PoseStamped"/]
        P2[/"A/B 로봇·상자·안전 상태 수신<br/>파일: fleet_manager.py<br/>Topic: /robot_a 또는 /robot_b/status, crate_status<br/>형식: RobotStatus.msg, CrateStatus.msg"/]
        P0 --> P1 --> P2
    end
    subgraph P_VAL["2. 상태 검증 및 통신 예외 (Validation)"]
        P3{"절단·파지 확인 및 데이터 최신?<br/>파일: safety_monitor.py<br/>bool, stamp, TF 유효성 검사"}
        P4["그리퍼 유지·안전 정지·제한 대기<br/>파일: exception_handler.py<br/>COMM_TIMEOUT / HOLDING_UNCONFIRMED<br/>기한 초과 시 실패 결과"]
        P5{"적재 가능한 A/B 존재?<br/>READY·정지·상자 고정·빈 슬롯"}
        P6["현재 딸기 유지, 다음 절단 금지<br/>파일: fleet_manager.py<br/>NO_AVAILABLE_ROBOT / WAIT_CRATE<br/>대기 제한 초과 시 안전 복구"]
        P7["대상 선택·주행 잠금·슬롯 예약<br/>파일: fleet_manager.py, slot_manager.py<br/>우선순위 + 원자적 예약<br/>Service: SetMotionLock.srv, ReserveSlot.srv"]
        P8{"잠금·예약·정지 재확인 성공?"}
        P9["부분 예약 보상 정리<br/>파일: exception_handler.py<br/>RESERVATION_FAILED<br/>암 접근 중이면 주행 잠금 유지"]
        P2 --> P3
        P3 -- "No" --> P4
        P4 -- "복구 및 재검증" --> P2
        P3 -- "Yes" --> P5
        P5 -- "No" --> P6
        P6 -- "기한 내 상태 갱신" --> P2
        P5 -- "Yes" --> P7 --> P8
        P8 -- "No" --> P9 --> P2
    end
    subgraph P_PROC["3. 데이터 처리 및 로봇 제어 (Processing)"]
        P10["절단 접근 반대 방향 0.12 m 후퇴<br/>파일: place_controller.py<br/>Cartesian Path / LIN, 충돌 검사<br/>데이터: PoseStamped; m, rad"]
        P11["예약 슬롯 좌표를 암 기준으로 변환<br/>파일: slot_manager.py, motion_planner.py<br/>Grid Allocation + TF2 + IK<br/>A 전방 / B 후방 경로 생성"]
        P12{"TF·IK·충돌·예약 유효?<br/>후퇴와 접근 모두 검사"}
        P13["그리퍼 유지·안전 복구<br/>파일: exception_handler.py<br/>ARM_IK_FAILED / TF_INVALID<br/>제한 횟수 재계획 또는 종료"]
        P14[/"적재 요청 및 하위 모션 실행<br/>파일: place_controller.py → robot_control_adapter.py<br/>Action: /harvest/place_berry; PlaceBerry.action<br/>하위: /motion/move_to_basket; MoveBasket.action"/]
        P15["11단계 상자 위 이동 → 12단계 하강·개방<br/>파일: robot_control_adapter.py<br/>MoveIt 2 + FollowJointTrajectory<br/>데이터: JointTrajectory; rad, s"]
        P16[/"상자 내부·낙하 높이·접촉력 확인<br/>파일: damage_monitor.py<br/>Isaac Physics API / 센서 어댑터<br/>bool, drop_height_m:float32, contact_force_n:float32"/]
        P17{"상자 내부 적재 확인?"}
        P18["손실 또는 위치 불명 기록<br/>BERRY_DROPPED / PLACEMENT_UNCERTAIN<br/>파일: slot_manager.py<br/>슬롯 재확인 후 해제 또는 격리"]
        P19["점유 확정 및 품질 기록<br/>파일: slot_manager.py, damage_monitor.py<br/>OCCUPIED; quality=OK / DAMAGED / UNKNOWN<br/>손상 딸기도 슬롯을 점유"]
        P20["로봇암 안전 자세 복귀<br/>파일: robot_control_adapter.py<br/>실제 TCP·관절 피드백 확인"]
        P21{"암 이탈·정지 확인?"}
        P22["안전 정지·주행 잠금 유지<br/>파일: safety_monitor.py<br/>ARM_CLEARANCE_FAILED"]
        P8 -- "Yes" --> P10 --> P11 --> P12
        P12 -- "No" --> P13
        P13 -- "재시도 허용" --> P11
        P12 -- "Yes" --> P14 --> P15 --> P16 --> P17
        P17 -- "No 또는 불명" --> P18 --> P20
        P17 -- "Yes" --> P19 --> P20 --> P21
        P21 -- "No" --> P22
    end
    subgraph P_OUT["4. 피드백 및 결과 송신 (Outbound)"]
        P23[/"최종 적재 결과·영속 이벤트 발행<br/>파일: place_controller.py, event_buffer.py<br/>Action Result + Topic: /harvest/place_result<br/>PlaceResult.msg; success:bool, status:string, error_code:string"/]
        P24["암 이탈 확인 후 주행 잠금 반환<br/>파일: fleet_manager.py<br/>Service: SetMotionLock.srv"]
        P32{"암 이탈·안전 복구 확인?<br/>미확인 시 잠금 유지·다음 동작 금지"}
        P25{"잔여 가용 슬롯 없음?<br/>점유·격리·예약 슬롯 모두 제외"}
        P26[/"해당 로봇 상자 교환 시작<br/>파일: fleet_manager.py<br/>Action: /robot_a 또는 /robot_b/exchange_crate<br/>ExchangeCrate.action; mission_id:string"/]
        P27{"다음 수확을 받을 A/B 준비 완료?"}
        P28["다른 READY 로봇으로 A↔B 전환<br/>파일: fleet_manager.py<br/>없으면 WAIT_CRATE, 제한 대기"]
        P29[/"다음 수확 준비 상태 송신<br/>파일: fleet_manager.py<br/>Topic: /farm/harvest_ready<br/>HarvestReady.msg; ready:bool, robot_id:string"/]
        P30(["다음 수확 사이클"])
        P31(["실패 기록 후 안전 복구 대기"])
        P33(["다음 수확 차단·운영 복구 대기"])
        P21 -- "Yes" --> P23 --> P32
        P32 -- "Yes" --> P24 --> P25
        P32 -- "No" --> P31
        P22 --> P23
        P4 -- "기한 초과, 실패 결과" --> P23
        P6 -- "기한 초과, 실패 결과" --> P23
        P13 -- "재시도 소진, 실패 결과" --> P23
        P25 -- "Yes" --> P26 --> P27
        P25 -- "No" --> P27
        P27 -- "No" --> P28 --> P27
        P28 -- "대기 기한 초과" --> P33
        P27 -- "Yes, 안전 재검증" --> P29 --> P30
    end
    classDef inputGreen fill:#dcfce7,stroke:#16a34a,color:#14532d
    classDef outputPurple fill:#ede9fe,stroke:#7c3aed,color:#1e1b4b
    classDef processBlue fill:#dbeafe,stroke:#2563eb,color:#1e3a8a
    classDef decisionYellow fill:#fef9c3,stroke:#ca8a04,color:#713f12
    classDef exceptionOrange fill:#ffedd5,stroke:#ea580c,color:#431407
    style P_IN fill:#f8fafc,stroke:#94a3b8
    style P_VAL fill:#f8fafc,stroke:#94a3b8
    style P_PROC fill:#f8fafc,stroke:#94a3b8
    style P_OUT fill:#f8fafc,stroke:#94a3b8
    class P1,P2,P16 inputGreen
    class P14,P23,P26,P29 outputPurple
    class P7,P10,P11,P15,P19,P20,P24 processBlue
    class P3,P5,P8,P12,P17,P21,P25,P27,P32 decisionYellow
    class P4,P6,P9,P13,P18,P22,P28,P31,P33 exceptionOrange
```

실행 실패 후에도 결과는 발행하지만 **결과 발행만으로 잠금을 풀지 않습니다**. `P32`에서 실제 암 이탈과 다음 동작의 안전 복구를 확인해야 잠금을 반환합니다. 파지·슬롯 상태가 불명확하면 안전 복구 대기로 보냅니다. 딸기를 떨어뜨렸거나 적재 여부가 불명확한 경우에도 슬롯을 무조건 `FREE`로 되돌리지 않습니다.

### 2.2 전방 A / 후방 B 상자 교환 및 복귀 / 재도킹

```mermaid
flowchart TD
    subgraph E_IN["1. 데이터 수신 및 요청 (Inbound)"]
        E0[/"교환 Goal 수신<br/>파일: transport_controller.py<br/>Action: /robot_a 또는 /robot_b/exchange_crate<br/>ExchangeCrate.action; mission_id, robot_id, crate_id:string"/]
        E1[/"로봇·암·도킹·컨베이어 상태 수신<br/>파일: safety_monitor.py<br/>RobotStatus.msg, DockingStatus.msg<br/>ConveyorStatus.msg; bool, float32, PoseStamped"/]
        E0 --> E1
    end
    subgraph E_VAL["2. 상태 검증 및 통신 예외 (Validation)"]
        E2{"상태 최신·암 이탈·주행 잠금 해제?<br/>로봇 정상·상자 고정?"}
        E3["정지·이동 금지·제한 대기<br/>파일: exception_handler.py<br/>MOTION_LOCKED / COMM_TIMEOUT"]
        E4["A는 전방 +X, B는 후방 -X 출구 선택<br/>파일: navigation_controller.py<br/>Graph A*; map 기준 PoseStamped"]
        E5{"이동 구간 예약·갱신 성공?<br/>파일: traffic_manager.py<br/>Service: ReservePath.srv"}
        E6["안전 위치 대기·재계획<br/>TRAFFIC_CONFLICT / PATH_BLOCKED<br/>기한 초과 시 최종 실패"]
        E1 --> E2
        E2 -- "No" --> E3
        E3 -- "복구 후" --> E1
        E2 -- "Yes" --> E4 --> E5
        E5 -- "No" --> E6
        E6 -- "기한 내 재시도" --> E4
    end
    subgraph E_PROC["3. 이동·상자 교환·복귀 (Processing)"]
        E7["스테이션 대기 위치로 이동<br/>파일: navigation_controller.py<br/>시뮬레이션: Nav2 NavigateToPose.action<br/>실기: MiR 어댑터의 미션 인터페이스"]
        E8{"스테이션 + 빈 상자 1개 예약 성공?<br/>파일: station_manager.py<br/>ReserveStation.srv / GetInventory.srv"}
        E9["지정 위치에서 제한 대기<br/>WAIT_STATION / EMPTY_CRATE_NONE<br/>빈 상자 없으면 찬 상자를 먼저 배출하지 않음"]
        E10["정지·도킹 접근 및 상대 오차 보정<br/>파일: docking_controller.py<br/>TF2 + 피드백 제어"]
        E11{"오차·정지·인터록 모두 만족?<br/>설계값: X/Y ±0.003 m<br/>yaw ±0.008727 rad"}
        E12{"재도킹 전제조건 정상?<br/>재시도 3회 미만·로봇/통신 정상<br/>상자 고정·벨트 정지·인계 미시작<br/>측정 최신·비상 정지 해제"}
        E13{"0.3 m 후퇴 경로 전체 확보?<br/>후퇴 구간 예약 및 센서 확인"}
        E14["장애물 해소 제한 대기<br/>파일: safety_monitor.py<br/>PATH_BLOCKED<br/>재시도 횟수는 소모하지 않음"]
        E15["재시도 증가 후 접근 반대로 0.3 m 이동<br/>파일: docking_controller.py<br/>TF2 + 충돌 검사; retry_count:uint8<br/>이동 중에도 안전 조건 지속 검사"]
        E16["찬 상자 배출 → 빈 상자 수령·고정<br/>파일: conveyor_controller.py<br/>Action: ControlConveyor.action<br/>UNLOAD_FULL → LOAD_EMPTY; 센서 단계 확인"]
        E17{"각 단계 인계 센서·상자 ID 정상?"}
        E18{"안전한 잼 복구 가능?<br/>부분 인계 상태 확인·최대 1회"}
        E19["벨트 정지 후 제한 역회전·재검증<br/>파일: conveyor_controller.py<br/>기존 제안: 최대 1초, 실험 전 기본 비활성"]
        E20{"빈 상자 존재·잠금·벨트 정지 확인?"}
        E21["도킹 해제·안전 구역 이탈 후 자원 반환<br/>파일: docking_controller.py, station_manager.py<br/>ReserveStation.srv; RELEASE"]
        E22[/"수확 로봇 최신 위치·복귀 슬롯 수신<br/>파일: formation_controller.py<br/>Topic: /harvest/odom + TF2<br/>nav_msgs/Odometry → PoseStamped"/]
        E23["A는 전방에서, B는 후방에서 복귀<br/>파일: formation_controller.py<br/>상대 목표 갱신 + 구간 예약<br/>수확 로봇과 복귀 접근 시간 조정"]
        E24{"대형 위치·정지·상자 고정·통신 정상?"}
        E25["제한 횟수 복귀 재계획<br/>RETURN_FAILED / TRAFFIC_CONFLICT"]
        E5 -- "Yes" --> E7 --> E8
        E8 -- "No" --> E9
        E9 -- "기한 내 재확인" --> E8
        E8 -- "Yes" --> E10 --> E11
        E11 -- "No" --> E12
        E12 -- "Yes" --> E13
        E13 -- "No" --> E14
        E14 -- "기한 내 전체 재검증" --> E12
        E13 -- "Yes" --> E15 --> E10
        E11 -- "Yes" --> E16 --> E17
        E17 -- "No" --> E18
        E18 -- "Yes" --> E19
        E19 -- "원장 기준 미완료 단계만 계속" --> E16
        E17 -- "Yes" --> E20
        E20 -- "Yes" --> E21 --> E22 --> E23 --> E24
        E24 -- "No" --> E25
        E25 -- "허용 횟수 내" --> E22
    end
    subgraph E_OUT["4. 피드백 및 결과 송신 (Outbound)"]
        E26[/"진행 상태·작업 이벤트 발행<br/>파일: transport_controller.py<br/>Action Feedback + /farm/task_status<br/>TaskStatus.msg; current_state:string, progress_ratio:float32"/]
        E27[/"READY 및 교환 성공 결과<br/>파일: transport_controller.py<br/>Action Result + /farm/exchange_result<br/>ExchangeResult.msg; success=true, new_crate_id:string"/]
        E28["안전 정지·부분 인계 상태 보존<br/>파일: exception_handler.py<br/>주행·벨트 금지, 필요한 자원 잠금 유지"]
        E29[/"실패·취소 결과 및 오류 발행<br/>ExchangeResult.msg, ErrorLog.msg<br/>success=false; status, error_code:string<br/>DB 영속 큐로 전달"/]
        E7 -. "이동 중" .-> E26
        E10 -. "도킹 중" .-> E26
        E16 -. "인계 중" .-> E26
        E23 -. "복귀 중" .-> E26
        E24 -- "Yes" --> E27
        E12 -- "No" --> E28
        E14 -- "대기 기한 초과" --> E28
        E18 -- "No 또는 복구 소진" --> E28
        E20 -- "No" --> E28
        E3 -- "기한 초과" --> E28
        E6 -- "기한 초과" --> E28
        E9 -- "기한 초과" --> E28
        E25 -- "횟수 소진" --> E28
        E28 --> E29
    end
    classDef inputGreen fill:#dcfce7,stroke:#16a34a,color:#14532d
    classDef outputPurple fill:#ede9fe,stroke:#7c3aed,color:#1e1b4b
    classDef processBlue fill:#dbeafe,stroke:#2563eb,color:#1e3a8a
    classDef decisionYellow fill:#fef9c3,stroke:#ca8a04,color:#713f12
    classDef exceptionOrange fill:#ffedd5,stroke:#ea580c,color:#431407
    class E0,E1,E22 inputGreen
    style E_IN fill:#f8fafc,stroke:#94a3b8
    style E_VAL fill:#f8fafc,stroke:#94a3b8
    style E_PROC fill:#f8fafc,stroke:#94a3b8
    style E_OUT fill:#f8fafc,stroke:#94a3b8
    class E26,E27,E29 outputPurple
    class E4,E7,E10,E15,E16,E21,E23 processBlue
    class E2,E5,E8,E11,E12,E13,E17,E18,E20,E24 decisionYellow
    class E3,E6,E9,E14,E19,E25,E28 exceptionOrange
```

`READY`는 단순히 빈 상자를 받았다는 뜻이 아니라 **복귀·대형·정지·고정까지 완료된 상태**입니다. 상자 교환 중인 로봇과 나머지 로봇의 수확은 병행할 수 있지만, 같은 구간·스테이션·로봇암 실행권은 공유 예약으로 보호합니다.

### 2.3 작업 결과 및 상태의 DB 저장

```mermaid
flowchart TD
    subgraph D_IN["1. 데이터 수신 및 요청 (Inbound)"]
        D0[/"생산자가 이벤트를 로컬 디스크에 먼저 기록<br/>파일: event_buffer.py<br/>형식: SQLite outbox; event_id:string + 직렬화 데이터<br/>Topic 송신은 저장 후 수행"/]
        D1[/"ROS 2 결과·상태·오류 수신<br/>파일: db_node.py<br/>PlaceResult.msg, ExchangeResult.msg, TaskStatus.msg<br/>RobotStatus.msg, CrateStatus.msg, ErrorLog.msg, CutDone.msg"/]
        D0 --> D1
    end
    subgraph D_VAL["2. 데이터 검증 및 통신 예외 (Validation)"]
        D2["수신 이벤트 영속 inbox 기록·파싱<br/>파일: event_buffer.py, data_validator.py<br/>SQLite + schema_version·ID·범위·상태 검사"]
        D3{"필수 항목·형식·의미 정상?"}
        D4["원문을 격리 큐에 보존<br/>파일: event_buffer.py<br/>INVALID_DATA_FORMAT / UNSUPPORTED_SCHEMA<br/>성공 ACK 금지, 오류 재귀 발행 금지"]
        D1 --> D2 --> D3
        D3 -- "No" --> D4
    end
    subgraph D_PROC["3. DB 처리 및 일관성 보장 (Processing)"]
        D5["중앙 DB Transaction 시작<br/>파일: db_manager.py<br/>schema.sql; PostgreSQL 설계안"]
        D6{"event_id가 이미 COMMIT되었나?"}
        D7["기존 결과·payload_hash 대조<br/>동일 재전송이면 변경하지 않음<br/>서로 다른 내용이면 충돌 격리"]
        D8{"이벤트 유형?"}
        D9["수확·적재 / 상자 교환 결과 저장<br/>harvest_results, exchange_missions<br/>관련 상자·슬롯·로봇 스냅샷 적용"]
        D10["로봇·상자·작업·오류·절단 상태 저장<br/>robots, crates, work_items, error_logs, harvest_logs<br/>버전 확인 후 스냅샷·절단 결과 적용"]
        D11["제약조건·수량·상태 전이 검사<br/>파일: data_validator.py, db_manager.py<br/>processed_events도 같은 Transaction에 기록"]
        D12{"COMMIT 성공?"}
        D13["ROLLBACK 또는 COMMIT 여부 재조회<br/>파일: db_manager.py<br/>연결·ACK 유실은 결과 불명으로 처리"]
        D14{"일시적 오류인가?"}
        D15["로컬 큐 유지·지수 백오프 재시도<br/>파일: event_buffer.py<br/>동일 event_id 사용; 로봇 동작은 재실행하지 않음"]
        D3 -- "Yes" --> D5 --> D6
        D6 -- "Yes" --> D7
        D6 -- "No" --> D8
        D8 -- "적재·교환" --> D9 --> D11
        D8 -- "상태·오류·절단" --> D10 --> D11
        D11 --> D12
        D12 -- "No 또는 불명" --> D13 --> D14
        D14 -- "Yes" --> D15 --> D5
        D14 -- "No, 의미·제약 오류" --> D4
        D7 -- "내용 충돌" --> D4
    end
    subgraph D_OUT["4. 피드백 및 결과 송신 (Outbound)"]
        D16[/"COMMIT 확인 후 저장 완료 ACK<br/>파일: db_node.py<br/>Topic: /db/save_result; SaveResult.msg<br/>event_id:string, saved=true"/]
        D17["생산자 outbox·수신 inbox 정리<br/>파일: event_buffer.py<br/>중앙 DB COMMIT 확인된 이벤트만 삭제"]
        D18[/"조회·모니터링 데이터 제공<br/>작업 성공 여부·품질·로봇 상태·상자 수량·오류<br/>조회 결과는 제어 명령으로 사용하지 않음"/]
        D19[/"격리 결과 ACK / 운영 검토 요청<br/>SaveResult.msg; saved=false, quarantined=true<br/>생산자도 원문을 격리 보존"/]
        D12 -- "Yes" --> D16
        D7 -- "동일 내용" --> D16
        D16 --> D17 --> D18
        D4 --> D19
    end
    classDef inputGreen fill:#dcfce7,stroke:#16a34a,color:#14532d
    classDef outputPurple fill:#ede9fe,stroke:#7c3aed,color:#1e1b4b
    classDef processBlue fill:#dbeafe,stroke:#2563eb,color:#1e3a8a
    classDef decisionYellow fill:#fef9c3,stroke:#ca8a04,color:#713f12
    classDef exceptionOrange fill:#ffedd5,stroke:#ea580c,color:#431407
    class D1 inputGreen
    style D_IN fill:#f8fafc,stroke:#94a3b8
    style D_VAL fill:#f8fafc,stroke:#94a3b8
    style D_PROC fill:#f8fafc,stroke:#94a3b8
    style D_OUT fill:#f8fafc,stroke:#94a3b8
    class D16,D18,D19 outputPurple
    class D0,D2,D5,D9,D10,D11,D17 processBlue
    class D3,D6,D8,D12,D14 decisionYellow
    class D4,D7,D13,D15 exceptionOrange
```

생산자 outbox와 수신 inbox를 모두 두는 이유는 DB 노드가 중단된 동안의 이벤트도 보존하기 위해서입니다. ROS 2의 `Reliable`만으로 프로세스 재시작 후 업무 이벤트 복구를 대체하지 않습니다. ACK가 유실되면 생산자는 **같은 이벤트만 재전송**합니다.

---

## 3. ROS 2 통신 인터페이스 요약표

`<r>`은 `robot_a` 또는 `robot_b`입니다. 아래 신규 메시지·채널·파일은 모두 **설계안/추가 제안**이며, 팀 기준 Action 2종은 이름과 스키마를 유지합니다. Topic 방향은 Publisher → Subscriber, Service·Action 방향은 Client → Server입니다.

### 3.1 상위 작업 및 상태 통신

| 구분 | 채널명 | 인터페이스 타입 | 통신 방향 | 호출 시점 및 역할 |
| :--- | :--- | :--- | :--- | :--- |
| Action / 팀 기준 | `/motion/harvest_stem` | `strawberry_msgs/action/HarvestStem` | `ros_main_node.py → strawberry_motion_node.py` | 접근·파지·절단까지; 적재 성공과 분리 |
| Action / 팀 기준 | `/motion/move_to_basket` | `strawberry_msgs/action/MoveBasket` | `place_controller.py → robot_control_adapter.py` | 기존 Motion 역할을 적재 조정기가 인계; 이송·개방·복귀 |
| Action | `/harvest/place_berry` | `strawberry_msgs/action/PlaceBerry` | `fleet_manager.py → place_controller.py` | 로봇·상자·예약 정보를 포함한 적재 조정 |
| Action | `/<r>/exchange_crate` | `strawberry_msgs/action/ExchangeCrate` | `fleet_manager.py → transport_controller.py` | 해당 A/B의 교환 및 복귀 전체 작업 |
| Topic | `/harvest/cut_done` | `strawberry_msgs/msg/CutDone` | `ros_main_node.py → fleet_manager.py, db_node.py` | 절단 성공 및 파지 인계 |
| Topic | `/<r>/status` | `strawberry_msgs/msg/RobotStatus` | `transport_controller.py → fleet_manager.py, safety_monitor.py, db_node.py` | 정지·잠금·암 이탈·현재 상태 |
| Topic | `/<r>/crate_status` | `strawberry_msgs/msg/CrateStatus` | `slot_manager.py → fleet_manager.py, db_node.py` | 상자 고정·점유·격리·가용 슬롯 |
| Topic | `/<r>/docking_status` | `strawberry_msgs/msg/DockingStatus` | `docking_controller.py → transport_controller.py, safety_monitor.py` | 도킹 오차 및 후퇴 경로 판정 |
| Topic | `/<r>/conveyor_status` | `strawberry_msgs/msg/ConveyorStatus` | `conveyor_controller.py → transport_controller.py, docking_controller.py` | 인계 센서·정지·잼·상자 잠금 |
| Topic | `/harvest/place_result` | `strawberry_msgs/msg/PlaceResult` | `place_controller.py → fleet_manager.py, ros_main_node.py, db_node.py` | 적재 최종 결과; Action Result와 동일 이벤트 |
| Topic | `/farm/exchange_result` | `strawberry_msgs/msg/ExchangeResult` | `transport_controller.py → fleet_manager.py, db_node.py` | 교환 최종 결과; Action Result와 동일 이벤트 |
| Topic | `/farm/task_status` | `strawberry_msgs/msg/TaskStatus` | 각 작업 조정기 `→ db_node.py` | 진행·대기·재시도·종료 상태 변경 이벤트 |
| Topic | `/farm/harvest_ready` | `strawberry_msgs/msg/HarvestReady` | `fleet_manager.py → ros_main_node.py` | 다음 수확 준비 상태; 절단 실행 명령이 아님 |
| Topic | `/farm/errors` | `strawberry_msgs/msg/ErrorLog` | `exception_handler.py → fleet_manager.py, db_node.py` | 발생·해결 오류 이벤트 |
| Topic | `/db/save_result` | `strawberry_msgs/msg/SaveResult` | `db_node.py → 각 생산자의 event_buffer.py` | 중앙 DB COMMIT 확인 또는 격리 ACK |

### 3.2 자원 예약 및 하위 제어

| 구분 | 채널명 | 인터페이스 타입 | 통신 방향 | 역할 |
| :--- | :--- | :--- | :--- | :--- |
| Service | `/<r>/set_motion_lock` | `strawberry_msgs/srv/SetMotionLock` | `fleet_manager.py → transport_controller.py` | 정지 확인·암 접근 중 주행 금지·안전 해제 |
| Service | `/farm/reserve_slot` | `strawberry_msgs/srv/ReserveSlot` | `fleet_manager.py, place_controller.py → slot_manager.py` | 슬롯 예약·갱신·점유 확정·해제 |
| Service | `/farm/reserve_path` | `strawberry_msgs/srv/ReservePath` | `transport_controller.py → traffic_manager.py` | 농로 구간 예약·갱신·반환 |
| Service | `/station/reserve` | `strawberry_msgs/srv/ReserveStation` | `transport_controller.py → station_manager.py` | 스테이션과 빈 상자 예약·갱신·반환 |
| Service | `/station/get_inventory` | `strawberry_msgs/srv/GetInventory` | `transport_controller.py → station_manager.py` | 예약되지 않은 빈 상자 재고 조회 |
| Action | `/<r>/control_conveyor` | `strawberry_msgs/action/ControlConveyor` | `transport_controller.py → conveyor_controller.py` | 찬 상자 배출·빈 상자 수령·안전한 잼 복구 |
| Action / 시뮬레이션 | `/<r>/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `navigation_controller.py → Nav2` | 전역 목표 주행. 실기 MiR 제어는 5절의 별도 어댑터 |
| Topic / 시뮬레이션 | `/<r>/cmd_vel` | `geometry_msgs/msg/Twist` | 속도 명령 중재기 `→ Isaac 주행 브리지` | `linear.x`(m/s), `angular.z`(rad/s); 단일 최종 명령원 |
| Topic | `/<r>/scan` | `sensor_msgs/msg/LaserScan` | 센서/Isaac 브리지 `→ safety_monitor.py` | 장애물·후퇴 이동체 외곽 전체의 충돌 검사 |
| Topic | `/harvest/odom`, `/<r>/odom` | `nav_msgs/msg/Odometry` | 주행 브리지 `→ formation_controller.py` | 대형 복귀의 위치·속도; TF로 좌표계 통일 |
| Topic | `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | TF 발행 노드 `→ 각 제어 노드` | 상자·로봇암·전역 좌표 변환 |

`ReleaseStation.srv`를 별도로 만들지 않고 `ReserveStation.operation=RELEASE`로 통합합니다. 상자 인계는 오래 걸리고 취소·진행 피드백이 필요하므로 기존 대화의 단순 Service 구상 대신 `ControlConveyor.action`을 제안합니다. Topic·Service·Action 선택의 기본 근거는 [ROS 2 공식 가이드](https://repo.test.ros2.org/en/humble/How-To-Guides/Topics-Services-Actions.html)입니다.

### 3.3 QoS·타임아웃·중복 요청 규칙

| 대상 | 제안 설정 / 동작 |
| :--- | :--- |
| 작업 결과·오류·작업 상태 | Reliable + Volatile + 유한 KeepLast; 디스크 outbox와 업무 ACK를 병행 |
| 로봇·상자 상태 | Reliable + Volatile; 상태 변화 시와 주기적 발행. 기동 시 최신 스냅샷 수신 전에는 `READY`로 판단하지 않음 |
| LaserScan / Odometry | 실제 센서 Publisher와 호환되는 SensorData QoS 사용; 별도 수신 시각으로 신선도 검사 |
| Service | Reliable + Volatile; `request_id`를 기준으로 같은 요청의 부수 효과 중복 실행 방지 |
| Action | Goal/Feedback/Result 사용; 서버의 수락과 작업 완료를 구분. 결과 불명 시 기존 Goal 상태를 조회하고 물리 동작을 새 Goal로 무조건 재실행하지 않음 |
| 로컬 감시 시간 | 통신·대기·후퇴·컨베이어·복귀 제한은 단조 시계 기준. 센서 stamp는 동일 시간축인지 함께 검사 |
| 시뮬레이션 시간 | `use_sim_time` 일치. 시뮬레이션 일시 정지·시간 역행은 실행 차단 및 상태 재동기화 |

QoS의 호환성, Service의 Volatile 권고, SensorData 설정은 [ROS 2 공식 QoS 문서 소스](https://raw.githubusercontent.com/ros2/ros2_documentation/humble/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)를 기준으로 합니다. 구체적인 주기·deadline·timeout은 7절의 미확정 파라미터로 관리합니다.

---

## 4. 커스텀 인터페이스 상세 명세 (`strawberry_msgs`)

파일은 `strawberry_msgs/msg/*.msg`, `srv/*.srv`, `action/*.action`에 둡니다. 아래 코드는 각 제목의 파일에 해당하는 정의이며, **4.3의 기존 Action 2종 외에는 신규 설계안**입니다. 의존 패키지는 `builtin_interfaces`, `geometry_msgs`, 기존 팀 서비스 재사용 시 `moveit_msgs`를 포함하고 `rosidl_default_generators`로 생성합니다.

### 4.1 Message (`.msg`)

#### ① `EventMeta.msg` — 공통 이벤트 식별자

```text
uint16 schema_version
string event_id
string session_id
string source_id
uint64 source_seq
builtin_interfaces/Time stamp
bool simulated_time
string task_id
string mission_id
```

`schema_version=1`, `event_id=UUID 문자열`을 사용합니다. 같은 이벤트를 재발행할 때 ID와 본문을 변경하지 않습니다. `source_seq`는 생산자별 디스크에 보존하는 증가 번호입니다. `stamp`는 ROS 시간이며 시뮬레이션에서는 UTC 시각으로 해석하지 않습니다. DB 수신 UTC 시각은 별도 저장합니다. 해당하지 않는 `task_id`·`mission_id`는 빈 문자열로 전송하고 DB에서는 NULL로 정규화합니다.

#### ② `CutDone.msg` — 절단 완료 인계

```text
strawberry_msgs/EventMeta meta
string berry_id
geometry_msgs/PoseStamped tcp_pose
bool cut_confirmed
bool gripper_holding
```

`cut_confirmed && gripper_holding`일 때만 적재 진입을 허용합니다. `tcp_pose`는 측정 시각과 `frame_id`가 필요합니다. `HarvestStem.Result`에 파지 센서나 TCP가 없으므로 Main이 로봇 상태를 조회·확인하여 보완합니다. 확인할 수 없으면 성공으로 추정하지 않습니다.

#### ③ `RobotStatus.msg` — 로봇 상태

```text
strawberry_msgs/EventMeta meta
string robot_id
string robot_type
string formation_position
string state
geometry_msgs/PoseStamped pose
geometry_msgs/Twist twist
bool stopped
bool motion_locked
string lock_owner
bool arm_clear
bool healthy
bool comm_ok
string active_crate_id
uint64 state_version
```

`robot_id`는 `robot_a` / `robot_b`, `formation_position`은 `FRONT` / `REAR`입니다. `stopped`는 속도 명령 0이 아니라 실제 속도·정지 유지시간으로 판정합니다. `arm_clear`는 검증된 암 구역 판정을 집계한 값이며, 오래된 `true`는 사용할 수 없습니다. `state_version`은 로봇별 영속 증가값입니다.

| `state` | 의미 | 적재 가능 |
| :--- | :--- | :--- |
| `READY` | 대형 복귀·정지·상자 고정 완료 | 추가 안전 조건 만족 시 가능 |
| `FOLLOW` | 수확 로봇과 대형 유지 주행 | 불가 |
| `LOADING` | 예약된 딸기 적재 중 | 다른 적재 진입 불가 |
| `FULL` | 가용 슬롯 없음, 교환 필요 | 불가 |
| `GO_STATION`, `WAIT_STATION` | 스테이션 이동 / 대기 | 불가 |
| `DOCK`, `TRANSFER`, `UNDOCK` | 도킹 / 상자 인계 / 도킹 해제 | 불가 |
| `RETURN` | 수확 로봇으로 복귀 중 | 불가 |
| `ERROR` | 안전 정지 또는 복구 필요 | 불가 |

#### ④ `CrateStatus.msg` — 상자 상태 및 슬롯 수량

```text
strawberry_msgs/EventMeta meta
string crate_id
string robot_id
string status
uint16 capacity
uint16 loaded_count
uint16 damaged_count
uint16 reserved_count
uint16 quarantined_count
uint16 remaining_slots
bool is_locked
uint64 state_version
```

`loaded_count`는 상자 내부 점유가 확인된 슬롯 수이며 손상 딸기도 포함합니다. `quarantined_count`는 점유 불명으로 사용 금지한 슬롯 수입니다. 다음 관계를 지킵니다.

```text
remaining_slots = capacity - loaded_count - reserved_count - quarantined_count
0 <= damaged_count <= loaded_count
loaded_count + reserved_count + quarantined_count <= capacity
```

`status`는 `EMPTY`, `ACTIVE`, `FULL`, `AT_STATION`, `QUARANTINED` 중 하나입니다. 수량은 `slot_manager.py`만 변경합니다. 이 메시지를 수신한 DB 노드는 작업 결과에 따라 `loaded_count += 1`을 별도로 실행하지 않습니다.

#### ⑤ `DockingStatus.msg` — 도킹 및 재도킹 판정 입력

```text
strawberry_msgs/EventMeta meta
string robot_id
string station_id
float32 error_x_m
float32 error_y_m
float32 error_yaw_rad
bool measurement_valid
bool rear_clear
float32 checked_retreat_distance_m
bool retreat_path_reserved
bool estop_active
bool docked
```

오차는 도킹 목표 좌표계의 부호 있는 값입니다. `rear_clear`는 접근 반대 방향의 이동체 전체 외곽과 여유 공간을 검사한 결과입니다. 단일 LiDAR 광선이 비었다는 뜻이 아닙니다. `checked_retreat_distance_m`가 요청 후퇴 거리보다 짧으면 후퇴를 허용하지 않습니다.

`error_yaw_rad`는 목표와 현재 자세의 차이를 `[-π, π]`로 정규화한 값이며, 임계값 비교 전 모든 오차의 유한성과 좌표계 일치를 검사합니다.

#### ⑥ `ConveyorStatus.msg` — 상자 인계 센서

```text
strawberry_msgs/EventMeta meta
string robot_id
string station_id
bool stopped
bool transfer_in_progress
bool jam_detected
bool full_crate_on_robot
bool full_crate_received_at_station
bool empty_crate_on_robot
bool crate_locked
string sensed_crate_id
string transfer_phase
```

`transfer_phase`는 `IDLE`, `UNLOADING`, `FULL_RECEIVED`, `LOADING_EMPTY`, `EMPTY_LOCKED`, `FAULT`입니다. 상자가 양쪽에 걸쳐 있거나 센서 조합이 모순되면 인계 완료로 처리하지 않습니다.

#### ⑦ `PlaceResult.msg` — 최종 적재 결과

```text
strawberry_msgs/EventMeta meta
string berry_id
string robot_id
string crate_id
int32 slot_index
bool success
string status
string error_code
bool inside_crate
bool inside_known
string quality_status
bool drop_height_valid
float32 drop_height_m
bool contact_force_valid
float32 contact_force_n
bool arm_clear
string slot_state
float32 duration_sec
bool crate_snapshot_valid
strawberry_msgs/CrateStatus crate_after
```

| 필드 | 의미 및 검증 |
| :--- | :--- |
| `success` | 적재 모션 완료 + `inside_known && inside_crate` + 안전 복귀·`arm_clear` 확인. **손상 여부와 구분** |
| `status` | `SUCCESS`, `FAILED`, `CANCELLED`; ROS Action 종료 상태와 일치 |
| `quality_status` | `OK`, `DAMAGED`, `UNKNOWN`; 손상 기준 미확정·측정 불가이면 `UNKNOWN` |
| `slot_index` | 예약 전 실패는 `-1`; 정상 슬롯은 `0 <= index < capacity` |
| `slot_state` | `FREE`, `OCCUPIED`, `QUARANTINED`, `NOT_RESERVED`; 놓침 확인 후에도 재확인 없이는 `FREE`로 만들지 않음 |
| `crate_after` | 슬롯 처리 완료 후의 권위 있는 상자 스냅샷. 유효한 경우 결과·슬롯·수량을 한 DB 트랜잭션에 반영 |
| 측정 유효성 | 유효 플래그가 false인 수치는 DB NULL. 0을 실제 측정값으로 오인하지 않음 |

`success=true, quality_status="DAMAGED"`는 **물리적 적재 성공·품질 손상**을 뜻합니다. 해당 경우 슬롯 점유와 손상 수량을 기록하고 `BERRY_DAMAGED` 오류/품질 이벤트를 남깁니다. 손상 판정 목표치와 품질을 반영한 종합 수확 성공률의 정의는 추후 확정합니다.

#### ⑧ `ExchangeResult.msg` — 최종 교환 결과

```text
strawberry_msgs/EventMeta meta
string robot_id
string formation_position
int8 exit_direction
string crate_id
string new_crate_id
string station_id
bool success
string status
string error_code
float32 duration_sec
float32 travel_distance_m
uint8 retry_count
bool docking_measurement_valid
float32 docking_error_x_m
float32 docking_error_y_m
float32 docking_error_yaw_rad
string final_transfer_phase
bool robot_snapshot_valid
strawberry_msgs/RobotStatus robot_after
strawberry_msgs/CrateStatus[] crates_after
```

`success=true`는 빈 상자 장착뿐 아니라 복귀·정지·대형 복구까지 성공한 경우입니다. 실패 시 `new_crate_id`가 빈 문자열일 수 있고 `final_transfer_phase`로 부분 인계를 구분합니다. `crates_after`는 구 상자·신 상자 중 확인된 0~2개 스냅샷입니다. 새 상자를 받았어도 복귀에 실패하면 교환 작업은 `FAILED`이며 실물 상자 상태는 그대로 기록합니다.

#### ⑨ `TaskStatus.msg` — 진행·대기·재시도 상태

```text
strawberry_msgs/EventMeta meta
string work_id
string work_type
string robot_id
string status
string current_stage
float32 progress_ratio
uint16 attempt_count
uint64 state_version
string error_code
```

`work_type`은 `PLACE` / `EXCHANGE`, `work_id`는 각각 `task_id` / `mission_id`입니다. `status`는 `PENDING`, `IN_PROGRESS`, `WAITING`, `RETRYING`, `SUCCESS`, `FAILED`, `CANCELLED`입니다. `progress_ratio`는 0.0~1.0의 단계 진행률이며 작업 성공 판정값으로 사용하지 않습니다. 최종 상태 이후 지연 도착한 진행 상태로 되돌리지 않습니다.

#### ⑩ `ErrorLog.msg` — 발생 및 해결 이벤트

```text
strawberry_msgs/EventMeta meta
string error_id
string robot_id
string error_code
string severity
string description
bool resolved
```

`severity`는 `INFO`, `WARN`, `ERROR`, `FATAL`입니다. 같은 오류의 해결 시 `error_id`는 유지하고 **새 event_id**를 발급합니다. 진단 JSON 등의 대용량 원문은 ROS 메시지에 무제한 적재하지 않고 로컬 격리 로그와 연결합니다.

#### ⑪ `HarvestReady.msg` — 다음 수확 준비 상태

```text
strawberry_msgs/EventMeta meta
bool ready
string robot_id
string reason
float32 valid_for_sec
```

수신 시각부터 유효기간을 검사하고, 만료·통신 상실 시 `ready=false`로 취급합니다. Main은 실제 다음 사이클을 시작하기 직전에 상태·실행권을 재확인합니다. **추가 제안**으로 절단 직전까지 슬롯을 미리 예약하면, 절단 후 빈 슬롯을 기다리는 상황을 줄일 수 있습니다.

#### ⑫ `SaveResult.msg` — 업무 저장 ACK

```text
string event_id
bool saved
bool duplicate
bool quarantined
string error_code
builtin_interfaces/Time committed_at
```

`saved=true`는 중앙 DB COMMIT이 확인된 경우만 허용합니다. `duplicate=true`도 본문 동일성과 기존 COMMIT 확인이 필요합니다. `quarantined=true`이면 생산자도 원문을 격리 보존하고 자동 재전송을 중단합니다. DB 노드가 발행하는 이 ACK는 다시 DB 저장 이벤트로 구독하지 않습니다.

#### ⑬ `ResourceGrant.msg` — 예약 권한

```text
string token
string owner_id
string resource_id
float32 lease_remaining_sec
uint64 resource_version
```

토큰은 예약 서버가 생성하며 클라이언트가 임의로 만들지 않습니다. 잔여 시간은 참고값이며 최종 유효성은 서버가 판정합니다. 재시작 후 토큰을 재사용하려면 자원 상태·실물 상태를 먼저 재조정합니다.

### 4.2 Service (`.srv`)

모든 요청은 `request_id`로 멱등 처리합니다. 같은 ID로 다른 본문을 보내면 거절합니다. 응답 유실 시 같은 요청을 재조회·재시도할 수 있으나, 다른 ID를 발급해 이미 수행된 동작을 반복하지 않습니다.

#### ① `SetMotionLock.srv`

```text
# Request
string request_id
string robot_id
string owner_id
bool lock
string token
---
# Response
bool success
bool motion_locked
string token
string error_code
```

획득은 `lock=true, token=""`, 해제는 `lock=false`와 반환받은 소유 토큰을 사용합니다. 획득 응답은 실제 정지·주행 명령 차단이 완료된 후 반환합니다. 해제 요청은 최신 암 이탈 확인을 다시 검사합니다. 소유자 소실 시에도 자동으로 풀지 않으며 복구 절차가 필요합니다.

#### ② `ReserveSlot.srv`

```text
# Request
uint8 RESERVE=0
uint8 RENEW=1
uint8 COMMIT=2
uint8 RELEASE=3
uint8 operation
string request_id
string task_id
string robot_id
string crate_id
string motion_lock_token
string reservation_token
int32 requested_slot_index
float32 requested_lease_sec
string final_slot_state
string berry_id
string quality_status
---
# Response
bool success
string error_code
strawberry_msgs/ResourceGrant grant
int32 slot_index
geometry_msgs/PoseStamped slot_pose
strawberry_msgs/CrateStatus crate_after
```

`requested_slot_index=-1`은 빈 슬롯 자동 선택입니다. `COMMIT`은 `OCCUPIED` 또는 `QUARANTINED`로 확정하며, 같은 작업·토큰의 반복 확정은 수량을 다시 증가시키지 않습니다. `RELEASE`는 실제 미사용이 확인된 예약 슬롯에만 허용합니다. 개방 후 위치가 불명확하거나 COMMIT 응답이 유실되면 조회·재조정 없이 해제하지 않습니다. `slot_pose`는 상자 좌표계 기준이며 실행 시각의 TF로 변환합니다.

#### ③ `ReservePath.srv`

```text
# Request
uint8 RESERVE=0
uint8 RENEW=1
uint8 RELEASE=2
uint8 operation
string request_id
string mission_id
string robot_id
string[] segment_ids
string reservation_token
float32 requested_lease_sec
---
# Response
bool success
string error_code
strawberry_msgs/ResourceGrant grant
```

필요 구간을 정해진 순서로 예약하고, 부분 획득 실패 시 진입하지 않은 구간은 반환합니다. 이미 점유 중인 구간은 로봇 이탈 확인 전 다른 로봇에 재할당하지 않습니다. 예약 불가 시 통로 안을 막지 않는 지정 위치에서 대기합니다.

#### ④ `ReserveStation.srv`

```text
# Request
uint8 RESERVE=0
uint8 RENEW=1
uint8 RELEASE=2
uint8 operation
string request_id
string mission_id
string robot_id
string station_id
string reservation_token
bool require_empty_crate
float32 requested_lease_sec
---
# Response
bool success
string error_code
strawberry_msgs/ResourceGrant grant
string reserved_empty_crate_id
```

`RESERVE` 시 스테이션과 빈 상자 1개를 함께 확보합니다. `RELEASE`는 로봇·상자가 인계 경계와 도킹 구역을 벗어난 후 수행합니다. 빈 상자를 실제 수령했는지는 재고 조회가 아니라 인계 센서·ID·고정 상태로 판정합니다.

#### ⑤ `GetInventory.srv`

```text
# Request
string station_id
---
# Response
bool success
uint16 empty_crate_count
uint16 available_empty_crate_count
builtin_interfaces/Time stamp
string error_code
```

`empty_crate_count`는 전체 재고, `available_empty_crate_count`는 다른 작업 예약을 제외한 재고입니다. 조회 성공만으로 상자 소유권을 확보하지 않습니다.

기존 팀 서비스 `GetStemPose.srv`, `PlanApproach.srv`, `CheckStemBBox.srv`, `GripCutShake.srv`는 상위 수확 파이프라인의 기준 계약을 재사용합니다. 이 적재 모듈에서 이름·필드를 변경하지 않습니다. 줄기 재접근 3회·털기 재시도 2회는 **재도킹 횟수와 별개 카운터**입니다.

### 4.3 Action (`.action`)

#### ① `HarvestStem.action` — 팀 기준 원본 유지

```text
# Goal
string berry_id
geometry_msgs/PoseStamped target_pose_base
float64[] backup_joints
uint8 max_reapproach_retries
uint8 max_shake_retries
---
# Result
bool success
string fail_reason
uint8 reapproach_count
uint8 shake_retry_count
float32 elapsed_sec
---
# Feedback
string current_stage
float32 bbox_offset_error
```

`success`는 절단 결과입니다. 이 Result에는 `task_id`, 파지 유지, 적재 위치가 없으므로 Main이 `berry_id`와 현재 실행 컨텍스트를 연결합니다. 실패·취소 시 `CutDone`을 발행하지 않습니다.

#### ② `MoveBasket.action` — 팀 기준 원본 유지

```text
# Goal
uint8 basket_slot
bool release_gripper
---
# Result
bool success
string message
---
# Feedback
float32 progress_ratio
```

`release_gripper=true`일 때만 실제 투하를 수행합니다. 개방 없이 이동만 성공한 경우 상위 적재 성공으로 처리하지 않습니다. 이 계약만으로는 A/B·상자·Pose·예약을 표현할 수 없으므로 1.4절의 어댑터가 필요합니다. **같은 Action 이름을 적재 로봇 주행이나 상자 운송에 사용하지 않습니다.**

#### ③ `PlaceBerry.action` — 적재 상위 조정기 제안

```text
# Goal
string session_id
string task_id
string berry_id
string robot_id
string crate_id
int32 slot_index
geometry_msgs/PoseStamped slot_pose
string motion_lock_token
string reservation_token
bool release_gripper
---
# Result
strawberry_msgs/PlaceResult result
---
# Feedback
string current_stage
float32 progress_ratio
geometry_msgs/PoseStamped current_tcp_pose
```

Goal 수락 전에 절단 인계, 잠금·예약 소유권, 상자 ID, 슬롯 범위, TF 및 암 실행권을 검사합니다. `slot_pose`가 예약 서버의 슬롯과 다르면 거절합니다. 단계는 `RETREATING`, `PLANNING`, `ABOVE_CRATE`, `LOWERING`, `RELEASING`, `VERIFYING`, `RETURNING_HOME`입니다. 개방 이후에는 같은 `task_id`로 투하를 재실행하지 않습니다.

#### ④ `ExchangeCrate.action` — A/B 공통 교환 제안

```text
# Goal
string session_id
string mission_id
string robot_id
string crate_id
string lane_id
string station_id
string formation_position
int8 exit_direction
---
# Result
strawberry_msgs/ExchangeResult result
---
# Feedback
string current_state
geometry_msgs/PoseStamped current_pose
float32 progress_ratio
uint8 retry_count
```

A/B의 코드 경로를 복제하지 않고 파라미터로 구분합니다. 서버 설정의 전후 역할과 Goal의 `formation_position`·`exit_direction`이 다르면 거절합니다. 이전 대화의 `progress_percent` 대신 0~1인 `progress_ratio`로 통일한 **명시적 수정 제안**입니다.

#### ⑤ `ControlConveyor.action` — 인계 및 제한 복구 제안

```text
# Goal
uint8 UNLOAD_FULL=0
uint8 LOAD_EMPTY=1
uint8 RECOVER_ONCE=2
uint8 operation
string command_id
string mission_id
string robot_id
string station_id
string station_token
string crate_id
float32 timeout_sec
---
# Result
bool success
string error_code
strawberry_msgs/ConveyorStatus final_status
---
# Feedback
string current_phase
float32 progress_ratio
strawberry_msgs/ConveyorStatus sensors
```

Goal 수락은 벨트 완료가 아닙니다. 상위 조정기는 `UNLOAD_FULL`의 센서 완료 후 `LOAD_EMPTY`를 요청합니다. 서버가 로봇 벨트·스테이션 벨트·상자 잠금을 순서 제어하고, 같은 `command_id`의 이미 완료한 인계 명령을 재실행하지 않습니다. `RECOVER_ONCE`는 안전 조건과 최대 1회 사용 이력을 검사하며 기본 비활성입니다.

### 4.4 공통 Action 종료 및 재시작 규칙

| 상황 | ROS Action 상태 | 결과 데이터 및 후속 동작 |
| :--- | :--- | :--- |
| 진입 조건 불만족 | Goal 거절 | 물리 동작 없음; 별도 오류/작업 상태 기록 |
| 정상 완료 | `SUCCEEDED` | `success=true`, `status="SUCCESS"` |
| 실행 중 최종 실패 | `ABORTED` | `success=false`, `status="FAILED"`, 오류 코드와 실물 상태 보존 |
| 사용자·상위 취소 수락 | 안전 정지 완료 후 `CANCELED` | `success=false`, `status="CANCELLED"`; 투하·부분 인계 후에는 롤백을 가정하지 않음 |
| 결과 응답 유실 | 아직 확정하지 않음 | 기존 Goal 및 작업 원장을 조회; 새 투하·상자 인계를 자동 시작하지 않음 |
| 프로세스 재시작 | 실행 차단 후 재조정 | 영속 작업 원장, 센서, 슬롯·상자 ID, 기존 Goal 상태 확인 후 재개 또는 수동 복구 |

Action Result와 결과 Topic은 **같은 최종 결과 객체 및 event_id**를 사용합니다. DB는 결과 Topic을 한 번만 업무 이벤트로 처리하며, Action 피드백을 별도 경로로 중복 저장하지 않습니다. `TaskStatus`는 상태 전환 시 별도 이벤트로 기록합니다.

---

## 5. 로봇 제어 인터페이스 양식

### 5.1 두산 M0609 + MoveIt 2

| 제어 단계 | 담당 파일 | 인터페이스 유형 / 타입 | 주요 필드 및 확인 사항 |
| :--- | :--- | :--- | :--- |
| 슬롯 접근 경로 생성 | `motion_planner.py` | Action / `moveit_msgs/action/MoveGroup` | 목표 Pose·PlanningScene·상자/로봇 충돌 형상; A/B 각각 IK 확인 |
| 절단 지점 후퇴·마지막 하강 | `robot_control_adapter.py` | MoveIt Cartesian Path 또는 Pilz LIN, 실기 매핑 시 `dsr_msgs2/srv/MoveLine` | `pos[6]`, `vel[2]`, `acc[2]`, `ref`, `mode`; 경로 생성과 실행을 구분 |
| 관절 경로 실행 | `robot_control_adapter.py` | Action / `control_msgs/action/FollowJointTrajectory` | `trajectory.joint_names`, `points[].positions`, `velocities`, `time_from_start` |
| 안전 자세 복귀 | `robot_control_adapter.py` | 동일 궤적 실행기 또는 `dsr_msgs2/srv/MoveJoint` | `pos[6]`, `vel`, `acc`; 측정 관절값·TCP로 완료 확인 |
| 그리퍼 개방 | `gripper_controller.py` | Service / `dsr_msgs2/srv/SetToolDigitalOutput` | 팀 문서의 `index`, `value`; 실제 설치 인터페이스와 I/O 배선표 대조 필요 |
| 물리 적재·손상 관측 | `damage_monitor.py` | Isaac Physics API 또는 실물 센서 어댑터 | 상자 내부 Pose, 낙하 높이, 접촉력; 측정 유효 플래그 포함 |

**명령원 단일화**: 같은 시점에 MoveIt 궤적과 두산 직접 모션 서비스를 함께 실행하지 않습니다. 설치된 제어 구성에 따라 하나의 실행 경로를 선택하고, `HarvestStem`·`MoveBasket`·안전 복귀 모두 같은 실행권을 거칩니다. 실제 컨트롤러 Action 경로는 설치 설정에서 확인하며 문서의 타입명만으로 고정하지 않습니다.

**단위·회전 변환**: ROS Pose는 `m`와 quaternion, JointTrajectory는 `rad`를 사용합니다. 두산 Humble 인터페이스에서 `MoveJoint.pos`는 `degree`, `MoveLine.vel`은 `[mm/s, deg/s]`이므로 드라이버 어댑터에서 변환해야 합니다. [공식 MoveJoint 정의](https://raw.githubusercontent.com/DoosanRobotics/doosan-robot2/humble/dsr_msgs2/srv/motion/MoveJoint.srv), [공식 MoveLine 정의](https://github.com/DoosanRobotics/doosan-robot2/blob/humble/dsr_msgs2/srv/motion/MoveLine.srv)

`MoveLine.pos`의 3개 자세값은 설치 드라이버가 요구하는 회전 표현으로 변환하며 quaternion의 성분을 그대로 복사하지 않습니다. 문서/브랜치에 따라 필드 표기가 다를 수 있으므로 실기 연결 전 `ros2 interface show`로 설치 타입을 확인합니다. 그리퍼 개방 I/O 번호와 극성은 **추후 확정**이며 팀 문서의 절단 I/O를 추측해 재사용하지 않습니다.

### 5.2 MiR250 및 시뮬레이션 이동 제어

MiR250은 기존 대화의 장비 가정입니다. 첨부 팀 명세서는 M0609를 기준으로 하므로 **A/B 실제 이동 플랫폼과 MiR 소프트웨어 버전은 팀 확인 대상**입니다.

| 환경 / 기능 | 인터페이스 / 담당 파일 | Payload 및 완료 판정 |
| :--- | :--- | :--- |
| Isaac Sim + Nav2 목표 주행 | `nav2_msgs/action/NavigateToPose` / `navigation_controller.py` | `pose:PoseStamped`, `behavior_tree:string`; Goal 도착 결과 + 실제 정지 확인 |
| 시뮬레이션 도킹 속도 보정 | `geometry_msgs/msg/Twist` / `docking_controller.py` | `linear.x`, `angular.z`; 속도 중재기에서 Nav2와 도킹 명령 중 하나만 선택 |
| 실기 MiR 목표 이동 | **장비 버전별 REST/미션 어댑터 제안** / `mir_adapter.py` | 내부 입력 `mission_id`, `goal_pose`, `route_token`; 공급사 지원 명령으로 변환 |
| 실기 상태·정지·취소 | MiR 어댑터 / `mir_adapter.py` | 미션 상태·현재 Pose·오류·정지 확인을 공통 `RobotStatus`로 변환 |
| 대형 복귀 | 공통 목표 주행 어댑터 / `formation_controller.py` | 최신 수확 로봇 Pose와 FRONT/REAR 상대 오프셋으로 목표 재계산 |

`NavigateToPose`의 Goal·Feedback 구조는 [Nav2 Humble 공식 Action 정의](https://raw.githubusercontent.com/ros-navigation/navigation2/humble/nav2_msgs/action/NavigateToPose.action)를 기준으로 하며, 적용 ROS 배포판은 별도로 고정해야 합니다. Jazzy 등 다른 배포판의 필드와 혼용하지 않습니다.

실기 MiR이 이 문서의 `/<r>/cmd_vel`을 기본 지원한다고 가정하지 않습니다. REST URL, 인증 방식, 실제 미션 생성·중지 Payload, 공급사 도킹 기능 지원 여부는 **미확정**입니다. 공급사 API 버전을 확보한 뒤 어댑터만 확정하며, 확인 전 이 표를 실행 가능한 MiR API 계약으로 사용하지 않습니다.

### 5.3 듀얼 컨베이어·잠금 제어

| 단계 | 로봇 측 / 스테이션 측 | 필수 인터록 / 센서 |
| :--- | :--- | :--- |
| 도킹 완료 | 벨트 정지 / 벨트 정지 | 오차 이내, 정지, 도킹 권한·상대 정렬, 암 이탈, 상자 고정 |
| 찬 상자 배출 | OUT / IN | 인계 지지·가이드 준비 확인 후 상자 잠금 해제, 양측 벨트 동기화 |
| 찬 상자 수신 확인 | 정지 / 정지 | 로봇 측 부재 + 스테이션 측 수신 + 상자 ID 일치 |
| 빈 상자 수령 | IN / OUT | 예약된 빈 상자 ID, 이송 경계 안전, 앞 단계 완료 |
| 고정·종료 | 정지·상자 고정 / 정지 | 빈 상자 존재, 잠금 센서, ID 일치, 인계 영역 비움 |

I/O 번호·모터 속도·센서 종류·PLC/드라이버 프로토콜은 **추후 확정**입니다. 하드웨어 신호는 `conveyor_controller.py`가 `ConveyorStatus.msg`로 정규화하며, 상위 노드는 제조사별 비트 주소를 직접 다루지 않습니다.

---

## 6. DB 적재 데이터 스키마

중앙 DB는 **PostgreSQL 제안**, 송수신 영속 큐는 **SQLite 제안**입니다. 다음 SQL은 `schema.sql`에 대응하는 **신규 DB용 기준안**이며 기존 팀 DB에 바로 적용하는 마이그레이션이 아닙니다. 기존 `harvest_logs`의 컬럼을 보존하고 적재·품질 연동 필드를 추가했습니다. DB 엔진·배포·보존 기간은 추후 확정합니다.

### 6.1 테이블 구성 및 메시지 매핑

| 테이블 | 주요 키 / 데이터 타입 | 입력 및 책임 |
| :--- | :--- | :--- |
| `processed_events` | `event_id VARCHAR PK`, `source_seq BIGINT`, `payload JSONB`, `payload_hash CHAR(64)` | 모든 영속 이벤트의 중복 방지·원문 보존. 업무 데이터와 같은 트랜잭션에서 COMMIT |
| `robots` | `robot_id VARCHAR PK`, `pose JSONB`, `state_version BIGINT` | `RobotStatus`; 실시간 최신 상태의 DB 사본 |
| `crates` | `crate_id VARCHAR PK`, `robot_id FK/NULL`, 수량 `INTEGER`, 고정 `BOOLEAN` | `CrateStatus`; 구 상자·새 상자·장착 관계 |
| `work_items` | `work_id VARCHAR PK`, `work_type VARCHAR`, `success BOOLEAN/NULL` | `TaskStatus` 및 최종 결과; 진행·대기·재시도·종료 상태 |
| `harvest_logs` | `berry_id VARCHAR PK`, 좌표 `JSONB`, 관절 `DOUBLE PRECISION[6]` | 팀 기준의 접근·절단 백업 및 최종 수확 결과 |
| `harvest_results` | `task_id VARCHAR PK`, `berry_id/robot_id/crate_id FK`, `slot_index INTEGER/NULL` | `PlaceResult`; 물리적 적재 성공·상자 내부·손상·오류 |
| `crate_slots` | `(crate_id, slot_index) PK`, `slot_state VARCHAR`, `task_id FK` | 최종 적재 결과의 슬롯 사본. 실제 예약 원장은 `slot_manager.py`가 영속 관리 |
| `exchange_missions` | `mission_id VARCHAR PK`, 구·신 상자 `FK/NULL`, `retry_count INTEGER` | `ExchangeResult`; 교환·도킹 오차·복귀 결과·부분 인계 |
| `error_logs` | `error_id VARCHAR PK`, `error_code VARCHAR`, `resolved BOOLEAN` | `ErrorLog`; 같은 오류의 발생·해결 이력 연결 |

### 6.2 SQL 정의 (`schema.sql` 대응)

```sql
CREATE TABLE processed_events (
    event_id VARCHAR(64) PRIMARY KEY,
    schema_version INTEGER NOT NULL CHECK (schema_version = 1),
    event_type VARCHAR(64) NOT NULL,
    session_id VARCHAR(64) NOT NULL,
    source_id VARCHAR(128) NOT NULL,
    source_seq BIGINT NOT NULL CHECK (source_seq >= 0),
    event_stamp_ns BIGINT NOT NULL,
    simulated_time BOOLEAN NOT NULL,
    task_id VARCHAR(64),
    mission_id VARCHAR(64),
    payload_hash CHAR(64) NOT NULL,
    payload JSONB NOT NULL,
    received_at TIMESTAMPTZ NOT NULL DEFAULT CURRENT_TIMESTAMP,
    processed_at TIMESTAMPTZ NOT NULL DEFAULT CURRENT_TIMESTAMP,
    UNIQUE (source_id, source_seq)
);

CREATE TABLE robots (
    robot_id VARCHAR(64) PRIMARY KEY,
    robot_type VARCHAR(64),
    formation_position VARCHAR(8)
        CHECK (formation_position IN ('FRONT', 'REAR')),
    state VARCHAR(32) NOT NULL DEFAULT 'ERROR',
    pose JSONB,
    twist JSONB,
    stopped BOOLEAN NOT NULL DEFAULT FALSE,
    motion_locked BOOLEAN NOT NULL DEFAULT TRUE,
    lock_owner VARCHAR(64),
    arm_clear BOOLEAN NOT NULL DEFAULT FALSE,
    healthy BOOLEAN NOT NULL DEFAULT FALSE,
    comm_ok BOOLEAN NOT NULL DEFAULT FALSE,
    active_crate_id VARCHAR(64),
    state_version BIGINT NOT NULL DEFAULT -1,
    updated_at TIMESTAMPTZ NOT NULL DEFAULT CURRENT_TIMESTAMP
);

CREATE TABLE crates (
    crate_id VARCHAR(64) PRIMARY KEY,
    robot_id VARCHAR(64) REFERENCES robots(robot_id),
    status VARCHAR(32) NOT NULL,
    capacity INTEGER NOT NULL CHECK (capacity BETWEEN 1 AND 65535),
    loaded_count INTEGER NOT NULL DEFAULT 0 CHECK (loaded_count >= 0),
    damaged_count INTEGER NOT NULL DEFAULT 0 CHECK (damaged_count >= 0),
    reserved_count INTEGER NOT NULL DEFAULT 0 CHECK (reserved_count >= 0),
    quarantined_count INTEGER NOT NULL DEFAULT 0 CHECK (quarantined_count >= 0),
    remaining_slots INTEGER NOT NULL CHECK (remaining_slots >= 0),
    is_locked BOOLEAN NOT NULL DEFAULT FALSE,
    state_version BIGINT NOT NULL DEFAULT -1,
    updated_at TIMESTAMPTZ NOT NULL DEFAULT CURRENT_TIMESTAMP,
    CHECK (damaged_count <= loaded_count),
    CHECK (loaded_count + reserved_count + quarantined_count
           + remaining_slots = capacity)
);
CREATE UNIQUE INDEX one_crate_per_robot ON crates(robot_id)
    WHERE robot_id IS NOT NULL;
ALTER TABLE robots ADD CONSTRAINT robots_active_crate_fk
    FOREIGN KEY (active_crate_id) REFERENCES crates(crate_id);

CREATE TABLE work_items (
    work_id VARCHAR(64) PRIMARY KEY,
    work_type VARCHAR(16) NOT NULL CHECK (work_type IN ('PLACE', 'EXCHANGE')),
    session_id VARCHAR(64) NOT NULL,
    robot_id VARCHAR(64) REFERENCES robots(robot_id),
    status VARCHAR(16) NOT NULL CHECK (status IN
        ('PENDING','IN_PROGRESS','WAITING','RETRYING','SUCCESS','FAILED','CANCELLED')),
    success BOOLEAN,
    current_stage VARCHAR(64),
    progress_ratio REAL CHECK (progress_ratio BETWEEN 0 AND 1),
    attempt_count INTEGER NOT NULL DEFAULT 0 CHECK (attempt_count >= 0),
    error_code VARCHAR(64),
    state_version BIGINT NOT NULL DEFAULT -1,
    updated_at TIMESTAMPTZ NOT NULL DEFAULT CURRENT_TIMESTAMP,
    CHECK ((status = 'SUCCESS' AND success IS TRUE)
        OR (status = 'FAILED' AND success IS FALSE)
        OR (status IN ('PENDING','IN_PROGRESS','WAITING','RETRYING','CANCELLED')
            AND success IS NULL))
);

CREATE TABLE harvest_logs (
    session_id VARCHAR(64) NOT NULL,
    berry_id VARCHAR(64) PRIMARY KEY,
    stem_pose_cam JSONB,
    stem_pose_base JSONB,
    planned_joints DOUBLE PRECISION[],
    bbox_offset_px DOUBLE PRECISION[],
    reapproach_count INTEGER NOT NULL DEFAULT 0 CHECK (reapproach_count >= 0),
    shake_retry_count INTEGER NOT NULL DEFAULT 0 CHECK (shake_retry_count >= 0),
    status VARCHAR(16) CHECK (status IN ('SUCCESS','FAIL')),
    fail_reason VARCHAR(64),
    cycle_time_sec DOUBLE PRECISION CHECK (cycle_time_sec >= 0),
    cut_success BOOLEAN,
    place_success BOOLEAN,
    quality_status VARCHAR(16) NOT NULL DEFAULT 'UNKNOWN'
        CHECK (quality_status IN ('OK','DAMAGED','UNKNOWN')),
    CHECK (planned_joints IS NULL OR cardinality(planned_joints) = 6),
    CHECK (bbox_offset_px IS NULL OR cardinality(bbox_offset_px) = 2)
);

CREATE TABLE harvest_results (
    task_id VARCHAR(64) PRIMARY KEY REFERENCES work_items(work_id),
    event_id VARCHAR(64) NOT NULL UNIQUE REFERENCES processed_events(event_id),
    berry_id VARCHAR(64) NOT NULL REFERENCES harvest_logs(berry_id),
    robot_id VARCHAR(64) REFERENCES robots(robot_id),
    crate_id VARCHAR(64) REFERENCES crates(crate_id),
    slot_index INTEGER CHECK (slot_index >= 0),
    success BOOLEAN NOT NULL,
    status VARCHAR(16) NOT NULL CHECK (status IN ('SUCCESS','FAILED','CANCELLED')),
    error_code VARCHAR(64),
    inside_crate BOOLEAN,
    quality_status VARCHAR(16) NOT NULL CHECK (quality_status IN ('OK','DAMAGED','UNKNOWN')),
    drop_height_m REAL CHECK (drop_height_m >= 0),
    contact_force_n REAL CHECK (contact_force_n >= 0),
    arm_clear BOOLEAN NOT NULL,
    slot_state VARCHAR(16) NOT NULL CHECK (slot_state IN
        ('FREE','OCCUPIED','QUARANTINED','NOT_RESERVED')),
    duration_sec REAL NOT NULL CHECK (duration_sec >= 0),
    completed_stamp_ns BIGINT NOT NULL,
    CHECK (success = (status = 'SUCCESS')),
    CHECK (NOT success OR (inside_crate IS TRUE AND arm_clear)),
    CHECK (slot_index IS NULL OR crate_id IS NOT NULL)
);
CREATE UNIQUE INDEX berry_inside_once ON harvest_results(berry_id)
    WHERE inside_crate IS TRUE;

CREATE TABLE crate_slots (
    crate_id VARCHAR(64) NOT NULL REFERENCES crates(crate_id),
    slot_index INTEGER NOT NULL CHECK (slot_index >= 0),
    slot_state VARCHAR(16) NOT NULL CHECK (slot_state IN
        ('FREE','OCCUPIED','QUARANTINED')),
    task_id VARCHAR(64) REFERENCES harvest_results(task_id),
    berry_id VARCHAR(64) REFERENCES harvest_logs(berry_id),
    quality_status VARCHAR(16) NOT NULL DEFAULT 'UNKNOWN'
        CHECK (quality_status IN ('OK','DAMAGED','UNKNOWN')),
    updated_at TIMESTAMPTZ NOT NULL DEFAULT CURRENT_TIMESTAMP,
    PRIMARY KEY (crate_id, slot_index)
);

CREATE TABLE exchange_missions (
    mission_id VARCHAR(64) PRIMARY KEY REFERENCES work_items(work_id),
    event_id VARCHAR(64) NOT NULL UNIQUE REFERENCES processed_events(event_id),
    robot_id VARCHAR(64) NOT NULL REFERENCES robots(robot_id),
    crate_id VARCHAR(64) NOT NULL REFERENCES crates(crate_id),
    new_crate_id VARCHAR(64) REFERENCES crates(crate_id),
    station_id VARCHAR(64) NOT NULL,
    formation_position VARCHAR(8) NOT NULL CHECK (formation_position IN ('FRONT','REAR')),
    exit_direction SMALLINT NOT NULL CHECK (exit_direction IN (-1, 1)),
    success BOOLEAN NOT NULL,
    status VARCHAR(16) NOT NULL CHECK (status IN ('SUCCESS','FAILED','CANCELLED')),
    error_code VARCHAR(64),
    retry_count INTEGER NOT NULL CHECK (retry_count BETWEEN 0 AND 3),
    duration_sec REAL NOT NULL CHECK (duration_sec >= 0),
    travel_distance_m REAL NOT NULL CHECK (travel_distance_m >= 0),
    docking_error_x_m REAL,
    docking_error_y_m REAL,
    docking_error_yaw_rad REAL,
    final_transfer_phase VARCHAR(32) NOT NULL,
    completed_stamp_ns BIGINT NOT NULL,
    CHECK (success = (status = 'SUCCESS')),
    CHECK (NOT success OR new_crate_id IS NOT NULL),
    CHECK (new_crate_id IS NULL OR new_crate_id <> crate_id),
    CHECK ((formation_position = 'FRONT' AND exit_direction = 1)
        OR (formation_position = 'REAR' AND exit_direction = -1))
);

CREATE TABLE error_logs (
    error_id VARCHAR(64) PRIMARY KEY,
    last_event_id VARCHAR(64) NOT NULL REFERENCES processed_events(event_id),
    session_id VARCHAR(64) NOT NULL,
    robot_id VARCHAR(64) REFERENCES robots(robot_id),
    task_id VARCHAR(64),
    mission_id VARCHAR(64),
    error_code VARCHAR(64) NOT NULL,
    severity VARCHAR(8) NOT NULL CHECK (severity IN ('INFO','WARN','ERROR','FATAL')),
    description TEXT NOT NULL,
    resolved BOOLEAN NOT NULL DEFAULT FALSE,
    first_stamp_ns BIGINT NOT NULL,
    last_stamp_ns BIGINT NOT NULL,
    last_source_seq BIGINT NOT NULL CHECK (last_source_seq >= 0),
    updated_at TIMESTAMPTZ NOT NULL DEFAULT CURRENT_TIMESTAMP
);
CREATE INDEX error_logs_open ON error_logs(robot_id, error_code)
    WHERE resolved = FALSE;
```

### 6.3 입력 검증 및 DB 반영 규칙

| 항목 | 규칙 |
| :--- | :--- |
| 타입 변환 | ROS `string → VARCHAR/TEXT`, `bool → BOOLEAN`, `uint16/int32 → INTEGER`, `float32 → REAL`; `PoseStamped → JSONB`에 frame·stamp·position·quaternion 보존 |
| 64비트 범위 | ROS `uint64`인 순번·버전은 DB `BIGINT` 범위인 `0~2^63-1`로 운용; 초과 거절. 스냅샷 미수신 초기 DB 버전은 `-1` |
| 미확인 값 | `inside_known=false → inside_crate=NULL`, 측정 유효성 false → 관련 수치 NULL, 예약 전 `slot_index=-1 → NULL`, 빈 식별자 → NULL |
| 수치 검증 | NaN·Inf·음수 시간/거리/힘·허용되지 않은 enum·잘못된 quaternion·누락 frame 거절. 도킹 오차는 부호 허용 |
| 팀 기존 데이터 | 카메라 좌표는 위치 3개, base Pose는 위치 3개+quaternion 4개, 관절 6개(rad) 저장. `backup_joints`와 배열 축 순서를 일치시킴 |
| 최초 ID 및 참조 | 로봇 등록·상자 capacity 확보 후 참조 생성. 이벤트가 먼저 도착하면 선행 스냅샷을 요청하고 제한 대기; capacity·상자 ID를 임의 생성하지 않음 |
| 중복 방지 | 트랜잭션 안에서 `processed_events`의 UNIQUE 키 삽입으로 처리권 획득. 충돌 시 기존 SHA-256 본문 해시 비교; 동일이면 재처리 없이 ACK |
| 이벤트 내용 충돌 | 같은 `event_id` 또는 `(source_id, source_seq)`에 다른 본문이면 `EVENT_ID_CONFLICT`; 성공 ACK 없이 격리 |
| 작업 중복 | `task_id`·`mission_id` 최종 결과도 유일. 다른 event_id로 같은 결과가 오면 의미 동등성 확인 후 무변경 처리; 충돌 결과는 격리 |
| 역순 상태 | 로봇·상자·작업은 `incoming.state_version > stored.state_version`일 때만 갱신. 동일 버전의 다른 내용은 오류; 이전 버전은 원문 이력만 저장 |
| 상자 관계 | 구 상자의 `robot_id`를 해제한 후 새 상자를 연결하고 `robots.active_crate_id`를 갱신. 두 방향 관계가 일치하는지 같은 트랜잭션에서 검사 |
| 수량·슬롯 | 유효한 `crate_after`로 절대 수량을 적용. 슬롯·상자 capacity·작업 ID를 검증하고 점유 슬롯을 다른 작업이 덮어쓰지 못하게 함 |
| 원자성 | 결과 행·확인된 슬롯·관련 스냅샷·최종 작업 상태·처리 이벤트를 한 번에 COMMIT. 하나라도 실패하면 전부 ROLLBACK |
| 일시적 불일치 | 선행 상태 미도착은 제한 대기·재조회 후 처리. 실제 슬롯/상자 충돌·불법 전이는 무한 재시도하지 않고 격리 |
| 오류 해결 역순 | 동일 `error_id`의 늦은 발생 이벤트로 해결 상태를 되돌리지 않도록 소유 생산자의 `source_seq` 비교 |

SQL의 FK·CHECK만으로 잡을 수 없는 슬롯 상한(`slot_index < capacity`), 로봇↔상자 양방향 일치, 허용 상태 전이, 스냅샷 버전, 쿼터니언 검사는 `data_validator.py`와 트랜잭션 내부 잠금으로 보완합니다. COMMIT 직후 ACK가 유실돼도 이벤트 유일 키로 저장 여부를 다시 확인합니다.

### 6.4 성공 여부·진행 상태·품질의 구분

| `work_items.status` | DB `success` | 의미 |
| :--- | :--- | :--- |
| `PENDING` | NULL | 작업 시작 전 |
| `IN_PROGRESS` | NULL | 실행 중 |
| `WAITING` | NULL | 자원·장애물·상자 대기 |
| `RETRYING` | NULL | 제한 복구 중 |
| `SUCCESS` | TRUE | 물리적 작업 및 안전 복귀 완료 |
| `FAILED` | FALSE | 최종 실패 |
| `CANCELLED` | NULL | 취소 종료; 성공/실패 평가 집계는 추후 확정 |

ROS 최종 결과의 `bool success`에는 NULL이 없으므로 취소 Result는 `success=false, status="CANCELLED"`로 보내고, `work_items.success`는 NULL로 저장합니다. 결과 원문·`harvest_results`·`exchange_missions`의 bool은 수신값을 보존합니다.

기존 팀 `harvest_logs.status`의 `SUCCESS` / `FAIL` 표기는 유지하며 신규 작업 상태의 `FAILED`와 어댑터에서 변환합니다. `cut_success`와 `place_success`가 모두 참인 경우만 기존 수확 성공으로 갱신합니다. 품질은 `quality_status`로 별도 기록하고, 품질 UNKNOWN을 정상으로 추정하지 않습니다. 기존 `db_logger_node.py`와 신규 `db_node.py`가 최종 상태를 서로 덮어쓰지 않도록 최종 갱신 책임을 `db_manager.py`로 통합하는 것을 제안합니다.

`PlaceResult.duration_sec`는 적재 구간, `ExchangeResult.duration_sec`는 교환 구간입니다. `harvest_logs.cycle_time_sec`는 기존 팀 정의의 **좌표 수신부터 적재 완료까지**이며 적재 시간으로 대체하지 않습니다. 전체 사이클 시작 시각은 기존 Main/DB 로깅과 연결하여 계산합니다.

### 6.5 영속 큐 및 DB 장애

생산자 outbox에는 `(event_id PK, topic, interface_type, payload, payload_hash, retry_count, next_attempt, state)`를, DB 노드 inbox/격리 큐에는 수신 원문·검증 오류·수신 UTC 시각을 보존합니다. 이 SQLite 큐는 중앙 DB의 `processed_events`와 별개입니다.

중앙 DB 장애 시 물리 작업을 되돌리지 않고 미저장 이벤트를 재전송합니다. 재시도 간격·상한·최대 큐 크기는 추후 확정합니다. 로컬 디스크 기록 자체가 실패하거나 큐 상한에 도달하면 새 작업 시작을 차단하고 진행 중 동작을 안전하게 마무리합니다. 영속 기록이 없는 상태로 계속 수확하여 데이터를 잃는 정책은 사용하지 않습니다.

---

## 7. 예외 처리 및 복구

### 7.1 재도킹 가능 여부의 판단

재도킹은 **도킹 오차가 허용 범위를 벗어났고 아직 상자 인계를 시작하지 않은 상태**에서만 검사합니다. 아래 조건을 모두 만족해야 합니다.

| 항목 | 조건 | 입력 / 담당 파일 |
| :--- | :--- | :--- |
| 재시도 횟수 | `retry_count < max_redock_retries` | `uint8`; `docking_controller.py` |
| 오차 측정 유효 | `measurement_valid=true`, 오차 유한값, 측정·TF 최신 | `DockingStatus.msg`, TF2 |
| 후퇴 공간 | 이동체 전체의 접근 반대 방향 경로가 비어 있음 | `rear_clear:bool`, LaserScan/Isaac Raycast; `safety_monitor.py` |
| 검사 거리 | `checked_retreat_distance_m >= retreat_distance_m` | `float32`; 센서 유효 범위 부족이면 불허 |
| 후퇴 구간 권한 | 자신의 경로 예약이 유효함 | `retreat_path_reserved:bool`, `ReservePath.srv` |
| 로봇 정상 | 구동·제어·위치 추정 정상, `estop_active=false` | `RobotStatus.msg`, `DockingStatus.msg` |
| 상자 고정 | `crate_locked=true` | 최신 `ConveyorStatus.msg`; 인계 전 찬 상자 기준 |
| 컨베이어 정지 | `stopped=true` | 최신 `ConveyorStatus.msg`; 명령 0만으로 대체하지 않음 |
| 인계 미시작 | `transfer_in_progress=false`, 양측에 걸친 상자 없음 | `transfer_phase`, 위치 센서 조합 |
| 통신 정상 | 센서·제어 응답 정상, 모든 필수 입력의 age가 설정값 이내 | `comm_ok` 및 노드 수신 감시 |
| 이동 허가 | 암 이탈, 해당 로봇의 적재 주행 잠금 해제, 다른 로봇과 충돌 없음 | 최신 안전 상태·주행 인터록 |

```python
def can_redock(s, p):
    # s는 최신 입력을 같은 제어 주기로 검증한 집계 상태이다.
    return (
        s.retry_count < p.max_redock_retries
        and s.measurement_valid
        and s.all_inputs_fresh
        and s.rear_clear
        and s.checked_retreat_distance_m >= p.retreat_distance_m
        and s.retreat_path_reserved
        and s.robot_healthy
        and not s.estop_active
        and s.crate_locked
        and s.conveyor_stopped
        and not s.transfer_started
        and not s.partial_transfer
        and s.comm_ok
        and s.arm_clear
        and not s.motion_locked
    )
```

여기서 `s`는 ROS 원본 메시지 자체가 아니라 `safety_monitor.py`가 만든 내부 집계 구조입니다. `can_redock=true`는 한 시점의 허가이므로 **후퇴 중에도 계속 검사**합니다. 조건이 깨지면 정지하며, 재도킹 검사를 통과했다는 이유로 상자 잠금을 해제하지 않습니다.

**재시도 카운트**: 최초 도킹은 0, 안전 확인 후 실제 후퇴·재접근을 시작할 때 1 증가합니다. 초기 설계값 3은 **최초 도킹 1회 + 재시도 최대 3회 = 총 최대 4회 접근**을 뜻합니다. 장애물 대기는 횟수를 소비하지 않지만 별도 대기 제한이 있습니다. 작업·스테이션별 카운터를 사용하고 프로세스 재시작으로 초기화하지 않습니다.

**일시 장애물과 위험 상태의 구분**: 후퇴 공간만 막힌 경우 정지 후 제한 시간 대기하고 모든 조건을 다시 검사합니다. 비상 정지·상자 고정 불량·센서 유실·부분 인계·재시도 소진이면 재도킹을 수행하지 않습니다. 인계 중 오류는 컨베이어 복구 절차로 보내며, 상자를 끌고 0.3 m 후퇴하지 않습니다.

### 7.2 초기 설계 파라미터와 미확정 항목

| 파라미터 | 기존 대화의 초기값 / 본 문서 처리 | 확정 수준 |
| :--- | :--- | :--- |
| 절단 후 후퇴 거리 | `0.12 m`, 절단 접근 반대 방향 | 설계값; 작업공간·충돌 검증 필요 |
| 도킹 X/Y 오차 | 각각 절댓값 `<= 0.003 m` | 설계값; 센서 분해능·구조물 유격 검증 필요 |
| 도킹 yaw 오차 | 절댓값 `<= 0.5° ≈ 0.008727 rad` | 설계값; 목표 자세와 동일 기준 사용 |
| 재도킹 후퇴 거리 | `0.30 m`, 도킹 접근 반대 방향 | 설계값; 고정적인 차체 후진 명령이 아님 |
| 최대 재도킹 재시도 | `3회` | 설계값; 총 접근 4회 정의를 팀과 확인 |
| 잼 복구 | 기존 대화: 역회전 최대 `1초`, `1회` | 검증 전 기본 비활성; 안전한 부분 인계 조건부터 검증 |
| 정지 속도·각속도·유지시간 | **추후 확정** | `stopped` 판정에 필요 |
| 센서·TF 신선도, 통신 타임아웃 | **추후 확정** | 시간축·발행 주기와 함께 설정 |
| 장애물·스테이션·빈 상자·현재 딸기 대기 제한 | **추후 확정** | 무한 대기 금지; 기한 초과 시 안전 복구 |
| 구간·슬롯·스테이션 예약 기간 및 갱신 주기 | **추후 확정** | 자원 서버 단조 시계로 판정 |
| 적재 재계획 횟수·복귀 재계획 횟수 | **추후 확정** | 재도킹·줄기 재접근 카운터와 분리 |
| 손상 판단 기준·센서 유효 범위 | **추후 확정** | 접촉력·낙하 높이를 수집하되 기준 미확정 시 `UNKNOWN` |
| A/B 대형 오프셋·도킹 속도·컨베이어 속도 | **추후 확정** | 실제 맵·로봇·상자 치수로 검증 |

위 수치는 동작 조건의 초기 제안이며 **평가지표 목표값이 아닙니다**. 미확정 파라미터는 운영 설정에서 필수값으로 취급하고, 설정·검증 전 관련 자동 동작을 활성화하지 않습니다. 최대 재도킹 횟수를 변경할 때에는 SQL CHECK와 메시지·운영 설정을 함께 변경합니다.

### 7.3 주요 오류 및 대응

| 오류 코드 / 상황 | 즉시 처리 | 복구 및 결과 기록 |
| :--- | :--- | :--- |
| `COMM_TIMEOUT`, `TF_INVALID` | 주행·암 신규 진입 금지, 현재 동작 안전 정지 | 최신 센서·TF·실물 상태를 다시 확인. 오래된 READY 재사용 금지 |
| `HOLDING_UNCONFIRMED` | 절단 딸기 파지 상태 확인, 그리퍼 명령 유지 | 파지 확인 불가 시 적재하지 않음. 제한 대기 후 수동/안전 회수 |
| `NO_AVAILABLE_ROBOT`, `WAIT_CRATE` | 다음 절단 금지, 현재 딸기 안전 유지 | 다른 로봇 READY 수신 시 재평가; 대기 기한 초과 시 작업 실패·회수 |
| `RESERVATION_FAILED` | 암 접근 금지 | 획득한 자원을 보상 정리. 암이 구역 안이면 주행 잠금 해제 금지 |
| `MOTION_LOCKED`, `ARM_CLEARANCE_FAILED` | 해당 적재 로봇 주행 금지 | 암 위치·동작 종료·정지 확인 후 소유자만 해제 |
| `ARM_IK_FAILED` | 딸기 파지 유지, 가능한 안전 자세에서 정지 | 허용 횟수 내 충돌 없는 재계획. 생성 실패를 실행 성공으로 처리하지 않음 |
| `BERRY_DROPPED` | 손실 위치 확인, 위험 구역 접근 금지 | 상자 밖임이 확인되면 손실 기록; 예약 슬롯은 비어 있음 확인 후 해제 |
| `PLACEMENT_UNCERTAIN` | 슬롯·딸기·상자 이동 상태 보존 | 슬롯 `QUARANTINED`, 수량 추정 금지. 재관측·운영 확인으로 해소 |
| `BERRY_DAMAGED` | 물리 점유는 유지 | 손상 수량·품질 이벤트 기록. 손상 딸기를 빈 슬롯처럼 재사용하지 않음 |
| `PATH_BLOCKED`, `TRAFFIC_CONFLICT` | 지정 안전 위치에서 정지 | 구간 권한 갱신·재계획, 제한 대기. 점유 구간을 만료만으로 타 로봇에 양도 금지 |
| `WAIT_STATION`, `EMPTY_CRATE_NONE` | 대기 위치 정지, 찬 상자 배출 전 확인 | 스테이션·빈 상자를 함께 예약하고 재검증 |
| `DOCKING_RETRY_EXCEEDED` | 재도킹 중단·정지 | 접근 횟수·최종 오차·센서 상태 기록, 운영 복구 요청 |
| `DOCKING_UNSAFE` | 후퇴·컨베이어 실행 금지 | 로봇·고정·통신·비상 정지·부분 인계를 확인한 후 복구 |
| `CONVEYOR_JAM`, `CRATE_LOCK_FAILED` | 양측 벨트 정지, 주행 금지, 도킹 유지 | 안전 확인된 경우만 1회 복구. 실패·부분 인계면 권한 보존 후 수동 복구 |
| `RETURN_FAILED` | 로봇 정지, 상태는 READY로 바꾸지 않음 | 최신 수확 로봇 위치로 제한 재계획. 실패 시 빈 상자 보유 상태도 기록 |
| `INVALID_DATA_FORMAT`, `UNSUPPORTED_SCHEMA` | DB 업무 반영 중단 | 원문 격리, 실패 ACK, 형식 수정 후 명시적 재처리 |
| `EVENT_ID_CONFLICT`, `DATA_INCONSISTENCY` | 해당 트랜잭션 ROLLBACK | 충돌 원문·작업·상자·슬롯 확인; 같은 이벤트 무한 재시도 금지 |
| `DB_CONNECTION_FAILED` | 로컬 큐 유지 | 같은 event_id로 백오프 재전송. 투하·컨베이어 동작 재실행 금지 |
| `LOCAL_STORAGE_FAILED`, `EVENT_QUEUE_FULL` | 새 수확·교환 시작 차단 | 진행 중 동작 안전 마무리, 저장 공간 복구 후 영속 이벤트 확인 |
| `ESTOP_ACTIVE`, 취소, 노드 재시작 | 하드웨어/제어 안전 정지, 필요한 잠금 유지 | 실행 단계·상자 ID·부분 인계·암 위치 재조정 후 재개. 단순 재기동으로 READY 금지 |

### 7.4 팀과 합의할 연동 항목

| 우선 합의 대상 | 제안 및 이유 |
| :--- | :--- |
| `HarvestStem`의 종료 경계 | 절단 결과에서 종료하고 적재는 상위 조정기가 호출하여 투하 중복 실행 방지 |
| `MoveBasket` A/B 선택 | 단일 프로세스 컨텍스트 호환안을 우선 검토. 분산 배치 시 별도 V2 Action에 대상·예약·Pose를 명시 |
| 서버 배치·암 실행권 | 팀 문서의 Motion/Robot Ctrl 역할을 실제 노드에 대응시키고, 모든 모션 실행 경로의 배타 실행을 보장 |
| 후방 B 도달 가능성 | M0609 도달 범위·상자 높이·장착 구조·케이블 간섭·충돌 모델로 검증 후 후방 적재 허용 |
| 플랫폼·주행 계약 | A/B가 MiR250인지 확정하고 공급사 API/도킹 기능을 확인. 시뮬레이션 Twist와 실기 미션 제어를 별도 매핑 |
| 적재·수확 성공 정의 | 절단·물리 적재·품질을 따로 저장. 팀 KPI 집계에서 손상·UNKNOWN·취소를 어떻게 다룰지는 추후 확정 |
| DB 최종 작성자 | `harvest_logs` 최종 성공은 적재 결과 이후 한 경로에서 갱신; 기존 로그 필드·복구 관절 정보 보존 |
| 재도킹·잼 복구 수치 | 3 mm·0.5°·0.3 m·3회는 초기값. 센서/구조물/맵 검증 후 승인된 설정으로 관리 |

---

## 8. 핵심 평가지표 (Evaluation Metrics)

**평가 항목, 측정 지표 정의, 집계 범위 및 목표 기준은 모두 추후 확정합니다.** 팀 문서나 기존 대화의 목표 수치를 임의로 옮기지 않습니다.

| 평가 항목 | 측정 지표 정의 | 목표 기준 |
| :--- | :--- | :--- |
| 추후 확정 | 추후 확정 | 추후 확정 |

관측 데이터(작업 시간·이동 거리·도킹 오차·재시도 횟수·상자 내부 여부·품질·오류)는 추후 평가 정의에 활용할 수 있도록 단위와 유효성을 포함해 저장합니다. 데이터 컬럼의 존재가 특정 KPI나 목표치의 확정을 의미하지 않습니다.

---

## 부록. 문서 적용 범위 및 근거

- **팀 기준 자료**: 첨부 「딸기 수확 로봇 시스템 아키텍처 및 ROS 2 인터페이스 명세서」. 기존 `HarvestStem.action`, `MoveBasket.action`, M0609/MoveIt 2 제어 양식, `harvest_logs`를 연동 기준으로 사용했습니다.
- **기존 대화**: [Flow Chart 변환](chatgpt-conversation://6b19fca3-77b0-83ee-9344-89bd61f849c8). 11·12단계, 전후 A/B 교대, 3개 플로우, 재도킹 초기값을 반영했습니다.
- **ROS 2 통신 분류**: [공식 Topics / Services / Actions 가이드](https://repo.test.ros2.org/en/humble/How-To-Guides/Topics-Services-Actions.html).
- **ROS 2 QoS**: [공식 문서 소스](https://raw.githubusercontent.com/ros2/ros2_documentation/humble/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst).
- **두산 인터페이스**: [공식 MoveLine.srv](https://github.com/DoosanRobotics/doosan-robot2/blob/humble/dsr_msgs2/srv/motion/MoveLine.srv), [공식 MoveJoint.srv](https://raw.githubusercontent.com/DoosanRobotics/doosan-robot2/humble/dsr_msgs2/srv/motion/MoveJoint.srv). 설치 버전의 타입·회전 표현·I/O 배선을 최종 대조해야 합니다.
- **Nav2 인터페이스**: [공식 Humble NavigateToPose.action](https://raw.githubusercontent.com/ros-navigation/navigation2/humble/nav2_msgs/action/NavigateToPose.action). ROS 배포판 확정 후 해당 버전으로 고정합니다.

이 파일은 **통합 설계 명세서**이며 실행 코드·장비 연결·실험 검증 결과를 포함하지 않습니다. 신규 메시지/서비스/액션, 노드 분리, DB 제약, 영속 큐 및 V2 확장은 구현 전 팀 합의 대상으로 구분했습니다.


