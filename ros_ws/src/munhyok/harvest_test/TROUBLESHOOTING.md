# M0609 RG2 Cutter 스펀지 파지 & 줄기 절단 트러블슈팅 가이드

Isaac Sim 5.1 (GPU Dynamics) + ROS2 Jazzy 환경에서 M0609 RG2 커터의 스펀지 패드 3종, 절단 로직 3종, 유연 줄기 단위 테스트를 구축·검증하면서 실제로 발생했던 문제와 해결 방법을 정리한 문서입니다.

---

## 목차
1. [USD 에셋 & Instanced Collider 수정 불가](#1-usd-에셋--instanced-collider-수정-불가)
2. [Prismatic / Compliant 패드가 칼날 폐쇄를 막던 문제](#2-prismatic--compliant-패드가-칼날-폐쇄를-막던-문제)
3. [FEM Deformable 패드가 핑거에서 떨어져 낙하한 문제](#3-fem-deformable-패드가-핑거에서-떨어져-낙하한-문제)
4. [FEM Deformable 테트라메시 쿠킹 실패 (Zero-Volume 퇴화 사면체)](#4-fem-deformable-테트라메시-쿠킹-실패-zero-volume-퇴화-사면체)
5. [FEM Deformable 패드에서 절단 직후 딸기가 툭 떨어지던 문제](#5-fem-deformable-패드에서-절단-직후-딸기가-툭-떨어지던-문제)
6. [그리퍼 방향(패드 vs 칼날 배치) 및 과육 끼임 문제](#6-그리퍼-방향패드-vs-칼날-배치-및-과육-끼임-문제)
7. [강체 칼날 충돌로 인한 절단 차단 및 줄기 튕김](#7-강체-칼날-충돌로-인한-절단-차단-및-줄기-튕김)
8. [`dynamic_split` 분할 순간 `780 m/s` 텔레포트 폭발](#8-dynamic_split-분할-순간-780-ms-텔레포트-폭발)
9. [ROS2 Jazzy 브리지 로드 실패 및 Articulation 경로 오류](#9-ros2-jazzy-브리지-로드-실패-및-articulation-경로-오류)
10. [줄기가 쇠막대처럼 뻣뻣해 테스트가 비현실적이던 문제 & 콜라이더 경고](#10-줄기가-쇠막대처럼-뻣뻣해-테스트가-비현실적이던-문제--콜라이더-경고)
11. [FEM Deformable 과압축 시 메시 깨짐(Tet Inversion) 및 슬립 — 최종 모델 Prismatic 채택](#11-fem-deformable-과압축-시-메시-깨짐tet-inversion-및-슬립--최종-모델-prismatic-채택)
12. [다중 줄기 클러스터 접근 시 손목 특이점(`joint_5≈0°`) 휩쓸림 및 반원뿔 팁 최적화](#12-다중-줄기-클러스터-접근-시-손목-특이점joint_50-휩쓸림-및-반원뿔-팁-최적화)
13. [GUI Stop 버튼 시 원위치 미복구 및 `timeline.play()` 비동기 종료 버그](#13-gui-stop-버튼-시-원위치-미복구-및-timelineplay-비동기-종료-버그)
14. [USD 머테리얼 변경이 뷰포트에 반영되지 않던 문제 (상위 `mesh_0` 바인딩 우선순위)](#14-usd-머테리얼-변경이-뷰포트에-반영되지-않던-문제-상위-mesh_0-바인딩-우선순위)

---

## 1. USD 에셋 & Instanced Collider 수정 불가

- **증상**:
  - `m0609_rg2_cutter_d455.usd`를 열어 `left_grip_pad/collisions/mesh_0/box`에 물리 재질(`PhysicsMaterial`)을 직접 바인딩하려 하면 USD에서 편집이 거부되거나 반영되지 않음.
  - 파일을 단독으로 열었을 때 `/physicsScene`이 없어 기본 CPU Dynamics로 동작하며 GPU 전용 Deformable이 동작하지 않음.
- **원인**:
  - URDF 임포트 구조(`m0609_rg2_cutter_physics.usd`)상 `visuals`와 `collisions` Xform에 `instanceable = True`가 설정되어 있어 하위 프림을 직접 수정할 수 없음.
  - 원본 `m0609_rg2_cutter_d455.usd`는 `defaultPrim`만 payload로 가져오므로 `m0609_rg2_cutter_physics.usd` 루트에 있던 `/physicsScene`이 포함되지 않음.
- **해결**:
  - 새 USD 파일 복사 시 `left/right_grip_pad/collisions`와 `visuals`에 `SetInstanceable(False)`를 적용한 뒤 `box` 프림에 물리·시각 재질을 바인딩.
  - 루트에 `/physicsScene` (`enableGPUDynamics=True`, `broadphaseType="GPU"`, `solverType="TGS"`, `enableCCD=True`, `timeStepsPerSecond=120`)을 추가하고 `customLayerData["omni_layer"]["authoring_layer"]`를 새 파일명으로 갱신.

---

## 2. Prismatic / Compliant 패드가 칼날 폐쇄를 막던 문제

- **증상**:
  - `finger_joint`에 `1.16 rad (66.46°)` 목표를 줘도 실제 각도가 `1.138 rad` (Prismatic) / `1.136 rad` (Compliant)에서 멈춰 칼날 완전 교차(`1.154 rad`)에 도달하지 못함.
- **원인**:
  - 실측 결과 `q=1.11 rad`에서 이미 좌·우 패드 중심 간격이 `7.37 mm`(패드 폭 `14 mm` 기준 내측면 `6.63 mm` 중첩)였고, `R=1.6 mm` 줄기까지 끼면 편측 `~7 mm` 이상 압축이 필요함.
  - Prismatic 초기 스트로크(`6 mm`)가 한계에 걸려(bottom-out) 핑거를 막았고, Compliant 초기 강성(`800 N/m`)이 `finger_joint` 구동력 대비 너무 단단했음.
- **해결**:
  - **Prismatic**: 압축 스트로크 `6 mm → 10 mm` 확장, `stiffness = 500 N/m`, `damping = 15 N·s/m` 조정 → `1.153 rad` 도달, `30 g` 유지 슬립 `0.01 mm`.
  - **Compliant**: `compliantContactStiffness = 800 → 250 N/m`, `damping = 25 → 15 N·s/m` 조정 → `1.150 rad` 도달, `30 g` 유지 슬립 `0.01 mm`.

---

## 3. FEM Deformable 패드가 핑거에서 떨어져 낙하한 문제

- **증상**:
  - 시뮬레이션 시작 직후 `left_sponge_pad`가 핑거에 붙어 있지 않고 중력으로 바닥(`z = -0.28 m`)으로 추락.
  - `Invalid attachment point detected ... Skipping attachment point [-0.32, -0.28, -0.500005]` 경고 발생.
- **원인**:
  - `PhysxPhysicsAttachment`의 `actor1`을 `PhysicsRigidBodyAPI`만 있는 빈 `Xform`(`/m0609_rg2_cutter/left_inner_finger`)으로 지정해 `PhysxAutoAttachmentAPI`가 실제 충돌체 볼륨을 찾지 못함.
  - 마운트 콜라이더의 Y·Z 크기가 스펀지 외곽과 정확히 일치해 경계면 샘플링 포인트가 수치 오차(`-0.500005`)로 스펀지 밖으로 벗어남.
- **해결**:
  - 각 핑거(`left/right_inner_finger`) 하위에 비가시 강체 마운트 콜라이더(`sponge_mount_collider`, `UsdGeom.Cube`, `purpose="guide"`, 크기 `0.004 × 0.013 × 0.021 m`)를 추가해 스펀지 후면 `4 mm`와 겹치도록 배치.
  - `actor1`을 이 `sponge_mount_collider`로 지정하고, 마운트 Y·Z를 스펀지(`0.014 × 0.022 m`)보다 `1 mm` 안쪽으로 줄여 `Invalid attachment point` 경고 `0`건 달성.

---

## 4. FEM Deformable 테트라메시 쿠킹 실패 (Zero-Volume 퇴화 사면체)

- **증상**:
  - `Mesh contains tetrahedra with zero volume` 경고 후 `PxTetMaker::createVoxelTetrahedronMesh failed` 에러 발생.
  - 실행 시 `Changing deformable body mesh or meshing related PhysxSchemaPhysxDeformableBodyAPI parameter during simulation is not supported` 경고 출력.
- **원인**:
  - `14×14×22 mm` 실측 크기의 삼각형 메시를 로컬 스케일 `1.0`으로 직접 테트라메시 쿠킹하면 개별 사면체 부피가 `~7e-9 m³` 수준으로 작아져 PhysX 내부 부피 허용치 이하(zero-volume)로 판정됨.
- **해결**:
  - `isaacsim.core.utils.deformable_mesh_utils.createTetraVoxelBox(4)`로 **단위 큐브(`[-0.5, 0.5]³`)** 정형 표면/사면체 메시를 생성하고, 프림의 `xformOp:scale`을 `(0.014, 0.014, 0.022)`로 설정.
  - 로컬 공간 사면체 부피가 충분히 커져 쿠킹 에러·경고 없이 `collision_simplification=False`, `simulation_hexahedral_resolution=6`으로 깔끔하게 쿠킹됨.

---

## 5. FEM Deformable 패드에서 절단 직후 딸기가 툭 떨어지던 문제

- **증상**:
  - GUI 및 단위 테스트에서 `deformable` 패드로 줄기를 자른 직후 딸기가 잡히지 않고 그대로 자유낙하(`v_max = 2.61 m/s`, `slip = 248~862 mm`).
- **원인**:
  - PhysX FEM 소프트바디는 별도 정지마찰(`staticFriction`) 없이 `dynamicFriction`만 사용하며, `youngsModulus`가 너무 낮으면(`40~800 kPa`) `R=1.6 mm` 가는 줄기를 누르는 수직항력 `F_n` 자체가 작아 `30 g` 과육 하중(`~0.3 N`) + 회전 토크를 버티지 못함.
  - 또한 `elasticityDamping=0.15`가 PhysX 권장치(`<< 1`)보다 높아 복원/접촉 응답이 둔해짐.
- **해결** (`m0609_rg2_cutter_d455_sponge_deformable.usd`):
  - `dynamicFriction`: `3.0 → 8.0`
  - `youngsModulus`: `800 kPa → 1.5 MPa`
  - `elasticityDamping`: `0.15 → 0.03`, `dampingScale`: `0.5 → 0.25`
  - `solverPositionIterationCount`: `32 → 48`, `contactOffset`: `0.001 → 0.002 m`
  - **결과**: `conditional_joint` (슬립 `1.6 mm`, 바구니 오차 `19.4 mm`), `dynamic_split` (슬립 `1.3 mm`, 바구니 오차 `46.7 mm`) 모두 **PASS**.

---

## 6. 그리퍼 방향(패드 vs 칼날 배치) 및 과육 끼임 문제

- **증상**:
  - `--z-offset +0.010` (`+10 mm` 딸기 상승) 스트레스 테스트에서 그리퍼가 닫히지 않아 절단 실패(`cut=False`).
- **원인**:
  - URDF 기구 배치상 스펀지 패드(`local Y = +5 mm`)보다 칼날(`local Y = +21~22 mm`)이 `+16.5 mm` 위에 위치함.
  - 따라서 그리퍼 `+Y`축이 **월드 `+Z`(위쪽)**를 향하도록 수평 접근(`q_wxyz = [0.5, 0.5, 0.5, 0.5]`)해야 위쪽을 자르고 아래쪽(딸기 측)을 잡을 수 있음.
  - 딸기가 기준보다 `+10 mm` 위로 올라오면 지름 `30 mm`짜리 과육 자체가 패드 사이에 끼어 물리적으로 그리퍼 폐쇄를 막음(실제 수확에서도 발생하는 기하 한계).
- **대응**:
  - 접근 시 패드 중심을 딸기 꼭지(calyx) 상단 `+15 ~ 20 mm` 지점에 정렬하고, 수평 직선 진입 → 선파지(`1.06 rad`, `0.2 s` 정지) → 전단(`1.165 rad`) → 수평 후퇴(`-X` `8 cm`) 순서로 제어.

---

## 7. 강체 칼날 충돌로 인한 절단 차단 및 줄기 튕김

- **증상**:
  - `dynamic_split`에서 `finger_joint`가 절단 트리거 각도(`1.135 rad`)에 도달하지 못하거나, `conditional_joint`에서 절단 직후 줄기가 고속(`2.6 m/s`)으로 튕겨 나감.
- **원인**:
  - 소프트웨어 트리거 절단 모드(Mode 1·2)에서도 두께 `0.75~1 mm` 강체 칼날과 줄기 사이의 물리 충돌이 켜져 있으면, 칼날이 `q≈1.124 rad`에서 줄기에 막혀 더 안 닫히거나 압축된 칼날 접촉력이 절단 순간 줄기를 튕겨냄.
- **해결**:
  - **Mode 1 (`conditional_joint`) & Mode 2 (`dynamic_split`)**: `UsdPhysics.CollisionGroup`으로 좌·우 칼날(`left/right_triangle_blade`)과 `StrawberryRig` 간 충돌만 필터링(스펀지 패드와 줄기 충돌은 100% 유지). 절단 트리거 각도도 `1.130 rad`로 조정.
  - **Mode 3 (`breakable_joint`)**: 순수 물리 전단 파단 테스트이므로 칼날–줄기 충돌을 유지하고, `breakForce = 3.5 N / breakTorque = 0.025 N·m`로 조정.

---

## 8. `dynamic_split` 분할 순간 `780 m/s` 텔레포트 폭발

- **증상**:
  - `dynamic_split`에서 절단 이벤트는 정상 발생했으나, 직후 딸기 속도가 `v_max ≈ 780 m/s`로 폭발하며 씬 밖으로 날아감(`slip > 40,000 mm`).
- **원인**:
  - 분할 후 교체할 `lower_harvested` 강체를 지하(`z = -5.5 m`)에 `kinematicEnabled = True` 상태로 대기시켰다가, 절단 프레임에 `z = +0.43 m`로 이동시키면서 동시에 `kinematicEnabled = False`로 전환함.
  - PhysX가 키네마틱 이동량을 속도로 환산해 `v = Δz / dt = 5.93 / (1/120) ≈ 712 m/s`의 초기 속도를 부여함.
- **해결** (`strawberry_rig.py`):
  - `lower_harvested`와 `upper_stub`를 처음부터 `rigidBodyEnabled = False`, `collisionEnabled = False` 상태로 비활성 대기시킴.
  - 분할 순간 기존 `whole_strawberry`의 실제 월드 위치·자세·속도를 읽어 제자리 좌표와 길이를 세팅한 뒤 `rigidBodyEnabled = True`로 활성화 → 절단 속도 `780 m/s → 0.10~0.16 m/s`로 완전 해소.

---

## 9. ROS2 Jazzy 브리지 로드 실패 및 Articulation 경로 오류

- **증상 1**:
  - `--ros2` 실행 시 `Could not load librmw_implementation.so: libament_index_cpp.so: cannot open shared object file` 및 `Could not create node using unrecognized type 'isaacsim.ros2.bridge.ROS2Context'` 에러.
- **원인 1**:
  - Isaac Sim 5.1 내장 ROS2 Jazzy 공유 라이브러리 경로가 `LD_LIBRARY_PATH`에 포함되지 않은 상태로 `python.sh`를 실행함.
- **해결 1**:
  - `run_ros2_test.sh` 래퍼를 만들어 아래 환경변수를 자동 설정 후 실행:
    ```bash
    export ROS_DISTRO=jazzy
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export LD_LIBRARY_PATH="${LD_LIBRARY_PATH}:/home/ubuntu/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib"
    ```
- **증상 2**:
  - 브리지 기동 후 `Prim /World/m0609_rg2_cutter is not an articulation` 및 `Failed to find articulation` 에러 반복 출력.
- **원인 2**:
  - `m0609_rg2_cutter_physics.usd` 구조상 `PhysicsArticulationRootAPI`가 로봇 루트 Xform이 아니라 하위 **`/World/m0609_rg2_cutter/root_joint`**에 적용되어 있음.
- **해결 2** (`ros2_bridge_setup.py`):
  - `ROS2PublishJointState`의 `targetPrim`과 `IsaacArticulationController`의 `robotPath`를 `/World/m0609_rg2_cutter/root_joint`로 지정해 에러 `0`건으로 정상 연동.
  - 추가로 `SubscribeJointState`를 조인트 이름(`joint_1..6`, `finger_joint`) 기반으로 연결해 패드 DOF가 2개 추가된 `prismatic` 모델도 제어 코드 수정 없이 호환되게 처리.

---

## 10. 줄기가 쇠막대처럼 뻣뻣해 테스트가 비현실적이던 문제 & 콜라이더 경고

- **증상**:
  - 줄기 마디가 `PhysicsFixedJoint`로 고정되어 접근 시 밀리거나 흔들리지 않아 실제 수확보다 테스트가 지나치게 쉬웠음.
  - 과육을 비균일 스케일 `(0.92, 0.92, 1.15)` 구(`Sphere`)로 만들어 `Non-uniform scale may result in a non matching collision representation` 경고 발생.
  - 강체 `solverVelocityIterationCount = 8` 설정으로 TGS 솔버 경고(`more than 4 velocity iterations`) 출력.
- **해결** (`strawberry_rig.py`):
  - `--stem-flexibility {rigid, medium, soft}` (기본 `medium`) 옵션 추가: 병진(`transX/Y/Z`)과 비틀림(`rotZ`)은 잠그고, 굽힘(`rotX/Y`, `±45°`)에 실제 딸기 줄기 굽힘 강성(`EI ≈ 1~3×10⁻⁴ N·m²`) 수준의 D6 스프링-댐퍼 드라이브 적용 → 좌우 `4 mm` 오프셋 시 `5.8~6.8 mm` 실제 흔들림(sway) 재현 및 2단계 선파지 안정화 검증.
  - 과육 콜라이더를 비균일 구에서 균일 스케일 `UsdGeom.Capsule` (`radius=15 mm, height=10 mm`)로 교체하고 `solverVelocityIterationCount = 4`로 맞춰 경고 제거.

---

## 11. FEM Deformable 과압축 시 메시 깨짐(Tet Inversion) 및 슬립 — 최종 모델 Prismatic 채택

- **증상**:
  - `m0609_rg2_cutter_d455_sponge_deformable.usd`에서 `dynamicFriction`을 `8.0`까지 올렸음에도, 그리퍼가 줄기를 강하게 집으며 닫힐 때 스펀지 메시가 찌그러지다 깨지는 현상과 함께 줄기가 점진적으로 미끄러짐.
- **원인**:
  - **과압축에 의한 사면체 반전(Tet Inversion)**: 전체 두께 `14 mm` 중 후면 `4 mm`가 마운트에 고정되어 실제 자유 변형 두께는 `10 mm`인데, `q = 1.165 rad` 완전 폐쇄 + 줄기 지름 `3.2 mm` 조건에서 편측 `~7~8 mm`(압축률 `70~80%`)까지 눌리며 사면체 요소가 납작해지거나 반전됨. 반전된 FEM 요소는 정상적인 복원력과 표면 법선을 잃어 마찰 계수를 높여도 파지력이 급감함.
  - **가는 줄기 대비 격자 해상도 한계**: `4×4×4` 테트라메시 한 변 길이(`3.5 × 5.5 mm`)가 줄기 지름(`3.2 mm`)보다 커서 강하게 압착할수록 줄기가 격자 꼭짓점 사이로 파고들며 슬립이 발생함. (격자를 더 잘게 쪼개면 실시간 ROS2 제어용 GPU 연산 부하가 과도하게 증가)
- **최종 결정**:
  - **ROS2 제어 수확 파이프라인의 최종 스펀지 패드 모델로 Type 1 (`prismatic` — `m0609_rg2_cutter_d455_sponge_prismatic.usd`)을 채택.**
  - **채택 이유**:
    1. 완전 폐쇄(`q = 1.165 rad`)까지 압축해도 형상 깨짐·반전 없이 최대 `10 mm` 스트로크로 안정적 흡수.
    2. 유연 줄기(`medium`/`soft`) + 좌우 `4 mm` 오프셋 조건에서도 `conditional_joint` 슬립 `0.2~0.6 mm`, `dynamic_split` 슬립 `3.1~3.3 mm`로 최고 수준의 재현성 달성.
    3. ROS2 `/joint_command`를 조인트 이름 기반으로 구독하므로 패드 조인트 2개가 추가되어도 기존 제어 코드 변경 없이 그대로 운용 가능.
    4. CPU/GPU 환경 모두 가볍고 안정적이며, 대응하는 표준 URDF(`m0609_rg2_cutter_sponge_prismatic.urdf`)까지 일관되게 유지 가능.
  - *(참고: `compliant` / `deformable` USD는 비교·시각화 레퍼런스 용도로 유지)*

---

## 12. 다중 줄기 클러스터 접근 시 손목 특이점(`joint_5≈0°`) 휩쓸림 및 반원뿔 팁 최적화

- **증상**:
  - 4가닥 방해 줄기 클러스터(`--cluster`)로 접근할 때 `+Y` 방해 줄기는 바깥으로 밀려났으나 `-Y` 방해 줄기는 오히려 안쪽(`+Y`)으로 끌려 들어오며 절단/파지에 실패함.
  - 또한 `q_approach = 1.04 rad`로 너무 좁혀 진입했을 때는 스펀지 패드 간격이 `1 mm`로 줄어 목표 줄기까지 앞으로 밀어냄.
- **원인**:
  1. **M0609 손목 특이점 통과**: 기존 높이 `z = 0.46 m`에서 `pre → approach` IK를 풀 때 `joint_5`가 `+3.9° → -4.6°`(0° 특이점)를 통과하면서 `joint_4`/`joint_6`이 `97°` 급회전해, 접근 도중 그리퍼가 `-Y`로 `17 mm` 크게 휘어 진입함.
  2. **클러스터 과육 초기 겹침**: 방해 딸기들을 목표 딸기와 같은 높이에 `±18 mm` 간격으로 배치해 과육 반지름(`15 + 12 = 27 mm`)이 스폰 시 서로 겹쳐 반발함.
  3. **반원뿔 팁 정렬 & 진입 개도**: 스펀지 내측면(`±26.5 mm`)과 반원뿔 내측면의 단차를 고려해 목표 줄기 통과 통로와 외측 쐐기 영역을 동시에 맞춰야 함.
- **해결**:
  - **특이점 회피 & 직교 직선 IK**: 작업 높이를 `z = 0.36 m`(`joint_5 ≈ 20°+`)로 조정하고 `Pre-approach → Approach`를 `1 cm` 간격 11포인트 직교 직선 IK 경로로 보간해 횡방향 오차 `0 mm`급 직진 진입 구현.
  - **반원뿔 니퍼 가이드 팁 (`nipper_tip.py`, `prismatic_nipper`)**: 내측 평탄면을 스펀지 중심선(`local X = ±19.5 mm`)에 맞추고, 외측 저마찰(`μ=0.15, combine="min"`) 반원뿔(`L=22 mm`)을 적용 + 클러스터 진입 개도 `0.90 rad`(스펀지 통과 통로 `17 mm` + 외측 쐐기 `±15.5~26.5 mm`).
  - **실제 화방형 줄기 길이 교차 배치**: 앞쪽 방해 줄기는 `88 mm`, 중간 방해 줄기는 `64 mm`로 과육 높이를 엇갈리게 배치해 스폰 간섭 제거.
  - **검증 결과**: 기존 뭉툭 팁(`prismatic`)은 방해 줄기 간섭으로 `FAIL`, 반원뿔 니퍼 팁(`prismatic_nipper`)은 방해 줄기 4가닥을 좌우 완벽 대칭(`[+5.7, +5.7, +4.8, +4.9] mm`)으로 헤쳐내고 `dynamic_split`(슬립 `0.4 mm`)·`conditional_joint`(슬립 `0.3 mm`) 모두 **PASS**.

---

## 13. GUI Stop 버튼 시 원위치 미복구 및 `timeline.play()` 비동기 종료 버그

- **증상**:
  1. GUI(`--keep-open`, `--ros2-manual`)에서 시뮬레이션 정지(Stop, ■) 버튼을 눌러도 절단된 딸기가 원래대로 돌아오지 않거나 로봇이 마지막 이송 자세 목표를 유지함.
  2. Stop 핸들러 추가 직후 헤드리스 자동 테스트가 시퀀스를 실행하지 않고 즉시 종료됨.
- **원인**:
  1. 시뮬레이션 중 코드가 USD 레이어에 직접 기록한 변경(`jointEnabled=False`, `dynamic_split`의 `upper_stub/lower_harvested` 가시성·활성화, 관절 `drive:targetPosition`)은 Isaac Sim의 기본 Stop 동작만으로 자동 롤백되지 않음.
  2. Isaac Sim에서 `timeline.play()`는 비동기 큐에 등록되므로 호출 직후 `timeline.is_playing()`이 한 프레임 동안 `False`를 반환해 루프 종료 조건에 걸림.
- **해결**:
  - `timeline.get_timeline_event_stream()`에 `TimelineEventType.STOP` 콜백을 등록해 Stop 즉시 `reset_robot_to_initial_pose()` + `rig.reset()`(방해 줄기 포함) + `cutter.reset()` 호출.
  - `timeline.play()` 직후 `timeline.commit(); simulation_app.update()`를 호출해 재생 상태가 즉시 확정되도록 수정.
  - `--keep-open` 모드에서는 Stop(■) → Play(▶) 재클릭 시 5단계 수확 시퀀스가 처음부터 깔끔하게 재실행되도록 구현.

---

## 14. USD 머테리얼 변경이 뷰포트에 반영되지 않던 문제 (상위 `mesh_0` 바인딩 우선순위)

- **증상**:
  - `left/right_grip_pad/visuals/mesh_0/box`에 노란 스펀지 머테리얼(`SpongePrismaticVisual`)을 바인딩했는데도 뷰포트에서는 여전히 검은 고무(`material_rubber_black`)로 표시됨.
- **원인**:
  - URDF 임포트 시 생성된 `m0609_rg2_cutter_base.usd`에서 리프 `box`가 아니라 **상위 프림 `visuals/mesh_0`**에 `material_rubber_black`이 바인딩되어 있었음.
  - USD 머테리얼 해석 규칙상 상위 프림의 `material:binding`이 하위 `box`의 바인딩을 덮어써 `UsdShade.MaterialBindingAPI(box).ComputeBoundMaterial()` 결과가 계속 `material_rubber_black`으로 계산됨.
- **해결**:
  - `visuals`의 `instanceable = False` 해제 후, 리프 메시 하나만 바인딩하지 않고 `Usd.PrimRange(vis)`로 **`visuals` → `mesh_0` → `box` 전체 계층**에 `UsdShade.Tokens.strongerThanDescendants`로 바인딩 적용(칼날 `BladeSteelVisual`도 동일 적용).
  - 수정 후 `ComputeBoundMaterial()`로 최종 리프 메시의 바인딩 결과를 직접 검증해 패드(짙은 노랑)·칼날(다크 스틸 그레이)·반원뿔 팁(하늘색 메탈릭)이 모두 정상 해석됨을 확인.
