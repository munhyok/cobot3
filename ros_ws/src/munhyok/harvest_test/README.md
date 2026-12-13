# M0609 RG2 Cutter — 스펀지 패드 & 딸기 줄기 절단 단위 테스트

Doosan M0609 + OnRobot RG2 커터 그리퍼(`m0609_rg2_cutter_d455`)의 **스펀지 파지 패드 3종**과 **줄기 절단 로직 3종**을 Isaac Sim 5.1 GPU Dynamics 및 ROS2 Jazzy 제어 파이프라인 환경에서 비교·검증하기 위한 단위 테스트 패키지입니다.

---

## 1. 디렉토리 및 생성 파일 구조

### 로봇 에셋 (`../robot/`)
원본 파일(`m0609_rg2_cutter_d455.usd`, `m0609_rg2_cutter.urdf`)은 변경하지 않고, GPU Dynamics(`120 Hz`, `TGS`, `CCD`)가 설정된 새 파일로 분리했습니다.

> **최종 채택 모델**: ROS2 수확 파이프라인 주력 모델은 **Prismatic 스펀지 + 반원뿔 니퍼 가이드 팁 (`prismatic_nipper` — `m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd`)** 입니다. (기존 `prismatic`에 스펀지·칼날은 유지하면서 외측 저마찰 반원뿔 팁을 추가해 다중 줄기 헤쳐내기 대응)

| 파일 | 방식 | 패드/팁 색상 | 핵심 물리 설정 | 특징 |
| --- | --- | --- | --- | --- |
| `m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd` | **최종 추천: Prismatic + 반원뿔 니퍼 팁** | 짙은 노란 패드 + 하늘색 강철 반원뿔 팁 + 다크 스틸 칼날 | Prismatic 패드 + 좌·우 핑거 끝단 반원뿔 가이드 팁 (`L=22 mm`, 내측 평탄 `X=±19.5 mm`, 외측 저마찰 `μ=0.15, combine="min"`) | 다중 줄기 헤쳐내기 + 완전 폐쇄 시 팁 간섭 0 |
| `m0609_rg2_cutter_sponge_prismatic_nipper.urdf` | 니퍼 팁 포함 URDF | 짙은 노란 패드 + 하늘색 팁 + 스틸 칼날 | `left/right_nipper_tip.stl` (`rg2/meshes/visual/`) + prismatic 패드 | `nipper_tip.py`로 메시 생성 |
| `m0609_rg2_cutter_d455_sponge_prismatic.usd` | **1. Prismatic 스프링-댐퍼** | 노란색 | X축 `PhysicsPrismaticJoint` (`10 mm` 압축), `stiffness=500 N/m`, `damping=15 N·s/m`, `staticF=1.8` | 뭉툭한 기본 팁 (단일 줄기 기준선) |
| `m0609_rg2_cutter_sponge_prismatic.urdf` | 1번 전용 URDF | 노란색 | `left/right_grip_pad_joint` prismatic (`±10 mm`) | 표준 URDF 기구학 반영 |
| `m0609_rg2_cutter_d455_sponge_compliant.usd` | **2. Compliant Contact** | 민트색 | `PhysicsFixedJoint` 유지, `compliantContactStiffness=250 N/m`, `damping=15 N·s/m`, `staticF=2.0` | 기존 DOF 수 유지, 연산량 최소 |
| `m0609_rg2_cutter_d455_sponge_deformable.usd` | **3. FEM Deformable Body** | 오렌지색 | `4×4×4` 정형 사면체 메시 `PhysxDeformableBodyAPI` (`1.5 MPa`, `poissons=0.25`, `dynamicFriction=8.0`, `solverIter=48`) + 후면 `4 mm` `sponge_mount_collider` 부착 | 실제 스펀지 변형 시각화 (GPU 필수) |

### 단위 테스트 코드 (`harvest_test/`)
- `strawberry_rig.py`: 매달린 딸기 테스트 지그(`R=1.6 mm`, 길이 `64 mm` 줄기 + `30 g` 과육 + 수확 바구니) 생성 — **다분절 Rigid Body + 탄성 D6 굽힘 조인트(`--stem-flexibility`)** 지원
- `cutting_modes.py`: 절단 로직 3종 구현
- `ros2_bridge_setup.py`: ROS2 Jazzy OmniGraph 브리지(`/clock`, `/joint_states`, `/joint_command`)
- `run_harvest_unit_test.py`: 5단계 자동 수확 단위 테스트 및 3×3 벤치마크 실행기
- `run_ros2_test.sh`: Isaac Sim 5.1 내장 ROS2 Jazzy 라이브러리 환경변수를 자동 설정하는 실행 래퍼
- `benchmark_results.csv`: `--matrix` 벤치마크 실행 결과 CSV
- `TROUBLESHOOTING.md`: 구현·검증 과정에서 발생한 주요 이슈(Deformable 쿠킹/부착/마찰, `dynamic_split` 텔레포트 속도, ROS2 Jazzy 브리지 등)와 해결 방법 정리

---

## 2. 그리퍼 기구 배치 및 컷팅 전략

`m0609_rg2_cutter.urdf` 기준 그리퍼 로컬 좌표계(`+Z`: 전방 접근 방향):
- **스펀지 패드**: `local Y = +5 mm` (`-2 ~ +12 mm`), `local Z = 31 ~ 53 mm`
- **가위 칼날**: `local Y = +21 ~ 22 mm` (패드보다 **`+Y`로 약 `16.5 mm` 위쪽**), `local Z = 31 ~ 53 mm`

### 적용된 5단계 수확 시퀀스
1. **Approach (수평 직선 진입)**: 그리퍼 `+Y`축이 **위쪽(식물/화방 방향)**을 향하도록 수평 정렬(`q_wxyz = [0.5, 0.5, 0.5, 0.5]`)한 뒤 열린 상태(`finger_joint = 0`)로 전방 `7 cm` 앞에서 직선 진입.
2. **Pre-grasp (선파지 & 감쇠)**: `finger_joint → 1.06 rad`까지 저속 폐쇄 후 `0.2 s` 정지해 줄기 흔들림을 감쇠시키고 중앙 정렬.
3. **Cut (전단 폐쇄)**: `finger_joint → 1.165 rad`까지 닫아 스펀지를 압축하면서 칼날 교차 전단.
4. **Retreat & Carry (수평 후퇴 후 이송)**: 상단 줄기 간섭을 피하기 위해 진입 역방향(`-X`)으로 `8 cm` 수평 후퇴한 뒤 바구니 상단으로 이동.
5. **Release (방출)**: 바구니 위에서 `finger_joint → 0` 개방 후 안착 여부 판정.

---

## 3. 절단 로직 3종 비교

| 모드 (`--cut-mode`) | 동작 원리 | 칼날-줄기 충돌 | 장점 / 주의점 |
| --- | --- | :---: | --- |
| **`conditional_joint`** | 4마디 줄기(`breakForce=inf`)에서 `finger_joint >= cut_angle` **AND** 칼날 교차 영역 내 마디의 `FixedJoint` 해제 | 필터링(OFF) | 조기 절단/튕김 없음. 제어 파이프라인 검증에 가장 안정적 |
| **`dynamic_split`** | 단일 줄기에서 절단 조건 충족 시 실제 칼날 높이 `z_blade`에 맞춰 상단 잔여 줄기 / 하단 수확 딸기로 실시간 스왑 | 필터링(OFF) | 임의 높이에서도 정확히 칼날 위치에서 깔끔하게 분할 (`z_err ≈ 0.0 mm`) |
| **`breakable_joint`** | 4마디 줄기의 `FixedJoint`에 실제 `breakForce / breakTorque` 설정 (기본 `3.5 N / 0.025 N·m`) | 활성(ON) | 순수 물리 전단 파단. 스펀지/줄기 강성에 민감해 파라미터 튜닝 필요 |

---

## 4. 실행 방법

### 4-1. GUI 단일 테스트 (내장 5단계 자동 시퀀스 + Stop 원위치 복구)
```bash
/home/ubuntu/isaacsim/python.sh /home/ubuntu/cobot3_ws/isaacpjt/M0609/harvest_test/run_harvest_unit_test.py \
    --sponge prismatic_nipper \
    --cut-mode dynamic_split \
    --keep-open
```
- `--sponge`: `prismatic_nipper` (기본) | `prismatic` | `compliant` | `deformable`
- `--cut-mode`: `conditional_joint` | `dynamic_split` | `breakable_joint`
- GUI에서 **Stop (■)** 버튼을 누르면 로봇 관절·링크와 딸기 줄기/조인트가 원래 초기 위치로 자동 복구되며, 다시 **Play (▶)**를 누르면 5단계 시퀀스를 재실행합니다.

### 4-1-B. 다중 줄기 가닥 헤쳐내기 테스트 (`--cluster`)
목표 빨간 딸기 양옆(`±18 mm`, `±30 mm`)에 미성숙 연두색 방해 딸기 줄기 4가닥을 배치하고, 반원뿔 팁이 방해 줄기를 양옆으로 헤쳐내며 목표 줄기만 선택 절단·수확하는지 테스트합니다.
```bash
# 반원뿔 니퍼 팁으로 다중 줄기 헤쳐내기 (GUI 확인)
/home/ubuntu/isaacsim/python.sh /home/ubuntu/cobot3_ws/isaacpjt/M0609/harvest_test/run_harvest_unit_test.py \
    --sponge prismatic_nipper \
    --cut-mode dynamic_split \
    --cluster \
    --keep-open

# 기존 뭉툭한 팁과 비교 테스트 (동일 클러스터 조건)
/home/ubuntu/isaacsim/python.sh /home/ubuntu/cobot3_ws/isaacpjt/M0609/harvest_test/run_harvest_unit_test.py \
    --sponge prismatic \
    --cut-mode dynamic_split \
    --cluster \
    --keep-open
```
- `--num-distractors 2` 또는 `4`로 방해 줄기 개수를, `--approach-finger-rad 0.90`으로 진입 시 그리퍼 개도를 직접 조절할 수 있습니다.

### 4-2. ROS2 Jazzy 연동 테스트 (외부 제어 노드 제어)
내장 ROS2 Jazzy 라이브러리가 자동 설정되는 `run_ros2_test.sh`를 사용합니다.
```bash
# 외부 ROS2 노드가 /joint_command로 직접 제어하는 모드
/home/ubuntu/cobot3_ws/isaacpjt/M0609/harvest_test/run_ros2_test.sh \
    --sponge prismatic \
    --cut-mode dynamic_split \
    --ros2-manual
```
- **발행 토픽**: `/clock`, `/joint_states`
- **구독 토픽**: `/joint_command` (`sensor_msgs/JointState`, 조인트 **이름 기반** `joint_1`~`joint_6`, `finger_joint`)
  - 이름 기반 제어이므로 패드 조인트 2개가 추가된 `prismatic` 모델도 기존 ROS2 제어 코드 수정 없이 동일하게 동작합니다.
  - Articulation 루트는 `/World/m0609_rg2_cutter/root_joint`에 연결됩니다.

### 4-3. 유연 줄기 + 오차·기울기 스트레스 테스트
```bash
/home/ubuntu/isaacsim/python.sh /home/ubuntu/cobot3_ws/isaacpjt/M0609/harvest_test/run_harvest_unit_test.py \
    --sponge prismatic \
    --cut-mode dynamic_split \
    --stem-flexibility soft \
    --y-offset 0.004 \
    --z-offset -0.006 \
    --tilt-deg 12 \
    --keep-open
```

### 4-4. 3×3 전체 매트릭스 자동 벤치마크 (Headless)
```bash
/home/ubuntu/isaacsim/python.sh /home/ubuntu/cobot3_ws/isaacpjt/M0609/harvest_test/run_harvest_unit_test.py \
    --matrix --headless
```
실행 후 콘솔에 9조합 요약표가 출력되며 `harvest_test/benchmark_results.csv`에 저장됩니다.

---

## 5. 주요 CLI 옵션

| 옵션 | 기본값 | 설명 |
| --- | --- | --- |
| `--sponge` | `prismatic_nipper` | 스펀지 모델 선택 (`prismatic_nipper`, `prismatic`, `compliant`, `deformable`) |
| `--cut-mode` | `conditional_joint` | 절단 방식 선택 (`conditional_joint`, `dynamic_split`, `breakable_joint`) |
| `--cluster` | `False` | 다중 줄기 클러스터 테스트 활성화 (방해 줄기 4가닥 스폰 + 좁은 진입 개도 `0.90 rad`) |
| `--num-distractors` | `0` | 방해 줄기 개수 직접 지정 (`0`, `2`, `4`) |
| `--approach-finger-rad` | 자동(`0.0` / `0.90`) | 접근 중 `finger_joint` 개도 (`rad`) |
| `--ros2` | `False` | ROS2 OmniGraph 브리지 활성화 |
| `--ros2-manual` | `False` | `--ros2`와 함께 사용 시 자동 시퀀스 없이 외부 ROS2 명령 대기 |
| `--headless` | `False` | GUI 없이 고속 실행 |
| `--matrix` | `False` | 스펀지 3종 × 절단 3종(9조합) 일괄 실행 및 CSV 저장 |
| `--x-offset` / `--y-offset` / `--z-offset` | `0.0` | 딸기 위치 오프셋 (`m`, X: 전후, Y: 좌우, Z: 상하) |
| `--stem-flexibility` | `medium` | 줄기 굽힘 유연성 (`rigid`: FixedJoint, `medium`: 실제 줄기 D6 굽힘 스프링, `soft`: 매우 연한 줄기 D6) |
| `--tilt-deg` | `0.0` | 줄기 기울기 (`deg`, 월드 X축 기준) |
| `--fruit-mass` | `0.030` | 딸기 과육 질량 (`kg`) |
| `--cut-angle` | `1.130` | Mode 1·2 절단 트리거 `finger_joint` 각도 (`rad`) |
| `--break-force` / `--break-torque` | `3.5` / `0.025` | Mode 3 물리 파단 임계값 (`N`, `N·m`) |
| `--keep-open` | `False` | GUI 테스트 종료 후 창 유지 |

---

## 6. 검증 결과 요약 (Isaac Sim 5.1 GPU Dynamics, `30 g` 딸기)

| 스펀지 | 절단 방식 | 결과 | 절단 각도 (`rad`) | 높이 오차 | 최대 튕김 속도 | 이송 슬립 | 비고 |
| --- | --- | :---: | :---: | :---: | :---: | :---: | --- |
| **Prismatic** | `conditional_joint` | **PASS** | `1.136` | `0.09 mm` | `0.03 m/s` | `0.6 mm` | 가장 안정적 (추천) |
| **Prismatic** | `dynamic_split` | **PASS** | `1.136` | `0.00 mm` | `0.13 m/s` | `3.1 mm` | 임의 높이 정위치 절단 (추천) |
| **Compliant** | `conditional_joint` | **PASS** | `1.136` | `0.01 mm` | `0.09 m/s` | `1.9 mm` | 기존 DOF 유지 |
| **Compliant** | `breakable_joint` | **PASS** | `1.154` | `0.30 mm` | `0.05 m/s` | `4.6 mm` | 순수 물리 전단 파단 성공 |
| **Prismatic / Deformable** | `breakable_joint` | 조건부 | `1.154~1.161` | — | — | `1.0~2.6 mm` | 후퇴 당김 시 파단 (`breakForce` 민감) |
| **Deformable** | `conditional_joint` | **PASS** | `1.131` | `0.10 mm` | `0.17 m/s` | `1.6 mm` | 고마찰(`8.0`)·강성(`1.5 MPa`) 튜닝 후 안정 파지/방출 |
| **Deformable** | `dynamic_split` | **PASS** | `1.130` | `0.00 mm` | `0.16 m/s` | `1.3 mm` | 고마찰(`8.0`)·강성(`1.5 MPa`) 튜닝 후 안정 파지/방출 |

#### 유연 줄기(탄성 D6 굽힘 조인트) + 좌우 `4 mm` 오프셋(`--y-offset 0.004`) 검증
| 스펀지 | 절단 방식 | 줄기 유연성 | 선파지 흔들림 (`sway`) | 결과 | 높이 오차 | 이송 슬립 |
| --- | --- | :---: | :---: | :---: | :---: | :---: |
| **Prismatic** | `conditional_joint` | `medium` | `5.8 mm` | **PASS** | `0.0 mm` | `0.6 mm` |
| **Prismatic** | `dynamic_split` | `medium` | `6.8 mm` | **PASS** | `0.0 mm` | `3.3 mm` |
| **Prismatic** | `conditional_joint` | `soft` | `5.8 mm` | **PASS** | `0.0 mm` | `0.2 mm` |

#### 다중 줄기 클러스터 헤쳐내기 비교 (`--cluster`, 방해 줄기 4가닥, `q_approach=0.90 rad`)
| 그리퍼 | 절단 방식 | 방해 줄기 4가닥 바깥쪽 헤쳐내기 (`mm`) | 선파지 흔들림 | 이송 슬립 | 결과 |
| --- | --- | --- | :---: | :---: | :---: |
| **반원뿔 니퍼 (`prismatic_nipper`)** | `dynamic_split` | **`[+5.7, +5.7, +4.8, +4.9]`** | `0.6 mm` | **`0.4 mm`** | **PASS** |
| **반원뿔 니퍼 (`prismatic_nipper`)** | `conditional_joint` | **`[+5.7, +5.7, +5.1, +5.1]`** | `0.2 mm` | **`0.3 mm`** | **PASS** |
| **기존 뭉툭 팁 (`prismatic`)** | `dynamic_split` | `[+1.6, +1.5, +2.4, +2.5]` (방해 줄기 간섭) | `4.7 mm` | 낙하 | **FAIL** |

---

## 7. 파라미터 튜닝 위치 (Isaac Sim USD)

- **Prismatic 강성/댐핑**: `/m0609_rg2_cutter/joints/left(right)_grip_pad_joint` → `drive:linear:physics:stiffness` (기본 `500`), `damping` (기본 `15`)
- **Compliant 유연 접촉**: `/m0609_rg2_cutter/Looks/SpongeCompliantPhysicsMaterial` → `physxMaterial:compliantContactStiffness` (기본 `250`), `compliantContactDamping` (기본 `15`)
- **Deformable 소프트바디**: `/m0609_rg2_cutter/Looks/SpongeDeformablePhysicsMaterial` → `physxDeformableBodyMaterial:youngsModulus` (기본 `1.5e6`), `dynamicFriction` (기본 `8.0`)
- **외부 씬에서 참조 시**: `defaultPrim`(`/m0609_rg2_cutter`)만 로드되므로, 사용 중인 씬의 `PhysicsScene`에서 **`Enable GPU Dynamics = True`**를 반드시 켜야 합니다(특히 Deformable 모델).
