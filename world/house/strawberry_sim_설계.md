# 딸기 수확 시뮬레이터 설계 (Isaac Sim + ROS2 Jazzy)

> 기능 폴더: `world/house/` (로봇 코드는 `machine/`, 공용은 `common/`. 예전 `ws/src/djshs2017/strawberry_sim/`)
> 범위: 로봇·그리퍼 선정 / 딸기 mesh·랜덤 배치 / 손상 없는 수확 / Isaac Sim 적용 / 2주 일정
> 원칙: **2주 안에 끝낼 수 있는 것부터**. 표의 ★ 개수 = 2주 내 구현 가능성 (★★★ 가장 높음)

---

## 0. 결론 (권장 조합)

| 역할 | 1순위 (먼저 구현) | 이유 |
|---|---|---|
| 수확 암 | **UR5e** (Isaac 내장) — 실물 시연이 목표면 **Doosan M0609** | UR5e 는 에셋·RMPflow·cuRobo 설정이 기본 제공. M0609 는 팀에 ROS2 Jazzy + MoveIt + RG2 통합 패키지가 이미 있음 |
| 이동 | **가상 레일 카트 + 리프트** (prismatic X·Z 관절) | 내비게이션 없이 통로를 따라 1축 이동. 구성도의 AMR+리프트 기둥을 가장 싸게 흉내냄 |
| 엔드이펙터 | **2지 그리퍼 + "절단 이벤트"** (손가락이 닫히면 CutJoint 해제 + 과경 고정) | 실제 날 절단을 물리로 풀 필요 없이 관절 해제로 처리 |
| 인식 | **Isaac 카메라(RGB-D) + D455 에셋** → GT 먼저, 이후 YOLO + HSV 착색률 | GT 로 수확 루프를 먼저 완성하고 인식은 나중에 붙임 |
| 상자 교환 | **카트가 교환대로 복귀 → 상자 교체** (1차는 텔레포트, 시간 남으면 고정 암) | 별도 로봇 없이 시나리오 완성 |
| 딸기 | **procedural mesh + 식물학 규칙 기반 배치** (이 폴더 코드) | 이미 구현·검증됨. 성숙도 → 색 → 착색률 GT 자동 생성 |

---

## 1. 환경 확인 결과 (중요)

이 PC 에서 직접 확인한 값과 요청서가 다릅니다.

| 항목 | 요청서 | 실제 확인값 | 영향 |
|---|---|---|---|
| OS | Ubuntu 22.04 | **Ubuntu 24.04.5** | ROS2 Jazzy 는 24.04 가 정식 지원이라 오히려 유리. Isaac Sim 5.x 도 24.04 지원 |
| GPU | RTX 5080 Laptop | **RTX 5060 Laptop** (드라이버 595) | 8 GB VRAM 이면 Isaac Sim 최소 사양 근처. 다른 노트북이 5080 이면 **Isaac Sim 은 5080 쪽에서** 돌리는 게 좋음 |
| Isaac Sim | — | 이 PC 에는 설치되어 있지 않음 | RTX 50 시리즈(Blackwell)는 **Isaac Sim 5.x** 권장 |

### 노트북 2대 역할 분담

```
[Laptop A: Isaac Sim (GPU 큰 쪽)]                     [Laptop B: ROS2 Jazzy]
  물리 + 렌더링 + ROS2 Bridge                            인식 (YOLO + HSV 착색률)
  /camera/rgb, /camera/depth, /joint_states, /tf  ──▶    수확 상태머신 (탐색→판정→수확→적재→교환)
  /strawberry/gt (GT, 디버그용)                    ◀──   MoveIt2 / IK → /joint_command, /cart_cmd
                       유선 LAN, 같은 ROS_DOMAIN_ID, 같은 RMW
```
- 카메라는 640×480 @15 Hz 정도로 낮춰 네트워크 부하를 줄인다.
- 양쪽 `RMW_IMPLEMENTATION` 을 같게 맞춘다 (Isaac Sim 내부 ROS2 라이브러리 기본은 Fast DDS).

---

## 2. 역할별 로봇 후보 (각 5가지)

### 2-A. 수확 암 (Manipulator)
고설 거터 높이 1.0 m, 딸기 높이 0.75~0.9 m, 통로 중심에서 거터 가장자리까지 약 0.45 m 이므로 **도달 거리 0.85 m 이상 + 리프트**면 충분하다.

| # | 로봇 | 도달/가반하중 | Isaac Sim 지원 | 장점 | 단점 | 2주 |
|---|---|---|---|---|---|---|
| 1 | **UR5e** | 850 mm / 5 kg | 내장 에셋, RMPflow·Lula·cuRobo 설정 제공 | 바로 사용 가능, 예제 많음, 구성도 외형과 유사 | 실물 연계 시 팀 장비 아님 | ★★★ |
| 2 | **Doosan M0609** | 900 mm / 6 kg | URDF → USD import 필요 (`dsr_description2`) | 팀에 Jazzy+MoveIt+RG2 패키지 있음, 실물 sim-to-real 가능 | 관절 drive 튜닝·충돌체 정리 필요, Lula 설정 직접 작성 | ★★☆ |
| 3 | Franka FR3 / Panda | 855 mm / 3 kg, 7축 | 내장 에셋 + 그리퍼, 공식 예제 가장 많음 | 7축이라 잎 사이 회피 자세 여유 | 외형이 농업용과 거리감, 가반하중 작음 | ★★★ |
| 4 | UR10e | 1300 mm / 12.5 kg | 내장 에셋 + RMPflow | 리프트 없이 높이·양쪽 거터 모두 커버 | 1.2 m 통로에서 팔이 커서 거터 충돌 위험 | ★★☆ |
| 5 | Kinova Gen3 | 902 mm / 4 kg, 7축 | 내장 에셋, cuRobo 지원 | 가볍고 슬림 → 좁은 통로 유리 | RMPflow 설정 지원 여부를 버전별로 확인해야 함 | ★★☆ |

### 2-B. 이동 플랫폼 (재배 라인 사이 주행)
| # | 방식 | Isaac Sim 지원 | 장점 | 단점 | 2주 |
|---|---|---|---|---|---|
| 1 | **가상 레일 카트 + 리프트** (prismatic X, Z 관절을 URDF 에 추가) | URDF/USD 직접 작성 | 내비게이션 불필요, 위치 정확, 로봇과 한 articulation | 통로 전환은 Y 축 추가 또는 순간이동 | ★★★ |
| 2 | Nova Carter + 리프트 기둥 | 내장 에셋, Nav2 예제 | ROS2 Nav2 그대로 사용 | 암 장착 시 무게중심·흔들림 튜닝 | ★★☆ |
| 3 | Clearpath Ridgeback (+ Franka) | Isaac Lab 에 Ridgeback-Franka 모바일 매니퓰레이터 | 전방향 이동, 암 일체형 예제 존재 | 암 교체(UR/M0609) 시 재구성 필요 | ★★☆ |
| 4 | Clearpath Jackal / Husky | 내장 에셋 | 차동구동, ROS2 생태계 풍부 | 크기 작음(Jackal) / 큼(Husky), 암 장착 직접 구성 | ★☆☆ |
| 5 | 온실 난방파이프 레일 대차 (실제 국내 온실 방식) | 직접 모델링 (파이프 + 바퀴 joint) | 실제 현장과 같은 구조 → 발표 설득력 | 바퀴-파이프 접촉 물리 튜닝 필요 | ★☆☆ |

### 2-C. 엔드이펙터 (가위로 과경 절단 + 잡기)
| # | 방식 | Isaac Sim 구현 | 과실 손상 | 2주 |
|---|---|---|---|---|
| 1 | **2지 그리퍼 + 절단 이벤트** (한쪽 손가락에 날, 반대쪽에 고무 패드: 자르면서 과경을 문다) | 닫힘 + 과경이 jaw 안에 있음 → `CutJoint` 해제 + 과실 고정(키네마틱/관절) | 과경만 접촉 → 0에 가까움 | ★★★ |
| 2 | 기존 OnRobot RG2 + 가상 절단 | 팀 URDF import, 위와 같은 이벤트 로직 | 동일 | ★★☆ |
| 3 | Robotiq 2F-85 + 날 손가락 | 내장 에셋, 손가락 mesh 만 교체 | 동일 | ★★☆ |
| 4 | Surface Gripper (흡착식 부착) | Isaac 내장 Surface Gripper 로 과경 Stub 에 부착 | 실제 동작과는 다르지만 가장 안정적인 "잡기" | ★★★ (1번의 잡기 수단으로 같이 사용 권장) |
| 5 | 소프트 핑거로 과실을 감싸 비틀어 따기 (Fin-ray / 공압) | 변형체(deformable) 필요, 또는 강체 근사 | 과실 접촉 → 압력 관리 필요 | ★☆☆ |

> 가는 과경(지름 3~4 mm)을 **마찰만으로** 잡는 건 PhysX 에서 미끄러지기 쉽다. 손가락은 보이는 용도로 쓰고, 실제 고정은 **부착(Surface Gripper, 고정 관절 또는 키네마틱 전환)** 으로 처리한다. 이 폴더의 데모는 키네마틱 전환 방식이다.

### 2-D. 인식 센서
| # | 센서 | Isaac Sim | 비고 | 2주 |
|---|---|---|---|---|
| 1 | **Isaac 기본 Camera + depth annotator** | 기본 기능 | 가장 단순, Replicator 와 바로 연결 | ★★★ |
| 2 | Intel RealSense D455 | 내장 에셋 | 팀은 D435 실물 보유 → 같은 계열, ROS2 토픽 호환 | ★★★ |
| 3 | Stereolabs ZED X | 내장 에셋 | 넓은 화각·스테레오 | ★★☆ |
| 4 | Orbbec Gemini 2 / Femto | 내장 에셋 | ToF 기반 근거리 정밀 | ★★☆ |
| 5 | 손목(eye-in-hand) + 전방(eye-to-hand) 2대 구성 | 위 카메라 2개 | 전방 = 탐색/성숙도, 손목 = 절단점 정밀 위치 | ★★☆ |

### 2-E. 상자 교환
| # | 방식 | 구현 | 2주 |
|---|---|---|---|
| 1 | **카트가 교환대로 복귀 → 상자 교체를 이벤트로 처리** (가득 찬 상자 → FullCrateZone, 빈 상자 → 카트) | 상자 prim 위치를 바꾸는 스크립트 | ★★★ |
| 2 | 수확 암이 직접 상자를 교체 (상자 손잡이 잡기) | 암 1대로 해결, 무게 0.5~1 kg 이라 가반하중 충분 | ★★☆ |
| 3 | 교환대 고정 암 (구성도의 기둥 위치에 UR10e / M1013) | 두 번째 로봇 + 상자 pick&place | ★★☆ |
| 4 | 컨베이어/롤러 + 카트 리프트로 밀어내기 | Isaac Conveyor 확장 + prismatic 푸셔 | ★☆☆ |
| 5 | 별도 운반 AMR (iw.hub 같은 물류 AMR) 이 상자를 셔틀 | 내장 에셋, 다중 로봇 조율 필요 | ★☆☆ |

---

## 3. 사실적인 딸기 mesh + 랜덤 위치 (5가지)

![성숙도별 생성 결과](docs_img/berry_ripeness.png)

| # | 방법 | 형상 | 위치 랜덤화 | 사실감 | 2주 |
|---|---|---|---|---|---|
| 1 | **Procedural 파라미터 mesh** (이 폴더 `strawberry_mesh.py`) | 회전체 프로파일 `r(t)=R·tᵖ(1−t)ᵠ` + 둘레 굴곡 + 저주파 노이즈, 씨는 피보나치 격자 홈+점, 꽃받침 mesh | 개체마다 크기·종횡비·굴곡 랜덤 | 중상. 성숙도에 따라 **끝부터·햇빛 쪽부터** 붉어짐 → 착색률 GT 자동 계산 | ★★★ (완료) |
| 2 | **식물 구조 기반 배치** (이 폴더 `plant_model.py`, `farm_layout.py`) | (1과 결합) + 잎·줄기 mesh | 포기 간격 25 cm → **생육 모델(적산온도)이 정식 후 N일째의 잎·화방·꽃·과실 상태를 계산** → 화방 신장 후 가장자리 넘어 늘어짐 → thyrse 분기(1→2→4) → 봉오리/꽃/과실/수확 흔적. 1차 과실이 가장 크고 먼저 익음, 충돌 거부 샘플링 (`strawberry_growth_분석.md`) | 상. 화방 단위 군집, 같은 화방 안에서 성숙도가 섞이고 잎이 과실을 일부 가림 | ★★★ (완료) |
| 3 | 에셋 라이브러리 + PointInstancer | Blender 로 만든 고품질 딸기 10~20종 (또는 CC0 3D 에셋) + 성숙도별 텍스처 | PointInstancer 로 수백 개 배치, 프로토타입 index 랜덤 | 상 (텍스처 품질 좋음). 단 물리/절단은 개별 prim 이 필요 | ★★☆ |
| 4 | Replicator 도메인 랜덤화 | 1 또는 3의 에셋 사용 | `rep.randomizer` 로 프레임마다 위치·회전·재질·조명·카메라 랜덤 | 인식 학습 데이터 다양성 최고 | ★★☆ (2주차 YOLO 학습용) |
| 5 | 3D 스캔 / 생성형 3D | 사진 측량(photogrammetry) 또는 이미지→3D 모델(Hunyuan3D, TRELLIS 등) | 1~4 중 하나와 결합 | 실물 질감 그대로. 결과물 정리(폴리곤 감량, 충돌체)가 필요 | ★☆☆ |

![배치 결과 (seed 0)](docs_img/farm_layout.png)

**권장**: 1+2 로 씬과 GT 를 만들고(완료), 인식 학습이 필요해지면 4(Replicator)로 같은 딸기를 조명/카메라/가림만 바꿔 대량 렌더링.

### 3-1. 포기(잎·줄기) 생성 구조

| 통로에서 본 모습 | 위에서 본 모습 |
|---|---|
| ![통로 시점](docs_img/plant_aisle_view.png) | ![위 시점](docs_img/plant_top_view.png) |

(미리보기는 matplotlib 으로 그린 것이라 앞뒤 가림이 부정확함. 실제 형상은 Isaac Sim 렌더에서 확인)

```
                 잎 (잎자루 + 3출엽, 144° 간격으로 돌아가며 나옴)
                    \ | /
   ────────────── 크라운 ──────────────  ← 거터 윗면(배지), 높이 1.0 m
   │   거터 0.3 m   ╲___   화방 줄기: 위로 솟았다가 가장자리를 넘어감
   │                │   ╲
   └────────────────┘    ● 마디 ─┬─ 1번과 과경 ── 꽃받침 ── 딸기
                                  ├─ 2차 분지 ── 과경들 ── 딸기
                                  └─ 2차 분지 ── 과경들 ── 딸기
```

| 부위 | 생성 방법 (`plant_mesh.py`, `plant_model.py`) | 랜덤 요소 |
|---|---|---|
| 크라운 | 짧은 원뿔대. 베드마다 2줄(베드 중심 ±8 cm), 주간 20 cm, 두 줄은 반 칸 엇갈림 | 위치 ±2 cm (X), ±1 cm (Y) |
| 잎자루 | 3차 베지어 곡선을 따라 원을 쓸어 만든 관 (꼬임 없는 parallel transport 프레임). 방향 = 출현 순번 × 144° (2/5 엽서) | 길이 10~22 cm, 잎 나이(phyllochron 130 °C·일 단위)에 따라 펼쳐지는 중 → 성엽(72~85°) → 오래된 잎(눕고 처짐), 밑동 붉은 기 |
| 잎몸 | 소엽 3장. 타원 외곽 × 톱니 10~14개, 주맥 따라 V자 접힘, 끝 처짐, 비틀림. 주맥은 밝게, 가장자리는 어둡게 정점 색 | 가운데 소엽 6~9 cm, 양쪽 소엽 ±35~55°, 새 잎은 작고 연두색 |
| 화방 줄기 | 크라운 → 위로 → 가장자리 위 → 바깥 아래로 내려가는 베지어. 90 %는 자기 줄 쪽(통로 쪽)으로 나옴 (정식 때 화방 방향을 통로 쪽으로 맞추는 관행). **거터 윗면을 뚫으면 들어 올려 다시 계산**. 첫 봉오리 후 경과 GDD 로 신장 → 어린 화방은 잎 사이, 자라면 가장자리 밖 | 방향 ±25°, 가장자리 밖 최대 약 6 cm, 늘어짐 4~14 cm |
| 분기·과경 | closed thyrse: 끝 마디에 1차 꽃, 분지 2개 끝에 2차 꽃, 그 분지에서 3차 꽃 (적화로 화방당 6/3/3개). 과경 끝은 과실이 클수록 수직 | 과경 3~8 cm, 퍼짐 ±50° |
| 꽃·봉오리 | 봉오리 = 녹색 타원(개화 직전 끝이 하얌), 꽃 = 흰 꽃잎 5장 + 노란 꽃턱 + 꽃받침 | 차수 순서로 개화 (1차 → 2차 → 3차) |
| 과실 | `strawberry_mesh.py` (위 1번 방법). 과경 끝 접선 방향으로 매달림. 수확된 자리는 절단된 과경만 남음 | 크기 = 최종 무게(0.05 × 수과 수 × 수정률 + 2 g) × S자 비대, 색 = 개화 후 진행도, 수정률 87 % 미만이면 기형 경향 |

- **mesh 합치기**: 포기마다 `Foliage`(잎 전부), `Stems`(줄기 전부), `Flowers`(꽃·봉오리) 1개씩만 만든다. 하우스 전체는 `--detail low`(기본)로 잎·과실 해상도를 낮추고, 근접 촬영 구간만 `--detail high` 로 만든다.
- **배지에 얹힘**: 처진 잎이 배지 아래로 파고들면 그 정점을 배지 표면에 얹는다 (실제 배지 위에 누운 잎 모양).
- **재현성**: 포기 키 `[seed, row, line, i]` 에 부위 번호(잎 index, 화방 index, 꽃 경로)를 붙인 하위 난수열을 쓴다. 같은 seed 는 항상 같은 농장이고, `--day` 만 바꾸면 같은 포기가 자라는 모습(타임랩스)이 된다.
- **밀도 조절**: 잎 수는 `GrowthConfig.max_leaves`·`phyllochron`, 크기는 `FarmConfig.leaflet_len`·`petiole_len`. 수확 대상 비율은 `--day`(기본 75일)와 `--tmax/--tmin` 으로 조절한다.

### 3-1-1. 과실 상태: 다 자란 과실로 통일 (기본 `--fruit-mode mature`)

하우스 안 포기들은 대부분 비슷한 생육 단계에 있으므로, 기본값은 **다 자란 과실 위주**로 만든다.

| | mature (기본) | growth |
|---|---|---|
| 화방 | 열매가 맺힌 화방만 (봉오리·꽃뿐인 화방은 뺌) | 생육 모델 그대로 |
| 꽃 자리 | 전부 과실 (화방당 1화방 6개, 이후 3개) | 봉오리 / 꽃 / 녹색과 / 수확된 자리 |
| 과실 | 약 70 % 다 자란 과실 (크기 100 %, 착색 거의 100 %)<br>약 30 % 살짝 덜 자란 과실 (크기 85~95 %, 착색 시작~약 75 %) | 진행도에 따라 녹색과~과숙 |
| 조절 | `--unripe-fraction`, `FarmConfig.ripe_ripeness / unripe_ripeness / unripe_size` | `--day`, `--tmax/--tmin` |

![mature vs growth](docs_img/fruit_mode_mature_vs_growth.png)

- 과실마다 독립 난수열로 상태를 정하므로 `--x-range` 로 일부만 만들어도 같은 과실은 같은 상태다.
- 과실이 촘촘한 화방에서는 겹치면 과경을 조금씩 길고 넓게 다시 뽑아(최대 16회) 높이를 달리해 매단다. 그래도 자리가 없는 과실(약 5~8 %)은 뺀다.

### 3-2. 하우스 규격 (한국 일반 딸기 고설재배 단동 하우스)

| 항목 | 값 | 근거 |
|---|---|---|
| 하우스 폭 | 7.6 m (베드 6줄형) | 농촌진흥청 딸기 고설재배용 단동 비닐하우스 모델 (7.6 m / 8.9 m 두 종) |
| 측고 / 동고 | 1.7 m / 3.7 m | 같은 모델. 측고 1.7 m = 벤치 높이 1 m + 초장 40~50 cm + 작업 여유 |
| 이랑 폭 | 1.3 m = 베드 30 cm + 통로 100 cm | 같은 모델 (통로 최소 80 cm, 작업 편의로 100 cm) |
| 베드 높이 | 1.0 m | 농진청 고설 벤치 표준 |
| 하우스 길이 | 70 m (베드 65 m + 출입구 쪽 3 m + 안쪽 2 m) | [가정] 3연동 500평 농가의 베드 길이 65 m 사례에 맞춤 |
| 정식 | 베드당 2줄, 주간 20 cm, 반 칸 엇갈림 | [가정] 베드 폭 30 cm 는 2줄 재배 기준. 결과 밀도 약 7,300포기/10a (고설 약 8,000포기/10a 와 비슷) |
| 1동 면적 | 7.6 × 70 = 532 m² (약 160평) | 딸기 농가 평균 재배면적 약 0.48 ha(2020) → 이런 하우스 약 9동 |

![하우스 단면](docs_img/house_cross_section.png)
![통로 시점](docs_img/house_aisle_view.png)

- 측벽 쪽 바깥 통로는 40 cm 뿐이라 로봇이 못 들어간다 (`aisles[*].robot_ok = False`). 가장자리 베드 바깥면 딸기는 수확 대상에서 빼거나 사람이 딴다고 본다.
- 하우스 1동 생성 결과 (seed 0, 정식 75일째, `--detail low`): 포기 3,900 / 잎 약 4.9만 장 / 과실 15,291 (수확 대상 3,772, 물리 적용 5,784) / 수확된 자리 6,668 / 자리 없어 생략 1,695 (약 10 %).
  usd-core 기준 2분 30초, 메모리 0.84 GB, 베드 파일 6개 합계 608 MB (베드당 약 100 MB), GT json 23 MB.

---

## 4. 손상 없는 안정적 수확 방법

### 4-1. 핵심 원칙: 과실을 만지지 않는다
1. **과경 절단 + 과경 파지**: 꽃받침 위 1~2 cm(`cut_offset`, 기본 15 mm)를 가위로 자르면서 같은 순간 과경 끝을 물고 있는다. 과실에 걸리는 접촉력은 설계상 0 이다.
2. **수평 접근**: 통로 쪽에서 과경 높이로 수평 접근 → 과실·이웃 과실을 밀지 않는다. 마지막 10 cm 는 저속(0.05 m/s).
3. **먼저 빼고 나중에 이동**: 자른 뒤 바깥으로 12 cm 후퇴 → 위로 → 상자 쪽. 잎·이웃 과실과 부딪히지 않는다.
4. **흔들림 억제**: 매달린 과실은 진자처럼 흔들리므로 운반 중 TCP 속도·가속도를 낮게 유지한다.
5. **바닥 바로 위에서 놓기**: 상자 바닥 3 cm 위까지 내린 뒤 놓는다. 상자는 **한 층 격자 슬롯**(35칸)으로 채워 겹쳐 눌리지 않게 한다.

### 4-2. 시뮬레이션 구현 (이 폴더 코드)
```
Plants/Plant_xxxx   Foliage, Stems  ← 정적 mesh (충돌체 없음). 과경은 절단점 위까지만 포함
Berries/Berry_xxxx
  Fruit     ──(CutJoint: Fixed, world↔Fruit, 절단점)  ← 절단 = physics:jointEnabled = False
     Stub(절단점~꽃받침 과경, 그리퍼가 무는 곳) / Calyx / Body(convexHull 충돌체, 질량 3~25 g)
```
줄기를 몇 g 짜리 강체 사슬로 만들면 PhysX 에서 떨림이 심하고 튜닝 부담이 커서, 줄기·잎은 정적으로 두고 과실만 절단점에 고정했다.
- **절단**: 그리퍼가 닫히고 TCP 가 Fruit 원점(=절단점)에서 1 cm 이내 → `CutJoint` 해제 + 과실 고정.
- **놓기**: 과실 고정 해제 → 착지 직전 속도 v 로 등가 낙하 높이 `h = v²/2g` 기록.
- **손상 판정**(`DamageMonitor`): 접촉력 > 3 N 또는 낙하 > 5 cm 면 손상. 3 N 은 보수적인 출발점이며, 품종/숙도별 문헌값이나 실측으로 조정한다.
  접촉력은 Isaac 의 Contact Sensor(또는 PhysX contact report)를 Fruit/Body 에 붙여 읽으면 된다.
- **지표**: 수확 성공률, 손상률, 1개당 사이클 타임, 상자 교환 횟수.

### 4-3. 성숙도 판정
- 착색률 = 과실 표면 중 붉은 면적 비율. **80% 이상이면 수확**(`HARVEST_THRESHOLD`, 품종/출하거리에 맞게 조정).
- 시뮬레이션 GT: 정점 색으로부터 계산한 `color_ratio` (카메라가 보는 것과 같은 기준).
- 실제 인식: YOLO 로 딸기 영역(mask/bbox) → HSV 에서 빨강(H<10 또는 H>170, S·V 임계) 픽셀 비율 → 같은 기준으로 판정.
- 단계: green / white / turning / ripe / overripe (`classify_stage`).

---

## 5. Isaac Sim 적용 방법

### 5-1. 씬 생성 (완료)
```bash
cd world/house
# usd-core 만으로도 됨:  pip install usd-core numpy
# 하우스 1동 전체 (농진청 6벤치형: 7.6 m × 70 m, 베드 6줄 × 65 m, 약 3,900포기)
~/isaacsim/python.sh build_scene.py --out out/strawberry_house.usd --seed 0 --day 75
# 개발용: 구조는 전체, 포기는 0~5 m 구간만, 근접용 고해상도
~/isaacsim/python.sh build_scene.py --out out/house_dev.usd --x-range 0 5 --detail high
```
- 베드마다 `out/strawberry_house_beds/bed_XX.usd` 로 나뉘어 하우스 씬에 **payload** 로 붙는다. Isaac Sim Stage 창에서 베드 단위로 Unload/Load 해서 필요한 베드만 올릴 수 있다.
- 딸기 수거 구역(상자 교환대)·카트는 이번 단계에서 뺐다. 출입구 쪽 3 m(`front_margin`)를 그 자리로 비워 둔다.
- `--physics ripe`(기본): 성숙도 0.6 이상만 물리 적용, 나머지는 정적 → GPU 부담 감소. `all` / `none` 선택 가능.
- `out/strawberry_house_gt.json`: 하우스 치수, 딸기별 `cut_point`, `fruit_center`, `approach_dir`, `color_ratio`, `stage`, `harvestable`, 생육 정보, prim 경로, 통로 웨이포인트(폭, 로봇 주행 가능 여부).
- seed 를 바꾸면 매번 다른 농장. 같은 seed 는 항상 같은 결과(재현성).

### 5-1-1. Nova Carter 통로 주행
```bash
~/isaacsim/python.sh build_scene.py --out out/house_dev.usd --x-range 0 10        # 개발용 하우스
~/isaacsim/python.sh nova_carter_drive.py --house out/house_dev.usd                # 첫 로봇 통로 끝까지
~/isaacsim/python.sh nova_carter_drive.py --house out/house_dev.usd --serpentine --save out/sim_scene.usd
```
- 하우스 파일은 건드리지 않는다: 새 stage 에 하우스를 **sublayer** 로 겹치고 `/World/NovaCarter` 를 reference 로 넣는다. `--save` 로 저장한 씬도 하우스를 참조만 하므로 하우스를 다시 생성해도 로봇 설정이 남는다.
- 베드 payload 는 주행할 통로 양옆 베드만 불러온다 (`--beds auto`, `all`, `0,1`).
- 바퀴 관절 이름·반지름·간격은 에셋에서 자동으로 찾는다. 못 찾으면 `--wheel-joints`, `--wheel-radius`, `--wheel-base`. 에셋 경로는 버전마다 달라 4곳을 차례로 찾고, 없으면 `--asset`.
- 경로·추종 로직은 `nav_utils.py` (Isaac 없이 테스트): 출입구 쪽 대기점(x = -1.5) → 통로 중심선 유지 직진 → 안쪽 끝 공간에서 옆 통로로 이동(지그재그). 단순 차동구동 모델에서 중심선 이탈 약 1 cm.
- ⚠️ Isaac Sim 에서는 아직 실행해 보지 않음. 처음 실행할 때 확인: 에셋 경로, 앞 방향(+X 가 아니면 경고와 함께 `--yaw-offset` 안내), 실제 중심선 이탈(베드까지 여유 약 25 cm).

### 5-2. 로봇 없이 수확 흐름 검증 (1주차 마일스톤)
```bash
~/isaacsim/python.sh isaac_harvest_demo.py --usd out/strawberry_farm.usd --max 10
```
가상 그리퍼가 GT 절단점으로 가서 자르고 카트 위 상자에 담는다. 이 흐름이 되면 **가상 그리퍼 이동 부분만 실제 로봇 TCP 제어로 교체**한다.

### 5-3. 로봇 붙이기
**A. UR5e (가장 빠름)**: Isaac 내장 에셋을 `/World/Cart/ArmMount` 에 reference → RMPflow(`isaacsim.robot_motion.motion_generation`) 로 `harvest_waypoints()` 의 각 목표 자세를 순서대로 추종.

**B. M0609 (팀 자산 활용)**: 레일·리프트를 xacro 에 추가해 한 articulation 으로 import.
```xml
<!-- rail_lift_m0609.urdf.xacro (개념) -->
<link name="world"/>
<joint name="rail_x" type="prismatic">
  <parent link="world"/><child link="cart"/><axis xyz="1 0 0"/>
  <limit lower="-1.5" upper="7.0" effort="2000" velocity="0.5"/>
</joint>
<link name="cart"> ... </link>
<joint name="lift_z" type="prismatic">
  <parent link="cart"/><child link="column"/><axis xyz="0 0 1"/>
  <limit lower="0.0" upper="0.4" effort="2000" velocity="0.2"/>
</joint>
<link name="column"> ... </link>
<joint name="arm_mount" type="fixed"><parent link="column"/><child link="base_link"/></joint>
<!-- 여기에 dsr_description2 의 m0609 매크로 + RG2 매크로 include -->
```
- Isaac Sim URDF Importer → `Fix Base Link` 켜기, 관절 drive stiffness/damping 튜닝.
- 제어: (a) Lula IK/RMPflow (설정 파일은 Lula Robot Description Editor 로 생성) 또는
  (b) ROS2: Isaac 의 `/joint_states`·`/joint_command` ↔ `topic_based_ros2_control` ↔ 팀의 `m0609_rg2_moveit`.
- 레일(rail_x)·리프트(lift_z)는 IK 에서 잠그고, 통로 이동 단계에서만 따로 움직이면 IK 가 단순해진다.

### 5-4. 인식 (2주차)
1. 카메라를 손목 + 카트 전방에 배치하고 ROS2 Bridge(OmniGraph `ROS2 Camera Helper`)로 RGB/Depth 를 publish 한다.
2. 데모 스크립트가 `strawberry_<stage>` semantic label 을 붙이므로, Replicator 로 bbox/mask 를 자동 생성할 수 있다:
```python
import omni.replicator.core as rep
cam = rep.create.camera(position=(1.0, 0.0, 0.85), look_at=(1.0, 0.7, 0.85))
rp = rep.create.render_product(cam, (640, 480))
writer = rep.WriterRegistry.get("BasicWriter")
writer.initialize(output_dir="out/sdg", rgb=True, bounding_box_2d_tight=True,
                  semantic_segmentation=True, distance_to_camera=True)
writer.attach([rp])
with rep.trigger.on_frame(num_frames=2000):
    with cam:
        rep.modify.pose(position=rep.distribution.uniform((0.2, -0.1, 0.75), (5.8, 0.1, 0.95)),
                        look_at=rep.distribution.uniform((0.2, 0.6, 0.8), (5.8, 0.7, 0.9)))
    with rep.get.prims(path_pattern="/World/Lights/Sun"):
        rep.modify.attribute("inputs:intensity", rep.distribution.uniform(1000, 4000))
rep.orchestrator.run()
```
   seed 를 바꿔 여러 농장을 만들고 각각 렌더링하면 형상·배치 다양성까지 확보된다.
3. Laptop B 에서 YOLO(detect 또는 seg) 학습 → 딸기 영역 + HSV 착색률 → 성숙도 판정.
4. 절단점 = 꽃받침 윗부분(검출 영역 상단 중심) + depth → 위로 1.5 cm. 손목 카메라로 접근 직전에 다시 보정한다.

---

## 6. 2주 일정 (구현 가능성 높은 순)

| 일차 | 작업 | 완료 기준 |
|---|---|---|
| D1–2 | Isaac Sim 5.x 설치, 씬 로드, 물리 안정화 | `isaac_harvest_demo.py` 가 10개 수확·적재 |
| D3–4 | 로봇 import (UR5e 또는 M0609+레일+리프트), drive 튜닝 | 관절 명령으로 안정적으로 움직임 |
| D5–6 | GT 기반 실제 로봇 수확 (RMPflow/Lula 또는 MoveIt2), 절단 이벤트를 그리퍼에 연결 | GT 대상 80% 이상 성공 |
| D7–8 | 카메라 + Replicator 합성 데이터 → YOLO 학습 (Laptop B) | 검증 mAP 확인, 성숙도 판정 동작 |
| D9–10 | 인식 결과 → 절단점 → 수확 연동, ROS2 노트북 2대 분리 | GT 없이 수확 루프 동작 |
| D11 | 상자 가득 참 → 교환대 → 교체 (방식 2-E-1) | 시나리오 끝까지 자동 진행 |
| D12–13 | 지표 측정(성공률·손상률·사이클 타임), 시연 영상 | 결과표 + 영상 |
| D14 | 예비일 / 발표 준비 | |

---

## 7. 폴더 구성 및 검증 상태

| 파일 | 내용 | 검증 |
|---|---|---|
| `strawberry_mesh.py` | 과실·꽃받침 procedural mesh, 성숙도 색, 착색률 | ✅ 닫힌 mesh·바깥 노멀·성숙도↑→착색률↑ 테스트 |
| `plant_mesh.py` | 관(줄기)·톱니 소엽·3출엽·크라운 mesh, mesh 합치기 | ✅ 아래 포기 테스트에 포함 |
| `growth_model.py` | 적산온도 생육 모델: 잎 출현, 화방·꽃 개화, 과실 진행도·무게, 수확 | ✅ 문헌 관계식, 단계 역행 없음, 차수 순 개화, 타임랩스 일관성 |
| `plant_model.py` | 생육 상태 → 형상: 잎 배치, 화방 신장, thyrse 분기, 꽃·봉오리, 과경, 절단점 | ✅ 줄기·잎이 거터 관통 없음(seed 0~4), 절단점이 과경 위, 과실은 아래로 매달림 |
| `farm_layout.py` | 하우스·베드·정식 규격(`FarmConfig`, 농진청 단동 6벤치형), 2줄 재식, 통로 웨이포인트 | ✅ 하우스 폭 7.6 m·통로 1 m·재식 밀도, 과실 간·거터와 겹침 없음, 부분 생성 일관성 |
| `build_scene.py` | USD 씬 생성 (하우스 골조·베드별 payload·포기 mesh·과실 물리·절단 관절) + GT json | ✅ usd-core 로 생성, 관절 타깃·절단점 일치, payload 로드/언로드 확인 |
| `harvest_utils.py` | 성숙도 판정, 수확 경로, 상자 슬롯, 손상 판정 | ✅ 단위 테스트 |
| `isaac_harvest_demo.py` | Isaac Sim 가상 그리퍼 수확 데모 | ⚠️ 이전 씬(상자 교환대·카트) 기준이라 **지금 씬과 맞지 않음**. 수거 구역을 다시 넣을 때 함께 고쳐야 함 |
| `nav_utils.py` | 통로 주행 경로(한 통로 / 지그재그), 차동구동 웨이포인트 추종 | ✅ 단순 운동학 모델로 5개 통로 완주, 중심선 이탈 < 5 cm |
| `nova_carter_drive.py` | Isaac Sim: 하우스 sublayer + Nova Carter + 필요한 베드만 로드 + 통로 주행 | ⚠️ 문법 검사·stage 구성 방식만 확인. **Isaac Sim 안에서는 아직 실행해 보지 않음** |
| `test_strawberry_sim.py` | 위 검증 모음 (`python test_strawberry_sim.py`) | 15/15 통과 |

Isaac Sim 에서 처음 실행할 때 확인할 것:
- 런타임에 `physics:kinematicEnabled` / `physics:jointEnabled` 를 바꿨을 때 PhysX 에 바로 반영되는지
- 몇 g 짜리 과실이 world 고정 관절에서 떨지 않는지 (떨면 `physxRigidBody:solverPositionIterationCount` 증가, `physics_dt` 1/240)
- 정점 색(`primvars:displayColor` → UsdPreviewSurface)이 RTX 렌더러에서 과실·잎·줄기 모두 제대로 보이는지
- 하우스 전체 씬의 로딩·프레임 속도 (느리면 필요한 베드만 payload Load, 또는 `--x-range` 로 구간 생성)
