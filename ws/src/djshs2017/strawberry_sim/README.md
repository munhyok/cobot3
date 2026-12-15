# strawberry_sim — 딸기 수확 시뮬레이터

Isaac Sim 에서 한국형 고설재배 딸기 하우스를 procedural 로 만들고, 로봇이 딸기를 **과실을 만지지 않고**(과경 절단 + 과경 파지) 수확하는 흐름을 검증하는 프로젝트입니다.

![통로 시점](../../../../ros_ws/src/djshs2017/strawberry_sim/docs_img/house_aisle_view.png)

- 하우스: 농진청 단동 6벤치형 (폭 7.6 m × 길이 70 m, 베드 높이 1.0 m, 통로 1.0 m)
- 딸기: 태호님이 만든 모종 변형 USD ([`world/variants/v2`](../../../../world/variants/v2), 32종, 실사형 딸기 [`world/strawberries`](../../../../world/strawberries)) 를 자리마다 참조로 심음
- 출력: USD 씬 + 딸기별 절단점·성숙도·수확 가능 여부가 담긴 GT json
- 같은 `--seed` 는 항상 같은 농장 (자리마다 어떤 변형을 심을지 seed 로 정함)

## 빠른 시작

```bash
cd ws/src/djshs2017/strawberry_sim

# 1) 테스트 (Isaac Sim 없이 numpy 만으로 실행, pxr 가 없으면 씬 빌드 테스트는 건너뜀)
python3 test_strawberry_sim.py

# 2) 씬 생성 (usd-core 만 있어도 됨: pip install usd-core numpy)
~/isaacsim/python.sh build_scene.py --out out/strawberry_house.usd --seed 0     # 하우스 1동 전체
~/isaacsim/python.sh build_scene.py --out out/house_dev.usd --x-range 0 5       # 개발용 0~5 m 구간

# 3) Nova Carter 통로 주행 (Isaac Sim 필요)
~/isaacsim/python.sh nova_carter_drive.py --house out/house_dev.usd --serpentine

# 4) 대형 주행: 후방 적재 B(MiR250) — 수확 로봇 H(Nova Carter) — 전방 적재 A(MiR250) (Isaac Sim 필요)
python3 test_mir250.py                                   # MiR250 URDF·USD·대형 제어 검증 (Isaac 없이)
~/isaacsim/python.sh formation_drive.py --house out/house_dev.usd --serpentine   # out/mir250.usd 는 자동 생성
```

`out/` 는 `.gitignore` 에 들어 있어 생성 결과는 커밋되지 않습니다 (하우스 1동 전체는 약 600 MB).

### 다른 컴퓨터에서 준비

이 폴더와 `third_party/`를 Git으로 함께 받으면 D4 원본 ZIP 없이 실행할 수 있습니다. D4 형상 JSON은 현재 코드 위치를 기준으로 읽으며, 사용자별 절대 경로나 Codex 작업 폴더에 의존하지 않습니다.

일반 Python에서는 별도 가상환경을 사용합니다. Linux/Bash의 검증 환경은 Python 3.12.3입니다.

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python test_d4_shapes.py
python test_scene_paths.py
python build_scene.py --out out/house_small.usd --rows 1 --length 2
```

`requirements.txt`는 검증한 numpy/코어 USD 버전을 고정합니다. Isaac Sim의 `python.sh`를 사용하면 포함된 numpy/pxr를 쓰므로 이 설치 단계를 생략합니다. 일반 Python 가상환경은 USD 생성까지 지원하며, 로봇 주행·PhysX 시뮬레이션에는 별도 Isaac Sim 설치가 필요합니다. `.venv/`와 `out/`은 Git에서 제외됩니다.

### 경로 규칙과 이동형 씬

모든 생성·주행 CLI에서 상대경로는 **코드 폴더 기준**입니다. 현재 작업 폴더에 따라 `out/` 위치가 달라지지 않습니다. 절대경로·`~` 경로는 그대로 지정할 수 있으며, Nova Carter/MiR의 외부 에셋 URL도 지원합니다.

```bash
# 기본 예제: 2개 베드 × 2 m, D4 형상, 생육 65일째. USD/GT/베드를 동시에 생성
python prepare_scene.py --with-mir
# 위 하우스가 기본 입력. Isaac Sim Python에서 주행·저장
~/isaacsim/python.sh formation_drive.py --save out/share/formation.usd
```

`scene_paths.load_scene_inputs()`가 USD와 GT 존재/형식을 앱 시작 전에 확인합니다. 업로드된 `house_dev_1m_02.usd`의 GT는 저장소에 없으므로 준비 스크립트로 새 예제를 생성하세요. JSON의 `usd`, `bed_files`도 GT 파일 위치 기준 상대경로로 기록합니다.

`--save`는 `_assets/`에 로컬 USD·베드·로봇·AssetPath 텍스처를 복사하고, 복사한 레이어의 sublayer/reference/payload/텍스처를 상대경로로 저장합니다. GT는 `<이름>_gt.json`, 파일 목록은 `<이름>_bundle.json`입니다. 원본 파일과 실행 중 stage는 변경하지 않습니다. 저장 폴더 전체를 옮겨야 하며, 외부 HTTP/Omniverse URL은 그대로 남으므로 대상 PC에서도 서버 접근이 필요합니다.

MiR250 기본 USD는 동봉 URDF를 사용하므로 ROS가 필요하지 않습니다. URDF를 다시 만들 때만 현재 Python에 `xacro`와 `PyYAML`이 필요합니다. 특정 ROS 배포판/설치 경로를 `sys.path`에 강제로 넣지 않습니다.

### `build_scene.py` 주요 옵션

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--out` | `out/strawberry_house.usd` | 출력 USD. 베드별 파일은 `<이름>_beds/bed_XX.usd` 로 payload 연결 |
| `--seed` | `0` | 농장 난수 시드 |
| `--variants` | 저장소의 `world/variants/v2` | 모종 변형 USD 폴더 (`variants.json` 이 있는 곳). 이 코드 폴더만 따로 옮겼을 때 지정 |
| `--x-range X0 X1` | 전체 | 포기를 이 구간만 생성 (구조물은 전체) |
| `--rows` / `--length` | `6` / `30` | 베드 줄 수 / 베드 길이 [m] |
| `--cover` | 꺼짐 | 반투명 비닐 피복 mesh 추가 |

### 모종 (태호님 변형 USD)

- 포기는 `/World/Farm/Row_XX/PlantsV2/Plant_XXXXX/Strawberry` 에 변형 USD 를 참조한다 (`world/1m_test_v2.usd` 와 같은 경로·배치).
- 딸기는 `.../Strawberry/Plant/Variant/Truss_t/Fruit_j` 이고, 빌드할 때 `strawberry:id`, `ripeness`, `stage`, `harvestable`, `order`, `berryAsset` 속성을 덧붙인다 (변형 USD 원본은 수정하지 않음).
- 모종 USD 에는 강체·절단 관절이 없다. 절단 물리는 수확 쪽(`PlantVariantCutter`)이 실행 중에 붙인다. GT 의 `physics` 는 항상 `false`, `cut_joint` 는 `null`.
- 베드 파일은 변형 USD 를 상대경로로 참조하므로, 저장소 안에서 만든 씬은 저장소를 통째로 옮겨도 열린다. 씬만 따로 옮길 때는 `--save` 묶음을 쓴다.
- 이웃 포기끼리 딸기가 겹치는지는 검사하지 않는다 (주간 20 cm 에 화방 폭이 최대 약 20 cm 라 일부 겹친다).
- `growth_model.py`·`plant_model.py`·`strawberry_mesh.py` 로 포기와 딸기를 직접 만들던 방식은 모종 에셋이 나오기 전의 임시 구현이고, `build_scene.py` 는 더 이상 쓰지 않는다.

### 4베드 5 m 하우스 (`build_longbed.py`, 2026-12-15)

문혁님 통합 코드의 월드 베이스(`world/longbed_mir250_integration.usda`, 설정 `integration_v2/config/zones_mir250_4bed.yaml`)와
같은 하우스를 코드로 만든다. 그 월드는 태원님 장면을 바탕으로 하고, 태원님 장면은 이 폴더의 `build_scene.py` 가 만든 1 m 하우스를
Isaac 화면에서 고친 것이라 다시 만들 스크립트가 없었다. 고친 값(베드 y, 1 m 베드 5개 이음, 하우스 길이)은 `longbed_layout.py` 상수로
옮겼고, 수확 통로·구역·모종 간격·교환대 도킹 자리는 통합 zones yaml 에서 읽는다.

```bash
/media/djshs2017/isaacsim/isaac-sim-5.1.0/python.sh build_longbed.py   # pxr 만 쓴다 (usd-core 도 된다)
python3 test_longbed_layout.py                                         # pxr 이 있으면 통합 월드와 베드 치수까지 비교
```

| 출력 | 내용 |
|---|---|
| `world/greenhouse/longbed_4bed.usd` | 하우스·베드(`Row_XX`, `Row_XX_segK`)·모종 80포기(`Row_XX_V2/PlantsV2`, 통합 월드와 같은 자리·변형·방향)·바닥 표시·길 표시점 |
| `world/greenhouse/longbed_4bed_gt.json` | 설정, 모종, 수확 구역·길, 적재 로봇 도로 |
| `world/longbed_4bed_ystation.usd` (+ `_info.json`) | 위 하우스 + 교환대(도킹 (−4.8, 1.92), yaw −90°) + 적재 로봇 + 상자 + 바닥판 |
| `strawberry_transport/config/roads_longbed_4bed.yaml` | 적재 로봇 도로 지도 (자동 생성, 교환대 범위는 USD 에서 잰다) |

길: 수확 로봇 길 = 통합 수확 통로(y +1.92 동쪽 → 동쪽 끝 도로 x 5.85 → y −1.92 서쪽). 적재 로봇은 이 길을 그대로 쓰고,
가운데 통로(y 0.01), 서쪽 끝 도로(x −0.90), 교환대 쪽 바깥 도로(x −2.20, 서쪽 끝 도로와 1.30 m 떨어져 두 대가 비켜 갈 수 있다),
교환대로 가는 길(→ (−2.2, 3.0) → 접근점 S (−4.8, 3.0) → 도킹 자리 D)을 더한 격자를 쓴다.
바닥 표시: 노랑 = 수확 구역 12개, 검정 = 수확 로봇 길(흰 점 = 구역 정지점), 파랑 = 적재 로봇만 쓰는 길(파란 점 = 교차점).

넣지 않은 것: 로봇(태원님 MiR250 + M0609 수확 로봇, ROS2_Bridge 그래프), 물리 딸기, 온실 LED 조명. 데모는 로봇을 실행 중에 넣고,
자르는 물리도 수확 쪽이 실행 중에 붙인다.

## 파일 구성

| 파일 | 역할 | 상태 |
|---|---|---|
| `build_scene.py` | USD 씬 생성 (하우스 골조, 베드별 payload, 태호님 모종 변형 참조) + GT json | ✅ |
| `farm_layout.py` | 하우스·베드·정식 규격 (`FarmConfig`), 통로 웨이포인트, 자리별 모종 변형 선택 (`plant_slots`) | ✅ |
| `growth_model.py` | 적산온도 생육 모델: 잎 출현, 화방·꽃 개화, 과실 비대·착색, 수확 | ✅ |
| `plant_model.py` | 생육 상태 → 형상 (잎 배치, 화방 신장, thyrse 분기, 과경, 절단점) | ✅ |
| `plant_mesh.py` | 줄기 관·톱니 소엽·3출엽·크라운 mesh, mesh 합치기 | ✅ |
| `strawberry_mesh.py` | 과실·꽃받침 mesh, 성숙도별 색, 착색률 계산 | ✅ |
| `shape_library.py` | D4 정규화 형상 로드·시드별 선택 | ✅ |
| `scene_paths.py` | 코드 기준 경로·USD/GT 사전 검사·로컬 의존성을 포함한 이동형 저장 | ✅ |
| `prepare_scene.py` | 기본 하우스 USD·GT·베드(+선택 MiR250)를 한 번에 준비 | ✅ |
| `test_scene_paths.py` | 실행 위치 독립성·원본 삭제 후 이동 로딩·텍스처/GT/로봇 검증 | ✅ |
| `third_party/d4_profiles/` | D4 윤곽 피팅 199개와 원본 출처·비상업 이용 조건 | |
| `test_d4_shapes.py` | 형상 재현성, 생육 중량·관성, 충돌체 및 USD 좌표계 검증 | ✅ |
| `harvest_utils.py` | 성숙도 판정(착색률 80 % 이상 수확), 수확 경로, 상자 슬롯, 손상 판정 | ✅ |
| `nav_utils.py` | 통로 주행 경로(한 통로 / 지그재그), 차동구동 추종, 진행 거리 기준 대형 주행(`FormationCoordinator`) | ✅ |
| `nova_carter_drive.py` | Isaac Sim: 하우스 + Nova Carter + 필요한 베드만 로드 후 통로 주행 | ⚠️ Isaac Sim 에서 미실행. 파일은 [`ros_ws/src/djshs2017/strawberry_sim/`](../../../../ros_ws/src/djshs2017/strawberry_sim/) 에 있음 |
| `robot_usd_utils.py` | 차동구동 로봇 USD 에서 articulation 루트·바퀴 관절·바퀴 치수 찾기, Isaac 에셋 찾기 (Nova Carter·MiR 공용) | ⚠️ 지금 이 폴더에 없음. `formation_drive.py` 가 아직 import 한다 |
| `mir250_asset.py` | MiR250 URDF(xacro) 생성, URDF → USD articulation 변환 (pxr 만 필요) | ✅ |
| `mir250_isaac_import.py` | (대안) Isaac URDF Importer 로 MiR250 USD 변환 | ⚠️ Isaac Sim 에서 미실행 |
| `full_cycle_demo.py` | Isaac Sim: 전체 흐름 한 번 (수확 → 적재 → 이동 → 교환 → 복귀). 실행 설정만 정하고 `world/y_station/isaac_y_station_demo.py --harvest` 를 부른다 | ✅ 12-14 headless 실행 (결과는 `world/y_station/README.md`) |
| `formation_drive.py` | Isaac Sim: 하우스 + Nova Carter + MiR250 적재 로봇 A·B 대형 주행 | ⚠️ Isaac Sim 에서 미실행 (가짜 Isaac 모듈로 흐름만 확인) |
| `robot_a_conveyor.py` | 적재 로봇 A(전방)·B(후방)(MiR250 + 단일 레인 컨베이어)와 수거 스테이션: ① 치수·도달 거리·도킹 오차·교환 순서 계산(numpy) ② USD 빌더(pxr) ③ Isaac 런타임 헬퍼(레인 구동, 상자 잠금) | ①② ✅, ③ ⚠️ Isaac Sim 에서 미실행 |
| `third_party/mir_description/` | DFKI MiR URDF·메시 (BSD-3, 출처 `SOURCE.md`) | |
| `test_mir250.py` | MiR250 에셋·MiR 적재 로봇 씬·대형 주행 검증 | ⚠️ 지금 이 폴더에 없음 |
| `test_mir250_wheels.py` | MiR250 바퀴 충돌체 단독 테스트 (numpy 만. USD 테스트는 pxr 가 없으면 건너뜀) | ✅ |
| `isaac_harvest_demo.py` | 가상 그리퍼 수확 데모 | ⚠️ 이전 씬 기준이라 현재 씬과 맞지 않음. 파일은 [`ros_ws/src/djshs2017/strawberry_sim/`](../../../../ros_ws/src/djshs2017/strawberry_sim/) 에 있음 |
| `test_strawberry_sim.py` | 위 모듈 검증 모음 | ✅ |
| `docs_img/` | 문서용 그림 | [`ros_ws/src/djshs2017/strawberry_sim/`](../../../../ros_ws/src/djshs2017/strawberry_sim/) 에 있음 |
| `requirements.txt` | 단독 테스트·USD 생성용 설치 목록 (`numpy`, `usd-core`). Isaac Sim 의 python 에는 설치하지 않는다 | |
| `longbed_layout.py` | 4베드 하우스 배치·모종 자리·수확 로봇 길·적재 로봇 도로·바닥 선 (pxr 없음) | |
| `build_longbed.py` | 4베드 하우스 + 교환대 장면 + 도로 지도 생성 | |
| `test_longbed_layout.py` | 위 둘의 단독 테스트 (통합 월드와 모종·도킹·베드 비교, 도로 여유) | |
| `house_dev_1m_02.usd`, `house_dev_1m_02_beds/` | 미리 만들어 둔 하우스 씬과 베드별 payload USD (`build_scene.py` 출력물) | |
| `out/` | 씬 생성 결과(USD, GT json). `out/path_portability_checks/` 는 경로 이동 시험 때의 기준 사본 | |

## 문서

- [strawberry_sim_설계.md](../../../../ros_ws/src/djshs2017/strawberry_sim/strawberry_sim_설계.md) — 로봇·그리퍼·센서 선정, 손상 없는 수확 방법, Isaac Sim 적용 방법, 2주 일정
- [strawberry_growth_분석.md](../../../../ros_ws/src/djshs2017/strawberry_sim/strawberry_growth_분석.md) — 딸기 생육 알고리즘(GDD, 엽 출현, thyrse 분기, 과실 비대) 문헌 분석과 적용 내용

## D4 형상과 생육·물리 보정 (이전 임시 구현)

> 아래는 포기·딸기를 코드로 직접 만들던 때의 내용이다. `build_scene.py` 는 이제 태호님 모종 변형을 쓰므로 이 형상·질량·충돌체는 씬에 들어가지 않고, `--shape-source`, `--fruit-mode`, `--day`, `--detail`, `--physics` 옵션도 없어졌다. 모듈(`shape_library.py`, `growth_model.py`, `plant_model.py`, `strawberry_mesh.py`)과 `test_d4_shapes.py` 는 남아 있다.

기본 형상은 D4의 실제 윤곽에 맞춘 `p`, `q`, 길이/지름 비율입니다. 같은 포기·화방·꽃 경로의 난수 키로 선택하므로 날짜와 부분 생성 구간을 바꿔도 같은 꽃의 프로파일은 유지됩니다. GT의 `shape.source`, `shape.profile_id`, `flower_path`로 확인할 수 있습니다. 과실 배치가 달라지면 생략되는 과실과 순차 `id`는 바뀔 수 있습니다.

크기는 수정률에 따른 변형을 먼저 적용하고, 매끈한 몸체의 부피를 적분해 최종 중량에 맞춥니다. 생육 모델의 선형 배율 `size_frac=s`를 적용한 현재 중량은 `final_mass_g*s³`입니다. `--fruit-mode growth --day N`에서 날짜별 생육 상태를 생성합니다. 기본 `mature`는 기존처럼 성숙과와 비교용 미숙과를 섞습니다. 씨 홈도 과실과 함께 축소하고, 정점 노멀은 홈 적용 뒤 다시 계산합니다.

USD `Fruit` 강체에는 질량·밀도·절단점 기준 질량중심·주관성 모멘트·관성축을 기록합니다. 질량과 관성은 시각용 `--detail`과 무관한 몸체 메시를 기준으로 계산하며, 꽃받침·절단 과경의 추가 질량은 생략합니다. GT에는 `volume_m3`, `mass_kg`, `density_kg_m3`, `center_of_mass_local_m`, `inertia_tensor_kg_m2`를 함께 기록합니다.

충돌은 별도의 `Fruit/Collision` 메시로 처리합니다. 씨 홈이 없는 현재 과실 형상에 `convexHull`을 적용하며, 이 메시의 해상도도 `--detail`과 무관합니다. 시각용 `Body`는 충돌에서 제외해 중복 충돌을 피합니다. 접촉 여유는 현재 과실 크기에 맞춰 최대 0.5 mm로 설정하고, 과실 배치의 경계 구도 형상·굴곡에 맞게 보정합니다. `--physics`의 기존 동적/정적 선택은 유지합니다.

```bash
# 기존 usd-core 가상환경 또는 Isaac Sim Python에서 실행
python3 test_d4_shapes.py
```

D4 원본 README는 **CC-BY-NC-SA / 비상업 이용**을 명시합니다. 이 프로파일로 생성한 형상에는 해당 데이터 조건을 유지해야 합니다. 프로파일은 2D 윤곽에서 추정한 회전체이며, 가려진 뒷면·비대칭의 정밀 3D 정답은 아닙니다. 원본과 변환 과정은 [출처 문서](third_party/d4_profiles/SOURCE.md)에 기록했습니다. USD 생성·읽기와 속성 검증은 가능하며, Isaac Sim의 실제 PhysX 실행 검증은 해당 런타임에서 별도로 수행해야 합니다.

## 다음 할 일

1. Isaac Sim 에서 `nova_carter_drive.py` 첫 실행 확인 (에셋 경로, 앞 방향, 중심선 이탈)
2. Isaac Sim 에서 `formation_drive.py` 첫 실행 확인 (MiR250 이 바퀴로 굴러가는지, 모듈·상자가 같이 움직이는지, 간격 10 ± 2 cm)
3. 상자 교환대·카트를 씬에 다시 넣고 `isaac_harvest_demo.py` 를 현재 씬에 맞게 수정
4. 수확 암(UR5e 또는 M0609 + 레일·리프트) 연결 → GT 기반 수확
5. 카메라 + Replicator 합성 데이터 → YOLO 성숙도 인식
