# 딸기 과육 에셋 생성 + 배치 설계

작성일: 2026-12-11 · 상태: 승인됨 (9·11자리, 뭉친 배치, 새 과경 추가 반영) · 커밋하지 않음

## 1. 의도 (왜)

고설 수경재배 딸기를 Isaac Sim 에서 재현하고, **실사 사진(s1/s2)으로 학습한 현재 탐지 모델(YOLOv8s / LSNet)** 로
딸기를 탐지한 뒤 D455 깊이로 파지점을 찾는 흐름을 검증한다.
모델은 실사로만 학습됐으므로 시뮬 딸기가 실사처럼 보이지 않으면 탐지부터 실패한다. 그래서 "실제처럼 보이는 것"이 필수 조건이다.

현재 `isaac/world/strawberry_plant.usd` 의 과육(`Body`)은 254 정점 단색(`displayColor`) 메시이고 UV·텍스처가 없다.
팀원 생성기(`djshs2017_strawberry-sim` 브랜치 `strawberry_mesh.py`)는 씨를 **형상 홈 + 정점 색**으로 만들어
① 씨가 너무 크고 ② 씨 홈 주변의 젖은 광택이 없다 (사용자가 Isaac 에서 직접 확인).

## 2. 목표 / 비목표 / 반목표

**목표**
1. 과육 USD 를 여러 개 생성한다 (기본 20개, 옵션). 한 폴더에 저장.
2. 씨는 **형상 굴곡 없이** 텍스처(색·노멀·거칠기)로만 표현, 실제 크기(~1 mm)·개수(~150–200개)에 맞춘다.
3. 젖은 듯한 광택: PBR 재질(낮은 거칠기 + clearcoat)로 씨 홈 가장자리 하이라이트가 보이게 한다.
4. 익음 단계: 익은 것 / 덜 익은 것 (s2 클래스 `ripe` / `unripe` 와 대응).
5. 배치: `strawberry_plant.usd` 의 딸기 자리(현재 10개 `Berry_000NN`)에 생성한 딸기를 무작위로 끼운 **배치 변형 USD 여러 개**를 만든다.
6. 자리 수 변형: **9자리**(한 자리 비움), **10자리**(원본), **11자리**(한 자리 추가).
7. 배치 모양 변형: **흩어진 배치**(원본 자리) + **뭉친 배치**(딸기 여러 개가 한 화방 끝에 모여 서로 닿거나 가림).
8. 새로 추가하거나 옮긴 딸기에는 **짧은 과경(pedicel)을 새로 만들어** 기존 줄기에 잇는다 (사용자 결정: 떠 있는 딸기 금지).

**비목표**
- 꽃받침(`Calyx`)·꼭지(`Stub`)·잎·기존 줄기 재제작 (원본 그대로 사용. 새 과경만 만든다)
- 학습 데이터(라벨 이미지) 자동 생성 — 현재 모델은 시험만 한다
- 물리(질량·충돌) 튜닝, 씨 형상 굴곡
- 여러 포기를 베드(거터) 위에 늘어놓는 하우스 레이아웃

**반목표 (돌아가도 실패)**
- 원본 `strawberry_plant.usd` / `strawberry_view_world.usd` 를 수정함
- 에셋이 무거워져 씬이 눈에 띄게 느려짐 (씨를 메시로 넣는 방식 금지)
- 실사 학습 모델이 시뮬 딸기를 탐지하지 못함

## 3. 제약

- Isaac Sim 5.1.0 (`~/isaacsim`), 실행은 `~/isaacsim/python.sh` (pxr·numpy·PIL 포함). 명령 실행은 사용자가 한다.
- 커밋·푸시 금지.
- s1/s2 와 D4 형상 원본(imanlab `strawberry-pp-w-r-dataset`)은 **CC-BY-NC-SA**. 형상 프로파일을 쓰는 결과물도 이 조건(저작자 표시·비상업·동일조건)을 따른다. 실사 이미지 픽셀은 에셋에 넣지 않는다.
- s1/s2 이미지는 640×480, 딸기 bbox 평균 약 59×68 px → 사진 속 씨는 1~2 px. 씨 크기·밀도는 문헌 값으로 정하고, 사진은 색·광택 보정의 시각 기준으로 쓴다.
- 팀원 코드는 다른 클론(`/home/rokey/cobot3`)의 원격 브랜치에만 있음 → 필요한 부분을 출처 표기와 함께 가져온다. 팀원 브랜치는 수정하지 않는다.

## 4. 접근 방식 (검토한 것)

| 방식 | 내용 | 판단 |
|---|---|---|
| **A. 팀원 생성기 확장 + 텍스처/PBR** | 형상·착색은 재사용, 씨 메시 제거, UV + 절차적 텍스처 3장 + OmniPBR | **선택** (사용자 결정) |
| B. 단일 이미지 → 3D (TRELLIS, Hunyuan3D, SAM 3D) | s1/s2 크롭으로 메시 생성 | 크롭 ~60 px 라 텍스처가 흐림, 촬영 조명이 굳어 버림, 익음 제어 불가 |
| C. 사진 조각을 텍스처로 투영 | s1/s2 픽셀을 albedo 로 | B 와 같은 해상도·조명 문제 + 데이터 라이선스 상속 |

A 를 고른 이유: 사용자가 지적한 두 문제(씨 크기, 광택)를 직접 고치고, 가볍고, 개수·익음을 조절할 수 있다.

## 5. 설계

### 5.1 구성

```
ros_ws/src/Hoteasik/isaac/
├── strawberry_asset/
│   ├── berry_shape.py        # 형상·착색 (팀원 strawberry_mesh.py / shape_library.py 에서 가져와 정리, 씨 메시 제거)
│   ├── berry_texture.py      # UV 해상도의 색·높이→노멀·거칠기 텍스처 생성 (numpy + PIL)
│   ├── make_berries.py       # CLI: 딸기 USD N 개 생성
│   ├── place_berries.py      # CLI: 배치 변형 USD K 개 생성
│   ├── third_party/d4_profiles/  # profiles.json + SOURCE.md (팀원 브랜치에서 복사, 라이선스 표기 유지)
│   └── REFERENCES.md         # 기능별 근거 목록 (6장 내용)
├── assets/strawberries/
│   ├── berry_000.usd … berry_019.usd
│   ├── textures/berry_000_albedo.png, _normal.png, _rough.png …
│   └── berries.json          # 딸기별 seed, 익음, 형상 id, 크기
└── world/variants/
    ├── strawberry_plant_v00.usd … (기본 5개)
    └── variants.json         # 변형별로 어느 자리에 어느 딸기를 끼웠는지
```

### 5.2 딸기 1개 생성 (`make_berries.py`)

1. **형상**: D4 프로파일 199개 중 하나를 골라 회전체 `r(t)=R·t^p·(1−t)^q` 로 만든다 (팀원 코드 재사용). 정점 수는 실루엣이 매끈할 정도(목표 약 2–4천)로, 씨 홈은 형상에 넣지 않는다.
2. **UV**: 회전체 매개변수 그대로 `u = φ/2π`, `v = t` 를 `primvars:st` 로 기록. 이음매는 정점 복제로 처리.
3. **씨 배치**: 표면에 Vogel(황금각) 나선 방식의 균일 분포로 150–200개 (팀원 코드의 피보나치 격자와 같은 원리). 각 씨는 길이 ~1.0–1.3 mm, 폭 ~0.7–0.9 mm 의 타원.
4. **텍스처 3장** (기본 1024×1024, 옵션):
   - 색(albedo): 익음 단계 착색(녹→백→끝부터 적색) + 씨 색(덜 익으면 연두/노랑, 익으면 노랑~갈색).
   - 노멀: 씨 자리에 오목한 높이맵(얕은 홈 + 볼록한 씨)을 그리고 유한차분으로 탄젠트 공간 노멀을 구한다.
   - 거칠기: 과육 낮게(광택), 씨는 높게(무광).
5. **재질**: OmniPBR — `diffuse_texture`, `normalmap_texture`, `reflectionroughness_texture`, clearcoat 켬. 거칠기·clearcoat 값은 근거 수치가 없으므로 s1/s2 사진과 나란히 보며 맞춘다 (6장 참고, 기본값은 상수로 노출).
6. **익음**: 기본 `--ripe-fraction 0.7`. 익음 값 범위 — ripe: 0.85–1.0, unripe: 0.1–0.6.
7. **크기**: 길이 30–50 mm 범위에서 샘플 (현재 `Body` 크기 3–5 cm 와 일치). 실제 배치에서는 자리별로 다시 맞춘다(5.3).
8. **USD 구조** (딸기 1개):
   ```
   /Berry (Xform, defaultPrim)
     ├── Body (Mesh, st, normals) — 원점 = 꽃받침 쪽 끝 중심, +Z = 꽃받침→끝 방향
     └── Looks/BerryMat (OmniPBR)
   ```
   원점과 축을 고정해 두어야 배치에서 꽃받침 위치에 정확히 붙일 수 있다.

### 5.3 배치 변형 생성 (`place_berries.py`)

1. 원본 `strawberry_plant.usd` 를 **참조(reference)** 하는 새 USD 를 만든다 → 원본은 바뀌지 않는다.
2. 원본의 각 `Berry_000NN/Fruit/Body` 에서 위치·주축(PCA)·크기(bbox)와 `Calyx` 위치를 읽어 꽃받침 쪽 끝과 방향을 구한다.
3. 각 자리에 대해: 원본 `Body` 를 숨기고(`visibility = invisible`), 고른 딸기 USD 를 참조로 붙인다. 원점을 꽃받침 쪽 끝에, +Z 를 주축 방향에 맞추고, 크기는 생성 크기(30–50 mm) 그대로 둔다 (사용자 결정 2026-12-11: 큰 딸기의 납작함 유지). 이웃 딸기와 캡슐 근사로 겹치면 기울기·딸기를 바꿔 다시 고른다.
4. 무작위 요소 (변형마다 seed 로 재현 가능): 어느 딸기를 끼울지, 주축 회전 0–360°, 주축 기울기 ±10°, 익음 비율.
5. 같은 딸기 USD 를 여러 자리에서 재사용하므로 텍스처는 공유되고 메모리가 늘지 않는다.
6. **자리 수** (`--slots 9|10|11`):
   - 9: 무작위로 한 자리의 `Berry_000NN` 전체(과육·꽃받침·꼭지)를 숨긴다. 그 자리의 줄기 끝은 그대로 남는다 (수확된 자리처럼 보임).
   - 10: 원본 자리 그대로.
   - 11: 한 자리를 추가한다. 붙일 곳은 기존 줄기 위의 한 점(5.4), 꽃받침·꼭지는 원본 `Berry_000NN` 하나에서 복제해 쓴다.
7. **배치 모양** (`--layout spread|cluster`):
   - spread: 원본 자리(＋9/11 규칙).
   - cluster: 화방 하나를 골라 딸기 3–5개를 그 화방 끝 근처에 모은다. 옮긴 딸기는 과육 사이 간격이 0–5 mm(닿거나 살짝 가림)가 되게 배치하고, 과육끼리 관통하지 않도록 bbox(또는 구 근사) 겹침 검사를 한다. 옮긴 자리의 원래 위치는 비운다.
   - 실제 화방 구조 근거: 화방당 1차 1개, 2차 2개, 3차 최대 4개 → 한 화방 끝에 여러 과실이 모이는 것이 자연스럽다 (6장). 모으는 개수 3–5 는 이 범위 안에서 정했다.
8. 기본 변형 세트: (9, 10, 11 자리) × (spread, cluster) = 6 종류 × 각 2개 = 12개. `--count`, `--seed` 옵션.

### 5.4 새 과경(pedicel) 만들기

1. 붙일 점: 원본 `Plant/Stems` 메시는 하나로 합쳐져 있으므로, 각 원본 `Calyx` 에 가장 가까운 줄기 정점을 "화방 끝"으로 찾고, 그 근처 줄기 정점 하나를 새 과경의 시작점으로 쓴다.
2. 모양: 시작점 → 꽃받침 위치까지 3차 베지어 곡선(아래로 처지게)을 따라 관(tube) 메시. 팀원 `plant_mesh.py` 의 `bezier()`, `tube_mesh()` 를 재사용한다.
3. 굵기·색: 원본 줄기에서 과실 근처 굵기(정점 반경)와 줄기 재질을 읽어 그대로 쓴다 (새 재질 만들지 않음).
4. 길이: 원본 딸기 10자리에서 "화방 끝 → 꽃받침" 거리를 측정한 범위 안에서 샘플 (과경 길이 문헌 수치를 찾지 못함 → 원본 모델 값 사용).
5. 새 과경은 변형 USD 안에만 들어가고, 원본 파일은 바뀌지 않는다.

### 5.5 확인 방법 (완료 기준)

- `make_berries.py` / `place_berries.py` 가 오류 없이 지정 개수를 만들고, Isaac Sim 에서 열린다 (텍스처 경로가 상대경로라 폴더를 옮겨도 깨지지 않음).
- 근접 시점 렌더에서 씨가 실제 크기(~1 mm)로 보이고, 씨 홈 가장자리에 하이라이트가 생긴다 — 사용자가 s1/s2 사진과 비교해 판단.
- 배치 변형에서 딸기가 꽃받침에 붙어 있고, 과육끼리 관통하지 않는다.
- 9/10/11 자리 변형의 보이는 딸기 수가 각각 9/10/11 이다.
- 옮기거나 추가한 딸기는 모두 새 과경으로 줄기에 이어져 있다 (떠 있는 딸기 없음).
- cluster 변형에서 딸기 3–5개가 한 화방 끝에 모여 있다.
- (사용자 측) 현재 탐지 모델을 시뮬 카메라 영상에 돌려 딸기가 탐지된다.

## 6. 근거 (기능별)

| 기능 | 근거 | 비고 |
|---|---|---|
| 형상 프로파일 | Tafuro et al., "Strawberry picking point localization, ripeness and weight estimation", ICRA 2022 · 데이터 github.com/imanlab/strawberry-pp-w-r-dataset → 팀원 D4 프로파일 199개 | CC-BY-NC-SA |
| 형상 다양성 | Feldmann et al., "Multi-dimensional machine learning approaches for fruit shape phenotyping in strawberry", GigaScience 2020, doi:10.1093/gigascience/giaa030 | 형상이 연속·다차원 형질 → 한 형상만 쓰지 않는 근거 |
| 회전체 생성·착색 코드 | 팀원 `strawberry_sim/strawberry_mesh.py`, `shape_library.py` (브랜치 `djshs2017_strawberry-sim`, `6f096ed`) | 재사용 출처 |
| 씨 크기 | US Plant Patent PP31774 ('Limvalnera'): achene 길이 약 1 mm · WUSTL PEB lab guide: F. vesca 1.1–1.3 × 0.7–0.9 mm | |
| 씨 개수 | PP31774: 약 150개/과 · UC ANR: 대략 200개 · Strik & Proctor 1988 (JASHS): 씨 수와 과중 양의 상관 | 크기에 비례해 개수 조정 |
| 씨 분포 | Vogel, "A better way to construct the sunflower head", Math. Biosci. 44:179–189, 1979 | 황금각 균일 분포 |
| 노멀맵 (굴곡 없이 음영) | Blinn, "Simulation of wrinkled surfaces", SIGGRAPH 1978 · Mikkelsen, "Simulation of wrinkled surfaces revisited", 2008 | 높이→노멀 |
| 익음 단계·색 | 4단계(녹/백/착색/적) — PMC5361166 (Sci. Rep. 2017) · 익을수록 a* 증가·b* 감소 — Foods 2022, PMC9318015 | 색 값은 s2 ripe/unripe 크롭 평균으로 보정 |
| 광택 | "Exploring the sheen: a review of research advances on fruit glossiness", Front. Plant Sci. 2025 (PMC12263603): 광택은 큐티클·왁스가 결정 · HortScience 60(1):120, 2025 (딸기 품종별 광택) | 딸기 거칠기 수치 문헌 없음 → 시각 보정 |
| 재질 | NVIDIA OmniPBR 문서 (docs.omniverse.nvidia.com …/templates/OmniPBR.html) · SimReady 재질 요구사항 | 파라미터 이름 확인 |
| 배치 무작위화 | Tobin et al., "Domain randomization for transferring deep neural networks from simulation to the real world", IROS 2017 (arXiv 1703.06907) · Isaac Sim Replicator randomizer 문서 | 이번엔 Replicator 대신 파일 변형 방식 |
| 화방 구조 (뭉친 배치) | "Strawberry inflorescence" 구조: closed thyrse, Plant Cell 35(6):2079, 2023 (algorithmicbotany.org/papers/strawberry2023.plantcell.pdf) · 화방당 1차 1·2차 2·3차 최대 4개, 차수가 내려갈수록 과중·씨 수 감소 — arXiv 2210.14522 (온실 딸기 생육·수분 시뮬레이션) | |
| 과경 관 메시 | 팀원 `plant_mesh.py` `bezier()`, `tube_mesh()` | 과경 길이 문헌 수치 없음 → 원본 모델에서 측정 |
| USD 참조·원본 비파괴 | Learn OpenUSD "References and Payloads", "Asset modularity/instancing" (docs.nvidia.com/learn-openusd) | |

## 7. 빌더에게 남기는 것 (내 판단으로 정한 값 포함)

- 정점 수, 텍스처 해상도(1024), 거칠기·clearcoat 초기값, 씨 높이맵 깊이 — 상수로 노출하고 시각 보정.
- s2 크롭에서 ripe/unripe 평균 색을 뽑는 보정 스크립트를 둘지 여부 (작은 일회성 스크립트 권장).
- 원본 `Body` 의 꽃받침 쪽 끝 판별: `Calyx` 중심에 가까운 주축 끝.
- cluster 에서 모으는 개수 3–5, 간격 0–5 mm, 기본 변형 세트 6종 × 2개 — 내가 정한 값.
- cluster 의 화방 끝 근처 배치 알고리즘 (예: 화방 끝 아래 반구면 위에 후보점을 뿌리고 겹침 검사로 채택).
- `--slots` 와 `--layout` 조합을 함께 쓸 때 9자리에서 숨길 자리는 cluster 로 옮겨지지 않은 자리 중에서 고른다.
- `strawberry_view_world.py` 는 건드리지 않는다. 변형 USD 를 월드에 넣는 건 별도 요청.
