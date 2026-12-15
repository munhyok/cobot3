# strawberry_asset — 실사형 딸기 과육 + 모종 배치 변형

실사 사진(s1·s2)으로 학습한 탐지 모델을 Isaac Sim 에서 그대로 시험하려고, 실제처럼 보이는 딸기 과육 USD 와 그 딸기를 모종에 여러 방식으로 배치한 변형 USD 를 만든다.

## 명령 (모두 `cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/isaac` 기준)

```bash
# 1) 딸기 20개 → ~/Desktop/cobot3/world/strawberries
strawberry_asset/isaac_py.sh strawberry_asset/make_berries.py
#    옵션: --count 20 --ripe-fraction 0.7 --seed 0 --tex-size 1024 --out <폴더>

# 2) 모종 변형 32개 → ~/Desktop/cobot3/world/variants/v1 (딸기 수에 맞는 화방 줄기를 변형마다 새로 만듦)
strawberry_asset/isaac_py.sh strawberry_asset/place_berries.py               # v1 → world/variants/v1
strawberry_asset/isaac_py.sh strawberry_asset/place_berries.py --style v2    # v2 → world/variants/v2
#    v2 = 이진 화방: 마디마다 두 갈래로만 갈라지고 딸기는 가지 끝에만, 분지 1.5배 길이 (45–90 · 30–70 mm), 화방당 딸기 최대 4개
#    옵션: --counts 1 2 3 4 5 9 10 11 --per-count 4 --seed 0 --merge --plant <모종.usd> --berries <폴더> --out <폴더>
#    --merge 없이 실행하면 variants.json 이 그 실행분으로 덮어써진다 (USD 파일은 남음).

# 4) 수확상자: 빈 상자 1 + 평균 높이 25·50·75·100 % 상자 각 3 → ~/Desktop/cobot3/world/box (1) 다음에 실행)
strawberry_asset/isaac_py.sh strawberry_asset/make_box.py
#    옵션: --levels 25 50 75 100 --per-level 3 --clumps 6 --seed 0 --berries <폴더> --out <폴더>

# 테스트
cd strawberry_asset && python3 -m pytest tests -q
./isaac_py.sh tests/check_box.py ~/Desktop/cobot3/world/box
./isaac_py.sh tests/check_berry_usd.py /tmp/chk_usd
./isaac_py.sh tests/check_make_berries.py /tmp/chk_make
./isaac_py.sh tests/check_plant_slots.py
./isaac_py.sh tests/check_variants.py /tmp/chk_var                                  # 임시로 만들어 검사
./isaac_py.sh tests/check_variants.py /tmp/chk_var ~/Desktop/cobot3/world/variants/v1   # 있는 변형만 검사 (v2 도 같은 방법)
```

`isaac_py.sh` 는 Isaac Sim python 에 USD 라이브러리 경로를 **이 프로세스에만** 넣는다 (`~/.bashrc` 수정 없음).

## 실측 분포 딸기 (imanlab, 2026-12-14)

`make_berries.py --real-dist ~/strawberry_ml/metrics/berry_real/real_dist.json` 이면 모양·크기를 imanlab 실측 분포에서 뽑는다
(`real_dist.py`: 클래스별 폭 변화 PCA 3개 + 실측 (길이, 폭, 두께) mm, 단면은 폭/두께 타원, ripe 비율은 실측 클래스 비).
`shape_class` 는 `"real"`, berries.json 에 `pc_scores`·`d_mm` 가 더해진다. 옵션 없이 돌리면 예전 8분류 동작 그대로다.
분포 추출·근거 보고서·검증: `~/strawberry_ml/berry_real/README.md`, 렌더 보정 순서: `color_calib/README.md` "실측 분포 기준".
재질 기본 반사는 `--specular` (OmniPBR `specular_level`) 로 바꾼다.

## 색 보정 (imanlab 기준, 2026-12-14)

팔레트는 `palette.json`(`make_berries.py --palette`), 숙도 분포는 `ripeness.json`(`--ripeness`)으로 바꿀 수 있다. 둘 다 없으면 예전과 같은 결과가 나온다.
후보 모드 `--ripeness-list r1 r2 …` 는 정해 준 숙도로 하나씩 만든다 (ripe = 숙도 ≥ 0.9).
운용 고설 베드에서 렌더해 보정하는 절차는 `color_calib/README.md` 에 있다.

## 출력

```text
cobot3/world/
├── strawberries/
│   ├── berry_000.usd … berry_019.usd     # /Berry (Body + OmniPBR_ClearCoat 재질)
│   ├── textures/berry_XXX_{albedo,normal,rough}.png
│   └── berries.json                      # 분류·익음·길이·mean/max 반경·씨 수
└── variants/
    └── v1/
        ├── strawberry_plant_s{n}_t{k}_{00..03}.usd   # n = 딸기 수 (1–5, 9–11), k = 화방 수
        └── variants.json                 # 화방별 딸기·차수·꽃받침 원본 자리·seed
    └── v2/                               # 이진 화방 (--style v2), 파일 구성은 v1 과 같음
└── box/
    ├── harvest_box_empty.usd             # /HarvestBox: Body·FloorHoles·Handle_Left/Right + Collision(상자 5개)
    ├── textures/harvest_box_vents.png    # 통기구멍 무늬 (1024×512, 긴 벽·짧은 벽 영역 + 민무늬)
    ├── harvest_box_{025,050,075,100}_{00..02}.usd   # 빈 상자 참조 + Fill/Clump_k·Berry_k(instanceable) + FillCollision
    ├── clumps/clump_00..05.usd           # 딸기 뭉치 (148×135 mm 칸, 11–13개)
    ├── clumps/clump_XX_{025,050,075}.usd # 같은 뭉치에서 딸기를 25·50·75 % 만 남긴 변형 (포함 관계)
    ├── clumps/lowpoly/berry_XXX_lp.usd   # 완숙 딸기 저해상도판 (QEM 삼각형 400, 아틀라스 텍스처)
    ├── textures/berry_atlas_{albedo,normal}.png   # 완숙 딸기 14종 색·노멀 256² 아틀라스 (1024², 거칠기는 상수)
    ├── legacy_v1/                        # 이전 판 (원본 텍스처 참조·링 솎기 딸기 830면) 그대로 보관
    └── box.json                          # 치수, 뭉치, 상자별 seed·딸기 수·윗면 높이·배치
```

### 수확상자 (`box_math.py`, `fill_math.py`, `usd_box.py`, `make_box.py`)

- 상자: 525×330×80 mm (바닥 455×280, 벽 윗단 492×302, 벽 2.5 · 바닥 3 mm, 림 11×8 mm). 둥근 모서리, 위로 벌어지는 벽, Y자·U자 통기구멍은 뚫지 않고 텍스처에 짙은 색으로 칠한다 (벽은 직선 면당 사각형 하나, 몸체 면 ~290개), 손잡이는 별도 prim. 바닥 구멍 7개도 짙은 원판으로 표시만 한다. 정적 충돌체 (RigidBody 없음).
- 채운 상자: 딸기 뭉치 6종을 미리 만들고 상자는 `instanceable` 로 참조만 한다 → 딸기 지오메트리는 뭉치 파일에 한 번만 있고, 채운 상자 파일은 약 35 KB. 채운 정도 = 상자 높이 80 mm 대비 **평균 높이** (안쪽 바닥 전체 2 mm 격자에서 표면 높이 평균, 딸기 없는 곳은 바닥 윗면 3 mm): 25 % = 20 mm, 50 % = 40, 75 % = 60, 100 % = 80 mm (±3 mm). 층을 쌓고 마지막 층은 칸마다 없음 / 25·50·75 % 변형 / 원본 중에서 덜 찬 칸부터 골고루 올려 맞춘다. 윗층은 이음매가 겹치지 않게 엇갈린다. 딸기가 커서(최대 지름 ~60 mm) 평균을 맞추면 봉우리가 림 위로 솟는다: 최고 높이 25 % ≈ 51–55, 50 % ≈ 88–94, 75 % ≈ 124–126 mm (`box.json` 의 top_max).
- **50·75·100 % 는 림 안으로 정리** (`--rim-full-levels 50 75 100`, 기본): 목표 평균으로 채운 뒤, 윗면이 림(80 mm)을 넘는 딸기를 빼서 남은 딸기 위 빈 곳 중 가장 낮은 자리(윗면 ≤ 80 mm, 벽 안쪽)에 다시 떨어뜨리고, 자리가 없는 딸기는 뺀다 (`fill_math.settle_over_rim`). 결과 (림 위 → 옮김·뺌 → 최종 딸기, 평균 높이): 50 % 4–5 → 4·0–1 → 89–96개, 39–40 mm / 75 % 25–32 → 14–22·10–11 → 116–119개, 47–48 mm / 100 % 57–67 → 33–42·24–26 → 139–146개, 54–56 mm. 모두 최고 80 mm. 이름의 % 는 처음 채운 목표이고, 정리 후 평균은 `box.json` 의 mean. 빼는 딸기가 있던 뭉치는 개별 딸기(`Fill/Berry_k`, 저해상도 딸기 instanceable 참조)로 풀었다.
- 저해상도 딸기 (`qem.py`, `berry_atlas.py`): 원본 딸기(삼각형 ~6,300)를 QEM(Garland & Heckbert 1997, half-edge collapse)으로 삼각형 400개로 줄인다. 남는 정점은 원본 정점이라 UV·노멀은 원본 값. UV 이음매 정점은 이음매끼리만 접고 극점은 고정, 면·UV 뒤집힘과 비다양체 접기는 막는다. 원본 대비 최대 오차 0.40–0.76 mm. 색·노멀 텍스처는 14종을 256² 로 줄여 아틀라스 한 장씩에 모으고(칸 가장자리 2 px 늘림), 거칠기는 원본 평균 상수. 원본 딸기 파일(`world/strawberries`)은 읽기만 한다.
- 뭉치: 딸기를 타원체(반축 max_radius, max_radius, 길이/2)로 보고 높이맵 위로 낮은 곳·칸 가장자리부터 떨어뜨려 쌓는다 (서로 안 겹침).
- `FillCollision`: 딸기 윗면 높이맵(10 mm 격자) 삼각형 메시, 보이지 않음, 정적 충돌 — 그 위에 딸기를 올려놓는 용도.

- 변형은 원본 `isaac/world/strawberry_plant.usd` 를 **상대경로로 참조**만 한다 (원본 수정 없음). 잎(`Foliage`)만 원본 그대로 두고, 원본 줄기(`Stems`, 떨어진 조각 19개)와 원래 딸기 10자리는 모두 숨긴다.
- 화방 줄기 (`truss_math.py` → `usd_truss.py`): 크라운(잎자루가 모이는 곳, `truss_math.CROWN`)에서 화방대가 앞쪽으로 휘며 내려오고, closed thyrse 로 갈라진다 (1차 1 · 2차 2 · 3차 최대 4 → 화방당 딸기 1–7개). 딸기가 달리는 자리만 분지를 만들어 딸기 없는 줄기 끝이 없다.
- 화방 수 k = `ceil(n/7) ~ min(n, 3)` 무작위. 화방대 방향(앞쪽 ±70° 를 k 칸으로 나눔)·길이·높이·분지 각·과경 길이가 seed 마다 달라 같은 딸기 수라도 모양이 다르다. 1차 자리에는 그 화방에서 가장 큰 익은 딸기.
- prim: `/Strawberry/Plant/Variant/Truss_{t}/Stalk` (화방대·분지·과경 관 메시, 굵기 2.0/1.6/1.3 mm), `/Strawberry/Plant/Variant/Truss_{t}/Fruit_{j}/{Berry, Calyx, Stub}` (꽃받침·꼭지는 원래 자리 복제, 꼭지 먼 끝 = 과경 끝).
- 딸기끼리·줄기와 딸기·다른 화방 줄기끼리 겹치지 않게 뽑는다 (크라운 15 mm 안은 화방대가 모이는 곳이라 제외). 못 찾으면 화방 30번 → 처음부터 40번 → seed 바꿔 5번.
- 예전 방식(원래 자리에 딸기를 바꿔 끼우는 `placement_math.plan_variant` + `usd_variant.py`)은 CLI 에서 더 쓰지 않는다. `usd_variant.py` 의 USD 도우미는 `usd_truss.py` 가 다시 쓴다.
- 폴더(`world/`, `ros_ws/`)의 상대 위치를 유지하면 cobot3 를 통째로 옮겨도 경로가 깨지지 않는다.

## 월드에서 쓰기

`strawberry_view_world.usd` 의 `/World/Strawberry` 는 원본 모종을 참조한다. 파일은 고치지 말고, Isaac Sim 에서 연 뒤 `/World/Strawberry` 의 Reference 를 `~/Desktop/cobot3/world/variants/v1/strawberry_plant_s11_t2_00.usd` 등으로 바꿔 본다. 변형 USD 하나만 열어서 볼 수도 있다.

## 눈으로 맞출 값

| 값 | 위치 |
|---|---|
| 광택 (clearcoat 세기·거칠기) | `usd_berry.MATERIAL_DEFAULTS` |
| 과육·씨 거칠기, 씨 홈 깊이 | `berry_texture.ROUGH_FLESH`, `ROUGH_SEED`, `PIT_DEPTH`, `SEED_BUMP` |
| 색 팔레트 | `berry_shape.GREEN … DEEP_RED` (`calibrate_colors.py` 로 사진과 비교) |
| 큰 딸기 단면 찌그러짐 | `berry_shape.XS_WEIGHT_MAX`, `XS_SIZE_RANGE` |
| 화방 (크라운, 화방대 방향·길이·높이, 분지 길이·각, 과경 길이, 딸기 기울기, 줄기 굵기) — 크기는 생성 크기 그대로 | `truss_math.CROWN`, `HEADING_SPREAD_DEG`, `STALK_REACH`, `STALK_END_Z`, `BRANCH_RANGE`, `BRANCH_SIDE_DEG`, `BRANCH_DROP_DEG`, `FRUIT_TILT_DEG`, `RADIUS`, `placement_math.PEDICEL_RANGE` |

## 근거·라이선스

기능별 논문·오픈소스·자료: [REFERENCES.md](REFERENCES.md). 회전체·관 메시 코드는 팀원 `strawberry_sim` (브랜치 `djshs2017_strawberry-sim`, `6f096ed`)에서 이식했다. 모양 기준 그림과 단면 예시 그림은 저작권 때문에 저장소에 넣지 않았다 (`fit_shape_classes.py`, `fit_cross_sections.py` 로 다시 잴 때 로컬 경로를 인자로 준다). s1·s2 사진(imanlab)은 CC-BY-NC-SA.
