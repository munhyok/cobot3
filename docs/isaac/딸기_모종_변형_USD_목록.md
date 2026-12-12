# 딸기 모종 변형 USD 목록 (`world/variants/`)

`~/Desktop/cobot3/world/variants/` 의 USD 32개와 `variants.json` 정리. 값은 `variants.json`·`world/strawberries/berries.json` 에서 가져왔다.

## 공통 구조

- 원본 모종 `../../ros_ws/src/Hoteasik/isaac/world/strawberry_plant.usd` 를 **참조**만 한다 (원본 수정 없음). 잎(`Foliage`)만 원본 그대로 보인다.
- 원본 줄기(`Stems`)와 원래 딸기 10자리(`Berries/*/Fruit`)는 모두 숨긴다.
- 변형마다 화방 줄기를 새로 만든다: `/Strawberry/Plant/Variant/Truss_{t}/Stalk` (화방대·분지·과경을 한 관 메시로, 재질 `/Strawberry/Looks/Stem`).
- 딸기: `/Strawberry/Plant/Variant/Truss_{t}/Fruit_{j}/Berry` 가 `../strawberries/berry_XXX.usd` 를 참조 (크기 배율 1.0). 꽃받침(`Calyx`)·꼭지(`Stub`)는 원래 자리(`source`)에서 복제.
- 좌표: Z-up, metersPerUnit 1.0, defaultPrim `/Strawberry`.

## 화방 구조

```text
크라운(잎자루가 모이는 곳) ── 화방대 ── 1차 마디 ─┬─ 1차 과경 → 딸기
                                           ├─ 2차 분지 ─┬─ 2차 과경 → 딸기
                                           │            └─ 3차 분지 → 3차 과경 → 딸기
                                           └─ 2차 분지 ─ …
```

- 화방 하나에 딸기 1~7개 (1차 1 · 2차 2 · 3차 4). 딸기가 달리는 자리만 분지를 만들어 **딸기 없는 줄기 끝이 없다** (딸기 수 = 과경 수).
- 화방 수 k 는 `ceil(n/7) ~ min(n, 3)` 에서 무작위. 화방대 방향은 앞쪽(−y) ±70° 를 k 칸으로 나눠 한 칸씩, 길이·높이·분지 각·과경 길이도 seed 마다 다르다.
- 1차 자리에는 그 화방에서 가장 큰 익은 딸기를 둔다. 익은 비율은 전체 딸기 비율(14/20)을 따른다.
- 딸기끼리, 줄기와 딸기, 다른 화방 줄기끼리 겹치지 않는다 (크라운 15 mm 안은 화방대가 모이는 곳이라 제외).

## 파일 이름

`strawberry_plant_s{n}_t{k}_{i}.usd` — n = 딸기 수, k = 화방 수, i = 같은 딸기 수 안의 순번 (00~03).

## 요약

| 파일 | 딸기 | 화방 | 화방별 딸기 | 익음/덜 익음 | seed |
|---|---:|---:|---|---|---:|
| `strawberry_plant_s1_t1_00.usd` | 1 | 1 | 1 | 1/0 | 100 |
| `strawberry_plant_s1_t1_01.usd` | 1 | 1 | 1 | 1/0 | 110 |
| `strawberry_plant_s1_t1_02.usd` | 1 | 1 | 1 | 1/0 | 120 |
| `strawberry_plant_s1_t1_03.usd` | 1 | 1 | 1 | 1/0 | 130 |
| `strawberry_plant_s2_t1_00.usd` | 2 | 1 | 2 | 1/1 | 200 |
| `strawberry_plant_s2_t1_01.usd` | 2 | 1 | 2 | 1/1 | 210 |
| `strawberry_plant_s2_t2_02.usd` | 2 | 2 | 1 + 1 | 1/1 | 220 |
| `strawberry_plant_s2_t2_03.usd` | 2 | 2 | 1 + 1 | 1/1 | 230 |
| `strawberry_plant_s3_t1_00.usd` | 3 | 1 | 3 | 2/1 | 300 |
| `strawberry_plant_s3_t1_01.usd` | 3 | 1 | 3 | 2/1 | 310 |
| `strawberry_plant_s3_t1_02.usd` | 3 | 1 | 3 | 2/1 | 320 |
| `strawberry_plant_s3_t2_03.usd` | 3 | 2 | 2 + 1 | 2/1 | 330 |
| `strawberry_plant_s4_t3_00.usd` | 4 | 3 | 2 + 1 + 1 | 3/1 | 400 |
| `strawberry_plant_s4_t2_01.usd` | 4 | 2 | 1 + 3 | 3/1 | 410 |
| `strawberry_plant_s4_t2_02.usd` | 4 | 2 | 1 + 3 | 3/1 | 420 |
| `strawberry_plant_s4_t1_03.usd` | 4 | 1 | 4 | 3/1 | 430 |
| `strawberry_plant_s5_t2_00.usd` | 5 | 2 | 2 + 3 | 4/1 | 500 |
| `strawberry_plant_s5_t1_01.usd` | 5 | 1 | 5 | 4/1 | 510 |
| `strawberry_plant_s5_t2_02.usd` | 5 | 2 | 4 + 1 | 4/1 | 520 |
| `strawberry_plant_s5_t1_03.usd` | 5 | 1 | 5 | 4/1 | 530 |
| `strawberry_plant_s9_t3_00.usd` | 9 | 3 | 3 + 3 + 3 | 6/3 | 900 |
| `strawberry_plant_s9_t3_01.usd` | 9 | 3 | 2 + 4 + 3 | 6/3 | 910 |
| `strawberry_plant_s9_t3_02.usd` | 9 | 3 | 2 + 5 + 2 | 6/3 | 920 |
| `strawberry_plant_s9_t2_03.usd` | 9 | 2 | 4 + 5 | 6/3 | 930 |
| `strawberry_plant_s10_t2_00.usd` | 10 | 2 | 5 + 5 | 7/3 | 1000 |
| `strawberry_plant_s10_t3_01.usd` | 10 | 3 | 3 + 4 + 3 | 7/3 | 1010 |
| `strawberry_plant_s10_t3_02.usd` | 10 | 3 | 2 + 2 + 6 | 7/3 | 1020 |
| `strawberry_plant_s10_t3_03.usd` | 10 | 3 | 3 + 3 + 4 | 7/3 | 1030 |
| `strawberry_plant_s11_t2_00.usd` | 11 | 2 | 6 + 5 | 8/3 | 1100 |
| `strawberry_plant_s11_t3_01.usd` | 11 | 3 | 2 + 4 + 5 | 8/3 | 1110 |
| `strawberry_plant_s11_t3_02.usd` | 11 | 3 | 6 + 1 + 4 | 8/3 | 1120 |
| `strawberry_plant_s11_t3_03.usd` | 11 | 3 | 4 + 3 + 4 | 8/3 | 1130 |

## 파일별 상세

과육: 딸기 파일 (모양 분류, 익음 정도, 길이 mm). 차수: 1·2·3차 자리.

### 딸기 1개

#### `strawberry_plant_s1_t1_00.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_014.usd` (globose_conic, 익음 0.97, 46.3 mm) | `Berry_00008` |

#### `strawberry_plant_s1_t1_01.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_011.usd` (conic, 익음 0.94, 37.4 mm) | `Berry_00014` |

#### `strawberry_plant_s1_t1_02.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_005.usd` (short_wedge, 익음 0.86, 36.9 mm) | `Berry_00008` |

#### `strawberry_plant_s1_t1_03.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_014.usd` (globose_conic, 익음 0.97, 46.3 mm) | `Berry_00004` |

### 딸기 2개

#### `strawberry_plant_s2_t1_00.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_012.usd` (necked, 익음 0.99, 35.8 mm) | `Berry_00005` |
| Truss_0 | Fruit_1 | 2 | `berry_007.usd` (long_wedge, 덜 익음 0.16, 46.0 mm) | `Berry_00006` |

#### `strawberry_plant_s2_t1_01.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_014.usd` (globose_conic, 익음 0.97, 46.3 mm) | `Berry_00003` |
| Truss_0 | Fruit_1 | 2 | `berry_013.usd` (conic, 덜 익음 0.46, 38.5 mm) | `Berry_00005` |

#### `strawberry_plant_s2_t2_02.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_016.usd` (globose_conic, 익음 0.86, 44.4 mm) | `Berry_00000` |
| Truss_1 | Fruit_0 | 1 | `berry_013.usd` (conic, 덜 익음 0.46, 38.5 mm) | `Berry_00003` |

#### `strawberry_plant_s2_t2_03.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_019.usd` (oblate, 덜 익음 0.23, 21.9 mm) | `Berry_00003` |
| Truss_1 | Fruit_0 | 1 | `berry_000.usd` (short_wedge, 익음 0.94, 30.8 mm) | `Berry_00003` |

### 딸기 3개

#### `strawberry_plant_s3_t1_00.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_014.usd` (globose_conic, 익음 0.97, 46.3 mm) | `Berry_00014` |
| Truss_0 | Fruit_1 | 2 | `berry_011.usd` (conic, 익음 0.94, 37.4 mm) | `Berry_00006` |
| Truss_0 | Fruit_2 | 2 | `berry_018.usd` (oblate, 덜 익음 0.39, 28.6 mm) | `Berry_00007` |

#### `strawberry_plant_s3_t1_01.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_008.usd` (conic, 익음 0.95, 33.0 mm) | `Berry_00006` |
| Truss_0 | Fruit_1 | 2 | `berry_000.usd` (short_wedge, 익음 0.94, 30.8 mm) | `Berry_00001` |
| Truss_0 | Fruit_2 | 2 | `berry_018.usd` (oblate, 덜 익음 0.39, 28.6 mm) | `Berry_00001` |

#### `strawberry_plant_s3_t1_02.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_014.usd` (globose_conic, 익음 0.97, 46.3 mm) | `Berry_00008` |
| Truss_0 | Fruit_1 | 2 | `berry_004.usd` (oblate, 익음 0.95, 28.0 mm) | `Berry_00007` |
| Truss_0 | Fruit_2 | 2 | `berry_007.usd` (long_wedge, 덜 익음 0.16, 46.0 mm) | `Berry_00004` |

#### `strawberry_plant_s3_t2_03.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_016.usd` (globose_conic, 익음 0.86, 44.4 mm) | `Berry_00001` |
| Truss_0 | Fruit_1 | 2 | `berry_013.usd` (conic, 덜 익음 0.46, 38.5 mm) | `Berry_00002` |
| Truss_1 | Fruit_0 | 1 | `berry_002.usd` (globose, 익음 0.87, 34.5 mm) | `Berry_00000` |

### 딸기 4개

#### `strawberry_plant_s4_t3_00.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_003.usd` (globose, 익음 0.90, 34.1 mm) | `Berry_00002` |
| Truss_0 | Fruit_1 | 2 | `berry_001.usd` (globose, 덜 익음 0.49, 43.0 mm) | `Berry_00000` |
| Truss_1 | Fruit_0 | 1 | `berry_005.usd` (short_wedge, 익음 0.86, 36.9 mm) | `Berry_00002` |
| Truss_2 | Fruit_0 | 1 | `berry_011.usd` (conic, 익음 0.94, 37.4 mm) | `Berry_00004` |

#### `strawberry_plant_s4_t2_01.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_017.usd` (long_conic, 익음 0.90, 46.1 mm) | `Berry_00008` |
| Truss_1 | Fruit_0 | 1 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00001` |
| Truss_1 | Fruit_1 | 2 | `berry_016.usd` (globose_conic, 익음 0.86, 44.4 mm) | `Berry_00001` |
| Truss_1 | Fruit_2 | 2 | `berry_018.usd` (oblate, 덜 익음 0.39, 28.6 mm) | `Berry_00000` |

#### `strawberry_plant_s4_t2_02.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_002.usd` (globose, 익음 0.87, 34.5 mm) | `Berry_00002` |
| Truss_1 | Fruit_0 | 1 | `berry_017.usd` (long_conic, 익음 0.90, 46.1 mm) | `Berry_00000` |
| Truss_1 | Fruit_1 | 2 | `berry_012.usd` (necked, 익음 0.99, 35.8 mm) | `Berry_00007` |
| Truss_1 | Fruit_2 | 2 | `berry_001.usd` (globose, 덜 익음 0.49, 43.0 mm) | `Berry_00005` |

#### `strawberry_plant_s4_t1_03.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_011.usd` (conic, 익음 0.94, 37.4 mm) | `Berry_00004` |
| Truss_0 | Fruit_1 | 2 | `berry_012.usd` (necked, 익음 0.99, 35.8 mm) | `Berry_00001` |
| Truss_0 | Fruit_2 | 2 | `berry_009.usd` (long_wedge, 덜 익음 0.30, 34.7 mm) | `Berry_00001` |
| Truss_0 | Fruit_3 | 3 | `berry_003.usd` (globose, 익음 0.90, 34.1 mm) | `Berry_00007` |

### 딸기 5개

#### `strawberry_plant_s5_t2_00.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_005.usd` (short_wedge, 익음 0.86, 36.9 mm) | `Berry_00000` |
| Truss_0 | Fruit_1 | 2 | `berry_001.usd` (globose, 덜 익음 0.49, 43.0 mm) | `Berry_00014` |
| Truss_1 | Fruit_0 | 1 | `berry_015.usd` (globose_conic, 익음 0.96, 45.4 mm) | `Berry_00004` |
| Truss_1 | Fruit_1 | 2 | `berry_008.usd` (conic, 익음 0.95, 33.0 mm) | `Berry_00004` |
| Truss_1 | Fruit_2 | 2 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00005` |

#### `strawberry_plant_s5_t1_01.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_014.usd` (globose_conic, 익음 0.97, 46.3 mm) | `Berry_00005` |
| Truss_0 | Fruit_1 | 2 | `berry_008.usd` (conic, 익음 0.95, 33.0 mm) | `Berry_00005` |
| Truss_0 | Fruit_2 | 2 | `berry_019.usd` (oblate, 덜 익음 0.23, 21.9 mm) | `Berry_00004` |
| Truss_0 | Fruit_3 | 3 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00006` |
| Truss_0 | Fruit_4 | 3 | `berry_005.usd` (short_wedge, 익음 0.86, 36.9 mm) | `Berry_00003` |

#### `strawberry_plant_s5_t2_02.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00000` |
| Truss_0 | Fruit_1 | 2 | `berry_018.usd` (oblate, 덜 익음 0.39, 28.6 mm) | `Berry_00008` |
| Truss_0 | Fruit_2 | 2 | `berry_011.usd` (conic, 익음 0.94, 37.4 mm) | `Berry_00004` |
| Truss_0 | Fruit_3 | 3 | `berry_005.usd` (short_wedge, 익음 0.86, 36.9 mm) | `Berry_00014` |
| Truss_1 | Fruit_0 | 1 | `berry_012.usd` (necked, 익음 0.99, 35.8 mm) | `Berry_00004` |

#### `strawberry_plant_s5_t1_03.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_016.usd` (globose_conic, 익음 0.86, 44.4 mm) | `Berry_00004` |
| Truss_0 | Fruit_1 | 2 | `berry_008.usd` (conic, 익음 0.95, 33.0 mm) | `Berry_00003` |
| Truss_0 | Fruit_2 | 2 | `berry_011.usd` (conic, 익음 0.94, 37.4 mm) | `Berry_00008` |
| Truss_0 | Fruit_3 | 3 | `berry_002.usd` (globose, 익음 0.87, 34.5 mm) | `Berry_00000` |
| Truss_0 | Fruit_4 | 3 | `berry_001.usd` (globose, 덜 익음 0.49, 43.0 mm) | `Berry_00007` |

### 딸기 9개

#### `strawberry_plant_s9_t3_00.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_014.usd` (globose_conic, 익음 0.97, 46.3 mm) | `Berry_00008` |
| Truss_0 | Fruit_1 | 2 | `berry_019.usd` (oblate, 덜 익음 0.23, 21.9 mm) | `Berry_00005` |
| Truss_0 | Fruit_2 | 2 | `berry_017.usd` (long_conic, 익음 0.90, 46.1 mm) | `Berry_00014` |
| Truss_1 | Fruit_0 | 1 | `berry_015.usd` (globose_conic, 익음 0.96, 45.4 mm) | `Berry_00005` |
| Truss_1 | Fruit_1 | 2 | `berry_018.usd` (oblate, 덜 익음 0.39, 28.6 mm) | `Berry_00006` |
| Truss_1 | Fruit_2 | 2 | `berry_009.usd` (long_wedge, 덜 익음 0.30, 34.7 mm) | `Berry_00001` |
| Truss_2 | Fruit_0 | 1 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00008` |
| Truss_2 | Fruit_1 | 2 | `berry_000.usd` (short_wedge, 익음 0.94, 30.8 mm) | `Berry_00000` |
| Truss_2 | Fruit_2 | 2 | `berry_016.usd` (globose_conic, 익음 0.86, 44.4 mm) | `Berry_00003` |

#### `strawberry_plant_s9_t3_01.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_005.usd` (short_wedge, 익음 0.86, 36.9 mm) | `Berry_00014` |
| Truss_0 | Fruit_1 | 2 | `berry_001.usd` (globose, 덜 익음 0.49, 43.0 mm) | `Berry_00004` |
| Truss_1 | Fruit_0 | 1 | `berry_017.usd` (long_conic, 익음 0.90, 46.1 mm) | `Berry_00000` |
| Truss_1 | Fruit_1 | 2 | `berry_007.usd` (long_wedge, 덜 익음 0.16, 46.0 mm) | `Berry_00005` |
| Truss_1 | Fruit_2 | 2 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00002` |
| Truss_1 | Fruit_3 | 3 | `berry_009.usd` (long_wedge, 덜 익음 0.30, 34.7 mm) | `Berry_00004` |
| Truss_2 | Fruit_0 | 1 | `berry_010.usd` (necked, 익음 0.88, 42.3 mm) | `Berry_00006` |
| Truss_2 | Fruit_1 | 2 | `berry_000.usd` (short_wedge, 익음 0.94, 30.8 mm) | `Berry_00003` |
| Truss_2 | Fruit_2 | 2 | `berry_003.usd` (globose, 익음 0.90, 34.1 mm) | `Berry_00005` |

#### `strawberry_plant_s9_t3_02.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_007.usd` (long_wedge, 덜 익음 0.16, 46.0 mm) | `Berry_00008` |
| Truss_0 | Fruit_1 | 2 | `berry_019.usd` (oblate, 덜 익음 0.23, 21.9 mm) | `Berry_00005` |
| Truss_1 | Fruit_0 | 1 | `berry_014.usd` (globose_conic, 익음 0.97, 46.3 mm) | `Berry_00008` |
| Truss_1 | Fruit_1 | 2 | `berry_004.usd` (oblate, 익음 0.95, 28.0 mm) | `Berry_00001` |
| Truss_1 | Fruit_2 | 2 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00004` |
| Truss_1 | Fruit_3 | 3 | `berry_008.usd` (conic, 익음 0.95, 33.0 mm) | `Berry_00007` |
| Truss_1 | Fruit_4 | 3 | `berry_013.usd` (conic, 덜 익음 0.46, 38.5 mm) | `Berry_00001` |
| Truss_2 | Fruit_0 | 1 | `berry_011.usd` (conic, 익음 0.94, 37.4 mm) | `Berry_00002` |
| Truss_2 | Fruit_1 | 2 | `berry_003.usd` (globose, 익음 0.90, 34.1 mm) | `Berry_00002` |

#### `strawberry_plant_s9_t2_03.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_017.usd` (long_conic, 익음 0.90, 46.1 mm) | `Berry_00001` |
| Truss_0 | Fruit_1 | 2 | `berry_007.usd` (long_wedge, 덜 익음 0.16, 46.0 mm) | `Berry_00002` |
| Truss_0 | Fruit_2 | 2 | `berry_013.usd` (conic, 덜 익음 0.46, 38.5 mm) | `Berry_00007` |
| Truss_0 | Fruit_3 | 3 | `berry_003.usd` (globose, 익음 0.90, 34.1 mm) | `Berry_00004` |
| Truss_1 | Fruit_0 | 1 | `berry_015.usd` (globose_conic, 익음 0.96, 45.4 mm) | `Berry_00007` |
| Truss_1 | Fruit_1 | 2 | `berry_012.usd` (necked, 익음 0.99, 35.8 mm) | `Berry_00003` |
| Truss_1 | Fruit_2 | 2 | `berry_018.usd` (oblate, 덜 익음 0.39, 28.6 mm) | `Berry_00014` |
| Truss_1 | Fruit_3 | 3 | `berry_016.usd` (globose_conic, 익음 0.86, 44.4 mm) | `Berry_00014` |
| Truss_1 | Fruit_4 | 3 | `berry_005.usd` (short_wedge, 익음 0.86, 36.9 mm) | `Berry_00014` |

### 딸기 10개

#### `strawberry_plant_s10_t2_00.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00002` |
| Truss_0 | Fruit_1 | 2 | `berry_013.usd` (conic, 덜 익음 0.46, 38.5 mm) | `Berry_00004` |
| Truss_0 | Fruit_2 | 2 | `berry_005.usd` (short_wedge, 익음 0.86, 36.9 mm) | `Berry_00014` |
| Truss_0 | Fruit_3 | 3 | `berry_019.usd` (oblate, 덜 익음 0.23, 21.9 mm) | `Berry_00006` |
| Truss_0 | Fruit_4 | 3 | `berry_012.usd` (necked, 익음 0.99, 35.8 mm) | `Berry_00014` |
| Truss_1 | Fruit_0 | 1 | `berry_017.usd` (long_conic, 익음 0.90, 46.1 mm) | `Berry_00014` |
| Truss_1 | Fruit_1 | 2 | `berry_003.usd` (globose, 익음 0.90, 34.1 mm) | `Berry_00014` |
| Truss_1 | Fruit_2 | 2 | `berry_010.usd` (necked, 익음 0.88, 42.3 mm) | `Berry_00000` |
| Truss_1 | Fruit_3 | 3 | `berry_008.usd` (conic, 익음 0.95, 33.0 mm) | `Berry_00007` |
| Truss_1 | Fruit_4 | 3 | `berry_007.usd` (long_wedge, 덜 익음 0.16, 46.0 mm) | `Berry_00014` |

#### `strawberry_plant_s10_t3_01.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_014.usd` (globose_conic, 익음 0.97, 46.3 mm) | `Berry_00000` |
| Truss_0 | Fruit_1 | 2 | `berry_002.usd` (globose, 익음 0.87, 34.5 mm) | `Berry_00006` |
| Truss_0 | Fruit_2 | 2 | `berry_015.usd` (globose_conic, 익음 0.96, 45.4 mm) | `Berry_00003` |
| Truss_1 | Fruit_0 | 1 | `berry_008.usd` (conic, 익음 0.95, 33.0 mm) | `Berry_00000` |
| Truss_1 | Fruit_1 | 2 | `berry_013.usd` (conic, 덜 익음 0.46, 38.5 mm) | `Berry_00003` |
| Truss_1 | Fruit_2 | 2 | `berry_000.usd` (short_wedge, 익음 0.94, 30.8 mm) | `Berry_00000` |
| Truss_1 | Fruit_3 | 3 | `berry_009.usd` (long_wedge, 덜 익음 0.30, 34.7 mm) | `Berry_00006` |
| Truss_2 | Fruit_0 | 1 | `berry_017.usd` (long_conic, 익음 0.90, 46.1 mm) | `Berry_00000` |
| Truss_2 | Fruit_1 | 2 | `berry_007.usd` (long_wedge, 덜 익음 0.16, 46.0 mm) | `Berry_00003` |
| Truss_2 | Fruit_2 | 2 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00000` |

#### `strawberry_plant_s10_t3_02.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_005.usd` (short_wedge, 익음 0.86, 36.9 mm) | `Berry_00004` |
| Truss_0 | Fruit_1 | 2 | `berry_000.usd` (short_wedge, 익음 0.94, 30.8 mm) | `Berry_00002` |
| Truss_1 | Fruit_0 | 1 | `berry_003.usd` (globose, 익음 0.90, 34.1 mm) | `Berry_00007` |
| Truss_1 | Fruit_1 | 2 | `berry_019.usd` (oblate, 덜 익음 0.23, 21.9 mm) | `Berry_00003` |
| Truss_2 | Fruit_0 | 1 | `berry_014.usd` (globose_conic, 익음 0.97, 46.3 mm) | `Berry_00005` |
| Truss_2 | Fruit_1 | 2 | `berry_009.usd` (long_wedge, 덜 익음 0.30, 34.7 mm) | `Berry_00002` |
| Truss_2 | Fruit_2 | 2 | `berry_012.usd` (necked, 익음 0.99, 35.8 mm) | `Berry_00005` |
| Truss_2 | Fruit_3 | 3 | `berry_018.usd` (oblate, 덜 익음 0.39, 28.6 mm) | `Berry_00003` |
| Truss_2 | Fruit_4 | 3 | `berry_010.usd` (necked, 익음 0.88, 42.3 mm) | `Berry_00014` |
| Truss_2 | Fruit_5 | 3 | `berry_016.usd` (globose_conic, 익음 0.86, 44.4 mm) | `Berry_00005` |

#### `strawberry_plant_s10_t3_03.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_014.usd` (globose_conic, 익음 0.97, 46.3 mm) | `Berry_00002` |
| Truss_0 | Fruit_1 | 2 | `berry_001.usd` (globose, 덜 익음 0.49, 43.0 mm) | `Berry_00000` |
| Truss_0 | Fruit_2 | 2 | `berry_012.usd` (necked, 익음 0.99, 35.8 mm) | `Berry_00001` |
| Truss_1 | Fruit_0 | 1 | `berry_017.usd` (long_conic, 익음 0.90, 46.1 mm) | `Berry_00001` |
| Truss_1 | Fruit_1 | 2 | `berry_000.usd` (short_wedge, 익음 0.94, 30.8 mm) | `Berry_00008` |
| Truss_1 | Fruit_2 | 2 | `berry_003.usd` (globose, 익음 0.90, 34.1 mm) | `Berry_00004` |
| Truss_2 | Fruit_0 | 1 | `berry_015.usd` (globose_conic, 익음 0.96, 45.4 mm) | `Berry_00008` |
| Truss_2 | Fruit_1 | 2 | `berry_009.usd` (long_wedge, 덜 익음 0.30, 34.7 mm) | `Berry_00006` |
| Truss_2 | Fruit_2 | 2 | `berry_002.usd` (globose, 익음 0.87, 34.5 mm) | `Berry_00003` |
| Truss_2 | Fruit_3 | 3 | `berry_018.usd` (oblate, 덜 익음 0.39, 28.6 mm) | `Berry_00002` |

### 딸기 11개

#### `strawberry_plant_s11_t2_00.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00002` |
| Truss_0 | Fruit_1 | 2 | `berry_011.usd` (conic, 익음 0.94, 37.4 mm) | `Berry_00005` |
| Truss_0 | Fruit_2 | 2 | `berry_003.usd` (globose, 익음 0.90, 34.1 mm) | `Berry_00008` |
| Truss_0 | Fruit_3 | 3 | `berry_002.usd` (globose, 익음 0.87, 34.5 mm) | `Berry_00005` |
| Truss_0 | Fruit_4 | 3 | `berry_000.usd` (short_wedge, 익음 0.94, 30.8 mm) | `Berry_00004` |
| Truss_0 | Fruit_5 | 3 | `berry_004.usd` (oblate, 익음 0.95, 28.0 mm) | `Berry_00014` |
| Truss_1 | Fruit_0 | 1 | `berry_017.usd` (long_conic, 익음 0.90, 46.1 mm) | `Berry_00014` |
| Truss_1 | Fruit_1 | 2 | `berry_019.usd` (oblate, 덜 익음 0.23, 21.9 mm) | `Berry_00002` |
| Truss_1 | Fruit_2 | 2 | `berry_010.usd` (necked, 익음 0.88, 42.3 mm) | `Berry_00006` |
| Truss_1 | Fruit_3 | 3 | `berry_001.usd` (globose, 덜 익음 0.49, 43.0 mm) | `Berry_00007` |
| Truss_1 | Fruit_4 | 3 | `berry_009.usd` (long_wedge, 덜 익음 0.30, 34.7 mm) | `Berry_00004` |

#### `strawberry_plant_s11_t3_01.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_014.usd` (globose_conic, 익음 0.97, 46.3 mm) | `Berry_00007` |
| Truss_0 | Fruit_1 | 2 | `berry_019.usd` (oblate, 덜 익음 0.23, 21.9 mm) | `Berry_00014` |
| Truss_1 | Fruit_0 | 1 | `berry_017.usd` (long_conic, 익음 0.90, 46.1 mm) | `Berry_00006` |
| Truss_1 | Fruit_1 | 2 | `berry_013.usd` (conic, 덜 익음 0.46, 38.5 mm) | `Berry_00004` |
| Truss_1 | Fruit_2 | 2 | `berry_015.usd` (globose_conic, 익음 0.96, 45.4 mm) | `Berry_00007` |
| Truss_1 | Fruit_3 | 3 | `berry_010.usd` (necked, 익음 0.88, 42.3 mm) | `Berry_00008` |
| Truss_2 | Fruit_0 | 1 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00003` |
| Truss_2 | Fruit_1 | 2 | `berry_005.usd` (short_wedge, 익음 0.86, 36.9 mm) | `Berry_00006` |
| Truss_2 | Fruit_2 | 2 | `berry_001.usd` (globose, 덜 익음 0.49, 43.0 mm) | `Berry_00000` |
| Truss_2 | Fruit_3 | 3 | `berry_000.usd` (short_wedge, 익음 0.94, 30.8 mm) | `Berry_00006` |
| Truss_2 | Fruit_4 | 3 | `berry_004.usd` (oblate, 익음 0.95, 28.0 mm) | `Berry_00006` |

#### `strawberry_plant_s11_t3_02.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_017.usd` (long_conic, 익음 0.90, 46.1 mm) | `Berry_00002` |
| Truss_0 | Fruit_1 | 2 | `berry_004.usd` (oblate, 익음 0.95, 28.0 mm) | `Berry_00007` |
| Truss_0 | Fruit_2 | 2 | `berry_010.usd` (necked, 익음 0.88, 42.3 mm) | `Berry_00005` |
| Truss_0 | Fruit_3 | 3 | `berry_019.usd` (oblate, 덜 익음 0.23, 21.9 mm) | `Berry_00001` |
| Truss_0 | Fruit_4 | 3 | `berry_016.usd` (globose_conic, 익음 0.86, 44.4 mm) | `Berry_00002` |
| Truss_0 | Fruit_5 | 3 | `berry_003.usd` (globose, 익음 0.90, 34.1 mm) | `Berry_00005` |
| Truss_1 | Fruit_0 | 1 | `berry_001.usd` (globose, 덜 익음 0.49, 43.0 mm) | `Berry_00007` |
| Truss_2 | Fruit_0 | 1 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00005` |
| Truss_2 | Fruit_1 | 2 | `berry_012.usd` (necked, 익음 0.99, 35.8 mm) | `Berry_00006` |
| Truss_2 | Fruit_2 | 2 | `berry_018.usd` (oblate, 덜 익음 0.39, 28.6 mm) | `Berry_00006` |
| Truss_2 | Fruit_3 | 3 | `berry_008.usd` (conic, 익음 0.95, 33.0 mm) | `Berry_00007` |

#### `strawberry_plant_s11_t3_03.usd`

| 화방 | 자리 | 차수 | 과육 | 꽃받침·꼭지 원본 |
|---|---|---:|---|---|
| Truss_0 | Fruit_0 | 1 | `berry_005.usd` (short_wedge, 익음 0.86, 36.9 mm) | `Berry_00006` |
| Truss_0 | Fruit_1 | 2 | `berry_004.usd` (oblate, 익음 0.95, 28.0 mm) | `Berry_00006` |
| Truss_0 | Fruit_2 | 2 | `berry_007.usd` (long_wedge, 덜 익음 0.16, 46.0 mm) | `Berry_00003` |
| Truss_0 | Fruit_3 | 3 | `berry_012.usd` (necked, 익음 0.99, 35.8 mm) | `Berry_00008` |
| Truss_1 | Fruit_0 | 1 | `berry_006.usd` (long_conic, 익음 0.97, 44.6 mm) | `Berry_00014` |
| Truss_1 | Fruit_1 | 2 | `berry_016.usd` (globose_conic, 익음 0.86, 44.4 mm) | `Berry_00008` |
| Truss_1 | Fruit_2 | 2 | `berry_013.usd` (conic, 덜 익음 0.46, 38.5 mm) | `Berry_00000` |
| Truss_2 | Fruit_0 | 1 | `berry_015.usd` (globose_conic, 익음 0.96, 45.4 mm) | `Berry_00001` |
| Truss_2 | Fruit_1 | 2 | `berry_018.usd` (oblate, 덜 익음 0.39, 28.6 mm) | `Berry_00007` |
| Truss_2 | Fruit_2 | 2 | `berry_008.usd` (conic, 익음 0.95, 33.0 mm) | `Berry_00001` |
| Truss_2 | Fruit_3 | 3 | `berry_002.usd` (globose, 익음 0.87, 34.5 mm) | `Berry_00001` |

## 다시 만들기

```bash
cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/isaac
strawberry_asset/isaac_py.sh strawberry_asset/place_berries.py
#    옵션: --counts 1 2 3 4 5 9 10 11 --per-count 4 --seed 0 --merge --plant <모종.usd> --berries <폴더> --out <폴더>
```

- seed = `seed·100000 + n·100 + i·10 + 재시도`. 같은 seed 면 같은 결과.
- `--merge` 없이 실행하면 `variants.json` 이 그 실행분으로 덮어써진다 (USD 파일은 남음).

## 월드에서 쓰기

Isaac Sim 에서 `strawberry_view_world.usd` 를 열고 `/World/Strawberry` 의 Reference 를 위 파일 중 하나로 바꾼다. 변형 USD 하나만 열어 볼 수도 있다.
