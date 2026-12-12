# 딸기 생육 알고리즘 분석과 시뮬레이터 적용

> 기능 폴더: `world/house/` (로봇 코드는 `machine/`, 공용은 `common/`. 예전 `ws/src/djshs2017/strawberry_sim/`)
> 관련 코드: `growth_model.py` (생육 상태 계산), `plant_model.py` (상태 → 3D 형상), `build_scene.py --day`
> 목표: 개수·성숙도를 '랜덤 분포'로 뽑던 방식을, **문헌의 생육 규칙으로 정식 후 N일째 상태를 계산**하는 방식으로 바꾼다.

![같은 포기의 생육 타임랩스](docs_img/growth_timelapse.png)

---

## 1. 요약

| # | 알고리즘 계열 | 대표 문헌 | 무엇을 설명하나 | 이 프로젝트에 넣은 것 |
|---|---|---|---|---|
| A | **적산온도(GDD) 물후 모델** | Cao & Qu 2022 (arXiv:2210.14522) | 개화·성숙 '시점' | GDD 식, 기준온도 3 °C, 화방별 개화 GDD, 개화→적숙 284 GDD, 적화 후 꽃 수 |
| B | **생물계절 단계 모델** | Hernández-Martínez et al. 2023 (Agronomy) | 봉오리→개화→낙화→녹색과→비대→성숙 단계 구분 | 단계 정의, 봉오리 기간(약 11일) |
| C | **엽 출현 간격(phyllochron)** | 브라질 연구들 (Ciência Rural 등) | 잎이 몇 °C·일마다 하나씩 나오는가 | 130 °C·일/잎 (보고값 86~200 의 중간) |
| D | **구조 모델(FSPM/MTG)** | Labadie et al. 2023 (J. Exp. Bot.), `openalea.strawberry` | 크라운·잎·겨드랑이눈의 배열과 운명 | 3출엽 로제트, 2/5 엽서(144°), 크라운 끝 화방(sympodial) |
| E | **화방 L-system (thyrse)** | Lembinen et al. 2023 (Plant Cell) | 화방이 어떻게 갈라지고 어떤 순서로 피는가 | 1차 1 → 2차 2 → 3차 4 분기, 1차→2차→3차 개화 순서 |
| F | **과실 비대·착색 / 무게** | HortScience 2024, Cao & Qu 2022 | 크기가 커지는 곡선, 색 변화, 최종 무게 | S자 비대 곡선, 착색 단계, `무게 = 0.05 × 수과 수 + 2` |

---

## 2. 알고리즘별 분석

### A. 적산온도(GDD) 물후 모델 — "언제 피고 언제 익나"
- **원리**: 식물 발달 속도는 달력 날짜가 아니라 기준온도를 넘는 열량의 누적에 비례한다.
  `GDD/일 = (Tmax + Tmin)/2 − Tbase`, 누적값이 단계별 요구량에 도달하면 다음 단계로 넘어간다.
- **Cao & Qu 2022 의 값** (온실 딸기 + 벌 수분 에이전트 모델)
  - Tbase = 3 °C
  - 1화방 개화 ~ N(586, 70) GDD, 2화방 개화 ~ N(946, 70) GDD (두 화방 개화 간격 약 20~30일 → 수확 피크 두 번)
  - 개화 → 적숙 ~ N(284, 30) GDD. 1차 수확 과실 약 30일, 2차 약 24일 (2화방 개화 시기가 더 따뜻하기 때문)
  - 적화 후 1화방 꽃 6개, 2화방(2개) 꽃 3개씩
- **장점**: 식 하나로 기온 변화에 따른 생육 속도를 표현. 개체 편차는 정규분포 SD 로 표현.
- **한계**: 기준온도·요구량이 품종·작형마다 다르다. 같은 Agronomy 2023 연구(Albion, San Andreas)는 봉오리→성숙에 600~800 GDD 를 보고했다. 품종에 맞게 보정해야 한다.
- **적용**: `GrowthConfig` 의 `tbase_fruit`, `truss_bloom_gdd`, `truss_bloom_sd`, `ripen_gdd`, `ripen_sd`, `truss_keep`.

### B. 생물계절 단계 모델 — "지금 어느 단계인가"
- **Hernández-Martínez et al. 2023** 는 꽃 하나의 일생을 6단계로 나눈다:
  꽃봉오리 → 핀 꽃 → 꽃잎 낙하 → 녹색과 → 비대(꽃턱이 하얘짐) → 성숙. Tbase 3 °C.
- 꽃봉오리 단계가 평균 약 11일로 가장 짧고, 비대 단계가 29~34일로 가장 길다.
- 표의 단계별 GDD 수치는 이미지로만 제공되어 확인하지 못했으므로 쓰지 않았다. 텍스트로 확인된 값(11일, 600~800 GDD)만 참고했다.
- **적용**: 꽃 상태 `bud → flower → fruit → harvested`. 봉오리 기간 `bud_gdd = 160` 은 11일을 GDD 로 환산한 근사(가정).

### C. 엽 출현 간격(phyllochron) — "잎이 얼마나 자주 나오나"
- **원리**: 크라운의 잎 수를 누적 열량에 대해 회귀한 기울기의 역수. 단위는 °C·일/잎.
- **보고값**: 품종·재배법에 따라 약 86 (Ventana) ~ 200 (Albion, 양액재배) °C·일/잎. 엽 출현 기준온도는 0 °C 로 추정한 연구가 있다.
- **적용**: `phyllochron = 130`, `tbase_leaf = 0`. 잎마다 '출현 후 몇 엽간격 지났나(age)'로
  펼쳐지는 중 → 성엽 → 오래된 잎(눕고 처짐)을 결정한다. 재배 관행인 적엽(오래된 잎 제거)을 반영해 12~16장만 남긴다.

### D. 구조 모델(FSPM / MTG) — "포기는 어떻게 생겼나"
- **Labadie et al. 2023** 는 딸기를 마디 단위 MTG(Multiscale Tree Graph)로 기록하고 `openalea.strawberry` 로 2D/3D 재구성한다.
  - 1차 크라운: 짧은 마디, 턱잎이 있는 3출엽이 **2/5 나선 엽서**로 로제트를 이루고, 끝에서 화방으로 끝난다.
  - **Sympodial 생장**: 크라운이 화방으로 끝나면 가장 위 겨드랑이눈이 연장 크라운이 되어 계속 자란다 → 다음 화방.
  - 겨드랑이눈의 운명(분지 크라운 / 휴면 / 런너)을 hidden hybrid Markov/semi-Markov 모델로 분석하여, 1차 크라운에 확률이 다른 세 구역이 있음을 보였다.
- **적용**: 잎 방향 = 출현 순번 × **144°**(이전 버전의 137.5° 황금각을 교체). 화방은 크라운 끝에서 차례로 나오는 것으로 처리.
- **넣지 않은 것**: 분지 크라운·런너·휴면눈의 확률 모델. 고설 촉성재배는 보통 런너를 제거하고, 2주 범위에서 효과 대비 비용이 크다(확장 후보).

### E. 화방 L-system (closed thyrse) — "꽃이 어떻게 갈라지고 어떤 순서로 피나"
- **Lembinen et al. 2023 (Plant Cell)**: 예전에는 취산꽃차례(dichasial cyme)로 불렸지만, 실제로는 **closed thyrse**이다.
  주축은 정단 꽃으로 끝나는 monopodial 축이고, 곁가지는 sympodial 로 갈라진다. L-system 과 Petri net 으로 모델링했고,
  화방 모양 차이를 TFL1/FT 유전자에 의한 **이시성(heterochrony)** 으로 설명한다.
- 일반적인 꽃 수: 1차 1, 2차 2, 3차 최대 4. 1차가 먼저 피고 2차, 3차 순서로 핀다.
- **L-system 식으로 쓰면** (이 프로젝트에서 쓰는 형태):
  ```
  A(n)  →  F  [ +B(n+1) ]  [ −B(n+1) ]  K(n)        n = 차수, K = 꽃, F = 마디 사이
  B(n)  →  F  A(n)           (n < 최대 차수)
  ```
- **적용**: `thyrse_paths()` 가 1→2→4 분기를 차수 순(= 개화 순)으로 나열한다. 적화로 앞에서 `truss_keep` 개만 남긴다.
  차수 간 개화 간격 `order_interval_gdd = 45` 는 문헌 수치가 없어 가정값이다(약 3~4일).
- **넣지 않은 것**: TFL1/FT 이시성 파라미터. 품종별 화방 모양 차이를 재현하려면 확장 대상이다.

### F. 과실 비대·착색과 최종 무게 — "얼마나 크고 무슨 색인가"
- **비대 곡선**: HortScience 2024 는 개화 후 5~55일 측정에서 초기 완만한 선형 증가 후 **단일 S자**(30~55 DAA)를 보고했다. 일본의 예전 연구는 이중 S자를 보고했다. → 단일 S자 채택.
- **착색 단계**: 녹색 → 백색 → 착색 25/50/75/100 % → 적숙. 백색에서 전체 적색까지 며칠밖에 걸리지 않는다는 관찰(예: 백색 16일 → 적색 20일)에 맞춰, 진행도 마지막 25 % 구간에서 색이 바뀌도록 했다.
- **최종 무게 (Cao & Qu 2022)**: `Y[g] = 0.05·X + 2.0`, X = 수정된 수과 수.
  꽃 차수별 암술 수 1차 ≈ 350, 2차 ≈ 260, 3차 ≈ 180. 2차 과실은 1차의 약 80 %. 수과의 87 % 이상이 수정되어야 정상 모양.
- **적용**:

| 차수 | 암술 수 | 수정률 0.9 일 때 무게 | 시뮬레이터 지름(대략) |
|---|---|---|---|
| 1차 | 350 | 17.8 g | 약 33 mm |
| 2차 | 260 | 13.7 g (1차의 77 %) | 약 30 mm |
| 3차 | 180 | 10.1 g | 약 27 mm |

  수정률이 87 % 미만이면 굴곡·노이즈를 키워 기형과 경향을 표현한다.

![과실 발달 곡선과 일자별 단계 개수](docs_img/growth_curves.png)

---

## 3. 통합 알고리즘 (이 프로젝트)

```
입력: seed, day(정식 후 일수), Tmax, Tmin
for 포기 in 농장:
    rng = 포기 키 [seed, row, plant] (부위별 하위 난수열 → 날짜가 바뀌어도 같은 개체)
    vigor ~ N(1, 0.05),  offset ~ N(0, 40 GDD)                         # 포기 간 편차
    G  = day × ((Tmax+Tmin)/2 − 3) × vigor + offset                     # [A] 과실용 적산온도
    GL = day × ((Tmax+Tmin)/2 − 0) × vigor + …                          # [C] 잎용 적산온도

    잎: 출현 수 = 4 + ⌊GL / 130⌋,  최근 12~16장만 유지(적엽)            # [C]
        잎 i 방향 = i × 144°,  나이 = (GL − 출현시점) / 130               # [D]

    화방 k: 개화 G_k ~ N(586, 70), N(946, 70), N(946, 70), …(+360 외삽)  # [A]
        꽃 = thyrse 경로 1 → 2 → 4 중 앞에서 truss_keep 개 (6, 3, 3)      # [E] + 적화
        꽃 개화 = G_k + (차수−1) × 45 + N(0, 8)
        상태 = 봉오리 | 핀 꽃 | 과실 | 수확됨                                # [B]
        과실 진행도 p = (G − 개화) / N(284, 30)                            # [A]
             크기 = 최종무게(0.05 × 암술수 × 수정률 + 2)^(1/3) × S자(p)      # [F]
             색   = p → 녹색/백색/착색/적숙/과숙                            # [F]
        마지막 수확(2일 전)에 p ≥ 1 이었으면 수확됨(5 % 는 놓쳐 과숙)
        다 딴 화방은 제거
    형상: 화방대 신장 = 첫 봉오리 후 경과 GDD / 370
          → 어린 화방은 잎 사이에 서 있고, 자라면 가장자리를 넘어 늘어짐
          과실은 클수록 과경 끝이 수직에 가깝게 매달림
```

## 4. 파라미터 출처 정리

| 파라미터 | 값 | 출처 |
|---|---|---|
| `tbase_fruit` | 3 °C | [A] Cao & Qu 2022, [B] Hernández-Martínez 2023 |
| `truss_bloom_gdd` / `sd` | 586, 946, 946 / 70 | [A] Table 2 |
| `ripen_gdd` / `sd` | 284 / 30 | [A] Table 3 |
| `truss_keep` | 6, 3, 3 | [A] 적화 설정 |
| 과실 무게 식 | 0.05·X + 2.0 | [A] Sec. 2.1.3 |
| 차수별 암술 수 | 350 / 260 / 180 | [A] (원 출처 인용) |
| 정상 과실 수정률 | 87 % | [A] |
| `phyllochron` | 130 °C·일/잎 | [C] 보고 범위 86~200 의 중간 |
| `tbase_leaf` | 0 °C | [C] |
| `divergence_deg` | 144° (2/5) | [D] |
| 분기 구조 1→2→4, 개화 순서 | — | [E] |
| 비대 곡선 모양 | 단일 S자 | [F] HortScience 2024 |
| `tmax`/`tmin` 24/8 °C | 가정 | 겨울 온실 관리온도 근처 |
| `order_interval_gdd` 45 | 가정 | 문헌 수치 없음 |
| `bud_gdd` 160, `open_gdd` 60 | 가정 | [B] 의 11일을 환산한 근사 / 수치 없음 |
| `max_leaves` 12~16, 런너 없음, 다 딴 화방 제거 | 가정 | 재배 관행 |
| `truss_interval_gdd` 360 (3번째 이후 화방) | 외삽 | [A] 의 946−586 |
| 4차 꽃 암술 120 | 외삽 | [A] 감소 추세 |

## 5. 검증

| 항목 | 결과 |
|---|---|
| 식이 그대로 들어갔는가 | GDD 식, `Y = 0.05X + 2`, 2차/1차 무게비 0.77 (문헌 약 0.8), 분기 1+2+4 → 테스트 통과 |
| 시간 순서 | 같은 꽃은 단계가 되돌아가지 않음, 같은 화방에서 1차→2차→3차 순으로 핌 → 테스트 통과 |
| 개화→적숙 일수 | 13 GDD/일 조건에서 약 22일 (문헌: 1차 수확 약 30일·2차 약 24일, 기온 조건 차이) |
| 타임랩스 일관성 | day 만 바꾸면 같은 꽃의 수정률·모양이 그대로 → 테스트 통과 |
| 거터 관통 | seed 0~4 × 45·75·110일: 줄기·잎·꽃 관통 정점 0 |
| 화방 구조 | 아래 근접 렌더: 1차 = 어린 녹색과, 2차 = 핀 꽃, 3차 = 봉오리 |

![thyrse 근접 (정식 62일째)](docs_img/truss_thyrse_closeup.png)

일자별 농장 상태 (seed 0, 2줄 × 6 m, 48포기):

| 정식 후 | 봉오리 | 꽃 | 과실 | 수확 대상 | 수확된 자리 |
|---|---|---|---|---|---|
| 40일 | 156 | 24 | 11 | 0 | 0 |
| 60일 | 115 | 52 | 200 | 19 | 15 |
| 75일 (기본값) | 125 | 69 | 195 | 42 | 80 |
| 95일 | 74 | 23 | 208 | 64 | 84 |

## 6. 한계와 확장
- **품종 보정**: 모든 GDD 값은 특정 연구의 품종·조건 값이다. 국내 품종(예: 설향)을 쓰려면 개화·수확 일자 기록으로 `truss_bloom_gdd`, `ripen_gdd` 를 맞춰야 한다.
- **기온 시계열**: 지금은 Tmax/Tmin 이 일정하다. 온실 기온 기록(CSV)을 받아 일별 GDD 를 누적하도록 바꾸기 쉽다 (`simulate_plant` 의 `gf` 계산부).
- **구조 확률 모델**: 분지 크라운·런너·휴면눈 확률([D]의 semi-Markov 구역)과 TFL1/FT 이시성([E])은 넣지 않았다.
- **물리**: 줄기·잎은 정적 mesh 다. 과실만 절단점에 고정된 강체다.

## 7. 사용법
```bash
# 정식 후 75일째 (1화방 수확기 + 2화방 개화기)
python3 build_scene.py --out out/farm.usd --day 75
# 같은 농장의 60일째 / 95일째 (타임랩스)
python3 build_scene.py --out out/farm_d60.usd --day 60
python3 build_scene.py --out out/farm_d95.usd --day 95
# 더 따뜻한 온실 → 더 빨리 자람
python3 build_scene.py --out out/farm_warm.usd --day 75 --tmax 27 --tmin 12
```
GT json 의 딸기마다 `order`(꽃 차수), `truss_index`, `progress`(개화 후 진행도), `gdd_since_anthesis`, `days_to_ripe`(적숙까지 남은 일수), `final_mass_g`, `fert` 가 추가되었다.
포기마다 `gdd` 와 `counts`(봉오리/꽃/과실/수확됨/생략 개수)가 기록된다. 인식 모델의 "성장 정도 판단"을 이 값으로 채점할 수 있다.

## 출처
- Cao, Z., Qu, H. (2022). Simulation-based Modelling of Growth and Pollination of Greenhouse Strawberry. [arXiv:2210.14522](https://arxiv.org/abs/2210.14522)
- Hernández-Martínez, N. R. et al. (2023). Agronomy 13(10):2489. [mdpi.com/2073-4395/13/10/2489](https://www.mdpi.com/2073-4395/13/10/2489)
- Labadie, M. et al. (2023). Spatio-temporal analysis of strawberry architecture. J. Exp. Bot. [hal.inrae.fr/hal-04084880](https://hal.inrae.fr/hal-04084880) · 코드 [github.com/openalea/strawberry](https://github.com/openalea/strawberry)
- Lembinen, S. et al. (2023). Diversity of woodland strawberry inflorescences arises from heterochrony regulated by TFL1 and FT. The Plant Cell 35(6). [PubMed 36943776](https://pubmed.ncbi.nlm.nih.gov/36943776/) · 모델 [algorithmicbotany.org/papers/strawberry2023.html](https://algorithmicbotany.org/papers/strawberry2023.html)
- 딸기 엽 출현 간격 연구: [Ciência Rural (SciELO)](https://www.scielo.br/j/cr/a/3wnzN3bNQJZPbM3wsLN4Z8B/?lang=en), [Revista Brasileira de Fruticultura](https://doaj.org/article/3c9008ac0aeb42aaa5b2a715444bbb24)
- 과실 비대 S자 곡선: HortScience (2024) [doaj.org/article/c6b8312e9fe84fa78343259b7fcab085](https://doaj.org/article/c6b8312e9fe84fa78343259b7fcab085)
- 꽃 차수와 개화 순서: [Manitoba Agriculture – Strawberry: the plant](https://gov.mb.ca/agriculture/crops/crop-management/fruit-crops/print%2Cstrawberry-the-plant.html)
