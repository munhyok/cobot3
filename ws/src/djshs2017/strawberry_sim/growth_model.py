"""딸기 생육 모델: 적산온도(GDD)로 '정식 후 N일째' 포기 상태를 계산한다 (numpy만 사용).

문헌에서 가져온 규칙 (자세한 분석은 strawberry_growth_분석.md)
    [A] 적산온도 모델 (Cao & Qu 2022, arXiv:2210.14522)
        GDD/일 = (Tmax + Tmin)/2 - Tbase,  Tbase = 3 °C
        1화방 개화   ~ N(586, 70) GDD,  2화방(×2) 개화 ~ N(946, 70) GDD  (간격 약 20~30일)
        개화 → 적숙 ~ N(284, 30) GDD
        적화(꽃 솎기) 후 꽃 수: 1화방 6개, 2화방 3개
        과실 무게 Y[g] = 0.05·X + 2.0  (X = 수정된 수과 수)
        1차/2차/3차 꽃의 암술(수과) 수 ≈ 350 / 260 / 180,  2차 과실 ≈ 1차의 80 %
        수과의 87 % 이상 수정되어야 정상 모양 (적으면 기형과)
    [B] 생물계절 단계 (Hernández-Martínez et al. 2023, Agronomy 13:2489)
        꽃봉오리 → 개화 → 꽃잎 낙하 → 녹색과 → 비대(백색) → 착색/성숙,  Tbase 3 °C
        꽃봉오리 단계 평균 약 11일, 봉오리 → 성숙 600~800 GDD
    [C] 엽 출현 간격 phyllochron: 86~200 °C·일/잎 (품종·재배법별 보고값)
    [D] 크라운 구조 (Labadie et al. 2023, J. Exp. Bot.): 3출엽 로제트, 2/5 나선 엽서(144°),
        크라운 끝에 화방이 생기고 가장 위 겨드랑이눈에서 연장 크라운이 이어 자람(sympodial)
    [E] 화방 구조 (Lembinen et al. 2023, Plant Cell): closed thyrse.
        1차 꽃 1 → 2차 2 → 3차 4 … 로 갈라지고, 1차 → 2차 → 3차 순서로 핀다.

문헌에 수치가 없어 '가정'으로 둔 값은 GrowthConfig 주석에 [가정] 으로 표시했다.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

# 차수별 암술(수과) 수 [A]. 4차는 감소 추세로 외삽한 [가정] 값.
ORDER_ACHENES = {1: 350, 2: 260, 3: 180, 4: 120}


@dataclass
class GrowthConfig:
    # --- 온실 기온 (일 최고/최저, 일정하다고 가정) ---
    tmax: float = 24.0  # [가정] 겨울 촉성재배 주간 관리온도 근처
    tmin: float = 8.0  # [가정] 야간 관리온도 근처
    tbase_fruit: float = 3.0  # [A][B]
    tbase_leaf: float = 0.0  # [C] 엽 출현 기준온도
    # --- 잎 ---
    phyllochron: float = 130.0  # [C] 86~200 °C·일/잎 범위의 중간값
    leaves_at_planting: int = 4  # [가정] 정식 묘의 잎 수
    max_leaves: tuple = (12, 16)  # [가정] 적엽(오래된 잎 제거) 후 남기는 잎 수
    divergence_deg: float = 144.0  # [D] 2/5 엽서
    # --- 화방 ---
    truss_bloom_gdd: tuple = (586.0, 946.0, 946.0)  # [A] 1화방, 2화방 ×2
    truss_bloom_sd: float = 70.0  # [A]
    truss_interval_gdd: float = 360.0  # [가정] 3번째 이후 화방: 946-586 간격으로 외삽
    truss_keep: tuple = (6, 3, 3)  # [A] 적화 후 꽃 수. 이후 화방은 마지막 값
    max_order: int = 3  # [E] 1+2+4 = 7개까지 분기
    order_interval_gdd: float = 45.0  # [가정] 차수 간 개화 간격 (약 3~4일)
    bud_gdd: float = 160.0  # [가정] 봉오리 보임 → 개화. [B] 의 11일을 GDD 로 환산한 근사
    open_gdd: float = 60.0  # [가정] 개화 → 꽃잎 낙하
    ripen_gdd: float = 284.0  # [A] 개화 → 적숙
    ripen_sd: float = 30.0  # [A]
    # --- 과실 ---
    fert_mean: float = 0.90  # [가정] 수정률 평균 (벌 수분)
    fert_sd: float = 0.05
    normal_fert: float = 0.87  # [A] 이보다 낮으면 기형 경향
    # --- 수확 ---
    days_since_harvest: float = 2.0  # [가정] 마지막 수확 후 지난 날 (적숙과는 그때 다 땀)
    harvest_miss_prob: float = 0.05  # [가정] 수확 때 놓친 비율 → 과숙과
    # --- 포기 간 편차 ---
    plant_offset_sd: float = 40.0  # [가정] 정식 묘 생육 차이 [GDD]
    vigor_sd: float = 0.05  # [가정] 미기후에 따른 적산 속도 차이 (비율)
    orientation_consistency: float = 0.9  # [가정] 화방이 포기 방향대로 나올 확률

    def gdd_per_day(self, tbase: float) -> float:
        """[A] 단순 평균법. 기준온도 이하는 0."""
        return max(0.0, (self.tmax + self.tmin) / 2.0 - tbase)


# ---------------------------------------------------------------------------
# 단위 관계식
# ---------------------------------------------------------------------------
def fruit_weight_g(order: int, fert: float) -> float:
    """[A] Y = 0.05·X + 2.0, X = 수정된 수과 수."""
    achenes = ORDER_ACHENES.get(order, ORDER_ACHENES[max(ORDER_ACHENES)])
    return 0.05 * achenes * fert + 2.0


def volume_fraction(p: float) -> float:
    """개화 후 진행도 p(0=개화, 1=적숙) → 최종 부피 대비 비율. 단일 S자 곡선 + 개화 시 씨방 크기 3 %."""
    v0 = 0.03
    s = lambda x: 1.0 / (1.0 + np.exp(-10.0 * (x - 0.55)))  # noqa: E731
    f = (s(np.clip(p, 0, 1)) - s(0.0)) / (s(1.0) - s(0.0))
    return float(v0 + (1 - v0) * f)


def ripeness_from_progress(p: float) -> float:
    """진행도 p → strawberry_mesh 의 ripeness 척도(색).

    p 0.00~0.60 : 녹색과 (ripeness 0.00~0.25)
    p 0.60~0.75 : 백색과 (0.25~0.45)
    p 0.75~1.00 : 끝부터 착색 0 → 100 % (0.45~0.90)   ← 적숙(p=1)에서 착색 100 %
    p 1.00~1.25 : 과숙 (0.90~1.00, 0.95 넘으면 검붉게)
    색이 마지막 25 % 기간에 빠르게 변하는 것은 '백색 16일 → 전체 적색 20일' 같은 관찰과 맞춘 것.
    """
    return float(np.interp(p, _P_XS, _P_YS))


_P_XS = [0.0, 0.60, 0.75, 1.00, 1.25]
_P_YS = [0.0, 0.25, 0.45, 0.90, 1.00]


def progress_from_ripeness(r: float) -> float:
    """ripeness_from_progress 의 역함수 (색 → 개화 후 진행도)."""
    return float(np.interp(r, _P_YS, _P_XS))


# ---------------------------------------------------------------------------
# 상태
# ---------------------------------------------------------------------------
@dataclass
class LeafState:
    index: int  # 출현 순번 (엽서 각도 = index × 144°)
    age: float  # 출현 후 경과 [phyllochron 단위]


@dataclass
class FlowerState:
    order: int  # 1 = 1차(정단) 꽃, 2 = 2차, 3 = 3차 …
    path: tuple  # thyrse 안 위치: () = 1차, (0,) (1,) = 2차, (0,0) … = 3차
    stage: str  # "bud" | "flower" | "fruit" | "harvested"
    anthesis_gdd: float  # 이 꽃의 개화 시점 (포기 적산온도 기준)
    bud_frac: float = 0.0  # 봉오리 크기 진행 0~1
    progress: float = 0.0  # 개화 후 진행도 p (1 = 적숙)
    ripeness: float = 0.0  # 색 척도 (ripeness_from_progress)
    fert: float = 0.9  # 수정률
    final_mass_g: float = 0.0
    size_frac: float = 0.0  # 최종 크기 대비 선형 크기 = volume_fraction^(1/3)
    gdd_since_anthesis: float = 0.0
    days_to_ripe: float = 0.0


@dataclass
class TrussState:
    index: int  # 0 = 1화방
    bloom_gdd: float  # 1차 꽃 개화 시점
    age_gdd: float  # 첫 봉오리가 보인 뒤 경과
    side: int  # 넘어가는 쪽 (+1 / -1)
    flowers: list = field(default_factory=list)  # 적화 후 남긴 꽃들


@dataclass
class PlantState:
    day: float
    gdd_fruit: float  # Tbase 3 °C 적산온도
    gdd_leaf: float  # Tbase 0 °C 적산온도
    orientation: int  # 포기 방향 (화방이 주로 나오는 쪽)
    leaves: list = field(default_factory=list)
    trusses: list = field(default_factory=list)


def thyrse_paths(max_order: int) -> list[tuple]:
    """[E] 1차 1개 → 2차 2개 → 3차 4개 … 를 차수 순(=개화 순)으로 나열."""
    out = [()]
    frontier = [()]
    for _ in range(max_order - 1):
        frontier = [p + (s,) for p in frontier for s in (0, 1)]
        out += frontier
    return out


def simulate_plant(rng: np.random.Generator, g: GrowthConfig, day: float, orientation: int | None = None) -> PlantState:
    """정식 후 day 일째 포기 상태.

    orientation: 화방이 주로 나올 쪽(+1/-1). 정식할 때 런너 자국을 베드 안쪽으로 두어
                 화방이 통로 쪽으로 나오게 맞추는 관행을 반영할 때 넘긴다. None 이면 무작위.
    """
    vigor = max(0.5, 1.0 + rng.normal(0, g.vigor_sd))
    offset = rng.normal(0, g.plant_offset_sd)
    rate_f = g.gdd_per_day(g.tbase_fruit) * vigor
    rate_l = g.gdd_per_day(g.tbase_leaf) * vigor
    gf = max(0.0, day * rate_f + offset)
    gl = max(0.0, day * rate_l + offset * (rate_l / max(rate_f, 1e-9)))
    o = int(rng.choice([-1, 1]))  # 넘겨받아도 난수는 똑같이 소비 (다른 난수 순서 유지)
    st = PlantState(day=day, gdd_fruit=gf, gdd_leaf=gl, orientation=o if orientation is None else int(orientation))

    # --- 잎 [C][D] ---
    n_emerged = g.leaves_at_planting + int(gl // g.phyllochron)
    keep = int(rng.integers(g.max_leaves[0], g.max_leaves[1] + 1))
    for j in range(max(0, n_emerged - keep), n_emerged):
        emerge = (j - g.leaves_at_planting + 1) * g.phyllochron  # 정식 전 잎은 음수 시점
        st.leaves.append(LeafState(index=j, age=(gl - emerge) / g.phyllochron))

    # --- 화방 [A][D][E] ---
    blooms = list(g.truss_bloom_gdd)
    while blooms[-1] - g.bud_gdd < gf + g.truss_interval_gdd:  # 앞으로 보일 화방까지 외삽
        blooms.append(blooms[-1] + g.truss_interval_gdd)
    paths = thyrse_paths(g.max_order)
    rate_day = g.gdd_per_day(g.tbase_fruit) * vigor
    g_last_harvest = gf - g.days_since_harvest * rate_day

    # 타임랩스 일관성: 날짜(day)가 달라도 같은 포기·같은 꽃은 같은 난수를 받도록,
    # 보이든 안 보이든 난수는 항상 같은 순서로 전부 뽑는다.
    for ti, b_mean in enumerate(blooms):
        bloom = b_mean + rng.normal(0, g.truss_bloom_sd)
        first_bud = bloom - g.bud_gdd
        side = st.orientation if rng.random() < g.orientation_consistency else -st.orientation
        n_keep = g.truss_keep[min(ti, len(g.truss_keep) - 1)]
        draws = [(rng.normal(0, 8.0), rng.normal(g.ripen_gdd, g.ripen_sd), rng.normal(g.fert_mean, g.fert_sd), rng.random())
                 for _ in paths[:n_keep]]
        if gf < first_bud:
            continue  # 아직 안 보임
        truss = TrussState(index=ti, bloom_gdd=bloom, age_gdd=gf - first_bud, side=side)
        for path, (d_anth, d_req, d_fert, d_miss) in zip(paths[:n_keep], draws):  # 적화: 고차 꽃부터 솎아냄
            order = len(path) + 1
            anth = bloom + (order - 1) * g.order_interval_gdd + d_anth
            req = max(150.0, d_req)
            fert = float(np.clip(d_fert, 0.5, 1.0))
            fl = FlowerState(order=order, path=path, stage="bud", anthesis_gdd=anth, fert=fert,
                             final_mass_g=fruit_weight_g(order, fert))
            if gf < anth - g.bud_gdd:
                continue  # 이 꽃의 봉오리는 아직 안 보임
            if gf < anth:
                fl.stage, fl.bud_frac = "bud", (gf - (anth - g.bud_gdd)) / g.bud_gdd
            elif gf < anth + g.open_gdd:
                fl.stage = "flower"
            else:
                fl.stage = "fruit"
            if fl.stage == "fruit":
                p = (gf - anth) / req
                p_last = (g_last_harvest - anth) / req
                if p_last >= 1.0 and d_miss >= g.harvest_miss_prob:
                    fl.stage = "harvested"
                fl.progress = float(p)
                fl.ripeness = ripeness_from_progress(p)
                fl.size_frac = volume_fraction(p) ** (1 / 3)
                fl.gdd_since_anthesis = gf - anth
                fl.days_to_ripe = max(0.0, (1 - p) * req / max(rate_day, 1e-9))
            truss.flowers.append(fl)
        if any(f.stage != "harvested" for f in truss.flowers):
            st.trusses.append(truss)  # 다 딴 화방은 화방대 제거(재배 관행)로 보고 뺀다
    return st
