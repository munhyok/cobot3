# 딸기 색 보정 (imanlab 기준, 고설 베드 렌더)

설계: `docs/superpowers/specs/2026-12-14-berry-color-remake-design.md`

운용 월드(`world/1m_test_v2_zones.usda`)에서 수확 카메라에 **보이는 색**이 imanlab 실사 분포를 따르도록
팔레트(`palette.json`)와 숙도 분포(`ripeness.json`)를 렌더 측정으로 보정하고, 새 딸기 60개를 만든다.

- 목표 분포: `~/strawberry_ml/metrics/class_check/boxes.csv` 의 imanlab 행. 색 특징은 class_check 와 같은 `stats.color_feats`.
- ripe 기준: 숙도 ≥ 0.9. 끝부터 물드는 딸기는 unripe 다 (imanlab 은 unripe 의 30 % 가 반 넘게 붉음).
- 판단: W / max(IQR, 최소 척도) < 0.25 이면 "가깝다".

현재 딸기의 기준 성적 (점검 렌더, 조명 1.0~1.4)

| | 실사 | 현재 렌더 |
|---|---|---|
| ripe 채도 · 명도 | 223 · 123 | 139 · 197 (밝고 옅음) |
| unripe 색상 · 채도 | 40° · 163 | 63° · 9 (거의 흰색) |

## 실행 (전부 직접, 로그는 logs/)

```bash
cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/isaac/strawberry_asset
B=~/strawberry_ml/berry_color; M=~/strawberry_ml/metrics/berry_color; LOG=~/Desktop/cobot3/logs
VPY=~/strawberry_ml/.venv/bin/python   # 측정용 (ml 가상환경 python, 켜지 않아도 됨)
```

렌더는 ROS 를 source 하지 않은 새 터미널에서 한다. 측정은 `$VPY`(ml 가상환경 python), 나머지는 시스템 `python3` 으로 한다.

**0. 목표 분포**

```bash
python3 color_calib/target_stats.py --out $M/target.json | tee $LOG/berry_color_target.log
```

**1. 팔레트 보정** (반복 k = 1, 2, 3. 1회차는 `--palette` 없이 현재 팔레트로 시작)

```bash
k=1; P=""            # 2회차부터: P="--palette $M/palette_$((k-1)).json"
./isaac_py.sh make_berries.py $P --ripeness-list 0.40 0.45 0.60 0.80 0.93 0.95 1.0 --tex-size 512 --out $B/pal$k
color_calib/run_render.sh --berries $B/pal$k --out $B/pal${k}_render --rounds 3 2>&1 | tee $LOG/berry_color_pal$k.log
$VPY color_calib/measure_colors.py --render $B/pal${k}_render
python3 color_calib/fit_palette.py --measurements $B/pal${k}_render/measurements.csv --meta $B/pal${k}_render/meta.json \
  --target $M/target.json ${P:+--base $M/palette_$((k-1)).json} --out $M/palette_$k.json
python3 color_calib/report.py --render $B/pal${k}_render --target $M/target.json
```

렌더는 "이득 × 텍스처"로 가정하지만, 반사광이 어두운 채널에 더해져 한 번에 맞지 않는다. 그래서 반복한다.
`report.md` 의 ripe 채도·명도와 unripe 색상·채도가 더 줄지 않으면 멈춘다 (보통 2~3회). 마지막 것을 `$M/palette.json` 으로 복사한다.

**1-b. 광택 (클리어코트 세기)** — 2회차에서 ripe 짙은 빨강의 G·B 가 0 근처인데도 채도가 148(실사 223)에 머물렀다.
원인은 광택 반사(색 없는 빛)라서, 색 대신 `--clearcoat` 를 0.5 / 0.25 / 0.1 / 0 으로 렌더해 고른다.

```bash
for cc in 0.5 0.25 0.1 0; do
  ./isaac_py.sh make_berries.py --palette $M/palette_2.json --clearcoat $cc \
    --ripeness-list 0.40 0.45 0.60 0.80 0.93 0.95 1.0 --tex-size 512 --out $B/cc$cc
  color_calib/run_render.sh --berries $B/cc$cc --out $B/cc${cc}_render --rounds 3 2>&1 | tee $LOG/berry_color_cc$cc.log
  $VPY color_calib/measure_colors.py --render $B/cc${cc}_render
  python3 color_calib/fit_palette.py --measurements $B/cc${cc}_render/measurements.csv --meta $B/cc${cc}_render/meta.json \
    --target $M/target.json --base $M/palette_2.json --out $M/palette_3_cc$cc.json
  python3 color_calib/report.py --render $B/cc${cc}_render --target $M/target.json | tee $LOG/berry_color_cc${cc}_report.log
done
```

ripe 채도·명도가 실사에 가장 가까운 광택을 고른다. 그 광택의 `palette_3_cc*.json` 을 `$M/palette.json` 으로 복사한다.
이후 2·3단계의 `make_berries.py` 에도 같은 `--clearcoat` 를 붙인다.

**2. 숙도 분포** (새 팔레트, 숙도 0.25~1.0, 0.025 간격 31개)

```bash
R=$(python3 -c "print(' '.join(f'{0.25+0.025*i:.3f}' for i in range(31)))")
./isaac_py.sh make_berries.py --palette $M/palette.json --ripeness-list $R --tex-size 512 --out $B/rip
color_calib/run_render.sh --berries $B/rip --out $B/rip_render --rounds 3 2>&1 | tee $LOG/berry_color_rip.log
$VPY color_calib/measure_colors.py --render $B/rip_render
python3 color_calib/fit_ripeness.py --measurements $B/rip_render/measurements.csv --target $M/target.json --out $M/ripeness.json
```

**3. 최종 60개와 확인**

```bash
./isaac_py.sh make_berries.py --palette $M/palette.json --ripeness $M/ripeness.json --count 60 --ripe-fraction 0.74 --out $B/final
color_calib/run_render.sh --berries $B/final --out $B/final_render --rounds 3 2>&1 | tee $LOG/berry_color_final.log
$VPY color_calib/measure_colors.py --render $B/final_render
python3 color_calib/report.py --render $B/final_render --target $M/target.json
```

`$B/final_render/report/report.md` 와 `spread_render_*.jpg` 를 `~/strawberry_ml/metrics/class_check/spread_imanlab_*.jpg` 와 나란히 본다.
결과를 Claude 에게 보여 주면, 함께 판단한 뒤 기존 딸기를 `world/strawberries_v1/` 로 옮기고 새 딸기로 바꾼다 (모종 변형·수확상자 다시 만들기 포함).

## 실측 분포 기준 (2026-12-14 이후, `berry_real`)

설계: `docs/superpowers/specs/2026-12-14-real-dist-berry-design.md`. 위 0~3 단계(박스 가운데 50 % 목표, 8분류 모양)는 기록으로 남기고,
이제 모양·크기·색 목표를 **imanlab 실측 분포**(`~/strawberry_ml/berry_real`, s2 train)에서 가져온다.
목표가 **윤곽 전체 색**이므로 렌더도 `--save-seg` 로 찍고 `--region outline` 으로 잰다 (같은 영역끼리 비교).

```bash
cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/isaac/strawberry_asset
B=~/strawberry_ml/berry_color; M=~/strawberry_ml/metrics/berry_real; LOG=~/Desktop/cobot3/logs
VPY=~/strawberry_ml/.venv/bin/python; RD=$M/real_dist.json
```

**A. 실측 분포** — `~/strawberry_ml/berry_real/README.md` 1단계 (`build_dist`). `$M/report.md` 를 Claude 와 함께 보고 승인한다.

**B. 목표 색**

```bash
python3 color_calib/target_stats.py --real-dist $RD --out $M/target_real.json | tee $LOG/berry_real_target.log
```

**줌 (2026-12-14)** — 운용 시점 렌더는 딸기가 작다 (가림 ≤ 0.3·안 잘린 ripe 축 중앙값 27.3 px, unripe 13~15 px).
실사 목표는 근접 촬영 (imanlab 640×480, 모양 필터 통과 ripe 축 중앙값 123 px, IQR 103~148). 렌더 색은 축 ≥ 30 px 만 재므로
unripe 가 0개가 되고, 작은 마스크는 가장자리 픽셀 비중이 커서 실사와 비교가 치우친다. → 시점·조명은 그대로, 초점거리만
`--zoom 4.5` (= `calib_math.zoom_for` 123 / 27.3) 로 늘려 렌더 딸기 픽셀 크기를 실사에 맞춘다.
줌만 하면 운용 카메라가 딸기 아래를 보고 있어 잡힌 딸기의 96 % 가 화면에 잘렸다 (sp*_zrender, 225개 중 216개) →
`--aim 2`: 시점마다 줌 없이 한 장을 먼저 렌더해 **실제로 보이는** 딸기(가림 ≤ 0.3, 화면에 안 잘림) 2개를 고르고
(`calib_math.pick_visible`; 화면 범위만 보고 고르면 베드 뒤에 숨은 딸기를 겨눠 aim_check 12장 모두 가운데가 줄기였다),
카메라 위치·조명은 그대로 두고 그 딸기를 겨눈다 (`aim_pose`, 화면 가로축 수평). 줌은 딸기마다 거리에 맞춰
ripe 표준 길이(후보 ripe 길이 중앙값) 딸기 축이 `--target-px 123` (실사 ripe 중앙값) 이 되게 정한다 (`focal_scale`;
고정 줌 4.5 는 거리에 따라 축 중앙값 62 px). unripe 는 실제로 작은 만큼 작게 찍힌다.
색은 화면에 잘리지 않은 딸기만 잰다 (실사 목표도 온전한 윤곽만). 아래 모든 `run_render.sh` 에 `--aim 2` 를 붙인다 (`--zoom` 불필요).

**C. 반사(specular_level) 고르기** — 이전 보정에서 ripe 짙은 빨강의 G·B 가 0 인데도 채도가 171 에 머물렀다 (색 없는 반사광).
광택은 이미 0 이므로 기본 반사 세기를 0.5(MDL 기본)/0.3/0.15/0 으로 렌더해 ripe 채도·명도가 가장 가까운 값을 고른다.

```bash
R="0.40 0.45 0.60 0.80 0.93 0.95 1.0"
for sp in 0.5 0.3 0.15 0; do
  ./isaac_py.sh make_berries.py --real-dist $RD --palette ~/strawberry_ml/metrics/berry_color/palette.json --clearcoat 0 \
    --specular $sp --ripeness-list $R --tex-size 512 --out $B/sp$sp
  color_calib/run_render.sh --berries $B/sp$sp --out $B/sp${sp}_render --rounds 3 --save-seg --aim 2 2>&1 | tee $LOG/berry_real_sp$sp.log
  $VPY color_calib/measure_colors.py --render $B/sp${sp}_render --region outline
  python3 color_calib/report.py --render $B/sp${sp}_render --target $M/target_real.json | tee $LOG/berry_real_sp${sp}_report.log
done
```

고른 값을 `SP` 로 둔다. 이후 모든 `make_berries.py` 에 `--real-dist $RD --clearcoat 0 --specular $SP` 를 붙인다.

**D. 팔레트 반복** (k = 1, 2, …; 위 1단계와 같되 목표·측정만 바뀜. `report.md` 가 더 좋아지지 않으면 멈춘다)

```bash
k=1; P="--palette $HOME/strawberry_ml/metrics/berry_color/palette.json"   # 2회차부터 P="--palette $M/palette_$((k-1)).json"
./isaac_py.sh make_berries.py --real-dist $RD --clearcoat 0 --specular $SP $P --ripeness-list $R --tex-size 512 --out $B/rpal$k
color_calib/run_render.sh --berries $B/rpal$k --out $B/rpal${k}_render --rounds 3 --save-seg --aim 2 2>&1 | tee $LOG/berry_real_pal$k.log
$VPY color_calib/measure_colors.py --render $B/rpal${k}_render --region outline
python3 color_calib/fit_palette.py --measurements $B/rpal${k}_render/measurements.csv --meta $B/rpal${k}_render/meta.json \
  --target $M/target_real.json --base ${P#--palette } --out $M/palette_$k.json
python3 color_calib/report.py --render $B/rpal${k}_render --target $M/target_real.json
```

마지막 것을 `$M/palette.json` 으로 복사한다.

**D~F 자동 실행 (2026-12-14)** — 아래 D·E·F 를 한 번에 돌리고 월드 교체 전에 멈춘다. 끝난 단계는 건너뛰므로 끊겨도 같은 명령으로 이어 간다.

```bash
color_calib/run_calib_auto.sh 2>&1 | tee ~/Desktop/cobot3/logs/berry_real_auto.log
```

- **v2 (2026-12-14 2차, 지금 기본)**: 1차(아래 1차 기록) 뒤 남은 ripe 색상 · 위치별 색 · unripe 착색 비율을 맞춘다.
  - 익은 딸기 꼭지→끝 10구간 색 `ripe_profile` (팔레트 새 항목): 실측 `color_position` 구간 중앙값 / 구간 이득. 없으면 예전처럼 한 색.
  - 팔레트 갱신은 로그 공간에서 `STEP` (기본 0.5) 만큼만 — 1차 2회차가 넘쳐 나빠졌다 (3.43 → 4.82).
  - 숙도: unripe 착색 비율(붉은 비율 > 0.5)의 실측 95 % 구간 안인 설정 중 W/IQR 최소, 격자를 착색 0.7 · 구간 0.70~0.89 까지 넓힘.
  - 렌더마다 위치별 측정(`berry_real.render_measure`) → 보고서 `report_v2/` 에 위치별 표, 멈춤 점수 = 8개 + 위치별 8개 합.
  - 회차 0 = 1차 최선 (`palette_1.json`, `rpal1_render`). 폴더 `$B/v2_*`, 팔레트 `$M/palette_v2_<k>.json`, 숙도 `$M/ripeness_v2.json`,
    요약 `$M/auto_v2/auto_summary.md`, 검증 `$M/validation_v2/`. 확정 시 `palette.json` · `ripeness.json` 은 백업 후 덮는다.
- 멈춤 (`auto_calib.py`): 점수가 직전보다 줄지 않음 · 모두 가깝다 · 팔레트 4회. 점수가 가장 작은 회차를 `palette.json` 으로.
- 이상 징후(측정 0개 후보, 팔레트 잘림, Traceback)면 그 자리에서 멈춘다 (종료 코드 2).
- 바꿀 값은 환경 변수: `TAG`, `SP`, `BASE_PALETTE`, `BASE_RENDER`, `MAX_ROUNDS`, `AIM`, `STEP`.
- 1차 기록 (2026-12-14): 회차 0 = `sp0.15_arender`, 폴더 `rpal<k>`, `rrip`, `real_final`, 요약 `$M/auto/`, 검증 `$M/validation_auto/` (16/39 다름).

**E. 숙도 분포** (숙도 0.25~1.0, 0.025 간격 31개)

```bash
R31=$(python3 -c "print(' '.join(f'{0.25+0.025*i:.3f}' for i in range(31)))")
./isaac_py.sh make_berries.py --real-dist $RD --clearcoat 0 --specular $SP --palette $M/palette.json --ripeness-list $R31 --tex-size 512 --out $B/rrip
color_calib/run_render.sh --berries $B/rrip --out $B/rrip_render --rounds 3 --save-seg --aim 2 2>&1 | tee $LOG/berry_real_rip.log
$VPY color_calib/measure_colors.py --render $B/rrip_render --region outline
python3 color_calib/fit_ripeness.py --measurements $B/rrip_render/measurements.csv --target $M/target_real.json --out $M/ripeness.json
```

**F. 최종 딸기와 검증** (`N` = `real_dist.json` 의 `recommended_count`)

```bash
N=$(python3 -c "import json;print(json.load(open('$RD'))['recommended_count'])")
./isaac_py.sh make_berries.py --real-dist $RD --clearcoat 0 --specular $SP --palette $M/palette.json --ripeness $M/ripeness.json \
  --count $N --out $B/real_final 2>&1 | tee $LOG/berry_real_final_make.log
color_calib/run_render.sh --berries $B/real_final --out $B/real_final_render --rounds 3 --save-seg --aim 2 2>&1 | tee $LOG/berry_real_final.log
cd ~/strawberry_ml
.venv/bin/python -m berry_real.render_measure --render $B/real_final_render
.venv/bin/python -m berry_real.validate --dist $RD --berries $B/real_final/berries.json --render $B/real_final_render \
  --out $M/validation_$(date +%Y%m%d_%H%M) 2>&1 | tee $LOG/berry_real_validate.log
```

검증 보고서(모양·크기·색·범주)를 Claude 와 함께 보고 승인하면, 기존 딸기를 `world/strawberries_v1/` 로 옮기고 새 딸기로 바꾼다.

## 테스트

```bash
python3 -m pytest tests -q
```

## 파일

| 파일 | 역할 |
|---|---|
| `calib_math.py` | 색상 원형 처리, sRGB↔linear, W/IQR, 이득·역산, 숙도 혼합 격자 탐색 |
| `target_stats.py` | boxes.csv → imanlab 목표 분포 |
| `render_berry_colors.py`, `run_render.sh` | 후보 딸기를 운용 월드에 매달아 운용 시점에서 렌더 (Isaac) |
| `measure_colors.py` | 렌더 → 색 특징 (ml .venv) |
| `fit_palette.py`, `fit_ripeness.py` | 1차 팔레트, 2차 숙도 분포 보정 |
| `report.py` | 실사 vs 렌더 표, 붉은 비율 순 시트, 위치별 색 (render_measurements.csv 가 있으면) |
