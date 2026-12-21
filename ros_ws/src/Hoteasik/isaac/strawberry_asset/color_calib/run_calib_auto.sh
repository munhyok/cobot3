#!/usr/bin/env bash
# 색 보정 D(팔레트 반복) → E(숙도 분포) → F(최종 100개 + 검증) 를 이어서 돌린다. 월드 교체 전에 멈춘다.
#
# 실행 (새 터미널, ROS source 안 한 곳):
#   ~/Desktop/cobot3/ros_ws/src/Hoteasik/isaac/strawberry_asset/color_calib/run_calib_auto.sh 2>&1 | tee ~/Desktop/cobot3/logs/berry_real_auto.log
#
# - 이어 하기: 끝난 단계(산출물이 있는 단계)는 건너뛴다. 중간에 끊겨도 같은 명령으로 다시 돌리면 된다.
#   (렌더 완료 표시 = meta.json, 생성 = berries.json, 측정 = measurements.csv, 위치별 측정 = render_measurements.csv, 보고서 = report_$TAG/report.md)
# - 멈춤 규칙: color_calib/auto_calib.py (W/IQR 합이 줄지 않음 · 8개 모두 가깝다 · 팔레트 MAX_ROUNDS 회).
# - 이상 징후(측정 0개 후보, 팔레트 잘림, Traceback)가 로그에 있으면 그 자리에서 멈춘다 (종료 코드 2).
# - 요약: $M/auto_$TAG/auto_summary.md, 회차별 렌더 사진: $M/auto_$TAG/round_<k>/, E·F 사진: $M/auto_$TAG/rip, final
# - v2 (2026-12-14 2차): 익은 딸기 꼭지→끝 10구간 색(ripe_profile)을 실측 위치별 색에 맞추고, 팔레트는 로그 공간 절반씩(STEP),
#   숙도는 unripe 착색 비율까지 맞추고, 점수에 위치별 색을 넣는다. 폴더는 TAG 로 나눠 1차 결과를 덮지 않는다.
#
# 환경 변수로 바꿀 수 있는 값 (기본은 2026-12-14 결정):
#   TAG=v2  SP=0.15 (반사 세기)  BASE_PALETTE=$M/palette_1.json · BASE_RENDER=$B/rpal1_render (회차 0 = 1차 최선)
#   MAX_ROUNDS=4  AIM=2  STEP=0.5
set -euo pipefail

HERE="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"   # strawberry_asset
cd "$HERE"
B="${B:-$HOME/strawberry_ml/berry_color}"
M="${M:-$HOME/strawberry_ml/metrics/berry_real}"
LOG="${LOG:-$HOME/Desktop/cobot3/logs}"
VPY="${VPY:-$HOME/strawberry_ml/.venv/bin/python}"
RD="$M/real_dist.json"
SP="${SP:-0.15}"
TAG="${TAG:-v2}"
BASE_PALETTE="${BASE_PALETTE:-$M/palette_1.json}"
BASE_RENDER="${BASE_RENDER:-$B/rpal1_render}"
MAX_ROUNDS="${MAX_ROUNDS:-4}"
AIM="${AIM:-2}"
STEP="${STEP:-0.5}"
R="0.40 0.45 0.60 0.80 0.93 0.95 1.0"
AUTO="$M/auto_$TAG"
AC="python3 color_calib/auto_calib.py"
mkdir -p "$AUTO" "$LOG"

say() { echo "[auto $(date +%H:%M:%S)] $*"; }
check() {  # check <단계 이름> <로그…>
    local name="$1"; shift
    if ! $AC check "$@"; then
        say "멈춤: $name 로그에 이상 징후 (위 줄). 확인 후 같은 명령으로 다시 돌리면 이어서 한다."
        exit 2
    fi
}
render_measure_report() {  # <후보 폴더> <렌더 폴더> <로그 이름>
    local berries="$1" render="$2" name="$3"
    if [[ ! -f "$render/meta.json" ]]; then
        say "렌더 $render"
        color_calib/run_render.sh --berries "$berries" --out "$render" --rounds 3 --save-seg --aim "$AIM" 2>&1 | tee "$LOG/${name}.log"
        check "렌더 $name" "$LOG/${name}.log"
        [[ -f "$render/meta.json" ]] || { say "멈춤: 렌더가 meta.json 을 남기지 않았다 ($render)"; exit 2; }
    fi
    if [[ ! -f "$render/measurements.csv" ]]; then
        say "측정 $render"
        $VPY color_calib/measure_colors.py --render "$render" --region outline 2>&1 | tee "$LOG/${name}_measure.log"
    fi
    check "측정 $name" "$LOG/${name}_measure.log"
    if [[ ! -f "$render/render_measurements.csv" ]]; then  # 위치별 색 (꼭지→끝 10구간) — 팔레트 ripe_profile · 점수에 씀
        say "위치별 측정 $render"
        (cd "$HOME/strawberry_ml" && .venv/bin/python -m berry_real.render_measure --render "$render") 2>&1 | tee "$LOG/${name}_render_measure.log"
        check "위치별 측정 $name" "$LOG/${name}_render_measure.log"
    fi
    if [[ ! -f "$render/report_$TAG/report.md" ]]; then
        python3 color_calib/report.py --render "$render" --target "$M/target_real.json" --out "$render/report_$TAG" \
            2>&1 | tee "$LOG/${name}_report.log"
    fi
}
make_set() {  # <출력 폴더> <로그 이름> <make_berries 추가 인자…>
    local out="$1" name="$2"; shift 2
    if [[ ! -f "$out/berries.json" ]]; then
        say "생성 $out"
        ./isaac_py.sh make_berries.py --real-dist "$RD" --clearcoat 0 --specular "$SP" "$@" --out "$out" 2>&1 | tee "$LOG/${name}_make.log"
        check "생성 $name" "$LOG/${name}_make.log"
        [[ -f "$out/berries.json" ]] || { say "멈춤: berries.json 이 없다 ($out)"; exit 2; }
    fi
}

[[ -f "$RD" && -f "$M/target_real.json" ]] || { say "멈춤: $RD 또는 target_real.json 이 없다 (A·B 단계 먼저)"; exit 2; }
[[ -f "$BASE_RENDER/measurements.csv" && -f "$BASE_PALETTE" ]] || { say "멈춤: 회차 0 렌더 측정 또는 팔레트가 없다 ($BASE_RENDER, $BASE_PALETTE)"; exit 2; }
render_measure_report "$BASE_RENDER" "$BASE_RENDER" "berry_real_${TAG}_base"   # 회차 0: 위치별 측정 · v2 보고서만 더 만든다

# ---------- D. 팔레트 반복 ----------
reports=("$BASE_RENDER/report_$TAG/report.md"); labels=("0($(basename "$BASE_PALETTE" .json))"); palettes=("$BASE_PALETTE")
$AC samples --render "$BASE_RENDER" --out "$AUTO/round_0"
k=1
while true; do
    P="$M/palette_${TAG}_$k.json"
    if [[ ! -f "$P" ]]; then
        prev_render=$([[ $k -eq 1 ]] && echo "$BASE_RENDER" || echo "$B/${TAG}_pal$((k - 1))_render")
        say "팔레트 $k 맞추기 (← $prev_render)"
        python3 color_calib/fit_palette.py --measurements "$prev_render/measurements.csv" --meta "$prev_render/meta.json" \
            --target "$M/target_real.json" --base "${palettes[-1]}" --out "$P" \
            --render-measurements "$prev_render/render_measurements.csv" --step "$STEP" 2>&1 | tee "$LOG/berry_real_${TAG}_pal${k}_fit.log"
    fi
    check "팔레트 $k" "$LOG/berry_real_${TAG}_pal${k}_fit.log"
    make_set "$B/${TAG}_pal$k" "berry_real_${TAG}_pal$k" --palette "$P" --ripeness-list $R --tex-size 512
    render_measure_report "$B/${TAG}_pal$k" "$B/${TAG}_pal${k}_render" "berry_real_${TAG}_pal$k"
    $AC samples --render "$B/${TAG}_pal${k}_render" --out "$AUTO/round_$k"
    reports+=("$B/${TAG}_pal${k}_render/report_$TAG/report.md"); labels+=("$k"); palettes+=("$P")
    verdict=$($AC next --reports "${reports[@]}" --labels "${labels[@]}" --max-rounds "$MAX_ROUNDS" --summary "$AUTO/auto_summary.md")
    say "회차 $k 판단: $verdict"
    [[ "$verdict" == continue ]] || break
    k=$((k + 1))
done
best=${verdict#stop }
if [[ -f "$M/palette.json" ]] && ! cmp -s "$M/palette.json" "${palettes[$best]}"; then
    cp "$M/palette.json" "$M/palette.prev_$(date +%Y%m%d_%H%M%S).json"
fi
cp "${palettes[$best]}" "$M/palette.json"
say "팔레트 확정: 회차 ${labels[$best]} → $M/palette.json"

# ---------- E. 숙도 분포 ----------
R31=$(python3 -c "print(' '.join(f'{0.25+0.025*i:.3f}' for i in range(31)))")
make_set "$B/${TAG}_rip" "berry_real_${TAG}_rip" --palette "$M/palette.json" --ripeness-list $R31 --tex-size 512
render_measure_report "$B/${TAG}_rip" "$B/${TAG}_rip_render" "berry_real_${TAG}_rip"
$AC samples --render "$B/${TAG}_rip_render" --out "$AUTO/rip"
RIP="$M/ripeness_$TAG.json"
if [[ ! -f "$RIP" || "$M/palette.json" -nt "$RIP" ]]; then
    say "숙도 분포 맞추기 (unripe 착색 비율 포함)"
    python3 color_calib/fit_ripeness.py --measurements "$B/${TAG}_rip_render/measurements.csv" --target "$M/target_real.json" \
        --out "$RIP" 2>&1 | tee "$LOG/berry_real_${TAG}_rip_fit.log"
    check "숙도" "$LOG/berry_real_${TAG}_rip_fit.log"
fi
if [[ -f "$M/ripeness.json" ]] && ! cmp -s "$M/ripeness.json" "$RIP"; then
    cp "$M/ripeness.json" "$M/ripeness.prev_$(date +%Y%m%d_%H%M%S).json"
fi
cp "$RIP" "$M/ripeness.json"

# ---------- F. 최종 딸기와 검증 ----------
N=$(python3 -c "import json;print(json.load(open('$RD'))['recommended_count'])")
F="$B/${TAG}_final"
make_set "$F" "berry_real_${TAG}_final" --palette "$M/palette.json" --ripeness "$M/ripeness.json" --count "$N"
render_measure_report "$F" "${F}_render" "berry_real_${TAG}_final"
$AC samples --render "${F}_render" --out "$AUTO/final"
VAL="$M/validation_$TAG"
(cd "$HOME/strawberry_ml" && .venv/bin/python -m berry_real.validate --dist "$RD" --berries "$F/berries.json" \
    --render "${F}_render" --out "$VAL") 2>&1 | tee "$LOG/berry_real_${TAG}_validate.log"
check "검증" "$LOG/berry_real_${TAG}_validate.log"

say "완료 | 요약 $AUTO/auto_summary.md · 검증 $VAL · 사진 $AUTO/"
say "여기서 멈춤: 검증 보고서를 확인·승인한 뒤 월드 딸기 교체(world/strawberries → strawberries_v1)를 한다."
