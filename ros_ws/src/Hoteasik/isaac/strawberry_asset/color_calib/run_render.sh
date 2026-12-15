#!/usr/bin/env bash
# render_berry_colors.py 실행기 (Isaac Sim 내장 Python, headless, ROS 2 불필요).
# 실행: color_calib/run_render.sh --berries <후보 폴더> --out <출력 폴더> [--rounds 3] [--limit N]
set -euo pipefail
ISAAC_ROOT="${ISAAC_ROOT:-$HOME/isaacsim}"
if [[ -n "${AMENT_PREFIX_PATH:-}" ]]; then
    echo "경고: 이 터미널에 ROS 가 source 돼 있다. 새 터미널에서 실행하는 것을 권한다." >&2
fi
export PYTHONUNBUFFERED=1
cd "$(dirname "$(readlink -f "$0")")"
exec "$ISAAC_ROOT/python.sh" render_berry_colors.py "$@"
