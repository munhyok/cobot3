#!/usr/bin/env bash
# Isaac Sim의 python으로 place_demo.py를 실행한다. Isaac 위치: ISAAC_SIM_DIR (기본 ~/isaacsim)
# 사용: ./run_place_demo.sh [--berries 3] [--headless] ...
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ISAAC_DIR="${ISAAC_SIM_DIR:-$HOME/isaacsim}"
if [ ! -x "$ISAAC_DIR/python.sh" ]; then
  echo "Isaac Sim을 찾지 못함: $ISAAC_DIR/python.sh (ISAAC_SIM_DIR 환경변수로 지정)" >&2
  exit 1
fi
PYTHONUNBUFFERED=1 exec "$ISAAC_DIR/python.sh" "$HERE/place_demo.py" "$@"
