#!/usr/bin/env bash
# Isaac Sim 의 python 으로 실행하되, SimulationApp 없이 pxr(USD) 만 쓸 수 있게 경로를 잡는다.
# 사용: ./isaac_py.sh <script.py> [args...]
set -e
SA_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ISAAC_DIR="${ISAAC_SIM_DIR:-$HOME/isaacsim}"
OMNI_USD_LIBS="$(ls -d "$ISAAC_DIR"/extscache/omni.usd.libs-* 2>/dev/null | head -1)"
if [ -z "$OMNI_USD_LIBS" ]; then
  echo "omni.usd.libs 를 찾지 못함: $ISAAC_DIR/extscache" >&2
  exit 1
fi
export PYTHONPATH="$OMNI_USD_LIBS:$SA_DIR${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$OMNI_USD_LIBS/bin${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$ISAAC_DIR/python.sh" "$@"
