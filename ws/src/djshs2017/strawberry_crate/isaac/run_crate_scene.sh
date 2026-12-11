#!/usr/bin/env bash
# Isaac 상자 장면을 ROS 2 발행 환경으로 띄운다 (I2). 인자는 crate_scene.py로 그대로 넘긴다.
#
#   isaac/run_crate_scene.sh --ros                     # GUI
#   isaac/run_crate_scene.sh --ros --headless --berries 2,12,7
#
# 환경 변수
#   CRATE_FASTDDS_PROFILE   Fast DDS 프로필. 기본 = 패키지 config/fastdds_large_images.xml (설계 I2 A안).
#                           keep = 지금 FASTRTPS_DEFAULT_PROFILES_FILE 그대로 (.bashrc 값 등)
#   ISAAC_SIM_DIR           Isaac Sim 폴더 (기본 ~/isaacsim)
#
# 측정 노드 쪽도 같은 프로필을 써야 한다:
#   ros2 launch strawberry_crate crate_system.launch.py fastdds_profile:=<같은 파일>
#
# 시스템 ROS(/opt/ros, Python 3.12)를 source한 터미널에서 실행해도 되도록, 그 경로를 Isaac(Python 3.11)
# 환경에서 뺀다. Isaac은 내장 Jazzy rclpy를 쓴다.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$(dirname "$HERE")"
ISAAC="${ISAAC_SIM_DIR:-$HOME/isaacsim}"

strip_ros() {  # 콜론 목록에서 /opt/ros·colcon install 경로 제거
    local IFS=':' out='' p
    for p in $1; do
        case "$p" in /opt/ros/*|*/install/*|'') ;; *) out="${out:+$out:}$p" ;; esac
    done
    printf '%s' "$out"
}

unset PYTHONPATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
export LD_LIBRARY_PATH="$(strip_ros "${LD_LIBRARY_PATH:-}")"
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
LIB="$ISAAC/exts/isaacsim.ros2.bridge/jazzy/lib"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$LIB"

PROFILE="${CRATE_FASTDDS_PROFILE:-$PKG/config/fastdds_large_images.xml}"
if [ "$PROFILE" != "keep" ]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$PROFILE"
fi
echo "Isaac: ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} RMW=$RMW_IMPLEMENTATION FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE:-}"

exec "$ISAAC/python.sh" "$HERE/crate_scene.py" "$@"
