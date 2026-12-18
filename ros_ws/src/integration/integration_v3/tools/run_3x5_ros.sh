#!/usr/bin/env bash
# 통합 ROS 스택을 3 × 5 적재 방식(place_controller_3x5)으로 띄운다. run_3x5_sim.sh 가 "실행 중" 을 찍은 뒤에 실행.
# 빌드 폴더: COBOT3_RUN (기본 ~/cobot3_run_3x5. SSD 가 exFAT 라 빌드는 홈에 둔다). 처음이거나 코드를 고쳤으면 --build
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../../../../.." && pwd)"
RUN="${COBOT3_RUN:-$HOME/cobot3_run_3x5}"
source /opt/ros/jazzy/setup.bash
if [ "$1" = "--build" ] || [ ! -d "$RUN/install" ]; then
  [ "$1" = "--build" ] && shift
  mkdir -p "$RUN" && (cd "$RUN" && colcon --log-base "$RUN/log" build --base-paths "$REPO/ros_ws/src" \
    --packages-select strawberry_msgs strawberry_harvest_msgs strawberry_harvest taewon_nav_vision integration_v3 \
    --build-base "$RUN/build" --install-base "$RUN/install") || exit 1
fi
source "$RUN/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp COBOT3_DIR="$REPO" PYTHONUNBUFFERED=1
cd "$RUN" && exec ros2 launch integration_v3 full_cycle_mir250.launch.py place_method:=3x5 enable_db_logger:=false "$@"
