#!/usr/bin/env bash
# Mo dashboard robot that: bat/tat Zenoh TB, Localizer, FMS ngay tren trang web.
#
#   ./run_dashboard.sh                  # http://localhost:8080
#   ./run_dashboard.sh --port 8090      # doi cong
#
# Ctrl+C o day se tat moi thu da bat tu trang web.
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
(cd "$ROOT/ros2_ws" && colcon build --packages-select fms_digital_twin)
source "$ROOT/ros2_ws/install/setup.bash"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$ROOT/ros2_ws/src/fms_digital_twin/config/cyclonedds_multi.xml}"
export FMS_HETHONG_PATH="${FMS_HETHONG_PATH:-$ROOT/HETHONG}"

if [ $# -eq 0 ] && [ -n "$DISPLAY" ] && command -v xdg-open >/dev/null; then
  (sleep 2; xdg-open http://localhost:8080 >/dev/null 2>&1) &
fi
exec ros2 run fms_digital_twin panel "$@"
