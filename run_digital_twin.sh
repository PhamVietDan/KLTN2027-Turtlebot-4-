#!/usr/bin/env bash
# Cai dat (neu thieu), build va chay mo phong Digital Twin ROS 2 + Gazebo.
#
#   ./run_digital_twin.sh                         # Gazebo, 5 robot, ban do Macdinh
#   ./run_digital_twin.sh robot_count:=3          # moi tham so sau duoc chuyen thang cho ros2 launch
#   ./run_digital_twin.sh sim:=kinematic          # khong can Gazebo
#
# Yeu cau: Ubuntu 24.04 + ROS 2 Jazzy (/opt/ros/jazzy).
set -e

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$ROOT/ros2_ws"
ROS_DISTRO_NAME="${ROS_DISTRO_NAME:-jazzy}"

if [ ! -f "/opt/ros/$ROS_DISTRO_NAME/setup.bash" ]; then
  echo "[!] Khong tim thay ROS 2 $ROS_DISTRO_NAME tai /opt/ros/$ROS_DISTRO_NAME."
  echo "    Cai ROS 2 Jazzy theo: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html"
  exit 1
fi
source "/opt/ros/$ROS_DISTRO_NAME/setup.bash"

# Cai Gazebo Harmonic + ros_gz neu chua co (chi can khi chay sim:=gazebo)
if [[ " $* " != *" sim:=kinematic "* ]] && ! ros2 pkg prefix ros_gz_sim >/dev/null 2>&1; then
  echo "[*] Chua co ros_gz -> cai ros-$ROS_DISTRO_NAME-ros-gz (can sudo)..."
  sudo apt update
  sudo apt install -y "ros-$ROS_DISTRO_NAME-ros-gz"
fi

if ! command -v colcon >/dev/null 2>&1; then
  echo "[*] Chua co colcon -> cai python3-colcon-common-extensions (can sudo)..."
  sudo apt install -y python3-colcon-common-extensions
fi

echo "[*] Build workspace: $WS"
cd "$WS"
colcon build --packages-select fms_digital_twin
source "$WS/install/setup.bash"

export FMS_HETHONG_PATH="${FMS_HETHONG_PATH:-$ROOT/HETHONG}"
echo "[*] HETHONG = $FMS_HETHONG_PATH"
echo "[*] Dashboard: http://localhost:8080  (bam 'Khoi dong' de bat dau dieu phoi)"
exec ros2 launch fms_digital_twin digital_twin.launch.py "$@"
