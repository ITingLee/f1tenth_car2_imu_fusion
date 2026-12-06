#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/jazzy/setup.bash
source "$HOME/f1tenth_ws/install/setup.bash"
for package in robot_localization slam_toolbox nav2_map_server; do
  ros2 pkg prefix "$package" >/dev/null || { echo 'Missing dependencies. Run: sudo apt install -y ros-jazzy-robot-localization ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server'; exit 1; }
done
cd "$root"
colcon build --symlink-install --packages-select f1tenth_control --allow-overriding f1tenth_control
