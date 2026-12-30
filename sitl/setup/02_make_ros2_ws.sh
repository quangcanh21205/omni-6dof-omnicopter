#!/usr/bin/env bash
# Phase 2 - Step 2: ROS 2 workspace with px4_msgs + px4_ros_com
# PX4 here is v1.18-beta (main line) -> use the 'main' branch of both repos so
# the uORB message definitions match. If you later pin PX4 to a tagged release,
# check out the matching px4_msgs branch instead.
set -eo pipefail
# ROS 2 setup scripts reference unbound vars; disable -u while sourcing.
set +u
source /opt/ros/humble/setup.bash
set -u

WS="$HOME/ros2_ws"
mkdir -p "$WS/src"
cd "$WS/src"
[ -d px4_msgs ]    || git clone -b main https://github.com/PX4/px4_msgs.git
[ -d px4_ros_com ] || git clone -b main https://github.com/PX4/px4_ros_com.git

cd "$WS"
colcon build --symlink-install
echo "==> ros2_ws built. Add to shell: source $WS/install/setup.bash"
