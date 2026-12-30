#!/usr/bin/env bash
# Phase 2 - Step 1: platform install (ROS 2 Humble + PX4 deps + gz + DDS Agent)
# Run on Ubuntu 22.04. Uses sudo; will prompt for your password.
set -euo pipefail

echo "==> [1/5] ROS 2 Humble (desktop)"
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
# Only add the ROS 2 apt source if it is not already configured. This machine
# already ships /etc/apt/sources.list.d/ros2.sources (deb822, inline key);
# adding a second .list with a different signed-by causes a Signed-By conflict.
if ! ls /etc/apt/sources.list.d/ros2.sources /etc/apt/sources.list.d/ros2.list >/dev/null 2>&1; then
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
fi
sudo apt update
sudo apt install -y ros-humble-desktop ros-dev-tools \
  python3-colcon-common-extensions python3-rosdep
sudo rosdep init 2>/dev/null || true
rosdep update

echo "==> [2/5] PX4 toolchain + gz (Tools/setup/ubuntu.sh)"
# Installs gz-harmonic (gz sim) used by PX4 v1.18 SITL.
bash "$HOME/PX4-Autopilot/Tools/setup/ubuntu.sh"

echo "==> [3/5] Micro-XRCE-DDS-Agent"
if ! command -v MicroXRCEAgent >/dev/null 2>&1; then
  tmp="$HOME/Micro-XRCE-DDS-Agent"
  [ -d "$tmp" ] || git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$tmp"
  cd "$tmp" && mkdir -p build && cd build
  cmake .. && make -j"$(nproc)" && sudo make install && sudo ldconfig /usr/local/lib/
fi

echo "==> [4/5] QGroundControl (optional, manual download if preferred)"
echo "    https://d176tv9ibo4jno.cloudfront.net/latest/QGroundControl.AppImage"

echo "==> [5/5] done. IMPORTANT: log out/in (or reboot) so the 'dialout' group"
echo "    and gz environment take effect, then run 02_make_ros2_ws.sh"
