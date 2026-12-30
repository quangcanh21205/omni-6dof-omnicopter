#!/usr/bin/env bash
# Phase 2 - Step 4: basic SITL loop check for the Phase-1 omnicopter.
# Open THREE terminals and run one block in each (left as reference; this
# script runs terminal 1 only).
#
#   Terminal 1 (this script):  PX4 + Gazebo Sim
#       cd ~/PX4-Autopilot && make px4_sitl gz_omnicopter_p1
#
#   Terminal 2:  Micro-XRCE-DDS Agent (PX4 <-> ROS 2 bridge)
#       MicroXRCEAgent udp4 -p 8888
#
#   Terminal 3:  check the bridge is up
#       source /opt/ros/humble/setup.bash
#       source ~/ros2_ws/install/setup.bash
#       ros2 topic list | grep /fmu/
#       # expect /fmu/out/vehicle_odometry and /fmu/in/trajectory_setpoint
#
# In the PX4 shell (Terminal 1) you can sanity-check the airframe:
#       param show CA_ROTOR_COUNT
#       commander takeoff          # should hover at ~1 m, level
set -euo pipefail
cd "$HOME/PX4-Autopilot"
# CMake 4.x removed compatibility with cmake_minimum_required < 3.5, which the
# system jsoncpp/gz config files still declare. This env var lets the configure
# step proceed. Harmless on older CMake.
export CMAKE_POLICY_VERSION_MINIMUM=3.5
make px4_sitl gz_omnicopter_p1
