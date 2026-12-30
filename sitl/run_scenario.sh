#!/bin/bash
# All-in-one Phase-2 6-DoF runner: SITL + agent + offboard_6dof node.
# Usage: run_scenario.sh <scenario> <target> <tmax>
#   e.g. run_scenario.sh 1 gz_omnicopter_mp1 30.37
SCN=${1:-1}; TGT=${2:-gz_omnicopter_mp1}; TMAX=${3:-30.37}
LOGD=/home/daoquangcanh/Documents/Omni/sitl/logs; mkdir -p "$LOGD"
S=$LOGD/_sitl.log; A=$LOGD/_agent.log; N=$LOGD/_node.log
kill_all(){ pkill -9 -x px4 2>/dev/null; pkill -9 -f "gz sim" 2>/dev/null; pkill -9 -f MicroXRCEAgent 2>/dev/null; rm -f /tmp/px4_lock-* /tmp/px4-sock-* 2>/dev/null; }
kill_all; sleep 2; : >"$S"; : >"$A"; : >"$N"

cd "$HOME/PX4-Autopilot"
# Pipe SITL output through a line-buffered filter that keeps only useful lines
# and drops the interactive 'pxh> [2K' redraw spam (which otherwise balloons
# _sitl.log to hundreds of MB). < /dev/null also gives px4 EOF on stdin.
setsid bash -c "CMAKE_POLICY_VERSION_MINIMUM=3.5 HEADLESS=1 exec make px4_sitl $TGT < /dev/null 2>&1 | stdbuf -oL tr '\r' '\n' | stdbuf -oL grep -aE 'Ready for takeoff|ERROR|WARN|Unable to find|Gazebo' >> '$S'" &
for i in $(seq 1 45); do tr '\r' '\n' <"$S" 2>/dev/null | grep -q "Ready for takeoff" && { echo "[run] SITL ready ${i}s"; break; }; sleep 1; done

setsid bash -c "exec MicroXRCEAgent udp4 -p 8888" >>"$A" 2>&1 &
sleep 5

# NODE env selects implementation: "py" (default, omni_offboard/offboard_6dof)
# or "cpp" (omni_offboard_cpp/offboard_6dof_cpp, Simulink-Coder controller).
if [ "${NODE:-py}" = "cpp" ]; then PKG=omni_offboard_cpp; EXE=offboard_6dof_cpp; else PKG=omni_offboard; EXE=offboard_6dof; fi
bash -c "set +u; source /opt/ros/humble/setup.bash; source \$HOME/ros2_ws/install/setup.bash; set -u; timeout 55 ros2 run $PKG $EXE --ros-args -p scenario:=$SCN -p tmax:=$TMAX" >>"$N" 2>&1

echo "[run] node log:"; grep -aE "ARMED|OFFBOARD|takeoff|settled|\[run\] nav|done|cmd (400|176)" "$N" | grep -vi px4_ros_com | tail -14
kill_all
echo "[run] finished scenario S$SCN on $TGT"
