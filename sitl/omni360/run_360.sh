#!/bin/bash
# 360 mm SITL in its own network/PID namespace and work dir: does not touch other
# running PX4/Gazebo sessions, nor the PX4 source tree. Usage: run_360.sh <1|2|3> [tmax] [profile]
H=$(cd "$(dirname "$0")" && pwd)
if [ -z "$OMNI_ISO" ]; then python3 "$H/make_model.py" || exit 1; OMNI_ISO=1 exec unshare -Urnmpf --mount-proc "$0" "$@"; fi
SCN=${1:-1}; TMAX=${2:-6.0}; PROF=${3:-omni360}
ip link set lo up; ip link set lo multicast on; ip route add 224.0.0.0/4 dev lo
mount -t tmpfs t /tmp; mount -t tmpfs t /dev/shm
B=$HOME/PX4-Autopilot/build/px4_sitl_default; W=/tmp/w; mkdir -p $W; cp -rL $B/etc $W/etc
cp "$H"/airframes/8014_* $W/etc/init.d-posix/airframes/; chmod +x $W/etc/init.d-posix/airframes/8014_*
export GZ_IP=127.0.0.1 HEADLESS=1 PX4_SIM_MODEL=gz_omni360
{ cat $B/gz_env.sh; echo "export GZ_SIM_RESOURCE_PATH=\$GZ_SIM_RESOURCE_PATH:$H/models"; echo "export PX4_GZ_MODELS=$H/models"; } > $W/gz_env.sh
L=$H/../logs/omni360; mkdir -p "$L"; cd $W
$B/bin/px4 -d -w $W $W/etc </dev/null >"$L/_px4_S$SCN.log" 2>&1 &
python3 -s "$H/signed_relay.py" >"$L/_relay.log" 2>&1 &
MicroXRCEAgent udp4 -p 8888 >/dev/null 2>&1 &
for i in $(seq 60); do grep -qa "Ready for takeoff" "$L/_px4_S$SCN.log" && break; sleep 1; done; echo "px4 wait ${i}s"
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_LOG_DIR=/tmp/ros
timeout 45 ros2 run omni_offboard offboard_6dof --ros-args -p scenario:=$SCN -p tmax:=$TMAX -p profile:=$PROF -p log_dir:="$L" >"$L/_node_S$SCN.log" 2>&1
grep -aE "Logging|ARMED|settled|done; |DENIED|REJECTED|Error" "$L/_node_S$SCN.log" | tail -8
