#!/bin/bash
# Fly the REAL-hardware node (omni_hw/hw_flight) against a SITL twin of the real
# vehicle (1.5 kg, QGC motor order, measured KM, the realtime/params safety params).
# Isolated network/PID namespace: does not touch other PX4/Gazebo sessions.
# Usage: run_hw_sitl.sh [extra ros-args...]   e.g.  run_hw_sitl.sh -p hold_time:=5.0
H=$(cd "$(dirname "$0")" && pwd); R=$(dirname "$H"); S=$R/../sitl/omni360
TMAX=${TMAX:-8.0}
if [ -z "$OMNI_ISO" ]; then
  python3 "$R/params/gen_params.py" >/dev/null || exit 1
  python3 "$S/make_model.py" --name omni360hw --id 8015 --geometry "$R/params/omni360_hw_nsh.txt" \
      --mass 1.5 --tmax "$TMAX" --extra "$R/params/omni360_hw_nsh.txt" || exit 1
  OMNI_ISO=1 exec unshare -Urnmpf --mount-proc "$0" "$@"
fi
ip link set lo up; ip link set lo multicast on; ip route add 224.0.0.0/4 dev lo
mount -t tmpfs t /tmp; mount -t tmpfs t /dev/shm
B=$HOME/PX4-Autopilot/build/px4_sitl_default; W=/tmp/w; mkdir -p $W; cp -rL $B/etc $W/etc
cp "$S"/airframes/8015_* $W/etc/init.d-posix/airframes/; chmod +x $W/etc/init.d-posix/airframes/8015_*
[ -n "$AF_EXTRA" ] && cat "$AF_EXTRA" >> $W/etc/init.d-posix/airframes/8015_gz_omni360hw   # e.g. no-GPS test
export GZ_IP=127.0.0.1 HEADLESS=1 PX4_SIM_MODEL=gz_omni360hw PX4_GZ_MODEL_POSE=0,0,0.185
{ cat $B/gz_env.sh; echo "export GZ_SIM_RESOURCE_PATH=\$GZ_SIM_RESOURCE_PATH:$S/models"; echo "export PX4_GZ_MODELS=$S/models"; } > $W/gz_env.sh
L=$R/logs/sitl; mkdir -p "$L"; cd $W
$B/bin/px4 -d -w $W $W/etc </dev/null >"$L/_px4.log" 2>&1 &
python3 -s "$S/signed_relay.py" omni360hw >"$L/_relay.log" 2>&1 &
MicroXRCEAgent udp4 -p 8888 >/dev/null 2>&1 &
python3 -s "$H/truth_logger.py" omni360hw_0 "$L/truth.csv" >"$L/_truth.log" 2>&1 &
for i in $(seq 60); do grep -qa "Ready for takeoff" "$L/_px4.log" && break; sleep 1; done; echo "px4 ready after ${i}s"
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_LOG_DIR=/tmp/ros
if [ -n "$JOY_SCRIPT" ]; then   # teleop test: scripted gamepad on /omni/joy_cmd
  (sleep 3; python3 "$H/joy_script.py" "$JOY_SCRIPT" >"$L/_joy.log" 2>&1) &
  timeout ${NODE_TIMEOUT:-60} ros2 run omni_hw teleop_flight --ros-args -p tmax:=$TMAX -p joy_source:=topic -p log_dir:="$L" "$@" >"$L/_node.log" 2>&1
else
  timeout ${NODE_TIMEOUT:-60} ros2 run omni_hw hw_flight --ros-args -p tmax:=$TMAX -p auto_arm:=true -p log_dir:="$L" "$@" >"$L/_node.log" 2>&1
fi
sleep ${POST_WAIT:-0}   # observe PX4 after the node exits (fault tests)
grep -aE " -> |SAFETY|KILL|saturation|differs|rejected|failed|Error|Traceback|touch-down" "$L/_node.log" | sed 's/^\[[A-Z]*\] \[[0-9.]*\] \[omni_hw_flight\]: //' | tail -12
grep -aE "Disarm|ailure|ERROR" "$L/_px4.log" | tail -4
