#!/usr/bin/env bash
# Read-only USB / ROS 2 diagnostics. Never open the serial port or start an Agent.
set -e
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/px4_msgs/share/px4_msgs/local_setup.bash"

shopt -s nullglob
ports=(/dev/ttyACM*)
printf 'USB ACM: %s\n' "${ports[*]:-không thấy}"
for port in "${ports[@]}"; do
    ls -l "$port"
    if command -v fuser >/dev/null; then
        fuser -v "$port" 2>&1 || true
    fi
done
pgrep -ax MicroXRCEAgent || echo "Không thấy tiến trình MicroXRCEAgent"
printf 'ROS_DOMAIN_ID=%s ROS_LOCALHOST_ONLY=%s RMW_IMPLEMENTATION=%s\n' \
    "${ROS_DOMAIN_ID:-0}" "${ROS_LOCALHOST_ONLY:-0}" "${RMW_IMPLEMENTATION:-default}"

python3 -B - <<'PY'
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import (VehicleStatus, BatteryStatus, FailsafeFlags,
                          EstimatorStatusFlags, VehicleLocalPosition)

streams = [
    ("vehicle_status", VehicleStatus, "arming_state nav_state failsafe pre_flight_checks_pass power_input_valid"),
    ("battery_status", BatteryStatus, "id source priority connected voltage_v cell_count warning faults"),
    ("failsafe_flags", FailsafeFlags, "battery_unhealthy fd_esc_arming_failure fd_motor_failure fd_motor_stuck_failure"),
    ("estimator_status_flags", EstimatorStatusFlags,
     "cs_tilt_align cs_yaw_align cs_mag_field_disturbed cs_mag_fault fs_bad_hdg"),
    ("vehicle_local_position", VehicleLocalPosition,
     "xy_valid z_valid v_xy_valid v_z_valid heading_good_for_control dead_reckoning"),
]
rclpy.init()
node = rclpy.create_node("omni_link_check", enable_rosout=False, start_parameter_services=False)
samples = {}
fields = {}
try:
    for name, msg_type, keys in streams:
        version = getattr(msg_type, "MESSAGE_VERSION", 0)
        topic = "/fmu/out/" + name + (f"_v{version}" if version else "")
        fields[topic] = keys.split()
        samples[topic] = []
        node.create_subscription(msg_type, topic, samples[topic].append, qos_profile_sensor_data)
    print("Đang nghe ROS 2 trong 6 giây...", flush=True)
    end = time.monotonic() + 6
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    # Our own subscriptions also appear in the ROS graph. Count publishers separately.
    for topic, messages in samples.items():
        print(f"{topic} publishers={node.count_publishers(topic)} samples={len(messages)}")
        if messages:
            print(" ", " ".join(f"{k}={getattr(messages[-1], k)}" for k in fields[topic]))
    latest = {type(msgs[-1]): msgs[-1] for msgs in samples.values() if msgs}
    battery = latest.get(BatteryStatus)
    if battery is not None:
        if not battery.connected or battery.cell_count == 0 or not battery.voltage_v > 0:
            print("Không có số đo pin hợp lệ để suy ra điện áp mỗi cell.")
        if battery.id == 1 and battery.source == BatteryStatus.SOURCE_POWER_MODULE and battery.cell_count != 6:
            print("BAT1 báo số cell khác bản lưu 6S. Chưa xác nhận tham số đang chạy.")
    status = latest.get(VehicleStatus)
    flags = latest.get(FailsafeFlags)
    if status is not None and flags is not None:
        # Only report failed estimates required by the current mode, like PX4 modeCheck.cpp.
        bit = 1 << status.nav_state
        missing = []
        for requirement, failure in (
            ("angular_velocity", "angular_velocity_invalid"),
            ("attitude", "attitude_invalid"),
            ("local_alt", "local_altitude_invalid"),
            ("local_position", "local_position_invalid"),
            ("local_position_relaxed", "local_position_invalid_relaxed"),
            ("global_position", "global_position_invalid"),
            ("global_position_relaxed", "global_position_invalid_relaxed"),
        ):
            if getattr(flags, "mode_req_" + requirement) & bit and getattr(flags, failure):
                missing.append(failure)
        print(f"Cờ ước lượng không đạt cho nav_state={status.nav_state}:",
              ", ".join(missing) or "không thấy trong nhóm đã kiểm tra")
    others = [name for name, _ in node.get_topic_names_and_types()
              if "/fmu/out/" in name and name not in fields and node.count_publishers(name)]
    print("Các topic PX4 khác có publisher:", len(others), *sorted(others)[:8])
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
