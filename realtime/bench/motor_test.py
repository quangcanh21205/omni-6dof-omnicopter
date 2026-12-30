#!/usr/bin/env python3
"""Spin ONE motor at a time through PX4's actuator test (vehicle disarmed), via ROS 2 / uXRCE-DDS.
Vehicle tied down, people clear. Needs MicroXRCEAgent on /dev/ttyACM0.
  motor_test.py --motors 1 2 3 --value 0.08 --time 1.0
value: fraction of full speed, + = the 'positive' direction of a reversible (3D) motor (max 0.25 here).
Refuses to start if the battery reads below 3.5 V/cell or the vehicle is armed. Ctrl+C stops all."""
import argparse, sys, time
import rclpy
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, QoSHistoryPolicy
from px4_msgs.msg import VehicleCommand, VehicleCommandAck, BatteryStatus, VehicleStatus

ap = argparse.ArgumentParser()
ap.add_argument('--motors', type=int, nargs='+', default=list(range(1, 9)))
ap.add_argument('--value', type=float, default=0.08)
ap.add_argument('--time', type=float, default=1.0)
ap.add_argument('--min-cell', type=float, default=3.5)
ap.add_argument('--pause', type=float, default=1.5, help='seconds between single motors')
ap.add_argument('--ramp', type=float, default=1.5, help='hover only: seconds to ramp up to --value')
ap.add_argument('--flip', type=int, nargs='*', default=[],
                help='hover only: negate the pattern sign of these motors (A/B direction test)')
ap.add_argument('--hover', action='store_true',
                help='all 8 together in the take-off pattern (pure upward thrust), --value = largest motor')
a = ap.parse_args()
tmax_time = 30.0 if a.hover else 3.0
vmax = 0.50 if a.hover else 0.25
if not 0 < abs(a.value) <= vmax or not 0 < a.time <= tmax_time or not all(1 <= m <= 8 for m in a.motors):
    sys.exit(f'value must be 0 < |value| <= {vmax}, time <= {tmax_time:.0f} s, motors 1..8')

rclpy.init()
n = rclpy.create_node('omni_motor_test')
qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT, durability=QoSDurabilityPolicy.VOLATILE,
                 history=QoSHistoryPolicy.KEEP_LAST, depth=10)
pub = n.create_publisher(VehicleCommand, '/fmu/in/vehicle_command_v1', qos)
st = {'bat': None, 'arm': None, 'ack': None}
n.create_subscription(BatteryStatus, '/fmu/out/battery_status_v1', lambda m: st.update(bat=m), qos)
n.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v5', lambda m: st.update(arm=m.arming_state), qos)
acks = {}


def on_ack(m):
    if m.command == VehicleCommand.VEHICLE_CMD_ACTUATOR_TEST:
        st['ack'] = m.result
        acks[m.result] = acks.get(m.result, 0) + 1


n.create_subscription(VehicleCommandAck, '/fmu/out/vehicle_command_ack_v2', on_ack, qos)


def spin(t):
    end = time.monotonic() + t
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.02)


def test(motor, value, timeout):
    m = VehicleCommand()
    m.timestamp = int(n.get_clock().now().nanoseconds / 1000)
    m.command = VehicleCommand.VEHICLE_CMD_ACTUATOR_TEST
    m.param1, m.param2, m.param5 = float(value), float(timeout), float(motor)   # param5: 1..8 = Motor n
    m.target_system = m.target_component = m.source_system = m.source_component = 1
    m.from_external = True
    pub.publish(m)


def stop_all():
    for k in range(1, 9):
        test(k, 0.0, 0.0)          # timeout 0 = release control


t_wait = time.monotonic()
while (st['bat'] is None or st['arm'] is None) and time.monotonic() - t_wait < 6.0:
    spin(0.2)               # DDS discovery can take a few s; battery_status is only 1 Hz
b = st['bat']
if b is None or st['arm'] is None:
    sys.exit('no data from PX4 (agent running?)')
cell = b.voltage_v / max(b.cell_count, 1)
print(f'battery {b.voltage_v:.2f} V, {b.cell_count} cells = {cell:.2f} V/cell; arming_state {st["arm"]}')
if st['arm'] != VehicleStatus.ARMING_STATE_DISARMED:
    sys.exit('vehicle is ARMED: refusing')
if cell < a.min_cell:
    sys.exit(f'battery below {a.min_cell} V/cell: charge it (or fix BAT1_V_DIV) first')
def hover_pattern():
    import os
    import numpy as np
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ros2', 'omni_hw'))
    from omni_hw.config import load_rotors
    pos, axis, km = load_rotors()
    B = np.vstack([axis.T, (np.cross(pos, axis) - km[:, None] * axis).T])
    f = np.linalg.pinv(B) @ np.array([0, 0, -1.0, 0, 0, 0])     # FRD: up = -z
    return f / np.max(np.abs(f))


try:
    if a.hover:
        pat = hover_pattern()
        for m in a.flip:
            pat[m - 1] = -pat[m - 1]
        if a.flip:
            print('FLIPPED sign of motors', a.flip, flush=True)
        print('take-off pattern (Motor 1..8):', ' '.join(f'{x:+.2f}' if k + 1 in a.motors else '  off'
                                                     for k, x in enumerate(pat * a.value)), flush=True)
        i0, ipk, vmin = st['bat'].current_a, 0.0, 99.0
        mah0 = st['bat'].discharged_mah
        # re-send every 0.5 s with a 1 s timeout: runs up to 15 s, stops within 1 s if this script dies
        t0 = time.monotonic(); end = t0 + a.time; nxt = 0.0; tick = 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= nxt:
                ramp = min(1.0, (now - t0) / a.ramp) if a.ramp > 0 else 1.0   # soft start: no inrush sag
                for k in range(8):
                    if k + 1 in a.motors:          # --motors limits the pattern to a group
                        test(k + 1, pat[k] * a.value * ramp, min(1.0, max(end - now, 0.1)))
                nxt = now + (0.1 if ramp < 1.0 else 0.5)
            rclpy.spin_once(n, timeout_sec=0.02)
            ipk, vmin = max(ipk, st['bat'].current_a), min(vmin, st['bat'].voltage_v)
            if st['bat'].voltage_v < 2.0 * st['bat'].cell_count:
                print(f'   ABORT: {st["bat"].voltage_v:.2f} V < 3.0 V/cell', flush=True)
                break
            if now - t0 >= tick:
                print(f'   t {now - t0:4.1f} s  {st["bat"].voltage_v:.2f} V  {st["bat"].current_a:.2f} A', flush=True)
                tick += 1.0
        t_run = time.monotonic() - t0
        spin(1.5)                  # battery_status arrives at ~1 Hz over DDS: wait for the final count
        print(f'   current {i0:.2f} -> peak {ipk:.2f} A (1 Hz raw samples, unreliable), min voltage {vmin:.2f} V')
        dmah = st['bat'].discharged_mah - mah0
        print(f'   used {dmah:.2f} mAh in {t_run:.1f} s -> AVERAGE current {dmah * 3.6 / t_run:.2f} A '
              f'(~{dmah * 3.6 / t_run * vmin:.0f} W)')
        names = {0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED', 3: 'UNSUPPORTED', 4: 'FAILED'}
        print('   acks', {names.get(k, k): v for k, v in acks.items()} or 'none received')
        a.motors = []
    for k in a.motors:
        print(f'Motor {k}: {a.value:+.2f} for {a.time:.1f} s', flush=True)
        st['ack'] = None
        test(k, a.value, a.time)
        i0, ipk, vmin, end = st['bat'].current_a, 0.0, 99.0, time.monotonic() + a.time + 0.2
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.02)
            ipk, vmin = max(ipk, st['bat'].current_a), min(vmin, st['bat'].voltage_v)
        print(f'   current {i0:.2f} -> peak {ipk:.2f} A, min voltage {vmin:.2f} V')
        print('   ack', {0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED', 3: 'UNSUPPORTED', None: 'none'}.get(st['ack'], st['ack']))
        stop_all()
        spin(a.pause)              # pause so each motor is clearly separate
finally:
    stop_all(); spin(0.3)
    print('all released')
