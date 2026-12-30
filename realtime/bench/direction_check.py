#!/usr/bin/env python3
"""Step 2: thrust-direction check, props ON, frame strapped down, people clear.
Interactive: for each motor it shows where the airflow must go, spins it ONLY after
Enter (low value, short), then asks what you saw. Results -> logs/direction_check_<date>.csv
  python3 direction_check.py [--value 0.10] [--time 2.0]
Hold a strip of paper / tissue next to the prop to see the airflow."""
import argparse, csv, os, sys, time
import rclpy
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, QoSHistoryPolicy
from px4_msgs.msg import VehicleCommand, BatteryStatus, VehicleStatus

H = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(H, '..', 'params'))
from gen_params import ROTORS
from motor_direction_table import words

ap = argparse.ArgumentParser()
ap.add_argument('--value', type=float, default=0.10)
ap.add_argument('--time', type=float, default=2.0)
a = ap.parse_args()
if not 0 < a.value <= 0.2 or not 0 < a.time <= 3:
    sys.exit('value must be in (0, 0.2], time <= 3 s')

rclpy.init()
n = rclpy.create_node('omni_direction_check')
qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT, durability=QoSDurabilityPolicy.VOLATILE,
                 history=QoSHistoryPolicy.KEEP_LAST, depth=10)
pub = n.create_publisher(VehicleCommand, '/fmu/in/vehicle_command_v1', qos)
st = {}
n.create_subscription(BatteryStatus, '/fmu/out/battery_status_v1', lambda m: st.update(bat=m), qos)
n.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v5', lambda m: st.update(arm=m.arming_state), qos)


def spin(t):
    end = time.monotonic() + t
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.02)


def test(motor, value, timeout):
    m = VehicleCommand()
    m.timestamp = int(n.get_clock().now().nanoseconds / 1000)
    m.command = VehicleCommand.VEHICLE_CMD_ACTUATOR_TEST
    m.param1, m.param2, m.param5 = float(value), float(timeout), float(motor)
    m.target_system = m.target_component = m.source_system = m.source_component = 1
    m.from_external = True
    pub.publish(m)


def stop_all():
    for k in range(1, 9):
        test(k, 0.0, 0.0)


spin(2.0)
if 'bat' not in st or 'arm' not in st:
    sys.exit('no data from PX4: start  MicroXRCEAgent serial --dev /dev/ttyACM0 -b 921600  first')
b = st['bat']
print(f"supply {b.voltage_v:.2f} V ({b.voltage_v / max(b.cell_count, 1):.2f} V/cell), arming_state {st['arm']}")
if st['arm'] != VehicleStatus.ARMING_STATE_DISARMED:
    sys.exit('vehicle is ARMED: refusing')
print('\nPROPS ON, frame strapped, nobody near the props. Ctrl+C at any time stops everything.\n')
os.makedirs(os.path.join(H, '..', 'logs'), exist_ok=True)
out = os.path.join(H, '..', 'logs', f'direction_check_{time.strftime("%Y%m%d_%H%M%S")}.csv')
rows = []
try:
    for k, (u, s, ax, km) in enumerate(ROTORS, 1):
        corner = ' '.join(('TRUOC' if s[0] > 0 else 'SAU', 'PHAI' if s[1] > 0 else 'TRAI', 'DUOI' if s[2] > 0 else 'TREN'))
        print(f'=== Motor {k} (URDF M{u}) o goc {corner}')
        print(f'    Luc day phai huong: {words(ax)}')
        print(f'    => GIO phai thoi ve phia: {words([-x for x in ax])}')
        cmd = input('    Enter = quay, s = bo qua, q = thoat: ').strip().lower()
        if cmd in ('q', 'quit'):
            break
        ans = 'skipped'
        if cmd != 's':
            test(k, a.value, a.time)
            spin(a.time + 0.2)
            stop_all()
            spin(0.5)
            ans = input('    Ket qua? [d]ung huong / [n]guoc huong / [k]hong quay / [l]a motor khac: ').strip().lower()[:1]
            ans = {'d': 'correct', 'n': 'REVERSED', 'k': 'NOT_SPINNING', 'l': 'WRONG_MOTOR'}.get(ans, ans or 'no answer')
        rows.append((k, u, corner, words(ax), ans))
        print('    ->', ans, '\n')
finally:
    stop_all(); spin(0.3)
    with open(out, 'w', newline='') as f:
        csv.writer(f).writerows([('qgc_motor', 'urdf', 'corner', 'thrust_should_be', 'result')] + rows)
    print('\nKET QUA:')
    for r in rows:
        print(f'  Motor {r[0]} ({r[2]}): {r[4]}')
    print('saved', os.path.abspath(out))
