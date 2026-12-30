#!/usr/bin/env python3
"""Step 3: static thrust test of ONE motor + 3D prop (run in a real terminal: it needs the keyboard).

Setup: that motor + prop on a rigid stand standing on a scale (>= 1.5 kg, 1 g), stand tied so it
cannot tip; LiPo 6S or a supply >= 15 A; THR_MDL_FAC = 0 on the FC; MicroXRCEAgent running.
For each level: Enter -> motor spins and KEEPS spinning while you read the scale -> type the
grams shown (minus sign if the reading went below zero) + Enter -> motor stops.
Hard limit 12 s per level; Ctrl+C stops everything.
Saves logs/thrust_<motor>_<date>.csv (u,grams,...) and prints Tmax and THR_MDL_FAC.
  python3 thrust_test.py --motor 1
"""
import argparse, csv, os, sys, threading, time
import rclpy
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, QoSHistoryPolicy
from px4_msgs.msg import VehicleCommand, BatteryStatus, VehicleStatus

H = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, H)
from thrust_fit import report

ap = argparse.ArgumentParser()
ap.add_argument('--motor', type=int, default=1, help='QGC Motor number 1..8')
ap.add_argument('--levels', type=float, nargs='+',
                default=[0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, -0.2, -0.4, -0.6])
ap.add_argument('--max-time', type=float, default=12.0)
ap.add_argument('--min-cell', type=float, default=3.4, help='abort if the supply sags below this [V/cell]')
a = ap.parse_args()
if not 1 <= a.motor <= 8 or any(abs(x) > 0.9 or x == 0 for x in a.levels):
    sys.exit('motor 1..8, levels in [-0.9, 0.9] and non-zero')

rclpy.init()
n = rclpy.create_node('omni_thrust_test')
qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT, durability=QoSDurabilityPolicy.VOLATILE,
                 history=QoSHistoryPolicy.KEEP_LAST, depth=10)
pub = n.create_publisher(VehicleCommand, '/fmu/in/vehicle_command_v1', qos)
st = {}
lock = threading.Lock()
n.create_subscription(BatteryStatus, '/fmu/out/battery_status_v1', lambda m: st.update(bat=m), qos)
n.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v5', lambda m: st.update(arm=m.arming_state), qos)


def test(motor, value, timeout):
    m = VehicleCommand()
    m.timestamp = int(n.get_clock().now().nanoseconds / 1000)
    m.command = VehicleCommand.VEHICLE_CMD_ACTUATOR_TEST
    m.param1, m.param2, m.param5 = float(value), float(timeout), float(motor)
    m.target_system = m.target_component = m.source_system = m.source_component = 1
    m.from_external = True
    with lock:
        pub.publish(m)


def stop_all():
    for k in range(1, 9):
        test(k, 0.0, 0.0)


class Keeper(threading.Thread):
    """Re-sends the test command (PX4 stops it after 1.5 s) until stopped or max-time;
    also spins ROS and records the supply sag."""
    def __init__(self, value):
        super().__init__(daemon=True)
        self.value, self.run_flag, self.vmin, self.imax = value, True, 99.0, 0.0
        self.t0 = time.monotonic()

    def run(self):
        last = 0.0
        while self.run_flag and time.monotonic() - self.t0 < a.max_time:
            if time.monotonic() - last > 0.5:
                test(a.motor, self.value, 1.5)
                last = time.monotonic()
            with lock:
                rclpy.spin_once(n, timeout_sec=0.02)
            b = st.get('bat')
            if b:
                self.vmin, self.imax = min(self.vmin, b.voltage_v), max(self.imax, b.current_a)
        self.timed_out = self.run_flag
        stop_all()


end = time.monotonic() + 2.0
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
if 'bat' not in st or 'arm' not in st:
    sys.exit('no data from PX4: start  MicroXRCEAgent serial --dev /dev/ttyACM0 -b 921600  first')
cells = max(st['bat'].cell_count, 1)
print(f"Motor {a.motor} | supply {st['bat'].voltage_v:.2f} V ({st['bat'].voltage_v / cells:.2f} V/cell) | arming_state {st['arm']}")
if st['arm'] != VehicleStatus.ARMING_STATE_DISARMED:
    sys.exit('vehicle is ARMED: refusing')
input('Motor OFF: zero (tare) the scale now, then press Enter... ')

os.makedirs(os.path.join(H, '..', 'logs'), exist_ok=True)
out = os.path.join(H, '..', 'logs', f'thrust_m{a.motor}_{time.strftime("%Y%m%d_%H%M%S")}.csv')
rows = []
try:
    for u in a.levels:
        cmd = input(f'\nLevel u = {u:+.2f}  ({"reverse" if u < 0 else "forward"})  Enter = spin, s = skip, q = finish: ').strip().lower()
        if cmd == 'q':
            break
        if cmd == 's':
            continue
        k = Keeper(u)
        k.start()
        txt = input('   spinning... type the scale reading in grams + Enter (empty = no reading): ').strip()
        k.run_flag = False
        k.join()
        if getattr(k, 'timed_out', False):
            print(f'   (stopped after {a.max_time:.0f} s limit)')
        try:
            g = float(txt.replace(',', '.'))
        except ValueError:
            g = None
        print(f'   recorded {g} g | supply min {k.vmin:.2f} V, FC current max {k.imax:.2f} A')
        if g is not None:
            rows.append((u, g, round(k.vmin, 2), round(k.imax, 2)))
        if k.vmin / cells < a.min_cell:
            print(f'   SUPPLY SAGGED below {a.min_cell} V/cell: stopping the test (use a stronger supply / LiPo)')
            break
        time.sleep(1.0)
finally:
    stop_all()
    with open(out, 'w', newline='') as f:
        csv.writer(f).writerows([('u', 'grams', 'v_min', 'i_max')] + rows)
    print('\nsaved', os.path.abspath(out))
    if rows:
        report([(u, g) for u, g, *_ in rows])
