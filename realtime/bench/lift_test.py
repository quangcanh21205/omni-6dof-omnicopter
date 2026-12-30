#!/usr/bin/env python3
"""Step 3 without a scale: use the vehicle (known mass) as the scale. Run in a real terminal.

All 8 motors ramp up slowly in the take-off pattern (pure upward force, zero torque).
The moment the vehicle just lifts off its stand, PRESS SPACE: the motors stop and the level
is recorded (any other key = stop without recording a lift). At lift-off  total upward thrust = (vehicle + added mass) * g, so
  Tmax = m g / sum_i up_i * c(|u p_i|),   c(x) = f x^2 + (1 - f) x,  f = THR_MDL_FAC.
Repeat with extra known masses hung under the centre (e.g. 0.5 L water bottles = 0.5 kg)
to fit THR_MDL_FAC too (>= 2 different masses).

SAFETY: props on, LiPo 6S (a 3 A bench supply cannot lift it), vehicle on an OPEN stand
(bottom props must not blow onto a table: ground effect), tethered with only 3-5 cm slack,
nobody near. Stopping always ramps the motors down over --ramp-down seconds (default 0.5 s)
instead of cutting them: 3D motors braking hard push energy back into the supply, which a
bench supply cannot absorb (voltage spike). Use a large low-ESR capacitor at the ESC input. Disarmed actuator test = NO attitude control: it stops automatically on
tilt > 10 deg, when the ramp reaches --max-u, when the supply sags below --min-cell
(0 = off), or on Ctrl+C.
  python3 lift_test.py --mass 1.5 [--rate 0.015 --max-u 0.6]
  python3 lift_test.py --fit          # fit Tmax / THR_MDL_FAC from all saved lifts
"""
import argparse, csv, glob, math, os, select, sys, termios, time, tty
import numpy as np

H = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.join(H, '..', 'logs')
sys.path.insert(0, os.path.join(H, '..', 'params'))
from gen_params import ROTORS, D


def pattern():
    """Take-off pattern p (max |p| = 1) and each rotor's upward thrust component."""
    pos = np.array([np.array(s, float) * D for _, s, _, _ in ROTORS])
    ax = np.array([a for _, _, a, _ in ROTORS], float)
    km = np.array([k for *_, k in ROTORS], float)
    B = np.vstack([ax.T, (np.cross(pos, ax) - km[:, None] * ax).T])
    f = np.linalg.pinv(B) @ np.array([0, 0, -1.0, 0, 0, 0])   # FRD: up = -z
    return f / np.max(np.abs(f)), -ax[:, 2]


def up_force_per_tmax(u, f_mdl):
    p, up = pattern()
    x = np.abs(u * p)
    c = f_mdl * x**2 + (1 - f_mdl) * x
    return float(np.sum(np.sign(p) * c * up))


def do_fit():
    rows = []
    for fn in sorted(glob.glob(os.path.join(LOGS, 'lift_*.csv'))):
        for r in csv.DictReader(open(fn)):
            if r['result'] == 'lift':
                rows.append((float(r['u']), float(r['mass_kg'])))
    if not rows:
        sys.exit('no recorded lifts in logs/lift_*.csv')
    print('lifts (u, mass):', rows)
    best = None
    for f in np.linspace(0, 1, 101):
        a = np.array([up_force_per_tmax(u, f) for u, _ in rows])
        b = np.array([m * 9.81 for _, m in rows])
        tmax = (a @ b) / (a @ a)
        e = math.sqrt(np.mean((tmax * a - b)**2))
        if best is None or e < best[2]:
            best = (f, tmax, e)
        if abs(f - 0.0) < 1e-9 or abs(f - 0.5) < 1e-9 or abs(f - 1.0) < 1e-9:
            print(f'  if THR_MDL_FAC = {f:.1f}: Tmax = {tmax:.2f} N')
    if len({m for _, m in rows}) >= 2:
        print(f'FIT: THR_MDL_FAC = {best[0]:.2f}, Tmax = {best[1]:.2f} N (rms {best[2]:.2f} N)')
    else:
        print('one mass only: THR_MDL_FAC cannot be separated from Tmax (see the lines above); '
              'add a run with a known extra mass')


ap = argparse.ArgumentParser()
ap.add_argument('--mass', type=float, help='total lifted mass [kg] (vehicle 1.5 + anything hung on it)')
ap.add_argument('--rate', type=float, default=0.015, help='ramp rate [1/s]')
ap.add_argument('--start-u', type=float, default=0.05)
ap.add_argument('--max-u', type=float, default=0.6)
ap.add_argument('--min-cell', type=float, default=3.3, help='stop if the supply sags below this [V/cell]; 0 = off')
ap.add_argument('--ramp-down', type=float, default=0.5, help='stop ramp duration [s]')
ap.add_argument('--fit', action='store_true')
a = ap.parse_args()
if a.fit:
    do_fit(); sys.exit()
if not a.mass or not 0 < a.rate <= 0.05 or not 0 < a.max_u <= 0.8 or not 0 <= a.ramp_down <= 2:
    sys.exit('need --mass, rate <= 0.05/s, max-u <= 0.8, ramp-down 0..2 s')

import rclpy
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, QoSHistoryPolicy
from px4_msgs.msg import VehicleCommand, BatteryStatus, VehicleStatus, VehicleOdometry

rclpy.init()
n = rclpy.create_node('omni_lift_test')
qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT, durability=QoSDurabilityPolicy.VOLATILE,
                 history=QoSHistoryPolicy.KEEP_LAST, depth=10)
pub = n.create_publisher(VehicleCommand, '/fmu/in/vehicle_command_v1', qos)
st = {}
n.create_subscription(BatteryStatus, '/fmu/out/battery_status_v1', lambda m: st.update(bat=m), qos)
n.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v5', lambda m: st.update(arm=m.arming_state), qos)
n.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', lambda m: st.update(odom=m), qos)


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


def ramp_down(u_from):
    """Bring all motors down to zero in a.ramp_down seconds (then release them)."""
    t0 = time.monotonic()
    while True:
        k = 1.0 - (time.monotonic() - t0) / a.ramp_down if a.ramp_down > 0 else 0.0
        if k <= 0:
            break
        for i in range(8):
            test(i + 1, p[i] * u_from * k, 0.3)
        time.sleep(0.04)
    stop_all()


def tilt_deg():
    q = st['odom'].q
    return math.degrees(2 * math.asin(min(1.0, math.hypot(q[1], q[2]))))


end = time.monotonic() + 2.0
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
if not all(k in st for k in ('bat', 'arm', 'odom')):
    sys.exit('no data from PX4: start  MicroXRCEAgent serial --dev /dev/ttyACM0 -b 921600  first')
b = st['bat']
cells = max(b.cell_count, 1)
print(f'supply {b.voltage_v:.2f} V ({b.voltage_v / cells:.2f} V/cell) | arming_state {st["arm"]} | tilt {tilt_deg():.1f} deg')
if st['arm'] != VehicleStatus.ARMING_STATE_DISARMED:
    sys.exit('vehicle is ARMED: refusing')
p, up = pattern()
print('take-off pattern (Motor 1..8):', ' '.join(f'{x:+.2f}' for x in p))
for f in (0.0, 0.5):
    print(f'  expected lift-off for Tmax 8 N, THR_MDL_FAC {f}: '
          f'u = {next((u for u in np.arange(0.01, 1, 0.001) if 8 * up_force_per_tmax(u, f) >= a.mass * 9.81), float("nan")):.3f}')
input(f'\nMass {a.mass} kg on an open stand, tether 3-5 cm, props clear. Enter = START ramp '
      f'(then SPACE THE MOMENT it lifts, any other key = stop)... ')

tilt0, u, t0, last, result = tilt_deg(), a.start_u, time.monotonic(), 0.0, 'aborted'
fd = sys.stdin.fileno()
old_tty = termios.tcgetattr(fd)
tty.setcbreak(fd)                      # single key press, no Enter needed
vmin = 99.0
try:
    while True:
        rclpy.spin_once(n, timeout_sec=0.01)
        now = time.monotonic()
        u = a.start_u + a.rate * (now - t0)
        if now - last > 0.2:
            for k in range(8):
                test(k + 1, p[k] * u, 0.6)
            last = now
            vmin = min(vmin, st['bat'].voltage_v)
            print(f'\r   u = {u:.3f}  tilt {tilt_deg():4.1f} deg  supply {st["bat"].voltage_v:5.2f} V   ', end='', flush=True)
        if select.select([sys.stdin], [], [], 0)[0]:
            result = 'lift' if sys.stdin.read(1) == ' ' else 'stopped'; break
        if tilt_deg() - tilt0 > 10:
            result = 'tilt'; break
        if u >= a.max_u:
            result = 'max_u'; break
        if a.min_cell > 0 and st['bat'].voltage_v / cells < a.min_cell:
            result = 'low_voltage'; break
finally:
    try:
        ramp_down(u)
    finally:
        stop_all()           # whatever happens, release every motor
        termios.tcsetattr(fd, termios.TCSADRAIN, old_tty)
    end = time.monotonic() + 0.3
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.02)
print(f'\n-> {result} at u = {u:.3f} (supply min {vmin:.2f} V)')
os.makedirs(LOGS, exist_ok=True)
fn = os.path.join(LOGS, f'lift_{time.strftime("%Y%m%d_%H%M%S")}.csv')
with open(fn, 'w', newline='') as fh:
    csv.writer(fh).writerows([('u', 'mass_kg', 'result', 'supply_min_v'), (f'{u:.4f}', a.mass, result, f'{vmin:.2f}')])
print('saved', os.path.abspath(fn))
if result == 'lift':
    for f in (0.0, 0.5, 1.0):
        print(f'  if THR_MDL_FAC = {f:.1f}: Tmax = {a.mass * 9.81 / up_force_per_tmax(u, f):.2f} N')
    print('run  lift_test.py --fit  after lifts with >= 2 different masses to get THR_MDL_FAC')
elif result == 'low_voltage':
    print('the supply could not deliver the power (voltage collapsed): it needs >= 35-40 A at 24 V, or use a LiPo')
elif result == 'tilt':
    print('it tipped before lifting: CoG off-centre or motors unequal; balance it / check the motors')
