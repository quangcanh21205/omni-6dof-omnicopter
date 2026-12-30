#!/usr/bin/env python3
"""Props-OFF sign check of the attitude loop. Never arms, never sends setpoints.
Hold the vehicle level, start, then tilt it by hand: nose down/up, roll left/right, yaw.
For each tilt it prints (1) what PX4 thinks the tilt is and (2) the torque the flight node
would command (same Cascade, gains and frame conversions as teleop_flight / hw_flight).
Correct: (1) matches what your hands did, and the torque turns the vehicle BACK.
  source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash
  python3 ~/Documents/Omni/realtime/bench/torque_check.py      (MicroXRCEAgent running)"""
import csv, math, os, sys, time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleOdometry

H = os.path.dirname(os.path.abspath(__file__))
REALTIME = os.path.dirname(H)
sys.path.insert(0, os.path.join(REALTIME, 'ros2', 'omni_hw'))
from omni_hw.config import load_profile                                  # noqa: E402
from omni_offboard.controller import Cascade, q2R                        # noqa: E402
from omni_offboard.offboard_6dof import enu2frd, ned2enu_p, ned2enu_q    # noqa: E402


def euler_frd(q):
    """roll, pitch, yaw [deg] of PX4 NED/FRD quaternion (w, x, y, z)."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return [math.degrees(a) for a in (roll, pitch, yaw)]


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


TILT = {(0, +1): 'LĂN PHẢI (cạnh phải hạ xuống)', (0, -1): 'LĂN TRÁI (cạnh trái hạ xuống)',
        (1, +1): 'NGÓC MŨI LÊN', (1, -1): 'CHÚI MŨI XUỐNG',
        (2, +1): 'QUAY PHẢI (nhìn từ trên: theo chiều kim đồng hồ)',
        (2, -1): 'QUAY TRÁI (nhìn từ trên: ngược chiều kim đồng hồ)'}


def main():
    prof = load_profile(os.path.join(REALTIME, 'config', 'gains_omni360_hw.json'), v_max=1.0, w_max=3.0)
    ctrl = Cascade(prof)
    rclpy.init()
    n = rclpy.create_node('omni_torque_check')
    st = {'o': None}
    n.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', lambda m: st.update(o=m),
                          qos_profile_sensor_data)
    t0 = time.monotonic()
    while st['o'] is None and time.monotonic() - t0 < 5:
        rclpy.spin_once(n, timeout_sec=0.1)
    if st['o'] is None:
        sys.exit('no /fmu/out/vehicle_odometry (MicroXRCEAgent running?)')
    print(__doc__)
    yaw0 = euler_frd(st['o'].q)[2]
    q_ref = np.array([math.cos(math.radians(-yaw0) / 2), 0, 0, math.sin(math.radians(-yaw0) / 2)])  # ENU yaw = -NED yaw
    os.makedirs(os.path.join(REALTIME, 'logs'), exist_ok=True)
    fn = os.path.join(REALTIME, 'logs', f'torque_check_{time.strftime("%Y%m%d_%H%M%S")}.csv')
    f = open(fn, 'w', newline='')
    log = csv.writer(f)
    log.writerow(['t', 'roll', 'pitch', 'dyaw', 'trq_x', 'trq_y', 'trq_z', 'verdict'])
    print(f'Tham chiếu: phẳng, yaw {yaw0:.0f}°. Log: {fn}\nCtrl+C để dừng.\n')
    last, tick = None, 0.0
    try:
        while True:
            rclpy.spin_once(n, timeout_sec=0.02)
            o = st['o']
            q, w = ned2enu_q(np.array(o.q, float)), ned2enu_p(o.angular_velocity)
            p = np.zeros(3)
            ctrl.rate.integ[:] = 0.0          # show the instantaneous response only
            _, tau = ctrl.step(p, np.zeros(3), q, w, p, np.zeros(3), q_ref, np.zeros(3), np.zeros(3), 0.005)
            trq = enu2frd(tau)                # what the node sends to PX4 (FRD)
            r, pch, y = euler_frd(o.q)
            ang = [r, pch, wrap(y - yaw0)]
            k = int(np.argmax(np.abs(ang)))
            now = time.monotonic() - t0
            if abs(ang[k]) < 10:
                cur, verdict = None, ''
            else:
                s = 1 if ang[k] > 0 else -1
                ok = trq[k] * s < 0           # torque must oppose the tilt
                cur = (k, s)
                verdict = 'ĐÚNG' if ok else 'SAI'
            log.writerow([f'{now:.2f}', f'{r:.1f}', f'{pch:.1f}', f'{ang[2]:.1f}', *[f'{x:.4f}' for x in trq], verdict])
            if cur != last or now >= tick:
                if cur is None:
                    print(f'\r  gần phẳng (roll {r:+5.1f}° pitch {pch:+5.1f}° yaw {ang[2]:+5.1f}°)      ', end='', flush=True)
                else:
                    k, s = cur
                    back = TILT[(k, -s)]
                    print(f'\nPX4 thấy: {TILT[cur]} {abs(ang[k]):.0f}°  -> mômen node: '
                          f'[{trq[0]:+.3f} {trq[1]:+.3f} {trq[2]:+.3f}] N·m (FRD) '
                          f'= muốn {back if verdict == "ĐÚNG" else TILT[cur]}  => {verdict}', flush=True)
                last, tick = cur, now + 1.0
    except KeyboardInterrupt:
        pass
    finally:
        f.close()
        print(f'\nĐã lưu {fn}')


if __name__ == '__main__':
    main()
