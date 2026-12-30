#!/usr/bin/env python3
"""Scripted 'pilot' for SITL: publishes logical gamepad commands on /omni/joy_cmd (50 Hz).
Scenarios: fly (arm, climb, translate, tilt, yaw, land) | kill (B in the air) | lost (stop publishing in the air)"""
import sys, time
import rclpy
from sensor_msgs.msg import Joy

SC = sys.argv[1] if len(sys.argv) > 1 else 'fly'
# (t_start, t_end, axes dict, buttons set)
BASE = [(0, 4, {}, set()), (4, 5.5, {'ly': -1}, {'START'}), (5.5, 7, {}, set()), (7, 10, {'ly': 0.7}, set()),
        (10, 12, {}, set())]
SCRIPTS = {
    'fly': BASE + [(12, 15, {'ry': 0.8}, set()), (15, 17, {}, set()), (17, 19, {'rx': 0.6}, set()), (19, 21, {}, set()),
                   (21, 24, {'rx': 0.5, 'ry': 0.5}, {'LB'}), (24, 26, {}, set()), (26, 28, {'lx': 0.6}, set()),
                   (28, 30, {}, set()), (30, 42, {'ly': -0.8}, set())],
    'kill': BASE + [(12, 13, {}, {'B'})],
    'lost': BASE,          # publisher goes silent at t = 12 s
}
END = {'fly': 44, 'kill': 16, 'lost': 12}[SC]
AX, BT = ('lx', 'ly', 'rx', 'ry', 'lt', 'rt'), ('A', 'B', 'X', 'Y', 'LB', 'RB', 'START')

rclpy.init(); n = rclpy.create_node('joy_script'); pub = n.create_publisher(Joy, '/omni/joy_cmd', 10)
t0 = time.monotonic()
while time.monotonic() - t0 < END:
    t = time.monotonic() - t0
    ax, bt = {}, set()
    for a, b, axd, btn in SCRIPTS[SC]:
        if a <= t < b:
            ax, bt = axd, btn
    m = Joy(); m.axes = [float(ax.get(k, -1.0 if k in ('lt', 'rt') else 0.0)) for k in AX]
    m.buttons = [int(k in bt) for k in BT]; pub.publish(m)
    time.sleep(0.02)
print(f'joy_script {SC} finished at {time.monotonic() - t0:.1f}s')
