#!/usr/bin/env python3
"""PX4's gz bridge sends reversible motors as 0..MAX (0 thrust = mid-range) and
never as a negative speed. Map MIN..MAX back to -WMAX..WMAX for Gazebo."""
import sys, time
from gz.transport13 import Node
from gz.msgs10.actuators_pb2 import Actuators
MIN, MAX, WMAX, M = 100.0, 1100.0, 1100.0, f'/{sys.argv[1] if len(sys.argv) > 1 else "omni360"}_0/command/motor_speed'
n = Node(); pub = n.advertise(M + '_signed', Actuators)
def cb(m):
    o = Actuators(); o.velocity.extend((v - (MIN+MAX)/2) / ((MAX-MIN)/2) * WMAX for v in m.velocity); pub.publish(o)
assert n.subscribe(Actuators, M, cb)
while True: time.sleep(1)
