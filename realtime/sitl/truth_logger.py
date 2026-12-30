#!/usr/bin/env python3
"""SITL only: log the true model position from Gazebo (t_wall, x, y, z ENU) at ~20 Hz."""
import sys, time
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
name, out = sys.argv[1], open(sys.argv[2], 'w'); last = [0.0]
def cb(m):
    now = time.monotonic()
    if now - last[0] < 0.05: return
    for p in m.pose:
        if p.name == name:
            last[0] = now; out.write(f'{time.time():.3f},{p.position.x:.4f},{p.position.y:.4f},{p.position.z:.4f}\n'); out.flush()
n = Node(); assert n.subscribe(Pose_V, '/world/default/pose/info', cb)
while True: time.sleep(1)
