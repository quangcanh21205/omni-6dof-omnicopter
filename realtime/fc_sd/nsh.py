#!/usr/bin/env python3
"""Run nsh commands on the FC through the MAVLink console (SERIAL_CONTROL), like QGC's MAVLink Console.
  nsh.py "ls /fs/microsd" "mkdir /fs/microsd/etc" ..."""
import sys, time
from pymavlink import mavutil
m = mavutil.mavlink_connection('/dev/ttyACM0', baud=115200, source_system=255, source_component=190)
if not m.wait_heartbeat(timeout=10):
    sys.exit('no MAVLink heartbeat on USB')
DEV, FLAGS = mavutil.mavlink.SERIAL_CONTROL_DEV_SHELL, mavutil.mavlink.SERIAL_CONTROL_FLAG_RESPOND | mavutil.mavlink.SERIAL_CONTROL_FLAG_EXCLUSIVE


def send(text):
    b = text.encode()
    for i in range(0, len(b), 70):
        chunk = list(b[i:i + 70])
        m.mav.serial_control_send(DEV, FLAGS, 0, 0, len(chunk), chunk + [0] * (70 - len(chunk)))


def drain(t=1.5):
    out, end = b'', time.time() + t
    while time.time() < end:
        r = m.recv_match(type='SERIAL_CONTROL', blocking=True, timeout=0.2)
        if r and r.count:
            out += bytes(r.data[:r.count]); end = max(end, time.time() + 0.4)
        elif not r:
            m.mav.serial_control_send(DEV, FLAGS, 0, 0, 0, [0] * 70)   # poll for output
    return out.decode(errors='replace')


send('\n'); drain(1)
for c in sys.argv[1:]:
    send(c + '\n'); print(drain(3).replace('\r', ''), end='')
m.mav.serial_control_send(DEV, 0, 0, 0, 0, [0] * 70)   # release the shell
