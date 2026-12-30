#!/usr/bin/env python3
"""MAVLink FTP helper (works only while MAVLink is on USB, i.e. before extras.txt is active).
  sd_tool.py put  LOCAL  /fs/microsd/etc/extras.txt
  sd_tool.py get  /fs/microsd/etc/extras.txt  LOCAL
  sd_tool.py rm   /fs/microsd/etc/extras.txt
  sd_tool.py ls   /fs/microsd/etc"""
import sys
from pymavlink import mavutil, mavftp
m = mavutil.mavlink_connection('/dev/ttyACM0', baud=115200, source_system=255, source_component=190)
if not m.wait_heartbeat(timeout=10):
    sys.exit('no MAVLink heartbeat on USB (extras.txt already active?)')
f = mavftp.MAVFTP(m, m.target_system, m.target_component)
cmd, args = sys.argv[1], sys.argv[2:]
r = {'put': lambda: f.cmd_put(args), 'get': lambda: f.cmd_get(args), 'rm': lambda: f.cmd_rm(args),
     'ls': lambda: f.cmd_list(args), 'mkdir': lambda: f.cmd_mkdir(args)}[cmd]()
if cmd == 'get':
    r = f.process_ftp_reply('OpenFileRO', timeout=20)
elif cmd == 'put':
    r = f.process_ftp_reply('CreateFile', timeout=20)
elif cmd == 'ls':
    print([e.name for e in f.list_result])
print(cmd, args, '->', getattr(r, 'return_code', r))
