#!/usr/bin/env python3
"""Read / back up / write PX4 parameters over MAVLink (USB /dev/ttyACM0).
  fc_params.py backup                  -> backup/fc_<date>.params (QGC format) + prints key values
  fc_params.py diff FILE.params        -> what FILE would change
  fc_params.py write FILE.params       -> write the differing params, read back and verify
Only while DISARMED. Close QGroundControl first (one program per port)."""
import os, struct, sys, time
from pymavlink import mavutil

DEV, BAUD = os.environ.get('FC_DEV', '/dev/ttyACM0'), 115200
H = os.path.dirname(os.path.abspath(__file__))


def connect():
    m = mavutil.mavlink_connection(DEV, baud=BAUD, source_system=255, source_component=190)
    hb = m.wait_heartbeat(timeout=10)
    if hb is None:
        sys.exit(f'no heartbeat on {DEV}')
    if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        sys.exit('vehicle is ARMED: refusing')
    return m


def read_all(m):
    m.mav.param_request_list_send(m.target_system, m.target_component)
    p, total, t = {}, None, time.time()
    while time.time() - t < 30:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)
        if msg is None:
            if total and len(p) >= total:
                break
            continue
        p[msg.param_id] = (decode(msg.param_value, msg.param_type), msg.param_type)
        total = msg.param_count
        if len(p) >= total:
            break
    missing = (total or 0) - len(p)
    for _ in range(3):           # re-request missing indices
        if not missing:
            break
        have = {k for k in p}
        for i in range(total):
            m.mav.param_request_read_send(m.target_system, m.target_component, b'', i)
            msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.3)
            if msg:
                p[msg.param_id] = (decode(msg.param_value, msg.param_type), msg.param_type)
        missing = total - len(p)
    return p, total


INT_TYPES = (1, 2, 3, 4, 5, 6)   # MAV_PARAM_TYPE_*INT8..INT32; REAL32 = 9


# PX4 uses MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE: integer bits travel inside the float field
def decode(v, t):
    return struct.unpack('<i', struct.pack('<f', v))[0] if t in INT_TYPES else v


def encode(v, t):
    return struct.unpack('<f', struct.pack('<i', int(round(v))))[0] if t in INT_TYPES else float(v)


def fmt(v, t):
    return str(int(round(v))) if t in INT_TYPES else f'{v:.6f}'


def load(f):
    out = {}
    for l in open(f):
        if l.startswith('#') or not l.strip():
            continue
        _, _, k, v, t = l.split('\t')
        out[k] = (float(v), int(t))
    return out


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else 'backup'
    m = connect()
    cur, total = read_all(m)
    print(f'{len(cur)}/{total} parameters read from {DEV} (sys {m.target_system})')
    if cmd == 'backup':
        os.makedirs(f'{H}/backup', exist_ok=True)
        fn = f'{H}/backup/fc_{time.strftime("%Y%m%d_%H%M%S")}.params'
        with open(fn, 'w') as f:
            f.write('# Onboard parameters for Vehicle 1\n# Vehicle-Id Component-Id Name Value Type\n')
            for k in sorted(cur):
                v, t = cur[k]
                f.write(f'{m.target_system}\t{m.target_component}\t{k}\t{fmt(v, t)}\t{t}\n')
        print('backup ->', fn)
        return
    want = load(sys.argv[2])
    diff = [(k, cur.get(k), v) for k, v in want.items() if k not in cur or abs(cur[k][0] - v[0]) > 1e-6]
    for k, c, v in diff:
        print(f'  {k:18s} {"MISSING" if c is None else fmt(*c):>12} -> {fmt(*v)}')
    print(f'{len(diff)} differ')
    if cmd != 'write' or not diff:
        return
    bad = []
    for k, c, (v, t) in diff:
        if c is None:
            bad.append(k); continue
        m.mav.param_set_send(m.target_system, m.target_component, k.encode(), encode(v, c[1]), c[1])
        r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=3)
        while r is not None and r.param_id != k:
            r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=3)
        if r is None or abs(decode(r.param_value, r.param_type) - v) > 1e-5:
            bad.append(k)
    print('written and verified' if not bad else f'FAILED / missing: {bad}')
    print('reboot the flight controller for CA_/DSHOT_ changes to take effect')


if __name__ == '__main__':
    main()
