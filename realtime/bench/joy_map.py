#!/usr/bin/env python3
"""Interactive gamepad mapping check: prompts one action at a time and records
which joystick axis/button responds. Writes config/joy_map.json."""
import json, os, struct, sys, time

DEV = sys.argv[1] if len(sys.argv) > 1 else '/dev/input/js0'
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'joy_map.json')
STEPS = [('left_up', 'axis', 'Day CAN TRAI len het co roi tha'), ('left_right', 'axis', 'Day CAN TRAI sang PHAI roi tha'),
         ('right_up', 'axis', 'Day CAN PHAI len het co roi tha'), ('right_right', 'axis', 'Day CAN PHAI sang PHAI roi tha'),
         ('LT', 'axis', 'Bop co LT roi tha'), ('RT', 'axis', 'Bop co RT roi tha'),
         ('A', 'button', 'Bam A'), ('B', 'button', 'Bam B'), ('X', 'button', 'Bam X'), ('Y', 'button', 'Bam Y'),
         ('LB', 'button', 'Bam LB'), ('RB', 'button', 'Bam RB'), ('BACK', 'button', 'Bam BACK (nut trai giua)'),
         ('START', 'button', 'Bam START (nut phai giua)')]

fd = os.open(DEV, os.O_RDONLY | os.O_NONBLOCK)
rest = {}
state, buttons = {}, {}


def read():
    try:
        _, v, typ, n = struct.unpack('IhBB', os.read(fd, 8))
        (state if typ & 2 else buttons)[n] = v
        return v, typ, n
    except BlockingIOError:
        time.sleep(0.005)
        return None


t = time.time()
while time.time() - t < 0.5:                     # initial state burst
    e = read()
    if e and e[1] & 0x82 == 0x82:
        rest[e[2]] = e[0]
res = {'device': DEV, 'axis_rest': rest}
def idle_for(sec):
    """Wait until every axis is near rest and no button is held for `sec` seconds."""
    calm = time.time()
    while time.time() - calm < sec:
        read()
        if any(abs(v - rest.get(n, 0)) > 8000 for n, v in state.items()) or any(buttons.values()):
            calm = time.time()


for name, kind, prompt in STEPS:
    idle_for(0.6)
    print(f'>>> {prompt}  (15 s)', flush=True)
    t, hit, peak = time.time(), None, {}
    while time.time() - t < 15 and hit is None:
        e = read()
        if not e or e[1] & 0x80:
            continue
        v, typ, n = e
        if kind == 'button' and typ & 1 and v:
            hit = {'button': n}
        if kind == 'axis' and typ & 2:
            d = v - rest.get(n, 0)
            if abs(d) > abs(peak.get(n, 0)):
                peak[n] = d
            if abs(d) > 22000:                   # let the motion finish, take the largest axis
                end = time.time() + 0.3
                while time.time() < end:
                    e2 = read()
                    if e2 and e2[1] & 2 and not e2[1] & 0x80:
                        d2 = e2[0] - rest.get(e2[2], 0)
                        if abs(d2) > abs(peak.get(e2[2], 0)):
                            peak[e2[2]] = d2
                a = max(peak, key=lambda k: abs(peak[k]))
                hit = {'axis': a, 'sign': 1 if peak[a] > 0 else -1}
    print('    ->', hit if hit else 'KHONG THAY (bo qua)', flush=True)
    res[name] = hit
json.dump(res, open(OUT, 'w'), indent=1)
print('saved', os.path.abspath(OUT))
