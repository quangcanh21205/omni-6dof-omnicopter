"""Gamepad input -> logical commands in [-1, 1].

Sources
  'dev'   : /dev/input/js0 read directly (mapping from realtime/config/joy_map.json)
  'topic' : sensor_msgs/Joy on /omni/joy_cmd already in logical order (SITL tests):
            axes [lx, ly, rx, ry, lt, rt] (up/right = +1), buttons [A, B, X, Y, LB, RB, START]
"""
import json
import os
import struct
import threading
import time

AXES = ('lx', 'ly', 'rx', 'ry', 'lt', 'rt')
BUTTONS = ('A', 'B', 'X', 'Y', 'LB', 'RB', 'START')


def shape(x, dz):
    """Dead zone with rescale so the output still reaches +-1."""
    if abs(x) < dz:
        return 0.0
    return (abs(x) - dz) / (1.0 - dz) * (1 if x > 0 else -1)


class Gamepad:
    def __init__(self, map_file=None, device=None, deadzone=0.2):
        self.state = {k: 0.0 for k in AXES}
        self.state.update({k: False for k in BUTTONS})
        self.state['lt'] = self.state['rt'] = -1.0
        self.ok = False
        self.last_event = None
        self.dz = deadzone
        self.lock = threading.Lock()
        if map_file is not None:
            mp = json.load(open(map_file))
            self.dev = device or mp['device']
            self.rest = {int(k): v for k, v in mp['axis_rest'].items()}
            src = {'lx': mp['left_right'], 'ly': mp['left_up'], 'rx': mp['right_right'],
                   'ry': mp['right_up'], 'lt': mp['LT'], 'rt': mp['RT']}
            self.axis_map = {v['axis']: (k, v['sign']) for k, v in src.items()}
            self.btn_map = {mp[b]['button']: b for b in BUTTONS if mp.get(b)}
            threading.Thread(target=self._reader, daemon=True).start()

    # ---- topic source
    def from_joy_msg(self, msg):
        with self.lock:
            for i, k in enumerate(AXES):
                if i < len(msg.axes):
                    self.state[k] = float(msg.axes[i])
            for i, k in enumerate(BUTTONS):
                if i < len(msg.buttons):
                    self.state[k] = bool(msg.buttons[i])
            self.ok, self.last_event = True, time.monotonic()

    # ---- device source
    def _reader(self):
        while True:
            try:
                fd = os.open(self.dev, os.O_RDONLY)
            except OSError:
                self.ok = False
                time.sleep(0.5)
                continue
            self.ok = True
            try:
                while True:
                    _, v, typ, n = struct.unpack('IhBB', os.read(fd, 8))
                    with self.lock:
                        self.last_event = time.monotonic()
                        if typ & 1 and n in self.btn_map:
                            self.state[self.btn_map[n]] = bool(v)
                        elif typ & 2 and n in self.axis_map:
                            k, sign = self.axis_map[n]
                            if k in ('lt', 'rt'):          # trigger: rest -1 .. pressed +1
                                self.state[k] = max(-1.0, min(1.0, v / 32767.0))
                            else:                           # stick: remove the rest offset
                                x = (v - self.rest.get(n, 0)) / 32767.0 * sign
                                self.state[k] = max(-1.0, min(1.0, x))
            except OSError:                                 # unplugged / dongle lost
                self.ok = False
                os.close(fd)

    def read(self, stale_after=None):
        """Shaped snapshot; ok=False if the device is gone (or, for topics, stale)."""
        with self.lock:
            s = dict(self.state)
            ok = self.ok
            if stale_after is not None and (self.last_event is None or time.monotonic() - self.last_event > stale_after):
                ok = False
        for k in ('lx', 'ly', 'rx', 'ry'):
            s[k] = shape(s[k], self.dz)
        s['ok'] = ok
        return s
