"""Flight-safety checks, pure Python so they can be unit tested without ROS.
Every check returns None (ok) or a reason string; the node disarms on a reason."""
import math

import numpy as np


class SafetyMonitor:
    def __init__(self, odom_timeout=0.10, fence_xy=1.0, fence_up=1.2, fence_down=0.3,
                 max_att_err_deg=25.0, max_rate=6.0, max_pos_err=0.5, loop_overrun=0.05):
        self.odom_timeout = odom_timeout
        self.fence_xy, self.fence_up, self.fence_down = fence_xy, fence_up, fence_down
        self.max_att_err = math.radians(max_att_err_deg)
        self.max_rate, self.max_pos_err, self.loop_overrun = max_rate, max_pos_err, loop_overrun

    @staticmethod
    def att_err(q, q_ref):
        d = abs(float(np.dot(q, q_ref)) / (np.linalg.norm(q) * np.linalg.norm(q_ref)))
        return 2.0 * math.acos(min(1.0, d))

    def check(self, now, odom_time, p, p_home, p_ref, q, q_ref, w, dt):
        """All vectors ENU; p_home = take-off point. Times in s (monotonic)."""
        if odom_time is None or now - odom_time > self.odom_timeout:
            return f'odometry stale ({"none" if odom_time is None else f"{now - odom_time:.3f} s"})'
        if not (np.all(np.isfinite(p)) and np.all(np.isfinite(q)) and np.all(np.isfinite(w))):
            return 'non-finite state'
        if dt > self.loop_overrun:
            return f'control loop overrun ({dt * 1e3:.0f} ms)'
        d = np.asarray(p) - np.asarray(p_home)
        if math.hypot(d[0], d[1]) > self.fence_xy:
            return f'geofence: {math.hypot(d[0], d[1]):.2f} m horizontal'
        if d[2] > self.fence_up or d[2] < -self.fence_down:
            return f'geofence: {d[2]:+.2f} m vertical'
        e = np.linalg.norm(np.asarray(p) - np.asarray(p_ref))
        if e > self.max_pos_err:
            return f'position error {e:.2f} m'
        a = self.att_err(q, q_ref)
        if a > self.max_att_err:
            return f'attitude error {math.degrees(a):.0f} deg'
        r = float(np.linalg.norm(w))
        if r > self.max_rate:
            return f'body rate {r:.1f} rad/s'
        return None
