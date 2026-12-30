import math
import numpy as np
from omni_hw.safety import SafetyMonitor

Q = np.array([1.0, 0, 0, 0]); Z = np.zeros(3); H = np.zeros(3)


def chk(**k):
    a = dict(now=10.0, odom_time=9.99, p=np.array([0, 0, 0.4]), p_home=H, p_ref=np.array([0, 0, 0.4]),
             q=Q, q_ref=Q, w=Z, dt=0.005)
    a.update(k)
    return SafetyMonitor().check(**a)


def test_nominal():
    assert chk() is None


def test_stale_and_missing_odometry():
    assert 'stale' in chk(odom_time=9.85)
    assert 'stale' in chk(odom_time=None)


def test_geofence():
    assert 'horizontal' in chk(p=np.array([1.1, 0, 0.4]), p_ref=np.array([1.1, 0, 0.4]))
    assert 'vertical' in chk(p=np.array([0, 0, 1.3]), p_ref=np.array([0, 0, 1.3]))


def test_tracking_attitude_rate_nan_overrun():
    assert 'position error' in chk(p=np.array([0.6, 0, 0.4]))
    a = math.radians(30)
    assert 'attitude' in chk(q=np.array([math.cos(a / 2), math.sin(a / 2), 0, 0]))
    assert 'rate' in chk(w=np.array([7.0, 0, 0]))
    assert 'non-finite' in chk(w=np.array([np.nan, 0, 0]))
    assert 'overrun' in chk(dt=0.08)
