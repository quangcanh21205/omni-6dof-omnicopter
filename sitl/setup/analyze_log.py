#!/usr/bin/env python3
"""Compute Phase-2 SITL tracking metrics from an omni_offboard CSV log and
compare them to the Phase-1 MIL acceptance criteria.

Usage: python3 analyze_log.py <log.csv>
The log stores odometry in NED and reference in ENU; we convert the reference
to NED (180 deg about X) before comparing.
"""
import csv
import glob
import math
import sys


def q_angle_err(qa, qb):
    """Angle [deg] between two quaternions [w,x,y,z]."""
    d = sum(a * b for a, b in zip(qa, qb))
    d = min(1.0, abs(d))
    return 2 * math.degrees(math.acos(d))


def main():
    if len(sys.argv) < 2:
        print('usage: analyze_log.py <log.csv>')
        return
    path = sorted(glob.glob(sys.argv[1]))[-1]
    scn = 'S1' if 'S1' in path else 'S2' if 'S2' in path else 'S3'
    rows = list(csv.DictReader(open(path)))
    if not rows:
        print('empty log')
        return

    perr, aerr = [], []
    for r in rows:
        p = [float(r['px']), float(r['py']), float(r['pz'])]
        # reference ENU -> NED
        pref_enu = [float(r['px_ref']), float(r['py_ref']), float(r['pz_ref'])]
        pref = [pref_enu[0], -pref_enu[1], -pref_enu[2]]
        perr.append(math.sqrt(sum((p[i] - pref[i])**2 for i in range(3))))
        q = [float(r['qw']), float(r['qx']), float(r['qy']), float(r['qz'])]
        qref_enu = [float(r['qw_ref']), float(r['qx_ref']), float(r['qy_ref']), float(r['qz_ref'])]
        qref = [qref_enu[0], qref_enu[1], -qref_enu[2], -qref_enu[3]]
        aerr.append(q_angle_err(q, qref))

    n = len(perr)
    rmse = math.sqrt(sum(e * e for e in perr) / n)
    att_rmse = math.sqrt(sum(e * e for e in aerr) / n)
    print(f'=== {scn}  ({n} samples, {path}) ===')
    print(f'Position RMSE : {rmse*1000:7.1f} mm   (max {max(perr)*1000:.1f} mm)')
    print(f'Attitude RMSE : {att_rmse:7.3f} deg  (max {max(aerr):.2f} deg)')
    crit = {
        'S1': 'MIL S1: overshoot<=10%, settle<=3s, cross-axis<=20mm, tilt<=1deg',
        'S2': 'MIL S2: pos dev<=50mm, att err<=5deg  (note: attitude-mode run, XY not held)',
        'S3': 'MIL S3: pos RMSE<=50mm, max<=150mm, att RMSE<=2deg',
    }[scn]
    print(crit)


if __name__ == '__main__':
    main()
