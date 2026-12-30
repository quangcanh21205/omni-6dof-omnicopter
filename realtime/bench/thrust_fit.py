#!/usr/bin/env python3
"""Fit Tmax and THR_MDL_FAC from a static thrust test of ONE motor + 3D prop on 6S.

CSV columns: u,grams  (u = actuator-test value, negative = reverse direction; extra columns ignored)
PX4 model: thrust/Tmax = f*u^2 + (1-f)*u  with f = THR_MDL_FAC.
Measure with THR_MDL_FAC = 0 on the FC (the actuator test applies the thrust curve).
  python3 thrust_fit.py thrust.csv
"""
import csv
import sys

import numpy as np


def fit(u, t):
    best = None
    for f in np.linspace(0, 1, 1001):
        x = f * u**2 + (1 - f) * u
        tmax = (x @ t) / (x @ x)
        e = np.sqrt(np.mean((tmax * x - t)**2))
        if best is None or e < best[2]:
            best = (f, tmax, e)
    return best


def load(path):
    rows = []
    for r in csv.reader(open(path)):
        try:
            rows.append((float(r[0]), float(r[1])))
        except (ValueError, IndexError):
            continue                       # header / empty
    return rows


def report(rows):
    out = {}
    for name, sel in (('forward', 1), ('reverse', -1)):
        d = np.array([(abs(u), abs(g) * 9.81e-3) for u, g in rows if u * sel > 0])
        if len(d) < 3:
            print(f'{name}: {len(d)} points, need >= 3')
            continue
        f, tmax, e = fit(d[:, 0], d[:, 1])
        out[name] = (f, tmax)
        print(f'{name}: Tmax = {tmax:.2f} N ({tmax / 9.81e-3:.0f} g)   THR_MDL_FAC = {f:.2f}   '
              f'rms error {e:.3f} N ({len(d)} points)')
    if 'forward' in out and 'reverse' in out:
        print(f"reverse / forward Tmax = {out['reverse'][1] / out['forward'][1]:.2f}")
    return out


if __name__ == '__main__':
    report(load(sys.argv[1]))
