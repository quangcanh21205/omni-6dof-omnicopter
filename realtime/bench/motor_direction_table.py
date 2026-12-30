#!/usr/bin/env python3
"""Bench check, props ON, vehicle strapped down, low slider (~10 %) in
QGC > Actuators, ONE motor at a time. A positive slider must push the frame
along the listed thrust direction (airflow leaves the opposite way)."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'params'))
from gen_params import ROTORS

def words(v):   # FRD vector -> words, largest components first
    names = (('forward', 'backward'), ('right', 'left'), ('down', 'up'))
    parts = sorted(((abs(c), names[i][c < 0]) for i, c in enumerate(v) if abs(c) > 0.3), reverse=True)
    return ' + '.join(n for _, n in parts)

def main():
    print(f"{'QGC':>4} {'URDF':>4}  {'corner (FRD)':<22} {'thrust with + slider':<30} {'airflow':<28} spin (KM)")
    for n, (u, s, a, km) in enumerate(ROTORS, 1):
        corner = ' '.join(('front' if s[0] > 0 else 'rear', 'right' if s[1] > 0 else 'left', 'bottom' if s[2] > 0 else 'top'))
        print(f'{n:>4} {"M"+str(u):>4}  {corner:<22} {words(a):<30} {words([-x for x in a]):<28} '
              f"{'CCW' if km > 0 else 'CW '} seen from where the thrust points ({km:+.3f})")


if __name__ == '__main__':
    main()
