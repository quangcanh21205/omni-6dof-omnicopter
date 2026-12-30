#!/usr/bin/env python3
"""Single source of the PX4 parameters for the real 360 mm omnicopter.

Writes  omni360_hw.params      (QGroundControl > Parameters > Tools > Load from file)
        omni360_hw_nsh.txt     (same as `param set` lines for the MAVLink console)
Rotor table = bench-verified QGC Motor 1..8 mapping (checked against
simulink/urdf/omni.urdf: positions and axes match, rank 6, cond(Bn) 1.33).
"""
import json, os, sys
H = os.path.dirname(os.path.abspath(__file__))
D = 0.107831
# QGC motor n -> (URDF id, position sign FRD, axis FRD, KM)
# 2026-12-29: M3-M6 axis negated, KM kept (= whole allocation column negated): bench A/B test showed their real thrust is opposite
# (take-off pattern with M3-M6 sign-flipped lifted straight; old table tipped 90 deg).
ROTORS = [
    (1, (-1, -1, -1), (0.729446, -0.116711, -0.674008), +0.016),
    (4, (-1, +1, -1), (-0.116711, -0.729446, -0.674008), -0.016),
    (2, (+1, -1, -1), (0.075862, 0.770295, -0.633159), -0.016),    # M3 flipped 2026-12-29
    (3, (+1, +1, -1), (-0.729446, 0.116711, -0.674008), +0.016),   # M4 flipped 2026-12-29
    (5, (-1, -1, +1), (-0.729446, 0.116711, -0.674008), -0.016),   # M5 flipped 2026-12-29
    (8, (-1, +1, +1), (0.116711, 0.729446, -0.674008), -0.016),    # M6 flipped 2026-12-29
    (6, (+1, -1, +1), (-0.075862, -0.770295, -0.633159), -0.016),
    (7, (+1, +1, +1), (0.729446, -0.116711, -0.674008), +0.016),
]
P = {'CA_AIRFRAME': 0, 'CA_ROTOR_COUNT': 8, 'CA_R_REV': 255,
     'CA_METHOD': 0,            # pseudo-inverse; the ROS node undoes its per-axis scaling
     'DSHOT_3D_ENABLE': 1, 'DSHOT_MIN': 0.0,
     'COM_DISARM_LAND': -1.0,   # land detector disarms in mid-air when tilted
     'COM_OF_LOSS_T': 0.5,      # offboard (ROS node) lost for 0.5 s ...
     'COM_OBL_RC_ACT': 7,       # ... -> disarm (tethered tests; PX4 MC modes do not fly this frame)
     'FD_TILT_ERROR': 45.0,     # hover tests: tilt > 45 deg for 0.3 s -> failure (set -1 for S2 flips)
     'FD_TILT_ERROR_T': 0.3,
     'THR_MDL_FAC': 0.0,        # replace with the value fitted by bench/thrust_fit.py
     }
for i, (_, s, a, km) in enumerate(ROTORS):
    for k, v in zip(('PX', 'PY', 'PZ'), s):
        P[f'CA_ROTOR{i}_{k}'] = v * D
    for k, v in zip(('AX', 'AY', 'AZ'), a):
        P[f'CA_ROTOR{i}_{k}'] = v
    P[f'CA_ROTOR{i}_KM'] = km

# DShot driver is not built for SITL, so its params are missing from parameters.json
# (types from src/drivers/dshot/module.yaml)
NOT_IN_SITL = {'DSHOT_3D_ENABLE', 'DSHOT_MIN'}


def main():
    meta = {}
    try:
        m = json.load(open(os.path.expanduser('~/PX4-Autopilot/build/px4_sitl_default/parameters.json')))
        meta = {p['name']: p['type'] for p in m['parameters']}
    except OSError:
        print('warning: PX4 parameters.json not found, types guessed', file=sys.stderr)
    qgc = ['# Onboard parameters for Vehicle 1', '# Vehicle-Id Component-Id Name Value Type']
    nsh = []
    for k, v in P.items():
        t = meta.get(k, 'Int32' if isinstance(v, int) else 'Float')
        if k not in meta and meta and k not in NOT_IN_SITL:
            sys.exit(f'unknown PX4 parameter {k}')
        val = f'{int(v)}' if t == 'Int32' else f'{float(v):.6f}'
        qgc.append(f'1\t1\t{k}\t{val}\t{6 if t == "Int32" else 9}')
        nsh.append(f'param set {k} {val}')
    open(f'{H}/omni360_hw.params', 'w').write('\n'.join(qgc) + '\n')
    open(f'{H}/omni360_hw_nsh.txt', 'w').write('\n'.join(nsh) + '\nparam save\n')
    print(f'{len(P)} parameters written')


if __name__ == '__main__':
    main()
