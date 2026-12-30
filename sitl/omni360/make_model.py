#!/usr/bin/env python3
"""Generate the 360 mm SITL model + airframe from omnicopter_p1 and
PID_tune_matlab_360/px4_ca_geometry_360.params. Spin, mass, J and Tmax are the
same placeholders as params_omnicopter.m (Tmax 6 N, kappa 0.016, tau 30 ms)."""
import argparse, math, os, re
H = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(H))
PX4 = os.path.expanduser('~/PX4-Autopilot'); KAPPA, TAU = 0.016, 0.03
ap = argparse.ArgumentParser()
ap.add_argument('--name', default='omni360'); ap.add_argument('--id', default='8014')
ap.add_argument('--geometry', default=f'{ROOT}/PID_tune_matlab_360/px4_ca_geometry_360.params',
                help='file with CA_ROTORi_* (and KM, then used for spin) lines')
ap.add_argument('--mass', type=float, default=1.20); ap.add_argument('--tmax', type=float, default=6.0)
ap.add_argument('--extra', help='extra "param set NAME VALUE" lines appended to the airframe')
a_ = ap.parse_args(); NAME, TMAX, MASS = a_.name, a_.tmax, a_.mass
geo = open(a_.geometry).read()
KMS = re.findall(r'CA_ROTOR(\d)_KM (\S+)', geo)
g = lambda i, n: float(re.search(rf'CA_ROTOR{i}_{n} (\S+)', geo).group(1))
s = open(f'{PX4}/Tools/simulation/gz/models/omnicopter_p1/model.sdf').read()
def rep(a, b, n=1):
    global s
    assert s.count(a) == n, (a, s.count(a)); s = s.replace(a, b)
rep("name='omnicopter_p1'", f"name='{NAME}'")
rep('<mass>1.2</mass>', f'<mass>{MASS - 0.04:.3f}</mass>')       # + 8 x 5 g rotors
js = MASS / 1.2                                                    # URDF inertia scaled by mass
rep('<ixx>0.020</ixx>', f'<ixx>{0.017*js - 0.0009:.5f}</ixx>'); rep('<iyy>0.020</iyy>', f'<iyy>{0.017*js - 0.0009:.5f}</iyy>')
rep('<izz>0.023</izz>', f'<izz>{0.019*js - 0.0009:.5f}</izz>')   # rotors add ~0.0009
rep('<size>0.3 0.3 0.3</size>', '<size>0.36 0.36 0.36</size>')
rep('<ixx>9.75e-07</ixx>', '<ixx>3.5e-06</ixx>', 8); rep('<iyy>0.000273104</iyy>', '<iyy>3.5e-06</iyy>', 8)
rep('<izz>0.000274004</izz>', '<izz>6.8e-06</izz>', 8)
rep('<motorConstant>2.50972e-05<', f'<motorConstant>{TMAX/1100**2:.6e}<', 8)
rep('<timeConstantUp>0.0125<', f'<timeConstantUp>{TAU}<', 8); rep('<timeConstantDown>0.025<', f'<timeConstantDown>{TAU}<', 8)
rep('<commandSubTopic>command/motor_speed<', '<commandSubTopic>command/motor_speed_signed<', 8)
km = []
for i in range(8):
    p = [g(i, 'PX'), -g(i, 'PY'), -g(i, 'PZ')]; a = [g(i, 'AX'), -g(i, 'AY'), -g(i, 'AZ')]
    spin = (1 if p[0]*p[1]*p[2] > 0 else -1) if not KMS else (1 if float(dict(KMS)[str(i)]) > 0 else -1)
    km.append(KAPPA*spin)
    pose = ' '.join(f'{x:.6f}' for x in p + [0, math.acos(a[2]), math.atan2(a[1], a[0])])
    s, n = re.subn(rf"(<link name='rotor_{i}'>\s*<pose>)[^<]*", rf'\g<1>{pose}', s); assert n == 1
    ax = ' '.join(f'{x:.6f}' for x in a)
    s, n = re.subn(rf"(<joint name='rotor_{i}_joint'.*?<xyz[^>]*>)[^<]*", rf'\g<1>{ax}', s, flags=re.S); assert n == 1
    s, n = re.subn(rf'(<linkName>rotor_{i}</linkName>\s*<turningDirection>)\w+', rf"\g<1>{'ccw' if spin > 0 else 'cw'}", s); assert n == 1
d = f'{H}/models/{NAME}'; os.makedirs(d, exist_ok=True); open(d + '/model.sdf', 'w').write(s)
open(d + '/model.config', 'w').write(f'<?xml version="1.0"?><model><name>{NAME}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>\n')
af = ['#!/bin/sh', '# @name 360 mm omnicopter SITL', '# @type Quadrotor Wide', '. ${R}etc/init.d/rc.mc_defaults',
      'PX4_SIMULATOR=${PX4_SIMULATOR:=gz}', 'PX4_GZ_WORLD=${PX4_GZ_WORLD:=default}', f'PX4_SIM_MODEL=${{PX4_SIM_MODEL:={NAME}}}', '\n'.join(re.sub(r'^param set ', 'param set-default ', l) for l in geo.splitlines()
                if re.match(r'param set(-default)? CA_', l) and '_KM ' not in l)]
af += [f'param set-default CA_ROTOR{i}_KM {k}' for i, k in enumerate(km)]
af += ['param set-default SIM_GZ_EN 1', 'param set-default THR_MDL_FAC 1.0',
       'param set-default COM_DISARM_LAND -1']   # land detector disarms in mid-air at 90 deg tilt
# THR_MDL_FAC 1: thrust = k*w^2
for i in range(1, 9):   # centre 600 = zero speed; signed_relay.py maps 100..1100 to -1100..1100 rad/s
    af += [f'param set-default SIM_GZ_EC_{k}{i} {v}' for k, v in (('FUNC', 100+i), ('MIN', 100), ('MAX', 1100), ('DIS', 600))]
if a_.extra:   # real-vehicle safety params etc. (DShot / THR_MDL_FAC lines are hardware-only)
    af += [l.replace('param set ', 'param set-default ') for l in open(a_.extra).read().splitlines()
           if l.startswith('param set ') and not re.search(r'CA_|DSHOT|THR_MDL_FAC', l)]
os.makedirs(H + '/airframes', exist_ok=True)
for f in os.listdir(H + '/airframes'):
    if f.endswith(f'_gz_{NAME}'): os.remove(f'{H}/airframes/{f}')
open(f'{H}/airframes/{a_.id}_gz_{NAME}', 'w').write('\n'.join(af) + '\n')
