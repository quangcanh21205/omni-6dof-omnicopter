"""Gains (JSON from PID_tune_matlab_360/export_gains_json.m) and PX4 rotor table
(realtime/params/gen_params.py) -> controller profile for omni_offboard.Cascade."""
import importlib.util
import json
import os

import numpy as np

from omni_offboard.px4_alloc import wrench_scale

REALTIME = os.path.expanduser('~/Documents/Omni/realtime')


def load_rotors(path=None):
    path = path or os.path.join(REALTIME, 'params', 'gen_params.py')
    spec = importlib.util.spec_from_file_location('gen_params', path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    pos = np.array([np.array(s, float) * m.D for _, s, _, _ in m.ROTORS])
    axis = np.array([a for _, _, a, _ in m.ROTORS], float)
    km = np.array([k for *_, k in m.ROTORS], float)
    return pos, axis, km          # FRD, PX4 CA_ROTOR order


def load_profile(gains_file, v_max=None, w_max=None, rotors=None):
    g = json.load(open(gains_file))
    arr = lambda d: {k: np.asarray(v, float) for k, v in d.items()}
    pos, axis, km = rotors or load_rotors()
    ts, qs = wrench_scale(pos, axis, km)
    # physical allocation (FRD) to estimate rotor thrusts for saturation monitoring
    B = np.vstack([axis.T, (np.cross(pos, axis) - km[:, None] * axis).T])
    return dict(M=float(g['M']), J=np.diag(g['J']),
                KP_POS=np.asarray(g['KP_POS'], float), KP_ATT=np.asarray(g['KP_ATT'], float),
                VEL=arr(g['VEL']), RATE=arr(g['RATE']),
                V_MAX=float(v_max if v_max is not None else g['V_MAX']),
                W_MAX=float(w_max if w_max is not None else g['W_MAX']),
                thrust_scale=ts, torque_scale=qs, Bpinv_frd=np.linalg.pinv(B),
                Tmax_model=float(g['Tmax']))
