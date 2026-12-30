function [ev, ew, e_att] = omni_ctrl_outer(p_ref, v_ref, q_ref, w_ref, xm, P)
%OMNI_CTRL_OUTER Outer P loops of the cascade (PX4-like structure).
%   Position:  v_sp = sat(Kp_pos .* (p_ref - p)) + v_ref    (world frame)
%   Attitude:  e    = 2*sign(qe_w)*qe_vec, qe = q^* (x) q_ref (body frame,
%              no Euler angles -> valid for any orientation incl. 180 deg)
%              w_sp = sat(Kp_att .* e + R(qe)*w_ref)
%   Returns the velocity error ev (input of the velocity PID) and the body
%   rate error ew (input of the rate PID).
%#codegen
p = xm(1:3);
v = xm(4:6);
q = xm(7:10) / norm(xm(7:10));
w = xm(11:13);

v_sp = P.ctrl.Kp_pos .* (p_ref - p);
nv = norm(v_sp);
if nv > P.ctrl.v_max
    v_sp = v_sp * (P.ctrl.v_max / nv);
end
ev = v_sp + v_ref - v;

qe = omni_qmul([q(1); -q(2:4)], q_ref);
if qe(1) < 0
    qe = -qe;
end
e_att = 2*qe(2:4);
w_sp = P.ctrl.Kp_att .* e_att + omni_q2R(qe) * w_ref;
nw = norm(w_sp);
if nw > P.ctrl.w_max
    w_sp = w_sp * (P.ctrl.w_max / nw);
end
ew = w_sp - w;
end
