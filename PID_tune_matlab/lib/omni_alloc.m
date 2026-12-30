function [f_cmd, wrench, sat] = omni_alloc(F_pid, tau_pid, a_ref, xm, P)
%OMNI_ALLOC Wrench generation and control allocation.
%   F_w   = F_pid + m*(a_ref + g*e3)      world force (gravity compensated)
%   F_b   = R' * F_w                      projected into the body frame
%   tau_b = tau_pid + w x (J*w)           gyroscopic compensation
%   f     = B^+ [F_b; tau_b], clipped to [Tmin, Tmax]
%   sat = 1 when at least one rotor command was clipped.
%#codegen
q = xm(7:10) / norm(xm(7:10));
w = xm(11:13);
R = omni_q2R(q);

F_w = F_pid + P.m*(a_ref + [0; 0; P.g]);
wrench = [R' * F_w; tau_pid + cross(w, P.J*w)];
f = P.Bpinv * wrench;
sat = double(any(f > P.motor.Tmax) || any(f < P.motor.Tmin));
f_cmd = min(max(f, P.motor.Tmin), P.motor.Tmax);
end
