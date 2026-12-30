function [wdot, f] = omni_motor(w_cmd, w, P)
%OMNI_MOTOR Reversible motor: first-order speed lag and thrust curve.
%   wdot = (w_cmd - w)/tau, f = kT*w^2 (forward) or -kT_neg*w^2 (reverse).
%#codegen
wdot = (w_cmd - w) / P.motor.tau;
f = zeros(size(w));
for i = 1:numel(w)
    if w(i) >= 0
        f(i) = P.motor.kT * w(i)^2;
    else
        f(i) = -P.motor.kT_neg * w(i)^2;
    end
end
% real propeller stronger/weaker than the controller's model (Tmax uncertainty study)
f = f * P.plant.kT_scale;
end
