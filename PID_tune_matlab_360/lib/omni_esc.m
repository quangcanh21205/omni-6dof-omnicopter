function w_cmd = omni_esc(f_cmd, w_meas, P)
%OMNI_ESC 3D ESC model: thrust command [N] -> rotor speed command [rad/s].
%   Saturates the thrust to [Tmin, Tmax] and converts it to a speed
%   command, then applies the bidirectional dead band: a 3D ESC cannot
%   hold a rotor slower than w_min, so |w_cmd| < w_min becomes 0.
%
%   Thrust linearisation (P.motor.lin_comp = 1) uses the measured rotor
%   speed w_meas (bidirectional DShot RPM telemetry):
%       w_cmd = w + (f_cmd - f(w)) / (df/dw),  df/dw = 2*kT*|w|
%   so that the thrust itself follows a first-order lag with time
%   constant tau. Without it the speed follows the lag and the thrust
%   f = kT*w*|w| responds differently on every rotor (operating-point
%   dependent), which produces parasitic torques during force transients.
%#codegen
f = min(max(f_cmd, P.motor.Tmin), P.motor.Tmax);
if P.motor.lin_comp > 0
    w_cmd = zeros(size(f));
    for i = 1:numel(f)
        w = w_meas(i);
        if w >= 0
            kT = P.motor.kT;
            fw = kT*w^2;
        else
            kT = P.motor.kT_neg;
            fw = -kT*w^2;
        end
        slope = 2*kT*max(abs(w), P.motor.w_min);
        w_cmd(i) = w + (f(i) - fw)/slope;
    end
    w_cmd = min(max(w_cmd, -P.motor.w_max), P.motor.w_max);
else
    w_cmd = omni_thrust2speed(f, P);
end
w_cmd(abs(w_cmd) < P.motor.w_min) = 0;
end
