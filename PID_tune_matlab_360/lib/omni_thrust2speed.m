function w = omni_thrust2speed(f, P)
%OMNI_THRUST2SPEED Signed rotor speed [rad/s] that produces thrust f [N].
%   Uses kT for forward and kT_neg for reversed rotation (asymmetric 3D
%   propeller), i.e. the inverse of omni_motor's thrust map.
%#codegen
w = zeros(size(f));
for i = 1:numel(f)
    if f(i) >= 0
        w(i) = sqrt(f(i) / P.motor.kT);
    else
        w(i) = -sqrt(-f(i) / P.motor.kT_neg);
    end
end
end
