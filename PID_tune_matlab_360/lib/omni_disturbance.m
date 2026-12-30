function [Fd_w, taud_b] = omni_disturbance(t, P)
%OMNI_DISTURBANCE Wind force (world) and torque (body): step + gust.
%#codegen
Fd_w = zeros(3, 1);
taud_b = zeros(3, 1);
if P.dist.enable > 0 && t >= P.dist.t_on
    Fd_w = P.dist.F_step + P.dist.F_gust .* sin(2*pi*P.dist.f_gust*t + [0; 2.1; 4.2]);
    taud_b = P.dist.tau_step;
end
end
