function xdot = omni_dynamics(x, f, Fd_w, taud_b, P)
%OMNI_DYNAMICS 6-DoF rigid-body dynamics of the omnicopter (quaternion).
%   x      = [p; v; q; w]  position/velocity (world), quaternion body->world,
%            angular rate (body)
%   f      = 8 rotor thrusts [N] (signed)
%   Fd_w   = external force, world frame [N]
%   taud_b = external torque, body frame [N m]
%#codegen
v = x(4:6);
q = x(7:10);
w = x(11:13);

m = P.m * P.plant.m_scale;
J = P.J * P.plant.J_scale;

qn = q / max(norm(q), 1e-9);
R = omni_q2R(qn);
wrench = P.B * f;

pdot = v;
vdot = (R*wrench(1:3) + Fd_w - P.cd_lin*v) / m - [0; 0; P.g];
Om = [0    -w(1) -w(2) -w(3);
      w(1)  0     w(3) -w(2);
      w(2) -w(3)  0     w(1);
      w(3)  w(2) -w(1)  0   ];
qdot = 0.5*Om*q + P.q_stab*(1 - q'*q)*q;
wdot = J \ (wrench(4:6) + taud_b - cross(w, J*w));

xdot = [pdot; vdot; qdot; wdot];
end
