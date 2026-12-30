function [F_b, tau_b] = omni_ctrl_codegen(p_ref, v_ref, a_ref, q_ref, w_ref, xm)
%OMNI_CTRL_CODEGEN Standalone 6-DoF cascade controller (codegen-ready).
%   Faithful port of the Phase-1 cascade (omni_ctrl_outer + Discrete PID banks
%   + wrench generation from omni_alloc), WITHOUT the B^+ allocation (PX4 does
%   that). All I/O in the Phase-1 ENU/FLU frame.
%
%   Inputs : p_ref,v_ref,a_ref (3), q_ref (4), w_ref (3), xm (13)=[p;v;q;w]
%   Outputs: F_b (3) [N], tau_b (3) [N.m]  (body frame)
%
%   PID = parallel, Backward-Euler integrator + Backward-Euler filtered
%   derivative (filter coeff N), clamping anti-windup — matching the Simulink
%   "Discrete PID Controller" blocks of build_omnicopter_sim.m.
%#codegen
Ts = 1/200;                 % must equal the model fixed-step
m  = 1.20; g = 9.81; J = diag([0.0200 0.0200 0.0230]);

% ---- Phase-1 tuned gains (results/phase1_results.mat) ----
Kp_pos = [1.76762683;1.76762683;1.76762683];
Kp_att = [5.33039387;5.33039387;5.33039387];
v_max  = 2.0; w_max = 6.0;
vKp=[9.03067222;9.03067222;9.03067222]; vKi=[12.73617107;12.73617107;12.73617107];
vKd=[0.19843573;0.19843573;0.19843573];  vN=[8.06925299;8.06925299;8.06925299];
vUmax=[7.2;7.2;7.2];
rKp=[0.47371354;0.47371354;0.54477057]; rKi=[1.65084922;1.65084922;1.8984766];
rKd=[0.01304216;0.01304216;0.01499848]; rN=[69.69832311;69.69832311;69.69832311];
rUmax=[2.29645215;2.60543932;2.69966317];

% ---- persistent PID states (per axis) ----
persistent vI vD vE rI rD rE init
if isempty(init)
    vI=zeros(3,1); vD=zeros(3,1); vE=zeros(3,1);
    rI=zeros(3,1); rD=zeros(3,1); rE=zeros(3,1); init=true;
end

p = xm(1:3); v = xm(4:6); q = xm(7:10)/norm(xm(7:10)); w = xm(11:13);

% ----- outer P loops (reuse Phase-1 structure) -----
v_sp = Kp_pos .* (p_ref - p);
nv = norm(v_sp); if nv > v_max, v_sp = v_sp*(v_max/nv); end
ev = v_sp + v_ref - v;

qe = qmul([q(1); -q(2:4)], q_ref);
if qe(1) < 0, qe = -qe; end
e_att = 2*qe(2:4);
w_sp = Kp_att .* e_att + q2R(qe)*w_ref;
nw = norm(w_sp); if nw > w_max, w_sp = w_sp*(w_max/nw); end
ew = w_sp - w;

% ----- inner Discrete PID banks (Backward Euler) -----
[F_pid, vI, vD, vE] = pid_be(ev, vKp,vKi,vKd,vN,vUmax,Ts, vI,vD,vE);
[tau_pid, rI, rD, rE] = pid_be(ew, rKp,rKi,rKd,rN,rUmax,Ts, rI,rD,rE);

% ----- wrench generation (omni_alloc.m:13-14, no B^+) -----
R = q2R(q);
F_w = F_pid + m*(a_ref + [0;0;g]);
F_b = R.' * F_w;
tau_b = tau_pid + cross(w, J*w);
end

function [u, I, D, Eprev] = pid_be(e, Kp,Ki,Kd,N,Umax,Ts, I,D,Eprev)
%#codegen
% Backward-Euler integrator + Backward-Euler filtered derivative, clamp AW.
D = (Kd.*N.*(e - Eprev) + D) ./ (1 + N*Ts);
Eprev = e;
I_try = I + Ki.*e.*Ts;
u_un = Kp.*e + I_try + D;
% freeze integrator on axes that saturate while pushing further out
sat = abs(u_un) >= Umax;
push = sign(u_un) == sign(e);
hold = sat & push;
I = I_try; I(hold) = I(hold) - Ki(hold).*e(hold).*Ts;  % undo on held axes
u = Kp.*e + I + D;
u = min(max(u, -Umax), Umax);
end

function r = qmul(a, b)
%#codegen
r = [a(1)*b(1)-a(2)*b(2)-a(3)*b(3)-a(4)*b(4);
     a(1)*b(2)+a(2)*b(1)+a(3)*b(4)-a(4)*b(3);
     a(1)*b(3)-a(2)*b(4)+a(3)*b(1)+a(4)*b(2);
     a(1)*b(4)+a(2)*b(3)-a(3)*b(2)+a(4)*b(1)];
end

function R = q2R(q)
%#codegen
q = q/norm(q); w=q(1); x=q(2); y=q(3); z=q(4);
R = [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y);
     2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x);
     2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)];
end
