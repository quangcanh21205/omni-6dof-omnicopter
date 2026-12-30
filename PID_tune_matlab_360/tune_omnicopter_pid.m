function [P, T] = tune_omnicopter_pid(P, resultsDir)
%TUNE_OMNICOPTER_PID Linearise around hover and tune the cascade with pidtune.
%   [P, T] = tune_omnicopter_pid(P, resultsDir) fills P.pid.vel, P.pid.rate,
%   P.ctrl.Kp_pos and P.ctrl.Kp_att and returns a table T of gains and
%   loop margins. Plots are saved in resultsDir when it is given.
%
%   Steps
%   1. Numerical linearisation of omni_dynamics at hover with the world-
%      frame wrench input u = [F_w; tau_b] (f = B^+ [R'F_w; tau_b]). This
%      shows the 6 channels are decoupled: x,y,z -> 1/(m s^2),
%      roll/pitch/yaw -> 1/(J_ii s^2).
%   2. Inner loops (velocity, body rate): plant per channel
%         G(s) = e^(-Td s) / ((tau_m s + 1) * k s),  k = m or J_ii
%      discretised with ZOH at Ts; discrete PIDF (Backward Euler, same
%      as the Simulink Discrete PID Controller blocks) via pidtune.
%   3. Outer loops (position, attitude): P gain via pidtune on the closed
%      inner loop followed by an integrator.

arguments
    P (1,1) struct
    resultsDir (1,:) char = ''
end

%% 1) Linearisation around hover
[A, Bu] = linearizeHover(P);
Cpos = [eye(3) zeros(3, 9)];
Catt = [zeros(3, 6) eye(3) zeros(3, 3)];
Bacc = Bu([4:6 10:12], :);            % accelerations per unit wrench
expected = blkdiag(eye(3)/P.m, inv(P.J));
coupling = norm(Bacc - diag(diag(Bacc))) / norm(diag(Bacc));
fprintf('\n=== Linearisation at hover (world-frame wrench input) ===\n');
fprintf('rank(B) = %d,  cond(B) = %.3f\n', P.Brank, cond(P.B));
fprintf('Input matrix (accelerations per unit wrench):\n');
disp(round(Bacc, 4));
fprintf('Max deviation from diag(1/m, 1/J): %.2e,  off-diagonal coupling: %.2e\n', ...
    max(abs(Bacc - expected), [], 'all'), coupling);
fprintf('Coupling attitude->translation in A: %.2e (gravity term removed by R''*F_w)\n', ...
    norm(A(4:6, 7:9)));
Gfull = ss(A, Bu, [Cpos; Catt], 0);
for i = 1:6
    Gi = zpk(minreal(Gfull(i, i), 1e-3, false));
    pz = @(v) num2str(round(real(v'), 3), '%.3g ');
    fprintf('G_%d%d(s): gain %.4f, poles [%s], zeros [%s]\n', i, i, Gi.K, ...
        pz(Gi.P{1}), pz(Gi.Z{1}));
end

%% 2) Inner loops
s = tf('s');
Ts = P.Ts;
Td = P.motor.delay_steps * Ts;
act = 1 / (P.motor.tau*s + 1);
act.InputDelay = Td;
C0 = pid(1, 1, 1, 10*Ts, Ts, 'IFormula', 'BackwardEuler', 'DFormula', 'BackwardEuler');
opt = pidtuneOptions('PhaseMargin', P.tune.PM, 'DesignFocus', 'balanced');
zInt = ss(c2d(1/s, Ts, 'zoh'));           % discrete integrator for outer loops

k = [P.m P.m P.m diag(P.J)'];
names = {'x', 'y', 'z', 'roll(p)', 'pitch(q)', 'yaw(r)'};
loop  = {'vel', 'vel', 'vel', 'rate', 'rate', 'rate'};
Kp = zeros(6,1); Ki = Kp; Kd = Kp; N = Kp; PM = Kp; GM = Kp; Wc = Kp;
Kout = Kp; PMout = Kp; OSout = Kp; TsOut = Kp;
Tin = cell(6, 1);
for i = 1:6
    G = ss(c2d(act / (k(i)*s), Ts, 'zoh'));
    if i <= 3
        wc = P.tune.wc_vel;  wcOut = P.tune.wc_pos;
    else
        wc = P.tune.wc_rate; wcOut = P.tune.wc_att;
    end
    C = pidtune(G, C0, wc, opt);
    % pidtune may return an unfiltered D term; cap N for real gyro noise.
    Nmax = P.tune.Nmax_vel; if i > 3, Nmax = P.tune.Nmax_rate; end
    C.Tf = max(C.Tf, 1/Nmax);
    L = C*G;
    [gm, pm, ~, wcp] = margin(L);
    Kp(i) = C.Kp; Ki(i) = C.Ki; Kd(i) = C.Kd; N(i) = 1/C.Tf;
    PM(i) = pm; GM(i) = 20*log10(gm); Wc(i) = wcp;
    Tin{i} = feedback(L, 1);

    % Outer P loop on (closed inner loop) * integrator
    Co = pidtune(Tin{i}*zInt, 'P', wcOut, pidtuneOptions('PhaseMargin', 70));
    Kout(i) = Co.Kp;
    [~, pmo] = margin(Co*Tin{i}*zInt);
    PMout(i) = pmo;
    si = stepinfo(feedback(Co*Tin{i}*zInt, 1));
    OSout(i) = si.Overshoot;
    TsOut(i) = si.SettlingTime;
end

P.pid.vel.Kp  = Kp(1:3);  P.pid.vel.Ki  = Ki(1:3);
P.pid.vel.Kd  = Kd(1:3);  P.pid.vel.N   = N(1:3);
P.pid.rate.Kp = Kp(4:6);  P.pid.rate.Ki = Ki(4:6);
P.pid.rate.Kd = Kd(4:6);  P.pid.rate.N  = N(4:6);
P.ctrl.Kp_pos = Kout(1:3);
P.ctrl.Kp_att = Kout(4:6);

T = table(names', loop', Kp, Ki, Kd, N, Wc, PM, GM, Kout, PMout, OSout, TsOut, ...
    'VariableNames', {'Channel', 'InnerLoop', 'Kp', 'Ki', 'Kd', 'N', ...
    'wc_rad_s', 'PM_deg', 'GM_dB', 'Kp_outer', 'PMouter_deg', 'OSouter_pct', 'TsOuter_s'});
fprintf('\n=== Tuned gains (inner PIDF: Backward Euler, Ts = %.4f s) ===\n', Ts);
disp(T);

%% Plots
if ~isempty(resultsDir)
    fig = figure('Visible', 'off', 'Position', [100 100 1100 700]);
    tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact');
    title(tl, 'Omnicopter cascade tuning (discrete, motor lag + delay)');
    nexttile(tl); hold on; grid on;
    for i = [1 3]
        step(Tin{i}, 1);
    end
    title('Inner velocity loop step'); legend(names([1 3]), 'Location', 'southeast');
    nexttile(tl); hold on; grid on;
    for i = 4:6
        step(Tin{i}, 0.5);
    end
    title('Inner rate loop step'); legend(names(4:6), 'Location', 'southeast');
    nexttile(tl); hold on; grid on;
    step(feedback(Kout(1)*Tin{1}*zInt, 1), 4);
    step(feedback(Kout(4)*Tin{4}*zInt, 1), 4);
    title('Outer loops (position x, attitude roll)'); legend('x', 'roll', 'Location', 'southeast');
    nexttile(tl);
    margin(ss(c2d(act/(k(4)*s), Ts, 'zoh')) * pid(Kp(4), Ki(4), Kd(4), 1/N(4), Ts, ...
        'IFormula', 'BackwardEuler', 'DFormula', 'BackwardEuler'));
    grid on; title('Open loop, roll rate');
    exportgraphics(fig, fullfile(resultsDir, 'tuning.png'), 'Resolution', 130);
    close(fig);
end
end

function [A, Bu] = linearizeHover(P)
% Jacobians of the 12-state error model dx = [dp; dv; dtheta; dw] with
% input u = [F_w; tau_b] (world force, body torque), at level hover.
x0 = P.x0;
u0 = [0; 0; P.m*P.g; 0; 0; 0];
f = @(dx, u) errDyn(dx, u, x0, P);
h = 1e-6;
A = zeros(12); Bu = zeros(12, 6);
for j = 1:12
    e = zeros(12, 1); e(j) = h;
    A(:, j) = (f(e, u0) - f(-e, u0)) / (2*h);
end
for j = 1:6
    e = zeros(6, 1); e(j) = h;
    Bu(:, j) = (f(zeros(12, 1), u0 + e) - f(zeros(12, 1), u0 - e)) / (2*h);
end
end

function dxd = errDyn(dx, u, x0, P)
% Map the error state to the full state, evaluate the dynamics with the
% controller's force projection f = B^+ [R'F_w; tau], map back.
dq = [1; dx(7:9)/2];
q = omni_qmul(x0(7:10), dq / norm(dq));
x = [x0(1:3) + dx(1:3); x0(4:6) + dx(4:6); q; x0(11:13) + dx(10:12)];
R = omni_q2R(q);
f = P.Bpinv * [R'*u(1:3); u(4:6)];
xd = omni_dynamics(x, f, zeros(3, 1), zeros(3, 1), P);
% theta_dot ~= 2*vec(q0^* (x) q_dot) for small errors
qdv = omni_qmul([x0(7); -x0(8:10)], xd(7:10));
dxd = [xd(1:3); xd(4:6); 2*qdv(2:4); xd(11:13)];
end
