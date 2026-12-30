function [P, T] = tune_no_toolbox(P)
%TUNE_NO_TOOLBOX Cascade tuning without Control System Toolbox (no pidtune).
%   Same plant, discrete PIDF (Backward Euler), crossover and phase-margin
%   targets as tune_omnicopter_pid. pidtune picks the remaining degrees of
%   freedom by its own heuristic; here the controller shape (Ti, Td and N
%   relative to wc) is that of the stored Phase-1 gains and Kp gives
%   |L(wc)| = 1. P.tune.PM is a minimum: Td is raised only if PM is below it.
Ts = P.Ts; tau = P.motor.tau; nd = P.motor.delay_steps;
a = exp(-Ts/tau);
k = [P.m P.m P.m diag(P.J)'];
% Phase-1 ratios: [wc*Kp/Ki, N/wc, wc*Kd/Kp]
ratio = [8*9.03067222/12.73617107, 8.06925299/8, 8*0.19843573/9.03067222; ...
         25*0.47371354/1.65084922, 69.69832311/25, 25*0.01304216/0.47371354];
names = {'x';'y';'z';'roll';'pitch';'yaw'};
G = zeros(6, 10);
wg = logspace(-1, log10(0.98*pi/Ts), 2e5);
for i = 1:6
    if i <= 3, wc = P.tune.wc_vel;  wo = P.tune.wc_pos; r = ratio(1, :);
    else,      wc = P.tune.wc_rate; wo = P.tune.wc_att; r = ratio(2, :);
    end
    plant = @(z) z.^(-nd) .* (Ts./(z-1) - tau*(1-a)./(z-a)) / k(i);
    N = r(2)*wc; Ti = r(1)/wc;
    % C = Kp * (1 + (1/Ti)*I + Td*D)
    I = @(z) Ts*z./(z-1);
    D = @(z) 1 ./ (1/N + I(z));
    shape = @(z, Td) 1 + I(z)/Ti + Td*D(z);
    zc = exp(1j*wc*Ts);
    want = wrapToPiLocal(-pi + deg2rad(P.tune.PM) - angle(plant(zc)));
    Td = r(3)/wc;
    short = @(x) wrapToPiLocal(angle(shape(zc, x)) - want);   % < 0: PM too low
    if short(Td) < 0, Td = fzero(short, [Td, 5/wc]); end
    Kp = 1 / abs(plant(zc)*shape(zc, Td));
    L = @(z) Kp*shape(z, Td).*plant(z);
    Tcl = @(z) L(z)./(1+L(z)) .* Ts./(z-1);
    Ko = 1 / abs(Tcl(exp(1j*wo*Ts)));
    [pm, gm, wcm] = margins(L(exp(1j*wg*Ts)), wg);
    [pmo, gmo] = margins(Ko*Tcl(exp(1j*wg*Ts)), wg);
    G(i, :) = [Kp, Kp/Ti, Kp*Td, N, wcm, pm, gm, Ko, pmo, gmo];
end
P.pid.vel.Kp = G(1:3,1);  P.pid.vel.Ki = G(1:3,2);
P.pid.vel.Kd = G(1:3,3);  P.pid.vel.N  = G(1:3,4);
P.pid.rate.Kp = G(4:6,1); P.pid.rate.Ki = G(4:6,2);
P.pid.rate.Kd = G(4:6,3); P.pid.rate.N  = G(4:6,4);
P.ctrl.Kp_pos = G(1:3,8); P.ctrl.Kp_att = G(4:6,8);
T = [table(names, 'VariableNames', {'Channel'}), array2table(G, 'VariableNames', ...
    {'Kp','Ki','Kd','N','wc_rad_s','PM_deg','GM_dB','Kp_outer','PMouter_deg','GMouter_dB'})];
end

function [pm, gm, wc] = margins(L, w)
m = abs(L); ph = unwrap(angle(L));
ph = ph - 2*pi*round((ph(1) + pi)/(2*pi));          % start near -180..-90 deg
i = find(m(1:end-1) >= 1 & m(2:end) < 1);
[pmr, j] = min(pi + ph(i)); pm = rad2deg(pmr); wc = w(i(j));
g = find(ph(1:end-1) > -pi & ph(2:end) <= -pi);
gm = min(-20*log10(m(g))); if isempty(gm), gm = inf; end
end

function x = wrapToPiLocal(x)
x = mod(x + pi, 2*pi) - pi;
end
