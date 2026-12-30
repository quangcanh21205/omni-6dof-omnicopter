function R = run_mil_tests(P, resultsDir)
%RUN_MIL_TESTS Run the three MIL scenarios and evaluate them.
%   R = run_mil_tests(P, resultsDir) simulates omnicopter_6dof for each
%   scenario of omni_scenario, computes the metrics, checks them against
%   the Phase-1 acceptance criteria and saves one figure per scenario.
%
%   Acceptance criteria (proposed Phase-1 requirements)
%     S1  overshoot <= 10 %, 2 % settling <= 3 s, cross-axis <= 2 cm,
%         tilt <= 1 deg
%     S2  position deviation <= 5 cm while rotating to 90/180 deg,
%         attitude tracking error <= 5 deg
%     S3  position RMSE <= 5 cm, max error <= 15 cm,
%         attitude RMSE <= 2 deg

arguments
    P (1,1) struct
    resultsDir (1,:) char
end

mdl = 'omnicopter_6dof';
load_system(mdl);
R = struct('id', {}, 'name', {}, 'metrics', {}, 'pass', {}, 'checks', {});
names = {'S1 translation steps', 'S2 hold position, roll/pitch 90 deg + flip 180 deg', ...
    'S3 3D trajectory, tilt 30 deg, noise + wind + mismatch'};

for id = 1:3
    Pk = omni_scenario(P, id);
    assignin('base', 'P', Pk);
    out = sim(mdl);
    d = unpack(out);
    switch id
        case 1
            [m, chk] = evalS1(d);
        case 2
            [m, chk] = evalS2(d, Pk);
        case 3
            [m, chk] = evalS3(d);
    end
    m.thrustRange = [min(d.f_act, [], 'all') max(d.f_act, [], 'all')];
    m.satFraction = mean(d.sat);
    R(id).id = id;
    R(id).name = names{id};
    R(id).metrics = m;
    R(id).checks = chk;
    R(id).pass = all([chk.ok]);
    report(R(id));
    plotScenario(d, Pk, R(id), fullfile(resultsDir, sprintf('S%d.png', id)));
end
assignin('base', 'P', P);
end

%% ------------------------------------------------------------------ data
function d = unpack(out)
d.t     = out.x.Time;
X       = squeeze(out.x.Data);
if size(X, 1) ~= numel(d.t), X = X'; end
d.p     = X(:, 1:3);
d.q     = X(:, 7:10);
ref     = getData(out.ref, d.t);
d.p_ref = ref(:, 1:3);
d.q_ref = ref(:, 10:13);
d.f_cmd = getData(out.f_cmd, d.t);
d.f_act = getData(out.f_act, d.t);
d.sat   = getData(out.sat, d.t);
% True attitude error angle [deg] between body and reference
d.attErr = zeros(numel(d.t), 1);
for k = 1:numel(d.t)
    qe = omni_qmul([d.q(k, 1); -d.q(k, 2:4)'], d.q_ref(k, :)');
    d.attErr(k) = rad2deg(2*atan2(norm(qe(2:4)), abs(qe(1))));
end
end

function Y = getData(ts, t)
Y = squeeze(ts.Data);
if size(Y, 1) ~= numel(t), Y = Y'; end
end

%% ------------------------------------------------------------ evaluation
function [m, chk] = evalS1(d)
axisName = 'xyz';
tStep = [1 5 9];
m.overshoot = zeros(1, 3);
m.settling = zeros(1, 3);
m.riseTime = zeros(1, 3);
m.crossAxis = zeros(1, 3);
for i = 1:3
    w = d.t >= tStep(i) & d.t < tStep(i) + 4;
    t = d.t(w) - tStep(i);
    y = d.p(w, i);
    y0 = d.p_ref(find(w, 1) - 1, i);
    s = stepMetrics(y, t, y0);
    m.overshoot(i) = s.Overshoot;
    m.settling(i)  = s.SettlingTime;
    m.riseTime(i)  = s.RiseTime;
    other = setdiff(1:3, i);
    m.crossAxis(i) = max(abs(d.p(w, other) - d.p_ref(w, other)), [], 'all');
end
m.maxTilt = max(d.attErr);
chk = [check('overshoot x/y/z [%]', max(m.overshoot), 10), ...
       check('settling 2% x/y/z [s]', max(m.settling), 3), ...
       check('cross-axis error [m]', max(m.crossAxis), 0.02), ...
       check('max tilt [deg]', m.maxTilt, 1)];
for i = 1:3
    fprintf('   %c: rise %.2f s, overshoot %.1f %%, settling %.2f s, cross-axis %.1f mm\n', ...
        axisName(i), m.riseTime(i), m.overshoot(i), m.settling(i), 1e3*m.crossAxis(i));
end
end

function [m, chk] = evalS2(d, P)
e = vecnorm(d.p - P.p0', 2, 2);
m.maxPosDev = max(e);
m.maxAttErr = max(d.attErr);
m.rmsAttErr = rms(d.attErr);
seg = P.scn.att_seg(P.scn.att_seg(:, 1) < 1e8, :);
m.segPosDev = zeros(1, size(seg, 1));
for k = 1:size(seg, 1)
    w = d.t >= seg(k, 1) & d.t < seg(k, 2) + 2;
    m.segPosDev(k) = max(e(w));
end
fprintf('   max position deviation per manoeuvre [mm]: %s\n', ...
    num2str(1e3*m.segPosDev, '%.1f  '));
chk = [check('max position deviation [m]', m.maxPosDev, 0.05), ...
       check('max attitude error [deg]', m.maxAttErr, 5)];
end

function [m, chk] = evalS3(d)
w = d.t >= 4;
e = vecnorm(d.p(w, :) - d.p_ref(w, :), 2, 2);
m.rmsePos = rms(e);
m.maxPosErr = max(e);
m.rmseAtt = rms(d.attErr(w));
m.maxAttErr = max(d.attErr(w));
chk = [check('position RMSE [m]', m.rmsePos, 0.05), ...
       check('max position error [m]', m.maxPosErr, 0.15), ...
       check('attitude RMSE [deg]', m.rmseAtt, 2)];
end

function c = check(name, value, limit)
c = struct('name', name, 'value', value, 'limit', limit, 'ok', value <= limit);
end

function report(r)
fprintf('\n=== %s ===\n', r.name);
for c = r.checks
    flag = 'PASS';
    if ~c.ok, flag = 'FAIL'; end
    fprintf('   %-30s %9.4f  (limit %g)  %s\n', c.name, c.value, c.limit, flag);
end
fprintf('   thrust range [%.2f, %.2f] N, saturated %.2f %% of time\n', ...
    r.metrics.thrustRange, 100*r.metrics.satFraction);
end

%% ----------------------------------------------------------------- plots
function plotScenario(d, P, r, file)
fig = figure('Visible', 'off', 'Position', [100 100 1200 800]);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
status = 'PASS';
if ~r.pass, status = 'FAIL'; end
title(tl, sprintf('%s  [%s]', r.name, status), 'Interpreter', 'none');
c = lines(3);

ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
for i = 1:3
    plot(ax, d.t, d.p(:, i), 'Color', c(i, :), 'LineWidth', 1.3);
    plot(ax, d.t, d.p_ref(:, i), '--', 'Color', c(i, :));
end
ylabel(ax, 'position [m]'); xlabel(ax, 't [s]');
legend(ax, {'x', 'x_{ref}', 'y', 'y_{ref}', 'z', 'z_{ref}'}, 'Location', 'best');

ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
plot(ax, d.t, 1e3*(d.p - d.p_ref), 'LineWidth', 1.1);
ylabel(ax, 'position error [mm]'); xlabel(ax, 't [s]');
legend(ax, {'e_x', 'e_y', 'e_z'}, 'Location', 'best');

ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
refAng = zeros(numel(d.t), 1);
for k = 1:numel(d.t)
    refAng(k) = rad2deg(2*acos(min(abs(d.q_ref(k, 1)), 1)));
end
yyaxis(ax, 'left');
plot(ax, d.t, refAng, 'LineWidth', 1.2);
ylabel(ax, 'reference rotation from level [deg]');
yyaxis(ax, 'right');
plot(ax, d.t, d.attErr, 'LineWidth', 1.1);
ylabel(ax, 'attitude error [deg]'); xlabel(ax, 't [s]');

ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
plot(ax, d.t, d.f_act, 'LineWidth', 0.9);
yline(ax, [P.motor.Tmin P.motor.Tmax], 'k--');
ylabel(ax, 'rotor thrust [N]'); xlabel(ax, 't [s]');
title(ax, sprintf('8 rotors, limits [%.1f, %.1f] N', P.motor.Tmin, P.motor.Tmax));

exportgraphics(fig, file, 'Resolution', 120);
close(fig);
end

function s = stepMetrics(y, t, y0)
% Unit-step metrics (replaces stepinfo, which needs Control System Toolbox).
e = y - y0;
s.Overshoot = max(0, 100*(max(e) - 1));
k = find(abs(e - 1) > 0.02, 1, 'last');
if isempty(k), s.SettlingTime = 0;
elseif k == numel(t), s.SettlingTime = NaN;
else, s.SettlingTime = t(k+1); end
i1 = find(e >= 0.1, 1); i2 = find(e >= 0.9, 1);
if isempty(i2), s.RiseTime = NaN; else, s.RiseTime = t(i2) - t(i1); end
end
