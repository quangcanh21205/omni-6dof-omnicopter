%RUN_PHASE1_NO_TOOLBOX Phase 1 for the 360 mm frame without Control System Toolbox.
root = fileparts(mfilename('fullpath'));
addpath(root, fullfile(root, 'lib'), fullfile(root, 'models'));
P = params_omnicopter();
fprintf('B: rank %d, cond %.3f | hover thrusts [%s] N\n', P.Brank, cond(P.B), num2str(P.f0', '%.2f '));
[P, T] = tune_no_toolbox(P); disp(T);
fprintf('tau_max [N m]: %s\n', mat2str(P.ctrl.tau_max', 4));
fprintf('velocity P I D / m      : %s\n', mat2str([P.pid.vel.Kp P.pid.vel.Ki P.pid.vel.Kd]/P.m, 4));
fprintf('rate P I D / tau_max    : %s\n', mat2str([P.pid.rate.Kp P.pid.rate.Ki P.pid.rate.Kd]./P.ctrl.tau_max, 4));
assignin('base', 'P', P);
build_omnicopter_sim(fullfile(root, 'models'));
R = run_mil_tests(P, fullfile(root, 'results'));
save(fullfile(root, 'results', 'phase1_results.mat'), 'P', 'T', 'R');
fprintf('\nMIL: %d/%d scenarios passed.\n', sum([R.pass]), numel(R));
