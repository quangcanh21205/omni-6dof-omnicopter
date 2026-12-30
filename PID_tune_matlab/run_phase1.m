%RUN_PHASE1 Omnicopter 6-DoF, Phase 1 (MIL): parameters -> tuning ->
%   Simulink model -> test scenarios. Run from any folder:
%       run('D:\Omnidrone\run_phase1.m')
%   Outputs: models\omnicopter_6dof.slx, results\*.png,
%            results\phase1_results.mat (P, gain table T, test results R)

root = fileparts(mfilename('fullpath'));
resultsDir = fullfile(root, 'results');
modelsDir = fullfile(root, 'models');
if ~isfolder(resultsDir), mkdir(resultsDir); end
if ~isfolder(modelsDir), mkdir(modelsDir); end
addpath(root, fullfile(root, 'lib'), modelsDir);

% Step 1: parameters, allocation matrix
P = params_omnicopter();
fprintf('B: rank %d, cond %.3f | thrust limits [%.2f, %.2f] N | hover thrusts [%s] N\n', ...
    P.Brank, cond(P.B), P.motor.Tmin, P.motor.Tmax, num2str(P.f0', '%.2f '));

% Step 3: linearisation + PID tuning
[P, T] = tune_omnicopter_pid(P, resultsDir);

% Step 2: Simulink model
assignin('base', 'P', P);
build_omnicopter_sim(modelsDir);

% Step 4: MIL scenarios
R = run_mil_tests(P, resultsDir);
save(fullfile(resultsDir, 'phase1_results.mat'), 'P', 'T', 'R');
fprintf('\nPhase 1 MIL: %d/%d scenarios passed.\n', sum([R.pass]), numel(R));
