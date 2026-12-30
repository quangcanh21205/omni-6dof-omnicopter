function mdl = build_omnicopter_sim(modelsDir)
%BUILD_OMNICOPTER_SIM Create the MIL Simulink model omnicopter_6dof.slx.
%   mdl = build_omnicopter_sim(modelsDir) builds the model from scratch.
%   Every block reads its parameters from the workspace struct P (see
%   params_omnicopter / tune_omnicopter_pid), so gains and scenarios can be
%   changed without rebuilding.
%
%   Signal flow
%     Digital Clock -> RefGen -> CtrlOuter (P loops) -> PID_vel / PID_rate
%     (one scalar Discrete PID per channel x,y,z / p,q,r: Backward Euler,
%     derivative filter N, clamping anti-windup) -> Alloc (gravity comp.,
%     R', B^+, clip) -> ESC delay -> ESC (thrust->speed with RPM-telemetry
%     thrust linearisation, dead band) -> Motor (speed lag, asymmetric
%     thrust curve) ->
%     Dynamics (6-DoF quaternion) -> Integrator -> ZOH + noise -> Sensor

arguments
    modelsDir (1,:) char
end

mdl = 'omnicopter_6dof';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
slxFile = fullfile(modelsDir, [mdl '.slx']);
if isfile(slxFile)
    delete(slxFile);
end
new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
    'FixedStep', 'P.dt_sim', 'StopTime', 'P.scn.Tend', ...
    'SaveOutput', 'off', 'SaveTime', 'off', 'SaveState', 'off', ...
    'SignalLogging', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'UnconnectedOutputMsg', 'none', 'UnconnectedInputMsg', 'error');

%% Reference and disturbance sources
add_block('simulink/Sources/Digital Clock', [mdl '/DigitalClock'], ...
    'SampleTime', 'P.Ts');
addFcn(mdl, 'RefGen', { ...
    'function [p_ref, v_ref, a_ref, q_ref, w_ref] = RefGen(t, P)'
    '[p_ref, v_ref, a_ref, q_ref, w_ref] = omni_refgen(t, P);'});
add_block('simulink/Sources/Clock', [mdl '/Clock']);
addFcn(mdl, 'Disturbance', { ...
    'function [Fd_w, taud_b] = Disturbance(t, P)'
    '[Fd_w, taud_b] = omni_disturbance(t, P);'});

%% Sensors
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/ZOH'], 'SampleTime', 'P.Ts');
add_block('simulink/Sources/Random Number', [mdl '/Noise'], ...
    'Mean', 'zeros(12,1)', 'Variance', 'ones(12,1)', ...
    'Seed', 'P.noise.seed + (1:12)''', 'SampleTime', 'P.Ts');
addFcn(mdl, 'Sensor', { ...
    'function xm = Sensor(x, n, P)'
    'xm = omni_sensor(x, n, P);'});

%% Controller
addFcn(mdl, 'CtrlOuter', { ...
    'function [ev, ew, e_att] = CtrlOuter(p_ref, v_ref, q_ref, w_ref, xm, P)'
    '[ev, ew, e_att] = omni_ctrl_outer(p_ref, v_ref, q_ref, w_ref, xm, P);'});
addPidBank(mdl, 'PID_vel', 'P.pid.vel', {'x', 'y', 'z'});
addPidBank(mdl, 'PID_rate', 'P.pid.rate', {'p', 'q', 'r'});
addFcn(mdl, 'Alloc', { ...
    'function [f_cmd, wrench, sat] = Alloc(F_pid, tau_pid, a_ref, xm, P)'
    '[f_cmd, wrench, sat] = omni_alloc(F_pid, tau_pid, a_ref, xm, P);'});

%% Actuators: ESC delay, 3D ESC, reversible motors
add_block('simulink/Discrete/Delay', [mdl '/ESC_Delay'], ...
    'DelayLength', 'P.motor.delay_steps', 'InitialCondition', 'repmat(P.f0, 1, 1, P.motor.delay_steps)', ...
    'SampleTime', 'P.Ts');
addFcn(mdl, 'ESC', { ...
    'function w_cmd = ESC(f_cmd, w_meas, P)'
    'w_cmd = omni_esc(f_cmd, w_meas, P);'});
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/RPM_Telemetry'], 'SampleTime', 'P.Ts');
addFcn(mdl, 'Motor', { ...
    'function [wdot, f] = Motor(w_cmd, w, P)'
    '[wdot, f] = omni_motor(w_cmd, w, P);'});
add_block('simulink/Continuous/Integrator', [mdl '/RotorSpeed'], ...
    'InitialCondition', 'P.motor.w0');

%% Plant
addFcn(mdl, 'Dynamics', { ...
    'function xdot = Dynamics(x, f, Fd_w, taud_b, P)'
    'xdot = omni_dynamics(x, f, Fd_w, taud_b, P);'});
add_block('simulink/Continuous/Integrator', [mdl '/State'], ...
    'InitialCondition', 'P.x0');

%% Logging
add_block('simulink/Signal Routing/Mux', [mdl '/RefMux'], 'Inputs', '5');
logs = {'x', 'ref', 'f_cmd', 'f_act', 'sat', 'e_att', 'w_rotor'};
for i = 1:numel(logs)
    add_block('simulink/Sinks/To Workspace', [mdl '/log_' logs{i}], ...
        'VariableName', logs{i}, 'SaveFormat', 'Timeseries', ...
        'SampleTime', 'P.Ts_log');
end

%% Wiring
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
L('DigitalClock/1', 'RefGen/1');
L('Clock/1', 'Disturbance/1');
L('RefGen/1', 'CtrlOuter/1');
L('RefGen/2', 'CtrlOuter/2');
L('RefGen/4', 'CtrlOuter/3');
L('RefGen/5', 'CtrlOuter/4');
L('RefGen/3', 'Alloc/3');
L('State/1', 'ZOH/1');
L('ZOH/1', 'Sensor/1');
L('Noise/1', 'Sensor/2');
L('Sensor/1', 'CtrlOuter/5');
L('Sensor/1', 'Alloc/4');
L('CtrlOuter/1', 'PID_vel/1');
L('CtrlOuter/2', 'PID_rate/1');
L('PID_vel/1', 'Alloc/1');
L('PID_rate/1', 'Alloc/2');
L('Alloc/1', 'ESC_Delay/1');
L('ESC_Delay/1', 'ESC/1');
L('ESC/1', 'Motor/1');
L('RotorSpeed/1', 'Motor/2');
L('RotorSpeed/1', 'RPM_Telemetry/1');
L('RPM_Telemetry/1', 'ESC/2');
L('Motor/1', 'RotorSpeed/1');
L('Motor/2', 'Dynamics/2');
L('State/1', 'Dynamics/1');
L('Disturbance/1', 'Dynamics/3');
L('Disturbance/2', 'Dynamics/4');
L('Dynamics/1', 'State/1');
for i = 1:5
    L(sprintf('RefGen/%d', i), sprintf('RefMux/%d', i));
end
L('State/1', 'log_x/1');
L('RefMux/1', 'log_ref/1');
L('Alloc/1', 'log_f_cmd/1');
L('Motor/2', 'log_f_act/1');
L('Alloc/3', 'log_sat/1');
L('CtrlOuter/3', 'log_e_att/1');
L('RotorSpeed/1', 'log_w_rotor/1');

Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl, slxFile);
fprintf('Model saved: %s\n', slxFile);
end

function addFcn(mdl, name, codeLines)
% MATLAB Function block whose argument P is a (tunable) parameter.
blk = [mdl '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk);
cfg = get_param(blk, 'MATLABFunctionConfiguration');
cfg.FunctionScript = strjoin(codeLines, newline);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
data = chart.find('-isa', 'Stateflow.Data', 'Name', 'P');
data.Scope = 'Parameter';
end

function addPidBank(mdl, name, prefix, axes)
% Subsystem with one scalar discrete PIDF per channel (derivative filter
% N, clamping anti-windup). Scalar blocks are used on purpose: in R2025a
% the Discrete PID Controller block with vector gains and a Backward Euler
% filter does not reproduce pid() (its output diverges), and one block per
% channel can also be opened directly in the PID Tuner app.
sub = [mdl '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', sub);
delete_line(sub, 'In1/1', 'Out1/1');
set_param([sub '/In1'], 'Name', 'e');
set_param([sub '/Out1'], 'Name', 'u');
add_block('simulink/Signal Routing/Demux', [sub '/Demux'], 'Outputs', '3');
add_block('simulink/Signal Routing/Mux', [sub '/Mux'], 'Inputs', '3');
add_line(sub, 'e/1', 'Demux/1');
add_line(sub, 'Mux/1', 'u/1');
for i = 1:3
    blk = [sub '/PID_' axes{i}];
    idx = sprintf('(%d)', i);
    add_block('simulink/Discrete/Discrete PID Controller', blk);
    set_param(blk, 'Controller', 'PID', 'Form', 'Parallel', ...
        'P', [prefix '.Kp' idx], 'I', [prefix '.Ki' idx], ...
        'D', [prefix '.Kd' idx], 'N', [prefix '.N' idx], 'SampleTime', 'P.Ts', ...
        'IntegratorMethod', 'Backward Euler', 'FilterMethod', 'Backward Euler', ...
        'LimitOutput', 'on', 'UpperSaturationLimit', [prefix '.u_max' idx], ...
        'LowerSaturationLimit', ['-' prefix '.u_max' idx], ...
        'AntiWindupMode', 'clamping');
    add_line(sub, sprintf('Demux/%d', i), ['PID_' axes{i} '/1']);
    add_line(sub, ['PID_' axes{i} '/1'], sprintf('Mux/%d', i));
end
Simulink.BlockDiagram.arrangeSystem(sub);
end
