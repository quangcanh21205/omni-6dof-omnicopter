function P = params_omnicopter()
%PARAMS_OMNICOPTER Parameters of the 8-rotor omnidirectional multicopter.
%   P = params_omnicopter() returns a struct (numeric fields only, so it
%   can be passed as a parameter to MATLAB Function blocks) with the rigid
%   body, frame geometry, reversible-motor model, allocation matrix,
%   controller limits and simulation settings.
%
%   Conventions
%     World frame W : z up, gravity = -g*e3.
%     Body frame  B : origin at the CoG, axes along the cube edges.
%     Quaternion  q : [qw qx qy qz]', Hamilton, maps body -> world.
%     Wrench      w : [F_b; tau_b] (body frame) = B * f, f = rotor thrusts
%                     [N] (signed: negative = reversed rotor).

%% Timing
P.Ts     = 1/400;   % controller / ESC update period [s]
P.dt_sim = 5e-4;    % fixed-step solver (ode4) [s]
P.Ts_log = 0.01;    % logging period [s]

%% Rigid body (nominal values used by the controller)
P.g      = 9.81;
P.m      = 1.20;                          % [kg]
P.J      = diag([0.0200 0.0200 0.0230]);  % [kg m^2]
P.cd_lin = 0.05;                          % linear aero drag [N/(m/s)]
P.q_stab = 1.0;                           % quaternion norm stabilisation

% Plant mismatch (set per scenario; 1 = plant equals nominal model)
P.plant.m_scale = 1.0;
P.plant.J_scale = 1.0;

%% Frame: 30 x 30 x 30 cm cube, one rotor on each vertex
P.frame.half = 0.15;                      % half edge [m]
S = [ 1 -1 -1  1  1 -1 -1  1;
      1  1 -1 -1  1  1 -1 -1;
      1  1  1  1 -1 -1 -1 -1];
P.rotor.pos  = P.frame.half * S;          % 3x8 rotor positions [m]
P.rotor.spin = prod(S, 1);                % +1 CCW / -1 CW (seen from thrust side)

% Thrust axes from design_rotor_axes(P.rotor.pos, P.rotor.spin, 0.016):
% every axis is perpendicular to its cube diagonal and the normalised
% allocation matrix is isotropic (condition number 1.002).
P.rotor.axis = [ 0.025106  0.694220 -0.719325;
                -0.816111 -0.429798 -0.386313;
                 0.816110 -0.429798  0.386313;
                -0.025106  0.694219  0.719325;
                -0.025106 -0.694219 -0.719325;
                -0.816111 -0.429798  0.386313;
                 0.816110 -0.429798 -0.386313;
                 0.025106 -0.694220  0.719325]';
P.rotor.axis = P.rotor.axis ./ vecnorm(P.rotor.axis);

%% Reversible motor + 3D ESC (5" 3D propeller, 4S)
P.motor.kT     = 9.6e-7;   % thrust coeff, forward [N/(rad/s)^2]
P.motor.kT_neg = 0.9 * P.motor.kT;  % reversed rotation is less efficient
P.motor.kappa  = 0.016;    % drag torque / thrust [m]
P.motor.w_max  = 2500;     % max rotor speed [rad/s]
P.motor.w_min  = 300;      % 3D ESC dead band: |w_cmd| < w_min -> stop
P.motor.tau    = 0.030;    % rotor speed time constant [s]
P.motor.delay_steps = 2;   % ESC/communication delay [samples of Ts]
P.motor.lin_comp = 1;      % 1: thrust linearisation with RPM telemetry (omni_esc)
P.motor.Tmax   =  P.motor.kT     * P.motor.w_max^2;   % [N]
P.motor.Tmin   = -P.motor.kT_neg * P.motor.w_max^2;   % [N]

%% Allocation matrix B (6x8) and its pseudo-inverse
U = P.rotor.axis;
P.B     = [U; cross(P.rotor.pos, U, 1) - P.motor.kappa * (P.rotor.spin .* U)];
P.Bpinv = pinv(P.B);
P.Brank = rank(P.B);

%% Hover trim (level attitude)
P.f0 = P.Bpinv * [0; 0; P.m*P.g; 0; 0; 0];
P.motor.w0 = omni_thrust2speed(P.f0, P);

%% Controller structure / limits (PX4-like cascade, gains set by tuning)
P.ctrl.v_max = 2.0;        % velocity set-point limit [m/s]
P.ctrl.w_max = 6.0;        % body-rate set-point limit [rad/s]
P.ctrl.a_max = 6.0;        % velocity-PID force limit / m [m/s^2]
% Torque available about each body axis with half the thrust range,
% leaving the other half for force.
fLim = min(P.motor.Tmax, -P.motor.Tmin);
P.ctrl.tau_max = 0.5 * fLim ./ max(abs(P.Bpinv(:, 4:6)), [], 1)';

% Tuning targets (crossover frequencies [rad/s], phase margin [deg])
P.tune.wc_rate = 25;
P.tune.wc_att  = 6;
P.tune.wc_vel  = 8;
P.tune.wc_pos  = 2;
P.tune.PM      = 60;

% Placeholder gains (overwritten by tune_omnicopter_pid)
P.ctrl.Kp_pos = 2 * ones(3, 1);
P.ctrl.Kp_att = 6 * ones(3, 1);
P.pid.vel  = struct('Kp', ones(3,1), 'Ki', zeros(3,1), 'Kd', zeros(3,1), ...
    'N', 100*ones(3,1), 'u_max', P.m*P.ctrl.a_max*ones(3,1));
P.pid.rate = struct('Kp', 0.1*ones(3,1), 'Ki', zeros(3,1), 'Kd', zeros(3,1), ...
    'N', 100*ones(3,1), 'u_max', P.ctrl.tau_max);

%% Initial state x = [p; v; q; w]
P.p0 = [0; 0; 1];
P.x0 = [P.p0; zeros(3,1); 1; 0; 0; 0; zeros(3,1)];

%% Sensors (noise enabled per scenario)
P.noise.enable    = 0;
P.noise.seed      = 100;
P.noise.sig_p     = 0.005;      % [m]
P.noise.sig_v     = 0.02;       % [m/s]
P.noise.sig_att   = deg2rad(0.2);
P.noise.sig_w     = 0.01;       % [rad/s]
P.noise.gyro_bias = [0.005; -0.003; 0.002];

%% External disturbance (enabled per scenario)
P.dist.enable   = 0;
P.dist.t_on     = 8;
P.dist.F_step   = [0.8; -0.5; 0.3];   % world force [N]
P.dist.F_gust   = [0.3; 0.3; 0.2];    % gust amplitude [N]
P.dist.f_gust   = 0.5;                % gust frequency [Hz]
P.dist.tau_step = [0.02; -0.02; 0.01];% body torque [N m]

%% Scenario (filled in by omni_scenario)
P.scn.id      = 1;
P.scn.Tend    = 10;
P.scn.att_seg = [1e9*ones(8,1), zeros(8,6)];   % [t0 t1 ax ay az a0 a1]
P.scn.traj    = [10; 1.0; 0.6; 0.4; 0.5; 3.5]; % [period Ax Ay Az tBlend0 tBlend1]
end
