function [U, info] = design_rotor_axes(R, s, kappa, nStarts)
%DESIGN_ROTOR_AXES Choose the 8 thrust axes of the omnicopter.
%   [U, info] = design_rotor_axes(R, s, kappa) returns unit thrust axes
%   U (3xn) for rotors at positions R (3xn, body frame, CoG origin) with
%   spin signs s (1xn, +1 = CCW seen from the thrust side) and drag-to-
%   thrust ratio kappa [m].
%
%   The axes are found by least squares so that the normalised allocation
%   matrix Bn = [U; T/L] (T = rotor torques per newton, L = arm length) is
%   as isotropic as possible:
%       U*U'  = n/3 * I   (same force authority in every direction)
%       T*T'  = b   * I   (same torque authority about every axis)
%       U*T'  = 0         (force and torque decoupled)
%   while pushing b towards its upper bound n/3. Run once at design time;
%   the result is hard-coded in params_omnicopter.m (the frame is built
%   with fixed motor mounts).
%
%   Requires Optimization Toolbox (lsqnonlin).

arguments
    R (3,:) double
    s (1,:) double
    kappa (1,1) double
    nStarts (1,1) double = 40
end

n = size(R, 2);
L = norm(R(:, 1));
opts = optimoptions('lsqnonlin', 'Display', 'off', ...
    'FunctionTolerance', 1e-14, 'StepTolerance', 1e-14, ...
    'OptimalityTolerance', 1e-12, 'MaxFunctionEvaluations', 4e4, ...
    'MaxIterations', 4e3);
stream = RandStream('mt19937ar', 'Seed', 7);

bestCost = inf;
bestZ = [];
for k = 1:nStarts
    z0 = [acos(2*rand(stream, n, 1) - 1); 2*pi*rand(stream, n, 1); 1];
    [z, cost] = lsqnonlin(@(z) isoResiduals(z, R, s, kappa, L), z0, ...
        [], [], opts);
    if cost < bestCost
        bestCost = cost;
        bestZ = z;
    end
end

U = sph2unit(bestZ(1:n), bestZ(n+1:2*n));
% Orient every axis so that it points "outwards-ish" (sign is irrelevant
% for reversible rotors but makes the table easier to read).
for i = 1:n
    if dot(U(:, i), R(:, i)) < 0
        U(:, i) = -U(:, i);
    end
end
Bn = [U; rotorTorques(R, U, s, kappa) / L];
sv = svd(Bn);
info = struct('cost', bestCost, 'b', bestZ(end), 'svNormalised', sv, ...
    'condNormalised', sv(1) / sv(end));
end

function r = isoResiduals(z, R, s, kappa, L)
n = size(R, 2);
U = sph2unit(z(1:n), z(n+1:2*n));
T = rotorTorques(R, U, s, kappa) / L;
b = z(end);
FF = U*U' - (n/3)*eye(3);
TT = T*T' - b*eye(3);
FT = U*T';
iu = triu(true(3));
r = [FF(iu); TT(iu); FT(:); 0.5*((n/3) - b)];
end

function T = rotorTorques(R, U, s, kappa)
% Torque per newton of thrust: lever arm + propeller reaction torque.
T = cross(R, U, 1) - kappa * (s .* U);
end

function U = sph2unit(theta, phi)
U = [sin(theta').*cos(phi'); sin(theta').*sin(phi'); cos(theta')];
end
