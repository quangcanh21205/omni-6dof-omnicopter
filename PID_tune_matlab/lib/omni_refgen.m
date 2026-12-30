function [p_ref, v_ref, a_ref, q_ref, w_ref] = omni_refgen(t, P)
%OMNI_REFGEN Reference generator for the MIL test scenarios.
%   Position (P.scn.id):
%     1  steps in x, y, z (no feed-forward, exposes the raw PID response)
%     2  hold P.p0
%     3  smooth 3D Lissajous figure with velocity/acceleration feed-forward
%   Attitude: rotations about fixed axes from level, one row of
%   P.scn.att_seg = [t0 t1 ax ay az angle0 angle1] per manoeuvre, with a
%   minimum-jerk angle profile between t0 and t1.
%#codegen
p_ref = P.p0;
v_ref = zeros(3, 1);
a_ref = zeros(3, 1);

switch P.scn.id
    case 1
        if t >= 1,  p_ref(1) = p_ref(1) + 1; end
        if t >= 5,  p_ref(2) = p_ref(2) + 1; end
        if t >= 9,  p_ref(3) = p_ref(3) + 1; end
        if t >= 13, p_ref = P.p0; end
    case 3
        tr = P.scn.traj;                 % [period Ax Ay Az tb0 tb1]
        W = 2*pi / tr(1);
        g   = [tr(2)*sin(W*t);        tr(3)*sin(2*W*t);          tr(4)*sin(W*t)];
        gd  = [tr(2)*W*cos(W*t);      2*tr(3)*W*cos(2*W*t);      tr(4)*W*cos(W*t)];
        gdd = [-tr(2)*W^2*sin(W*t);  -4*tr(3)*W^2*sin(2*W*t);   -tr(4)*W^2*sin(W*t)];
        [s, sd, sdd] = minJerk(t, tr(5), tr(6));
        p_ref = P.p0 + s*g;
        v_ref = sd*g + s*gd;
        a_ref = sdd*g + 2*sd*gd + s*gdd;
    otherwise
        % hold P.p0
end

q_ref = [1; 0; 0; 0];
w_ref = zeros(3, 1);
seg = P.scn.att_seg;
k = 0;
for i = 1:size(seg, 1)
    if t >= seg(i, 1)
        k = i;
    end
end
if k > 0
    ax = seg(k, 3:5)';
    ax = ax / max(norm(ax), 1e-9);
    [s, sd] = minJerk(t, seg(k, 1), seg(k, 2));
    ang  = seg(k, 6) + (seg(k, 7) - seg(k, 6))*s;
    rate = (seg(k, 7) - seg(k, 6))*sd;
    q_ref = [cos(ang/2); sin(ang/2)*ax];
    w_ref = rate*ax;
end
end

function [s, sd, sdd] = minJerk(t, t0, t1)
% Minimum-jerk blend from 0 (t <= t0) to 1 (t >= t1) and its derivatives.
T = t1 - t0;
tau = min(max((t - t0)/T, 0), 1);
s   = 10*tau^3 - 15*tau^4 + 6*tau^5;
if tau > 0 && tau < 1
    sd  = (30*tau^2 - 60*tau^3 + 30*tau^4) / T;
    sdd = (60*tau - 180*tau^2 + 120*tau^3) / T^2;
else
    sd = 0;
    sdd = 0;
end
end
