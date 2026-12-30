function export_gains_json(P, file)
%EXPORT_GAINS_JSON Write the tuned cascade (SI units) for the ROS 2 hardware node.
%   export_gains_json(P, file) after run_phase1: P from results/phase1_results.mat.
g.source = 'PID_tune_matlab_360/run_phase1.m';
g.created = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm'));
g.M = P.m;  g.J = diag(P.J)';
g.Tmax = P.motor.Tmax;  g.Tmin = P.motor.Tmin;
g.KP_POS = P.ctrl.Kp_pos';  g.KP_ATT = P.ctrl.Kp_att';
g.V_MAX = P.ctrl.v_max;  g.W_MAX = P.ctrl.w_max;
f = {'Kp', 'Ki', 'Kd', 'N'};
for k = 1:4
    g.VEL.(f{k}) = P.pid.vel.(f{k})';  g.RATE.(f{k}) = P.pid.rate.(f{k})';
end
g.VEL.umax = P.pid.vel.u_max';  g.RATE.umax = P.pid.rate.u_max';
fid = fopen(file, 'w');  fprintf(fid, '%s\n', jsonencode(g, 'PrettyPrint', true));  fclose(fid);
end
