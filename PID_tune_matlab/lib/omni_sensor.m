function xm = omni_sensor(x, n, P)
%OMNI_SENSOR Measured state = true state + noise (+ gyro bias).
%   n is a 12x1 vector of unit-variance Gaussian samples.
%#codegen
e = P.noise.enable;
p = x(1:3)  + e*P.noise.sig_p*n(1:3);
v = x(4:6)  + e*P.noise.sig_v*n(4:6);
q = x(7:10) / max(norm(x(7:10)), 1e-9);
dth = e*P.noise.sig_att*n(7:9);
dq = [1; 0.5*dth];
q = omni_qmul(q, dq / norm(dq));
q = q / norm(q);
w = x(11:13) + e*(P.noise.sig_w*n(10:12) + P.noise.gyro_bias);
xm = [p; v; q; w];
end
