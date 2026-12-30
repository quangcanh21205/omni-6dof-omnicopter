%% VERIFY_SIL_EQUIVALENCE  (Hướng A, Bước 2)
% So khớp back-to-back: omni_ctrl_codegen.m (MATLAB) vs mã sinh (MEX) trên cả
% 3 kịch bản S1/S2/S3. Sai lệch phải ~ sai số dấu phẩy động (<1e-6).
% Chạy:  cd ~/Documents/Omni/simulink; verify_sil_equivalence

addpath('../PID_tune_matlab','../PID_tune_matlab/lib');
P = params_omnicopter();

% Sinh MEX từ hàm controller
args = {zeros(3,1),zeros(3,1),zeros(3,1),[1;0;0;0],zeros(3,1), ...
        [0;0;1;zeros(3,1);1;0;0;0;zeros(3,1)]};
codegen -config:mex omni_ctrl_codegen -args args -o omni_ctrl_codegen_mex

maxerr = 0;
for id = 1:3
    Pk = omni_scenario(P, id);
    clear omni_ctrl_codegen omni_ctrl_codegen_mex   % reset persistent states
    t = 0; dt = 1/200; x = P.x0;
    for k = 1:round(Pk.scn.Tend/dt)
        [p_ref,v_ref,a_ref,q_ref,w_ref] = omni_refgen(t, Pk);
        % cùng trạng thái đo (ở đây dùng x danh nghĩa làm đầu vào kiểm thử)
        [F1,T1] = omni_ctrl_codegen(p_ref,v_ref,a_ref,q_ref,w_ref,x);
        [F2,T2] = omni_ctrl_codegen_mex(p_ref,v_ref,a_ref,q_ref,w_ref,x);
        maxerr = max([maxerr; abs([F1-F2; T1-T2])]);
        % tiến trạng thái thô để quỹ đạo kiểm thử có thay đổi (không cần chính xác)
        x(1:3) = x(1:3) + 0.001*(p_ref - x(1:3));
        t = t + dt;
    end
    fprintf('S%d: max|Δ[F;tau]| = %.3e\n', id, maxerr);
end
if maxerr < 1e-6
    fprintf('PASS: mã sinh tương đương MATLAB (sai số %.2e).\n', maxerr);
else
    fprintf('FAIL: sai lệch %.2e — kiểm tra lại cấu hình codegen / trạng thái.\n', maxerr);
end
