%% EXPORT_CONTROLLER_CODEGEN  (Hướng A, Bước 1 + 3)
% Sinh mã C++ độc lập cho khối Controller 6-DoF (omni_ctrl_codegen.m).
% Chạy trong MATLAB:  cd ~/Documents/Omni/simulink; export_controller_codegen
%
% Hai nhánh (chọn 1):
%   (A) MATLAB Coder  -> C++ với omni_ctrl_codegen_initialize/step/terminate
%       Ổn định nhất, không cần dựng sơ đồ Simulink. (MẶC ĐỊNH)
%   (B) Simulink Coder (grt.tlc) -> model omni_ctrl_6dof_codegen.slx với rtU/rtY
%       Theo đúng mô tả Hướng A; cần Simulink + Simulink Coder.

addpath('../PID_tune_matlab','../PID_tune_matlab/lib');
here = fileparts(mfilename('fullpath'));
outdir = fullfile(here,'generated'); if ~exist(outdir,'dir'), mkdir(outdir); end

USE_SIMULINK = false;   % đặt true nếu muốn nhánh (B)

%% ---------- (A) MATLAB Coder ----------
if ~USE_SIMULINK
    args = {zeros(3,1),zeros(3,1),zeros(3,1),[1;0;0;0],zeros(3,1),[0;0;1;zeros(3,1);1;0;0;0;zeros(3,1)]};
    cfg = coder.config('lib');            % thư viện tĩnh C++
    cfg.TargetLang = 'C++';
    cfg.GenerateReport = true;
    cfg.GenCodeOnly = true;
    cfg.FilePartitionMethod = 'SingleFile';
    codegen -config cfg omni_ctrl_codegen -args args -d generated/omni_ctrl_codegen_matlabcoder
    fprintf('\n[A] C++ sinh ra tại: %s\n', fullfile(outdir,'omni_ctrl_codegen_matlabcoder'));
    fprintf('    Giao diện: omni_ctrl_codegen(F_b, tau_b, p_ref,v_ref,a_ref,q_ref,w_ref,xm)\n');
    fprintf('    + omni_ctrl_codegen_initialize()/_terminate() cho persistent state.\n');
    return
end

%% ---------- (B) Simulink Coder (grt.tlc) ----------
mdl = 'omni_ctrl_6dof_codegen';
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl);
Ts = 1/200;

% Inports (gộp thành 1 MATLAB Function block cho gọn)
ins = {'p_ref','v_ref','a_ref','q_ref','w_ref','xm'};
for k=1:numel(ins)
    add_block('simulink/Sources/In1',[mdl '/' ins{k}],'Position',[30 30+40*k 60 50+40*k]);
end
add_block('simulink/User-Defined Functions/MATLAB Function',[mdl '/Ctrl'],'Position',[150 60 320 260]);
% nạp code gọi omni_ctrl_codegen vào MATLAB Function block
sf = sfroot; chart = sf.find('-isa','Stateflow.EMChart','Path',[mdl '/Ctrl']);
chart.Script = sprintf(['function [F_b, tau_b] = fcn(p_ref,v_ref,a_ref,q_ref,w_ref,xm)\n' ...
    '%%#codegen\n[F_b, tau_b] = omni_ctrl_codegen(p_ref,v_ref,a_ref,q_ref,w_ref,xm);\n']);
add_block('simulink/Sinks/Out1',[mdl '/F_b'],'Position',[380 90 410 110]);
add_block('simulink/Sinks/Out1',[mdl '/tau_b'],'Position',[380 160 410 180]);
for k=1:numel(ins), add_line(mdl,[ins{k} '/1'],['Ctrl/' num2str(k)],'autorouting','on'); end
add_line(mdl,'Ctrl/1','F_b/1','autorouting','on');
add_line(mdl,'Ctrl/2','tau_b/1','autorouting','on');

set_param(mdl,'SolverType','Fixed-step','FixedStep',num2str(Ts),'Solver','FixedStepDiscrete');
set_param(mdl,'SystemTargetFile','grt.tlc','TargetLang','C++','GenCodeOnly','on');
save_system(mdl, fullfile(here,[mdl '.slx']));
rtwbuild(mdl);
fprintf('\n[B] Mã C++ grt tại %s_grt_rtw/ -> copy vào generated/\n', mdl);
