function setup_sim(kind, ctrl, scen)
% SETUP_SIM  Nạp mọi biến robot_sim.slx cần vào base workspace
%   setup_sim('A','FPID','S2')
%   kind : 'A' (gắp-đặt) | 'B' (đường tròn)
%   ctrl : 'PID' | 'FPID' | 'CTC' | 'LQR' | 'ZERO'
%   scen : 'S1' danh định | 'S2' tải thật 0.40 kg (mô hình vẫn 0.30) | 'S3' nhiễu đo 1e-3 rad
    p  = params();                                    % mô hình danh định cho CTC/LQR
    pP = p; if strcmp(scen,'S2'), pP = params(p.m_cam_real); end
    noise = 0; if strcmp(scen,'S3'), noise = 1e-3; end
    ref = make_reference(kind, p);
    G   = gains_ga(p);
    ids = struct('PID',1,'FPID',2,'CTC',3,'LQR',4,'ZERO',5);
    v = struct( ...
        'Ts', p.Ts, 'TEND', ref.t(end), 'REF', ref.REF, 'q0', ref.Q(1,:).', 'dq0', zeros(3,1), ...
        'TAU_MAX', p.tau_max, 'PVEC_PLANT', pP.vecx, 'FV', pP.Fv, 'PVEC_NOM', p.vecx, 'FV_NOM', p.Fv, ...
        'NOISE_SIG', noise, 'CTRL_ID', ids.(ctrl), ...
        'KP', G.PID.Kp, 'KI', G.PID.Ki, 'KD', G.PID.Kd, ...
        'F_K1', G.FPID.K1, 'F_K2', G.FPID.K2, 'F_K3', G.FPID.K3, 'F_KI', G.FPID.Ki, ...
        'CTC_KP', G.CTC.Kp, 'CTC_KD', G.CTC.Kd, 'LQR_K', G.LQR.K, 'LQR_U0', G.LQR.u0);
    f = fieldnames(v);
    for i = 1:numel(f), assignin('base', f{i}, v.(f{i})); end
    assignin('base', 'ref', ref);
end
