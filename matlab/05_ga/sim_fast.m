function out = sim_fast(ctrl, G, ref, pP, pN, noise, seed)
% SIM_FAST  Mô phỏng vòng kín bằng script (RK4, bước Ts, mômen giữ không đổi trong 1 bước)
%   Giống hệt robot_sim.slx (ode4 + ZOH Ts) nhưng nhanh hơn -> dùng cho GA.
%   ctrl: 'PID' | 'FPID' | 'CTC' | 'LQR' | 'ZERO'
%   G   : struct hệ số (xem gains_ga.m);  pP: params plant;  pN: params danh định
    if nargin < 6, noise = 0; end
    if nargin < 7, seed = 1; end
    rs = RandStream('mt19937ar', 'Seed', seed);
    Ts = pP.Ts; K = size(ref.Q,1); TM = pP.tau_max;
    q = ref.Q(1,:).'; dq = zeros(3,1); s = zeros(3,1);
    Qlog = zeros(K,3); TAU = zeros(K,3); ok = true;
    f = @(q,dq,tau) robot_ddq(tau, q, dq, pP.vecx, pP.Fv);
    for k = 1:K
        qd = ref.Q(k,:).'; dqd = ref.DQ(k,:).'; ddqd = ref.DDQ(k,:).';
        qm = q; if noise > 0, qm = q + noise*randn(rs,3,1); end   % nhiễu đo encoder
        switch ctrl
            case 'PID',  [tau, s] = ctrl_pid(qd-qm, dqd-dq, s, G.Kp, G.Ki, G.Kd, TM, Ts);
            case 'FPID', [tau, s] = ctrl_fpid(qd-qm, dqd-dq, s, G.K1, G.K2, G.K3, G.Ki, TM, Ts);
            case 'CTC',  tau = ctrl_ctc(qd, dqd, ddqd, qm, dq, G.Kp, G.Kd, pN.vecx, pN.Fv);
            case 'LQR',  tau = ctrl_lqr(qd, dqd, qm, dq, G.K, G.u0);
            otherwise,   tau = zeros(3,1);
        end
        tau = min(max(tau, -TM), TM);                       % bão hoà cơ cấu chấp hành
        Qlog(k,:) = q.'; TAU(k,:) = tau.';
        k1=dq; l1=f(q,dq,tau); k2=dq+Ts/2*l1; l2=f(q+Ts/2*k1,dq+Ts/2*l1,tau);
        k3=dq+Ts/2*l2; l3=f(q+Ts/2*k2,dq+Ts/2*l2,tau); k4=dq+Ts*l3; l4=f(q+Ts*k3,dq+Ts*l3,tau);
        q = q + Ts/6*(k1+2*k2+2*k3+k4); dq = dq + Ts/6*(l1+2*l2+2*l3+l4);
        if any(~isfinite(q)) || max(abs(q)) > 20, ok = false; Qlog(k+1:end,:) = NaN; break; end
    end
    out = struct('t', ref.t, 'Q', Qlog, 'TAU', TAU, 'ok', ok);
end
