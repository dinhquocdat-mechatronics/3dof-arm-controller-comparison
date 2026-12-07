function tau = ctrl_ctc(qd, dqd, ddqd, q, dq, KP, KD, PVEC_NOM, FV_NOM)
% CTRL_CTC  Điều khiển mômen tính toán (Nguyễn Mạnh Tiến 6.3)
%   tau = M^(q) (ddq_d + KD e' + KP e) + C^(q,dq) dq + G^(q) + Fv^ dq
%   Dùng mô hình DANH ĐỊNH (^): khi tải thật khác danh định -> sai số mô hình.
%   Nếu mô hình đúng: e'' + KD e' + KP e = 0 (tuyến tính, tách kênh), KP = wn^2, KD = 2 zeta wn
    e  = qd - q; de = dqd - dq;
    v  = ddqd + KD.*de + KP.*e;
    tau = dyn_M(q,PVEC_NOM)*v + dyn_C(q,dq,PVEC_NOM)*dq + dyn_G(q,PVEC_NOM) + FV_NOM*dq;
end
