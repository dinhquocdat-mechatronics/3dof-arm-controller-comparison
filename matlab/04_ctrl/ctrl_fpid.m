function [tau, s] = ctrl_fpid(e, de, s, K1, K2, K3, KI, TAU_MAX, Ts)
% CTRL_FPID  Fuzzy-PID dạng "Fuzzy-PD + I" (từng khớp, KHÔNG bù trọng lực)
%   tau = K3 .* F(K1.*e, K2.*de) + KI .* integral(e)
%   K1, K2: hệ số chuẩn hoá đầu vào (1/K1 = sai số được coi là "lớn")
%   K3    : hệ số đầu ra [N.m];  KI: hệ số tích phân - cả 4 được GA tối ưu
    tau  = K3.*fuzzy_pd(K1.*e, K2.*de) + KI.*s;
    push = (abs(tau) >= TAU_MAX) & (sign(e) == sign(tau));
    s    = s + (~push).*e*Ts;
end
