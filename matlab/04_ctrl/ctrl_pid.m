function [tau, s] = ctrl_pid(e, de, s, KP, KI, KD, TAU_MAX, Ts)
% CTRL_PID  PID độc lập từng khớp (Nguyễn Mạnh Tiến 6.2), KHÔNG bù trọng lực
%   tau = KP.*e + KI.*s + KD.*de,   s = tích phân sai số (rời rạc, chu kỳ Ts)
%   Chống bão hoà tích phân (anti-windup, clamping): ngừng tích phân khi tau đã
%   vượt TAU_MAX và sai số còn đẩy tau đi xa thêm.
    tau  = KP.*e + KI.*s + KD.*de;
    push = (abs(tau) >= TAU_MAX) & (sign(e) == sign(tau));
    s    = s + (~push).*e*Ts;
end
