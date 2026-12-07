function G = gains_ga(p)
% GAINS_GA  Hệ số tốt nhất tìm bằng GA
%   Hàm mục tiêu: J = J(quỹ đạo A) + 0.1*J(quỹ đạo C), xem cost_fn.m
%   GA mã hoá log, x trong [0,1]; PID/Fuzzy-PID: pop 40 x 40 thế hệ, 2 seed; CTC/LQR: pop 24 x 20 thế hệ
%   (chạy bằng bản mô phỏng Python tương đương sim_fast.m, sai khác < 1e-6). Giải mã bằng decode_gains.m
%   Giá trị đã giải mã (tham khảo):
%     PID  Kp  = [34.72, 52.49, 28.13]
%     PID  Ki  = [2891, 5295, 2251]
%     PID  Kd  = [7.146, 15.07, 2.295]
%     FPID K1  = [3.909, 7.169, 8.277]
%     FPID K2  = [3.178, 2.064, 0.2685]
%     FPID K3  = [3.6, 5.091, 2.522]
%     FPID Ki  = [2531, 3804, 1270]
%     CTC  Kp = 58.78, Kd = 30.67  (wn = 7.67 rad/s, zeta = 2)
%     LQR  Q = diag([qp qv qp qv qp qv]), qp = 8489, qv = 0.01, R = I

    X.PID = [0.513541092237, 0.573355056025, 0.483053676744, 0.892222322352, 0.944768258679, 0.870458178931, 0.718363266397, 0.826353994109, 0.553920256300];
    X.FPID = [0.297694438280, 0.385500560054, 0.406305138555, 0.676458163266, 0.625764187352, 0.386325300765, 0.778150099354, 0.853394331854, 0.700877972943, 0.880662765500, 0.916042254211, 0.820794578226];
    X.CTC = [0.497500746210, 1.000000000000];
    X.LQR = [0.561263917946, 0.000000000000];
    G.PID  = decode_gains(X.PID,  'PID',  p);
    G.FPID = decode_gains(X.FPID, 'FPID', p);
    G.CTC  = decode_gains(X.CTC,  'CTC',  p);
    G.LQR  = decode_gains(X.LQR,  'LQR',  p);
end
