function [s, ds, dds, info] = lspb212(t, tc, kappa)
% LSPB212  Luật thời gian dạng 2-1-2 (Nguyễn Mạnh Tiến, mục 5.3.3, Hình 5.9)
%   Tham số s đi từ 0 -> 1 trong thời gian tc: parabol (tăng tốc) - tuyến tính - parabol (giảm tốc)
%   Áp dụng cho biến s rồi nhân với đoạn đường -> dùng được cho cả không gian khớp và Đề-các.
%
%   Gia tốc giai đoạn khởi động/hãm chọn theo (5-11): a >= 4|qc-q0|/tc^2  (ở đây qc-q0 = 1)
%       a = kappa*4/tc^2,  kappa > 1 (mặc định 1.5)
%   Thời điểm hết tăng tốc theo (5-9):  t1 = tc/2 - 1/2*sqrt((tc^2*a - 4)/a)
    if nargin < 3, kappa = 1.5; end
    a  = kappa*4/tc^2;
    t1 = tc/2 - 0.5*sqrt((tc^2*a - 4)/a);
    t  = min(max(t, 0), tc);
    if t < t1                       % đoạn parabol tăng tốc
        s = 0.5*a*t^2;  ds = a*t;  dds = a;
    elseif t < tc - t1              % đoạn tốc độ không đổi
        v = a*t1;  s = 0.5*a*t1^2 + v*(t - t1);  ds = v;  dds = 0;
    else                            % đoạn parabol hãm
        tr = tc - t;  s = 1 - 0.5*a*tr^2;  ds = a*tr;  dds = -a;
    end
    info = struct('a', a, 't1', t1, 'vmax', a*t1);
end
