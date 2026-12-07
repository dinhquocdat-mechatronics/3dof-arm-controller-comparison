function m = metrics(out, ref, p)
% METRICS  Chỉ số so sánh bộ điều khiển
%   rms_q  [deg]  : RMS sai số từng khớp
%   rms_x, max_x [mm]: RMS / cực đại sai số vị trí đầu cuối (qua FK)
%   eng    [N^2 m^2 s]: tích phân tổng tau^2  (đại diện năng lượng điều khiển)
%   tv     [N.m/s]: tổng biến thiên mômen / thời gian (độ "rung" tín hiệu điều khiển)
    E = ref.Q - out.Q; K = size(E,1); Ts = p.Ts;
    X = zeros(K,3); for k = 1:K, X(k,:) = fk3(out.Q(k,:).', p.vec).'; end
    ec = vecnorm(X - ref.X, 2, 2);
    m.rms_q  = rad2deg(sqrt(mean(E.^2, 1)));
    m.rms_x  = 1e3*sqrt(mean(ec.^2));
    m.max_x  = 1e3*max(ec);
    m.eng    = sum(out.TAU(:).^2)*Ts;
    m.maxtau = max(abs(out.TAU), [], 1);
    m.tv     = sum(sum(abs(diff(out.TAU))))/(K*Ts);
    m.ok     = out.ok;
    m.ec     = ec;
end
