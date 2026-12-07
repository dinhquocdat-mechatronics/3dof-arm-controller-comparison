function q = ik3(x, pvec, elbow)
% IK3  Động học ngược GIẢI TÍCH, nhánh "phía trước" (r > 0)
%   q = ik3(x, pvec)          % mặc định khuỷu trên (elbow-up, th3 < 0)
%   q = ik3(x, pvec, +1)      % khuỷu dưới (th3 > 0)
%   Định lý cos:  c3 = (r^2 + z'^2 - L1^2 - L2^2) / (2 L1 L2)
    if nargin < 3, elbow = -1; end
    L1 = pvec(7); L2 = pvec(8); d1 = pvec(9);
    th1 = atan2(x(2), x(1));
    r   = hypot(x(1), x(2));
    zp  = x(3) - d1;
    c3  = (r^2 + zp^2 - L1^2 - L2^2) / (2*L1*L2);
    if abs(c3) > 1
        error('ik3:reach', 'Điểm (%.3f, %.3f, %.3f) nằm ngoài vùng làm việc', x);
    end
    th3 = elbow*acos(c3);
    th2 = atan2(zp, r) - atan2(L2*sin(th3), L1 + L2*cos(th3));
    q   = [th1; th2; th3];
end
