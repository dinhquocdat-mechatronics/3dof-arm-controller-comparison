function [K, A, B, q0, u0] = lqr_design(p, Qw, Rw, x_op)
% LQR_DESIGN  LQR quanh điểm làm việc (Advanced Feedback Control, Ch.2)
%   x = [th1 dth1 th2 dth2 th3 dth3]',  u0 = G(th0),  u = u0 - K (x - x_d)
%   Tuyến tính hoá:  d(ddq)/dq = -M^-1 dG/dq,  d(ddq)/d(dq) = -M^-1 Fv,  d(ddq)/du = M^-1
%   Riccati: A'S + SA - S B R^-1 B' S + Q = 0,  K = R^-1 B' S   (dùng S, không dùng P)
%   Chỉ đúng gần th0 -> đi xa th0 thì u0 = G(th0) không còn khớp trọng lực thật.
    if nargin < 4, x_op = [0.30; 0; 0.30]; end      % điểm Home của quỹ đạo
    q0 = ik3(x_op, p.vecx);
    M  = dyn_M(q0, p.vecx); Mi = inv(M);
    h = 1e-6; dG = zeros(3);
    for k = 1:3, e = zeros(3,1); e(k) = h; dG(:,k) = (dyn_G(q0+e,p.vecx) - dyn_G(q0-e,p.vecx))/(2*h); end
    Aqq = -Mi*dG; Aqv = -Mi*p.Fv;
    pos = [1 3 5]; vel = [2 4 6];
    A = zeros(6); B = zeros(6,3);
    for i = 1:3
        A(pos(i), vel(i)) = 1;
        A(vel(i), pos) = Aqq(i,:);
        A(vel(i), vel) = Aqv(i,:);
        B(vel(i), :)   = Mi(i,:);
    end
    [K, ~, ~] = lqr(A, B, Qw, Rw);
    u0 = dyn_G(q0, p.vecx);
end
