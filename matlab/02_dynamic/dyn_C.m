function C = dyn_C(q, dq, pvecx)
% DYN_C  Ma trận Coriolis/ly tâm ĐẦY ĐỦ (ký hiệu Christoffel) = C_func + phần do I1, I2
%   Phần thêm suy từ dM11 = f(th2,th3) = I1 cos^2(th2) + I2 cos^2(th2+th3):
%   f2 = df/dth2, f3 = df/dth3;  c_ijk = 1/2(dMij/dqk + dMik/dqj - dMjk/dqi)
    I1 = pvecx(11); I2 = pvecx(12);
    C  = C_func(q, dq, pvecx(1:10));
    f2 = -I1*sin(2*q(2)) - I2*sin(2*(q(2)+q(3)));
    f3 = -I2*sin(2*(q(2)+q(3)));
    dC = [ (f2*dq(2) + f3*dq(3))/2,  f2*dq(1)/2,  f3*dq(1)/2;
          -f2*dq(1)/2,               0,           0;
          -f3*dq(1)/2,               0,           0];
    C  = C + dC;
end
