function M = dyn_M(q, pvecx)
% DYN_M  Ma trận khối lượng ĐẦY ĐỦ = phần chất điểm (M_func từ MCQ.m) + quán tính quay khâu
%   pvecx = p.vecx = [p.vec, I1, I2]
%   Động năng quay: T_rot = 1/2*I1*(dth2^2 + cos(th2)^2*dth1^2)
%                         + 1/2*I2*((dth2+dth3)^2 + cos(th2+th3)^2*dth1^2)
    I1 = pvecx(11); I2 = pvecx(12);
    M  = M_func(q, pvecx(1:10));
    dM = [I1*cos(q(2))^2 + I2*cos(q(2)+q(3))^2, 0,       0;
          0,                                    I1 + I2, I2;
          0,                                    I2,      I2];
    M  = M + dM;
end
