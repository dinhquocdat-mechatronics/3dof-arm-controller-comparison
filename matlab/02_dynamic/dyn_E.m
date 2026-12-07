function E = dyn_E(q, dq, pvecx)
% DYN_E  Tổng năng lượng E = K + V,  K = 1/2 dq' M(q) dq  (đã gồm I1, I2)
    E = 0.5*dq.'*dyn_M(q,pvecx)*dq + V_func(q, pvecx(1:10));
end
