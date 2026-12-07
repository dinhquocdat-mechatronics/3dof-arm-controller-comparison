function ddq = robot_ddq(tau, q, dq, pvecx, Fv)
% ROBOT_DDQ  Phương trình Euler-Lagrange: M q'' + C q' + G + Fv q' = tau
%   Dùng chung cho khối PLANT (Simulink) và sim_fast.m (script/GA).
    M = dyn_M(q, pvecx);
    C = dyn_C(q, dq, pvecx);
    G = dyn_G(q, pvecx);
    ddq = M \ (tau - C*dq - G - Fv*dq);
end
