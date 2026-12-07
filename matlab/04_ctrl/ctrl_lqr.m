function tau = ctrl_lqr(qd, dqd, q, dq, K, U0)
% CTRL_LQR  u = u0 - K (x - x_d),  x = [th1 dth1 th2 dth2 th3 dth3]'
    x  = [q(1); dq(1); q(2); dq(2); q(3); dq(3)];
    xd = [qd(1); dqd(1); qd(2); dqd(2); qd(3); dqd(3)];
    tau = U0 - K*(x - xd);
end
