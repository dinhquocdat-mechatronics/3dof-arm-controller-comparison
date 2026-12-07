function G = decode_gains(x, ctrl, p)
% DECODE_GAINS  x trong [0,1] -> hệ số thật theo thang LOG (mã hoá log, mỗi bậc 10 như nhau)
    sp = ga_space(ctrl); per = 3*any(strcmp(ctrl,{'PID','FPID'})) + 1*~any(strcmp(ctrl,{'PID','FPID'}));
    lo = log10(sp.lo); hi = log10(sp.hi);
    v  = 10.^(repelem(lo,per) + x(:).'.*repelem(hi-lo,per));
    switch ctrl
        case 'PID',  G = struct('Kp',v(1:3).','Ki',v(4:6).','Kd',v(7:9).');
        case 'FPID', G = struct('K1',v(1:3).','K2',v(4:6).','K3',v(7:9).','Ki',v(10:12).');
        case 'CTC',  G = struct('Kp',v(1)^2*ones(3,1),'Kd',2*v(2)*v(1)*ones(3,1),'wn',v(1),'zeta',v(2));
        case 'LQR'
            [K,~,~,~,u0] = lqr_design(p, diag(repmat([v(1) v(2)],1,3)), eye(3));
            G = struct('K',K,'u0',u0,'qp',v(1),'qv',v(2));
    end
end
