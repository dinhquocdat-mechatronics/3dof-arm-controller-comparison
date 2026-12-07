function sp = ga_space(ctrl)
% GA_SPACE  Miền tìm kiếm (thang log) của từng bộ điều khiển
    switch ctrl
        case 'PID',  sp.names = {'Kp','Ki','Kd'};       sp.lo = [1 0.1 0.05];      sp.hi = [1000 1e4 50];
        case 'FPID', sp.names = {'K1','K2','K3','Ki'};  sp.lo = [0.5 0.01 0.1 0.1]; sp.hi = [500 50 10 1e4];
        case 'CTC',  sp.names = {'wn','zeta'};          sp.lo = [1 0.3];           sp.hi = [60 2];
        case 'LQR',  sp.names = {'qp','qv'};            sp.lo = [1 0.01];          sp.hi = [1e7 1e4];
    end
end
