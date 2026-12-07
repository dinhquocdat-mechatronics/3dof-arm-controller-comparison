% RUN_GA  Tối ưu hệ số bằng GA (Global Optimization Toolbox) trên quỹ đạo A (huấn luyện)
%   Kết quả có sẵn trong gains_ga.m (đã chạy GA bằng bản mô phỏng Python tương đương). Chạy file này để TÁI LẬP trong MATLAB (~20-60 phút/bộ).
clear; clc;
root = fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root));
p = params(); refs = {make_reference('A', p), make_reference('C', p)};
ctrls = {'PID','FPID','CTC','LQR'}; res = struct();
for c = 1:numel(ctrls)
    ctrl = ctrls{c}; sp = ga_space(ctrl);
    n = numel(sp.lo) * (3*any(strcmp(ctrl,{'PID','FPID'})) + ~any(strcmp(ctrl,{'PID','FPID'})));
    opts = optimoptions('ga', 'PopulationSize', 40, 'MaxGenerations', 40, ...
        'EliteCount', 2, 'Display', 'iter', 'UseParallel', false, 'PlotFcn', @gaplotbestf);
    rng(0);
    [x, J] = ga(@(x) cost_fn(x, ctrl, refs, p), n, [], [], [], [], zeros(1,n), ones(1,n), [], opts);
    res.(ctrl) = struct('x', x, 'J', J, 'G', decode_gains(x, ctrl, p));
    fprintf('%s: J = %.4f\n', ctrl, J);
end
save(fullfile(root,'07_result','ga_matlab.mat'), 'res');
