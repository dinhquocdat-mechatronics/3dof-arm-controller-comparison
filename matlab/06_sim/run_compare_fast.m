% RUN_COMPARE_FAST  Cùng 4 kịch bản như run_compare.m nhưng dùng sim_fast.m (không cần Simulink)
%   Dùng để: (1) đối chiếu với kết quả Simulink (phải trùng tới ~1e-6),
%            (2) có số liệu ngay cả khi model Simulink gặp lỗi.
clear; clc;
root = fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root));
p = params(); G = gains_ga(p);
ctrls = {'PID','FPID','CTC','LQR'};
scen  = {'S1','A',0.30,0; 'S2','A',0.40,0; 'S3','A',0.30,1e-3; 'S4','B',0.30,0};
refs.A = make_reference('A', p); refs.B = make_reference('B', p);
rows = {};
for s = 1:size(scen,1)
    pP = params(scen{s,3}); ref = refs.(scen{s,2});
    for c = 1:numel(ctrls)
        out = sim_fast(ctrls{c}, G.(ctrls{c}), ref, pP, p, scen{s,4}, 3);
        m = metrics(out, ref, p);
        rows(end+1,:) = {scen{s,1}, ctrls{c}, m.rms_q(1), m.rms_q(2), m.rms_q(3), m.rms_x, m.max_x, max(m.maxtau), m.tv}; %#ok<SAGROW>
        fprintf('%s %-5s | RMS_q = [%6.3f %6.3f %6.3f] deg | RMS_x = %7.3f mm | max_x = %7.3f mm | TV = %6.1f\n', ...
            scen{s,1}, ctrls{c}, m.rms_q, m.rms_x, m.max_x, m.tv);
    end
end
T = cell2table(rows, 'VariableNames', {'Scenario','Controller','RMS_q1_deg','RMS_q2_deg','RMS_q3_deg', ...
    'RMS_x_mm','Max_x_mm','Max_tau_Nm','TV_tau'});
writetable(T, fullfile(root,'07_result','Table_compare_fast.csv'));
