% RUN_COMPARE  Mô phỏng 4 bộ điều khiển PID, Fuzzy-PID, CTC, LQR trong robot_sim.slx
%   S1  quỹ đạo A (gắp-đặt, Đề-các, 2-1-2), danh định
%   S2  quỹ đạo A, tải thật 0.40 kg nhưng CTC/LQR vẫn dùng mô hình 0.30 kg
%   S3  quỹ đạo A, nhiễu đo encoder sigma = 1e-3 rad
%   S4  quỹ đạo B (đường tròn) - kiểm tra tổng quát hoá (GA không thấy quỹ đạo này)
%   S5  quỹ đạo C (điểm-điểm trong không gian khớp 0 -> 1 -> -1 rad) - đánh giá quá độ
%   Lưu: 07_result/compare_results.mat ; sau đó chạy make_figures để vẽ hình + bảng
clear; clc;
root = fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root));
if ~exist(fullfile(root,'06_sim','robot_sim.slx'),'file'), build_robot_sim; end
load_system('robot_sim');
p = params();
ctrls = {'PID','FPID','CTC','LQR'};
scen  = {'S1','A','S1'; 'S2','A','S2'; 'S3','A','S3'; 'S4','B','S1'; 'S5','C','S1'};
R = struct();
for s = 1:size(scen,1)
    for c = 1:numel(ctrls)
        setup_sim(scen{s,2}, ctrls{c}, scen{s,3});
        ref = evalin('base','ref');
        tic; out = sim('robot_sim'); tsim = toc;
        qL = arr3(out.q_log); tL = arr3(out.tau_log); xL = arr3(out.x_log);
        K = min(size(qL,1), numel(ref.t));
        o  = struct('Q', qL(1:K,:), 'TAU', tL(1:K,:), 'ok', all(isfinite(qL(:))));
        rf = ref; rf.Q = ref.Q(1:K,:); rf.X = ref.X(1:K,:); rf.t = ref.t(1:K);
        m  = metrics(o, rf, p);
        R.(scen{s,1}).(ctrls{c}) = struct('t',rf.t,'Q',o.Q,'TAU',o.TAU,'X',xL(1:K,:), ...
            'Xd',rf.X,'Qd',rf.Q,'DQd',ref.DQ(1:K,:),'m',m,'tsim',tsim);
        fprintf('%s %-5s | RMS_q = [%6.3f %6.3f %6.3f] deg | RMS_x = %7.3f mm | max_x = %7.3f mm | %.1f s\n', ...
            scen{s,1}, ctrls{c}, m.rms_q, m.rms_x, m.max_x, tsim);
    end
end
save(fullfile(root,'07_result','compare_results.mat'), 'R', 'scen', 'ctrls');
fprintf('Đã lưu 07_result/compare_results.mat -> chạy make_figures\n');

function v = arr3(x)
% To Workspace ghi tín hiệu [3x1] thành mảng 3x1xN -> đổi về N x 3
    v = squeeze(x);
    if size(v,2) ~= 3, v = v.'; end
end
