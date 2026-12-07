% TEST_ENERGY_SIM  Kiểm chứng PLANT trong Simulink (robot_sim.slx), tau = 0
%   (a) Fv = 0   -> E(t) gần như không đổi (bảo toàn năng lượng)
%   (b) Fv = 0.1 -> E(t) giảm đơn điệu, dạng bậc thang, về V_min
%   Lưu 07_result/energy_test.mat (make_figures vẽ Hình 8)
clear; clc;
root = fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root));
if ~exist(fullfile(root,'06_sim','robot_sim.slx'),'file'), build_robot_sim; end
p = params(); res = cell(2,1); Fvs = {zeros(3), p.Fv};
for c = 1:2
    setup_sim('A','ZERO','S1');
    assignin('base','q0',[0; deg2rad(30); deg2rad(-30)]); assignin('base','dq0',[1;0;0]);
    assignin('base','FV',Fvs{c}); assignin('base','TEND',10);
    out = sim('robot_sim');
    res{c} = squeeze(out.E_log);
end
E0 = res{1}; E1 = res{2}; t = (0:numel(E0)-1).'*p.Ts;
save(fullfile(root,'07_result','energy_test.mat'), 't', 'E0', 'E1');
fprintf('E(0) = %.4f J | Fv=0: max-min = %.2e J | Fv=0.1: E(10s) = %.4f J, tăng lớn nhất = %.1e J\n', ...
    E0(1), max(E0)-min(E0), E1(end), max(diff(E1)));
