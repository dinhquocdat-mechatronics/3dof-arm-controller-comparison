% RUN_ALL  Chạy trọn: kiểm chứng PLANT -> 5 kịch bản x 4 bộ điều khiển (Simulink) -> hình + bảng
%   Khuyên chạy bằng: go_batch('06_sim/run_all.m')  (tiến trình nền, không mở cửa sổ đồ hoạ)
root = fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root)); cd(root);
run(fullfile(root,'06_sim','test_energy_sim.m'));
run(fullfile(root,'06_sim','run_compare.m'));
run(fullfile(root,'06_sim','make_figures.m'));
run(fullfile(root,'08_simscape','rst_validate.m'));
