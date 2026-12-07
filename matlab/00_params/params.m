function p = params(m_cam)
% PARAMS  Thông số DUY NHẤT của robot 3-DOF R⊢R∥R (đơn vị SI)
%   p = params();          % tải danh định m_cam = 0.30 kg
%   p = params(0.40);      % plant có tải thật 0.40 kg (kịch bản sai mô hình)
%
% Nguồn: số đo robot thật (03/12/2026).
% Ước lượng, chờ CAD: d1, lc1, lc2, Izz0 (đánh dấu TODO CAD).
% Quy ước tên: m1/L1/lc1/I1 thuộc LINK 2 (cánh tay trên),
%              m2/L2/lc2/I2 thuộc LINK 3 (cẳng tay).

    %% 1. Hình học [m]
    p.d1 = 0.17695 + 0.080;   % TODO CAD: mặt đất -> trục khớp 2 (tạm = đế + link1)
    p.L1 = 0.250;             % link 2
    p.L2 = 0.175;             % link 3

    %% 2. Khối lượng [kg]
    p.m1 = 0.60491;           % link 2
    p.m2 = 0.24451;           % link 3
    p.m_cam_nom  = 0.30;      % mô hình danh định (bộ điều khiển biết)
    p.m_cam_real = 0.40;      % plant thật (kịch bản sai tải)
    if nargin < 1, m_cam = p.m_cam_nom; end
    p.m_cam = m_cam;

    %% 3. Trọng tâm [m], đo từ khớp dọc theo khâu
    p.lc1 = p.L1/2;           % TODO CAD: giả sử thanh đồng chất
    p.lc2 = p.L2/2;           % TODO CAD

    %% 4. Quán tính [kg.m^2]
    m_link1 = 1.62247;                          % link 1, quay quanh z0, không bị nâng
    p.Izz0 = m_link1*(0.200^2 + 0.080^2)/12;    % TODO CAD: hộp 200x80, giả sử rộng 80 mm
    p.I1   = p.m1*p.L1^2/12;                    % thanh mảnh quanh trọng tâm
    p.I2   = p.m2*p.L2^2/12;

    %% 5. Môi trường, cơ cấu chấp hành & mô phỏng
    p.g  = 9.81;
    p.Ts = 1e-3;                     % [s] bước mẫu bộ điều khiển = bước tích phân
    p.Fv = diag([0.1 0.1 0.1]);      % [N.m.s/rad] ma sát nhớt, TODO: tra động cơ
    p.tau_max = [1.5; 4.0; 1.5];     % [N.m] ~1.7-8 lần mômen cần thiết trên quỹ đạo A

    %% 6. Vector tham số
    % p.vec : 10 phần tử, đúng thứ tự MCQ.m (dòng 486) cho M/C/G/T/V_func
    % p.vecx: thêm I1, I2 ở CUỐI -> dùng cho dyn_M/dyn_C/dyn_T (có quán tính khâu)
    p.vec  = [p.m1, p.m2, p.m_cam, p.Izz0, p.lc1, p.lc2, ...
              p.L1, p.L2, p.d1, p.g];
    p.vecx = [p.vec, p.I1, p.I2];
end
