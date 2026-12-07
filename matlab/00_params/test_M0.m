% TEST_M0  Kiểm tra params.m và mô hình động lực học (G, M)
clear; clc;
root = fileparts(fileparts(mfilename('fullpath')));   % thư mục MATLAB\ (cha của 00_params)
addpath(genpath(root));
p = params();

%% T1: Trọng lực ở q = 0, so với tính tay theo cánh tay đòn
G0 = G_func([0;0;0], p.vec);
G3_tay = p.g*( p.m2*p.lc2 + p.m_cam*p.L2 );
G2_tay = p.g*( p.m1*p.lc1 + p.m2*(p.L1 + p.lc2) + p.m_cam*(p.L1 + p.L2) );
G_tay  = [0; G2_tay; G3_tay];
disp('T1  G_func | tính tay [N.m]'); disp([G0, G_tay]);
assert(norm(G0 - G_tay) < 1e-9, 'T1 FAIL: G(0)');

%% T2: M xác định dương
q  = deg2rad([30; 45; -20]);
M  = M_func(q, p.vec);
ev = eig(M);
disp('T2  eig(M):'); disp(ev);
assert(all(ev > 0), 'T2 FAIL: M không SPD');

%% T3: M đối xứng
fprintf('T3  ||M - M''|| = %.2e\n', norm(M - M'));
assert(norm(M - M') < 1e-10, 'T3 FAIL: M không đối xứng');

fprintf('M0: tất cả test PASS\n');
