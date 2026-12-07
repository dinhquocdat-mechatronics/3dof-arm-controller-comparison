% TEST_M2  Kiểm tra mô hình động lực học ĐẦY ĐỦ (có I1, I2)
clear; clc;
root = fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root));
p = params(); q = deg2rad([30;45;-20]);

%% T4: phần tăng thêm của M do I1, I2
dM = dyn_M(q,p.vecx) - M_func(q,p.vec);
fprintf('T4  dM11 = %.7f (mong đợi %.7f)\n', dM(1,1), p.I1*cos(q(2))^2 + p.I2*cos(q(2)+q(3))^2);
fprintf('    dM22 = %.7f (I1+I2 = %.7f),  dM23 = dM33 = %.8f (I2)\n', dM(2,2), p.I1+p.I2, dM(3,3));
assert(abs(dM(2,2)-(p.I1+p.I2)) < 1e-12 && abs(dM(2,3)-p.I2) < 1e-12);

%% T5: Mdot - 2C phản đối xứng (kiểm tra số tại điểm ngẫu nhiên)
rng(3); q = randn(3,1); dq = randn(3,1); h = 1e-6;
Md = (dyn_M(q+h*dq,p.vecx) - dyn_M(q-h*dq,p.vecx))/(2*h);
N  = Md - 2*dyn_C(q,dq,p.vecx);
fprintf('T5  ||N + N''|| = %.2e\n', norm(N+N')); assert(norm(N+N') < 1e-6);

%% T6: Bảo toàn năng lượng (tau = 0, Fv = 0), RK4 bước Ts, 10 s
q = [0; deg2rad(30); deg2rad(-30)]; dq = [1;0;0]; Ts = p.Ts; n = round(10/Ts);
E = zeros(n,1); f = @(q,dq) robot_ddq(zeros(3,1), q, dq, p.vecx, zeros(3));
for k = 1:n
    E(k) = dyn_E(q,dq,p.vecx);
    k1=dq; l1=f(q,dq); k2=dq+Ts/2*l1; l2=f(q+Ts/2*k1,dq+Ts/2*l1);
    k3=dq+Ts/2*l2; l3=f(q+Ts/2*k2,dq+Ts/2*l2); k4=dq+Ts*l3; l4=f(q+Ts*k3,dq+Ts*l3);
    q = q + Ts/6*(k1+2*k2+2*k3+k4); dq = dq + Ts/6*(l1+2*l2+2*l3+l4);
end
fprintf('T6  E(0) = %.4f J,  max-min E = %.2e J\n', E(1), max(E)-min(E));
assert(max(E)-min(E) < 1e-3);
fprintf('M2: tất cả test PASS\n');
