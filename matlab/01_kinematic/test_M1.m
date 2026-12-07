% TEST_M1  Kiểm tra động học: FK, IK giải tích, Jacobian
clear; clc;
root = fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root));
p = params(); pv = p.vec;

%% K1: Tư thế duỗi ngang q = 0  ->  x = [L1+L2; 0; d1]
x0 = fk3([0;0;0], pv);
fprintf('K1  FK(0) = [%.4f %.4f %.4f], mong đợi [%.4f 0 %.4f]\n', x0, p.L1+p.L2, p.d1);
assert(norm(x0 - [p.L1+p.L2; 0; p.d1]) < 1e-12);

%% K2: FK -> IK -> phải ra lại q (500 tư thế ngẫu nhiên, khuỷu trên)
rng(1); err = 0;
for k = 1:500
    q = [ (rand-0.5)*2*pi*0.9 ; -0.3 + 1.5*rand ; -(0.1 + rand*2.8) ];   % vùng r > 0
    err = max(err, norm(ik3(fk3(q,pv), pv) - q));
end
fprintf('K2  max |IK(FK(q)) - q| = %.2e\n', err); assert(err < 1e-9);

%% K3: Jacobian giải tích vs sai phân số
q = deg2rad([30; 45; -60]); h = 1e-7; Jn = zeros(3);
for i = 1:3, e = zeros(3,1); e(i) = h; Jn(:,i) = (fk3(q+e,pv) - fk3(q-e,pv))/(2*h); end
fprintf('K3  |J - J_số| = %.2e\n', norm(jac3(q,pv) - Jn)); assert(norm(jac3(q,pv) - Jn) < 1e-7);

%% K4: det J = -L1*L2*sin(th3)*r   (công thức kỳ dị)
r = p.L1*cos(q(2)) + p.L2*cos(q(2)+q(3));
fprintf('K4  det J = %.6f, công thức = %.6f\n', det(jac3(q,pv)), -p.L1*p.L2*sin(q(3))*r);
assert(abs(det(jac3(q,pv)) + p.L1*p.L2*sin(q(3))*r) < 1e-12);

%% K5: hai kỳ dị
fprintf('K5  det J khi th3 = 0 (duỗi thẳng): %.1e\n', det(jac3([0.3;0.5;0],pv)));
qs = [0.3; pi/2; 0];                             % tay dựng đứng -> r = 0
fprintf('K5  det J khi r = 0 (đầu cuối trên trục z0): %.1e\n', det(jac3(qs,pv)));
fprintf('M1: tất cả test PASS\n');
