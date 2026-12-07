%% ========================================================
% MCQ.m
%
% 3-DOF ROBOT - SYMBOLIC DYNAMIC MODEL
%
% Muc dich:
%   1. Xay dung vi tri COM cua cac link
%   2. Xay dung Jacobian van toc cua COM
%   3. Tinh dong nang T
%   4. Tinh the nang V
%   5. Sinh M(q)
%   6. Sinh C(q,dq)
%   7. Sinh G(q)
%   8. Kiem tra cac tinh chat cua mo hinh
%   9. Xuat:
%         M_func.m
%         C_func.m
%         G_func.m
%         V_func.m
%         T_func.m
%
% Luu y:
%   - Bang DH va FK/J end-effector da duoc tinh rieng
%     trong Kinematics_DH.m
%   - O day chi dung lai DH_transform.m de xay dung
%     cac bien doi can thiet cho mo hinh dong luc hoc.
%
% ========================================================

clear;
clc;

disp(' ');
disp('========================================================');
disp('       3-DOF ROBOT - DYNAMIC MODEL GENERATION');
disp('========================================================');


%% ========================================================
% 1. KHAI BAO BIEN SYMBOLIC
% ========================================================

% ---------- Joint position ----------
syms theta1 theta2 theta3 real

% ---------- Joint velocity ----------
syms dtheta1 dtheta2 dtheta3 real

% ---------- Mass ----------
syms m1 m2 m_cam real

% ---------- Inertia ----------
syms Izz0 real

% ---------- Center of mass ----------
syms lc1 lc2 real

% ---------- Geometry ----------
syms L1 L2 d1 real

% ---------- Gravity ----------
syms g real


%% ========================================================
% 2. VECTOR KHOP
% ========================================================

q = [theta1;
     theta2;
     theta3];

qdot = [dtheta1;
        dtheta2;
        dtheta3];


%% ========================================================
% 3. MA TRAN BIEN DOI DH CAN THIET CHO DYNAMICS
%
% Bang DH cua robot:
%
%        a       alpha       d       theta
% ---------------------------------------------------------
%   1    0        pi/2       d1       theta1
%   2    L1       0          0        theta2
%   3    L2       0          0        theta3
%
% Bang DH da duoc kiem tra trong file Kinematics_DH.m
% ========================================================

% Base -> Frame 1
T01 = DH_transform( ...
    theta1, ...
    d1, ...
    0, ...
    sym(pi)/2);

% Frame 1 -> Frame 2
T12 = DH_transform( ...
    theta2, ...
    0, ...
    L1, ...
    0);

% Frame 2 -> Frame 3
T23 = DH_transform( ...
    theta3, ...
    0, ...
    L2, ...
    0);


%% ========================================================
% 4. BIEN DOI TONG
% ========================================================

% Base -> Frame 2
T02 = simplify(T01 * T12);

% Base -> Frame 3 / End-effector
T03 = simplify(T02 * T23);


%% ========================================================
% 5. VI TRI KHOI TAM LINK 1
%
% Link 1 nam theo truc x sau phep quay theta2.
%
% COM link 1:
%     T01 * A(theta2, 0, lc1, 0)
%
% ========================================================

T01_c1 = T01 * DH_transform( ...
    theta2, ...
    0, ...
    lc1, ...
    0);

p_c1 = simplify(T01_c1(1:3,4));


%% ========================================================
% 6. VI TRI KHOI TAM LINK 2
%
% Link 2 nam theo truc x sau phep quay theta3.
%
% COM link 2:
%     T02 * A(theta3, 0, lc2, 0)
%
% ========================================================

T02_c2 = T02 * DH_transform( ...
    theta3, ...
    0, ...
    lc2, ...
    0);

p_c2 = simplify(T02_c2(1:3,4));


%% ========================================================
% 7. VI TRI CAMERA / END-EFFECTOR
%
% Camera nam tai cuoi robot.
% ========================================================

p_cam = simplify(T03(1:3,4));


%% ========================================================
% 8. HIEN THI CAC VI TRI
% ========================================================

disp(' ');
disp('================ POSITIONS ================');

disp('p_c1 = ');
disp(p_c1);

disp('p_c2 = ');
disp(p_c2);

disp('p_cam = ');
disp(p_cam);


%% ========================================================
% 9. JACOBIAN VAN TOC CUA CAC KHOI TAM
%
% Công thức:
%
%     v = J(q) * qdot
%
% J_c1  : Jacobian cua COM link 1
% J_c2  : Jacobian cua COM link 2
% J_cam : Jacobian cua camera
% ========================================================

J_c1 = simplify(jacobian(p_c1, q));

J_c2 = simplify(jacobian(p_c2, q));

J_cam = simplify(jacobian(p_cam, q));


%% ========================================================
% 10. VAN TOC CAC KHOI TAM
% ========================================================

v_c1 = simplify(J_c1 * qdot);

v_c2 = simplify(J_c2 * qdot);

v_cam = simplify(J_cam * qdot);


%% ========================================================
% 11. HIEN THI JACOBIAN
% ========================================================

disp(' ');
disp('================ COM JACOBIANS ================');

disp('J_c1 = ');
disp(J_c1);

disp('J_c2 = ');
disp(J_c2);

disp('J_cam = ');
disp(J_cam);


%% ========================================================
% 12. DONG NANG T
%
% Mo hinh hien tai:
%
% T = dong nang quay duoc mo hinh hoa
%   + dong nang tinh tien cua link 1
%   + dong nang tinh tien cua link 2
%   + dong nang tinh tien cua camera
%
% LUU Y:
% Izz0 hien dang chi mo ta thanh phan quan tinh quay
% duoc dat trong mo hinh hien tai.
%
% Ta se kiem tra bo sung mo hinh quan tinh cua tung
% link o buoc validation dynamics.
% ========================================================

T = ...
    0.5 * Izz0 * dtheta1^2 ...
    + 0.5 * m1 * (v_c1.' * v_c1) ...
    + 0.5 * m2 * (v_c2.' * v_c2) ...
    + 0.5 * m_cam * (v_cam.' * v_cam);

T = simplify(T);


%% ========================================================
% 13. THE NANG V
%
%     V = sum(m_i * g * z_i)
%
% Camera duoc mo hinh nhu mot khoi luong diem tai p_cam.
% ========================================================

V = ...
    m1     * g * p_c1(3) ...
    + m2   * g * p_c2(3) ...
    + m_cam * g * p_cam(3);

V = simplify(V);


%% ========================================================
% 14. HIEN THI NANG LUONG
% ========================================================

disp(' ');
disp('================ ENERGY ================');

disp('Kinetic Energy T = ');
disp(T);

disp('Potential Energy V = ');
disp(V);


%% ========================================================
% 15. MA TRAN KHOI LUONG M(q)
%
%     M_ij =
%     d2(T) / d(dq_i)d(dq_j)
%
% ========================================================

M = sym(zeros(3,3));

for i = 1:3

    for j = 1:3

        M(i,j) = diff( ...
            diff(T, qdot(i)), ...
            qdot(j));

    end

end

M = simplify(M);


%% ========================================================
% 16. KIEM TRA M(q) DOI XUNG
%
%     M = M^T
%
% Neu dung:
%     M - M^T = 0
% ========================================================

M_symmetry_error = simplify(M - M.');


%% ========================================================
% 17. HIEN THI M(q)
% ========================================================

disp(' ');
disp('================ MASS MATRIX M(q) ================');

disp('M(q) = ');
disp(M);

disp('M(q) - M(q)^T = ');
disp(M_symmetry_error);


%% ========================================================
% 18. MA TRAN CORIOLIS C(q,dq)
%
% Christoffel:
%
% c_ijk =
% 1/2 * (
%       dM_ij/dq_k
%     + dM_ik/dq_j
%     - dM_jk/dq_i
% )
%
% Sau do:
%
% C_ij = sum(c_ijk * dq_k)
%
% ========================================================

C = sym(zeros(3,3));

for i = 1:3

    for j = 1:3

        cij = sym(0);

        for k = 1:3

            c_ijk = 0.5 * ( ...
                diff(M(i,j), q(k)) ...
                + diff(M(i,k), q(j)) ...
                - diff(M(j,k), q(i)));

            cij = cij + c_ijk * qdot(k);

        end

        C(i,j) = cij;

    end

end

C = simplify(C);


%% ========================================================
% 19. HIEN THI C(q,dq)
% ========================================================

disp(' ');
disp('================ CORIOLIS MATRIX C(q,dq) ================');

disp('C(q,dq) = ');
disp(C);


%% ========================================================
% 20. DAO HAM THEO THOI GIAN CUA M(q)
%
%     Mdot(i,j) =
%     dM(i,j)/dq * qdot
%
% ========================================================

Mdot = sym(zeros(3,3));

for i = 1:3

    for j = 1:3

        Mdot(i,j) = ...
            jacobian(M(i,j), q) * qdot;

    end

end


%% ========================================================
% 21. KIEM TRA TINH CHAT SKEW-SYMMETRIC
%
% Dat:
%
%     N = Mdot - 2*C
%
% Ly thuyet:
%
%     N + N^T = 0
%
% ========================================================

N = simplify(Mdot - 2*C);

Skew_test = simplify(N + N.');


%% ========================================================
% 22. HIEN THI KET QUA KIEM TRA
% ========================================================

disp(' ');
disp('================ SKEW-SYMMETRIC TEST ================');

disp('N + N^T = ');
disp(Skew_test);


%% ========================================================
% 23. VECTOR TRONG LUC G(q)
%
%     G(q) = dV/dq
%
% ========================================================

G = jacobian(V, q).';

G = simplify(G);


%% ========================================================
% 24. HIEN THI G(q)
% ========================================================

disp(' ');
disp('================ GRAVITY VECTOR G(q) ================');

disp('G(q) = ');
disp(G);


%% ========================================================
% 25. VECTOR THAM SO
%
% Thu tu tham so:
%
% [m1, m2, m_cam, Izz0, lc1, lc2, L1, L2, d1, g]
%
% SAU NAY cac file M_func/C_func/G_func phai dung
% DUNG thu tu nay.
% ========================================================

params = [ ...
    m1, ...
    m2, ...
    m_cam, ...
    Izz0, ...
    lc1, ...
    lc2, ...
    L1, ...
    L2, ...
    d1, ...
    g];


%% ========================================================
% 26. VECTOR Q VA QDOT CHO CODE GENERATION
% ========================================================

q_sym = [ ...
    theta1;
    theta2;
    theta3];

qdot_sym = [ ...
    dtheta1;
    dtheta2;
    dtheta3];


%% ========================================================
% 27. XUAT CAC HAM NUMERIC
%
% Ket qua:
%
%     M_func.m
%     C_func.m
%     G_func.m
%     V_func.m
%     T_func.m
%
% ========================================================

disp(' ');
disp('================ EXPORT FUNCTIONS ================');

matlabFunction( ...
    M, ...
    'Vars', {q_sym, params}, ...
    'File', 'M_func');


matlabFunction( ...
    C, ...
    'Vars', {q_sym, qdot_sym, params}, ...
    'File', 'C_func');


matlabFunction( ...
    G, ...
    'Vars', {q_sym, params}, ...
    'File', 'G_func');


matlabFunction( ...
    V, ...
    'Vars', {q_sym, params}, ...
    'File', 'V_func');


matlabFunction( ...
    T, ...
    'Vars', {q_sym, qdot_sym, params}, ...
    'File', 'T_func');


%% ========================================================
% 28. HOAN TAT
% ========================================================

disp(' ');
disp('========================================================');
disp('     DYNAMIC MODEL GENERATION COMPLETED');
disp(' ');
disp('Generated files:');
disp('     M_func.m');
disp('     C_func.m');
disp('     G_func.m');
disp('     V_func.m');
disp('     T_func.m');
disp('========================================================');