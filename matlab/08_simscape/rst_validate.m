% RST_VALIDATE  Kiểm chứng ĐỘC LẬP mô hình động lực học + mô hình 3D của robot
%   1) Nhập URDF (cùng params.m) vào Robotics System Toolbox (rigidBodyTree, thuật toán Newton-Euler)
%   2) So M(q), G(q), C(q,dq)dq, tau = inverseDynamics với mô hình Euler-Lagrange (dyn_M, dyn_C, dyn_G)
%   3) Vẽ robot 3D ở nhiều tư thế dọc quỹ đạo + xuất GIF chuyển động (Fuzzy-PID, kịch bản S1)
%   Chạy: go_batch('08_simscape/rst_validate.m')
root = fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root)); cd(root);
set(groot,'DefaultFigureVisible','off');
FD = fullfile(root,'07_result','figures_final'); TD = fullfile(root,'07_result','tables');
if ~exist(FD,'dir'), mkdir(FD); end
if ~exist(TD,'dir'), mkdir(TD); end
p = params(); u = write_urdf(p);
rb = importrobot(u, 'DataFormat','column'); rb.Gravity = [0 0 -p.g];

%% 1) So sánh tại 1000 trạng thái ngẫu nhiên
rng(5); n = 1000; eM = 0; eG = 0; eC = 0; eT = 0;
for k = 1:n
    q = [(rand-0.5)*2*pi; -0.5+2*rand; -(0.1+2.9*rand)]; dq = 2*randn(3,1); ddq = 5*randn(3,1);
    M = dyn_M(q,p.vecx); C = dyn_C(q,dq,p.vecx); G = dyn_G(q,p.vecx);
    eM = max(eM, norm(M - massMatrix(rb,q)));
    eG = max(eG, norm(G - gravityTorque(rb,q)));
    eC = max(eC, norm(C*dq - velocityProduct(rb,q,dq)));
    eT = max(eT, norm(M*ddq + C*dq + G - inverseDynamics(rb,q,dq,ddq)));
end
T = table({'M(q)';'G(q)';'C(q,dq)dq';'tau = M ddq + C dq + G'}, [eM;eG;eC;eT], ...
    'VariableNames', {'DaiLuong','SaiSoLonNhat'});
writetable(T, fullfile(TD,'Tab_validate_RST.csv')); disp(T);

%% 2) Hình robot 3D ở 4 tư thế đặc trưng của quỹ đạo A (Home, gắp, phía trên điểm đặt, đặt)
ref = make_reference('A', p);
P4 = [0.30 0 0.30; 0.25 0.15 0.15; 0.25 -0.15 0.25; 0.25 -0.15 0.15];
nm4 = {'(a) Home','(b) Điểm gắp A','(c) Phía trên điểm đặt B_1','(d) Điểm đặt B'};
f = figure('Units','centimeters','Position',[2 2 18 5.5],'Color','w','Renderer','painters');
tl = tiledlayout(f,1,4,'TileSpacing','compact','Padding','compact');
for i = 1:4
    ax = nexttile(tl); hold(ax,'on');
    [~, k] = min(vecnorm(ref.X - P4(i,:), 2, 2));
    show(rb, ref.Q(k,:).', 'Parent', ax, 'Frames','off', 'PreservePlot', false);
    plot3(ax, ref.X(:,1), ref.X(:,2), ref.X(:,3), 'Color',[0 0.45 0.74], 'LineWidth',1.4);
    plot3(ax, P4(i,1), P4(i,2), P4(i,3), 'o', 'MarkerFaceColor',[0.85 0.33 0.1], 'MarkerEdgeColor','k');
    axis(ax,'equal'); view(ax,40,22); xlim(ax,[-0.12 0.42]); ylim(ax,[-0.25 0.25]); zlim(ax,[0 0.45]);
    title(ax, nm4{i}, 'FontWeight','normal'); grid(ax,'on');
    set(ax,'FontName','Times New Roman','FontSize',8); xlabel(ax,'X'); ylabel(ax,'Y'); zlabel(ax,'Z [m]');
end
exportgraphics(f, fullfile(FD,'Fig23_robot3D_poses.png'), 'Resolution', 300);
exportgraphics(f, fullfile(FD,'Fig23_robot3D_poses.pdf'), 'ContentType','image', 'Resolution', 300); close(f);

%% 3) GIF chuyển động thật (q từ mô phỏng Simulink, Fuzzy-PID, S1) nếu có kết quả
rf = fullfile(root,'07_result','compare_results.mat');
if exist(rf,'file')
    S = load(rf); d = S.R.S1.FPID; Q = d.Q; Xr = d.X;
    f = figure('Units','pixels','Position',[50 50 640 520],'Color','w'); ax = axes(f);
    gif = fullfile(FD,'Anim_S1_FuzzyPID.gif'); if exist(gif,'file'), delete(gif); end
    for i = 1:100:size(Q,1)
        cla(ax); show(rb, Q(i,:).', 'Parent', ax, 'Frames','off', 'PreservePlot', false); hold(ax,'on');
        plot3(ax, d.Xd(:,1), d.Xd(:,2), d.Xd(:,3), '--', 'Color',[.5 .5 .5]);
        plot3(ax, Xr(1:i,1), Xr(1:i,2), Xr(1:i,3), 'Color',[0 0.45 0.74], 'LineWidth',1.5);
        axis(ax,'equal'); view(ax,40,22); xlim(ax,[-0.1 0.45]); ylim(ax,[-0.3 0.3]); zlim(ax,[0 0.5]);
        title(ax, sprintf('Fuzzy-PID, t = %.1f s', d.t(i))); drawnow;
        exportgraphics(ax, gif, 'Append', true);
    end
    close(f);
end
fprintf('RST xong.\n');
