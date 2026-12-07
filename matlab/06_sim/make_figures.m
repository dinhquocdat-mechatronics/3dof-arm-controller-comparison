% MAKE_FIGURES  Vẽ toàn bộ hình + bảng chuẩn bài báo từ 07_result/compare_results.mat
%   Hình xuất 2 dạng: PDF vector (chèn Word/LaTeX) và PNG 300 dpi, vào 07_result/figures
%   Bảng CSV vào 07_result/tables. Cấu trúc hình bám theo báo cáo tham khảo (Ân):
%   tập mờ, bề mặt điều khiển, đáp ứng góc - sai số - tín hiệu điều khiển, đáp ứng 3D,
%   đáp ứng trong không gian làm việc, bảng đánh giá bám quỹ đạo / năng lượng / quá độ.
clear; clc; close all;
root = fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root));
FD = fullfile(root,'07_result','figures_final'); TD = fullfile(root,'07_result','tables');
if ~exist(FD,'dir'), mkdir(FD); end
if ~exist(TD,'dir'), mkdir(TD); end
set(groot,'DefaultFigureVisible','off');
S = load(fullfile(root,'07_result','compare_results.mat')); R = S.R;
p = params(); G = gains_ga(p);
C4 = {'PID','FPID','CTC','LQR'}; N4 = {'PID','Fuzzy-PID','CTC','LQR'};
COL = [0.85 0.33 0.10; 0.00 0.45 0.74; 0.47 0.67 0.19; 0.49 0.18 0.56]; KREF = [0 0 0];
LS = {'-','-','-','-'};

%% ===== Hình 1: vùng làm việc + robot ở tư thế Home + quỹ đạo =====
f = newfig(16, 9); rng(0); n = 6000;
qs = [(rand(n,1)-0.5)*2*pi, deg2rad(-30+120*rand(n,1)), deg2rad(-160+160*rand(n,1))];
W = zeros(n,3); for k = 1:n, W(k,:) = fk3(qs(k,:).', p.vec).'; end
ax = subplot(1,2,1); hold on; scatter3(W(:,1),W(:,2),W(:,3),2,[.75 .75 .75],'filled');
draw_robot(ik3([0.30;0;0.30],p.vec), p); refA = make_reference('A',p); refB = make_reference('B',p);
plot3(refA.X(:,1),refA.X(:,2),refA.X(:,3),'Color',COL(2,:),'LineWidth',1.6);
plot3(refB.X(:,1),refB.X(:,2),refB.X(:,3),'Color',COL(1,:),'LineWidth',1.6);
axis equal; view(40,22); xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]'); sty(ax); title('(a)');
ax = subplot(1,2,2); hold on;
plot(hypot(W(:,1),W(:,2)), W(:,3), '.', 'Color',[.75 .75 .75], 'MarkerSize',3);
plot(hypot(refA.X(:,1),refA.X(:,2)), refA.X(:,3), 'Color',COL(2,:), 'LineWidth',1.6);
plot(hypot(refB.X(:,1),refB.X(:,2)), refB.X(:,3), 'Color',COL(1,:), 'LineWidth',1.6);
axis equal; xlabel('r = \surd(X^2+Y^2) [m]'); ylabel('Z [m]'); sty(ax); title('(b)');
legend({'Vùng làm việc','Quỹ đạo A (gắp-đặt)','Quỹ đạo B (tròn)'},'Location','southoutside','Box','off');
save_fig(f, FD, 'Fig01_workspace', false);

%% ===== Hình 2: luật thời gian 2-1-2 (Hình 5.9 giáo trình) =====
f = newfig(9, 9); tc = 1.2; tt = linspace(0,tc,600); y = zeros(3,numel(tt));
for k = 1:numel(tt), [y(1,k),y(2,k),y(3,k),info] = lspb212(tt(k),tc); end
lab = {'s(t)','ds/dt [1/s]','d^2s/dt^2 [1/s^2]'};
for i = 1:3
    ax = subplot(3,1,i); plot(tt,y(i,:),'k','LineWidth',1.3); hold on;
    xline(info.t1,':'); xline(tc-info.t1,':'); ylabel(lab{i}); sty(ax);
end
xlabel('t [s]'); save_fig(f, FD, 'Fig02_LSPB_212');

%% ===== Hình 3-4: quỹ đạo đặt A trong không gian Đề-các và không gian khớp =====
f = newfig(16, 8); xyz = {'X','Y','Z'};
for i = 1:3
    ax = subplot(2,3,i); plot(refA.t, refA.X(:,i),'k','LineWidth',1.2); ylabel([xyz{i} '_d [m]']); sty(ax);
    ax = subplot(2,3,3+i); plot(refA.t, refA.Xd(:,i),'k','LineWidth',1.2); ylabel(['d' xyz{i} '_d/dt [m/s]']); xlabel('t [s]'); sty(ax);
end
save_fig(f, FD, 'Fig03_refA_cartesian');
f = newfig(16, 10); lb = {'\\theta_{%d,d} [deg]','d\\theta_{%d,d}/dt [deg/s]','d^2\\theta_{%d,d}/dt^2 [deg/s^2]'};
D = {refA.Q, refA.DQ, refA.DDQ};
for r = 1:3, for j = 1:3
    ax = subplot(3,3,(r-1)*3+j); plot(refA.t, rad2deg(D{r}(:,j)),'k','LineWidth',1.1); ylabel(sprintf(lb{r},j)); sty(ax);
    if r == 3, xlabel('t [s]'); end
end, end
save_fig(f, FD, 'Fig04_refA_joint');

%% ===== Hình 5-7: bộ suy luận mờ =====
f = newfig(16, 6); x = linspace(-1.2,1.2,800); Cc = linspace(-1,1,7);
nm = {'NB','NM','NS','ZE','PS','PM','PB'};
for pnl = 1:2
    ax = subplot(1,2,pnl); hold on;
    for i = 1:7, plot(x, max(0,1-3*abs(min(max(x,-1),1)-Cc(i))), 'LineWidth',1.2); text(Cc(i),1.07,nm{i},'HorizontalAlignment','center','FontSize',8); end
    ylim([0 1.18]); ylabel('\mu'); sty(ax);
    if pnl == 1, xlabel('e_n = K_1 e'); title('(a) Sai số chuẩn hoá');
    else,        xlabel('de_n = K_2 de/dt'); title('(b) Đạo hàm sai số chuẩn hoá'); end
end
save_fig(f, FD, 'Fig05_fuzzy_MF');
f = newfig(9, 8); SC = [-1 -0.75 -0.45 0 0.45 0.75 1]; T = zeros(7);
for a = 1:7, for b = 1:7, T(a,b) = SC(min(max(a+b-4,1),7)); end, end
imagesc(T); colormap(gca, redblue(64)); caxis([-1 1]); colorbar; axis square;
for a = 1:7, for b = 1:7
    tc_ = [0 0 0]; if abs(T(a,b)) > 0.6, tc_ = [1 1 1]; end
    text(b,a,nm{min(max(a+b-4,1),7)},'HorizontalAlignment','center','FontSize',7,'Color',tc_);
end, end
set(gca,'XTick',1:7,'XTickLabel',nm,'YTick',1:7,'YTickLabel',nm); xlabel('de'); ylabel('e'); sty(gca);
save_fig(f, FD, 'Fig06_fuzzy_rules');
f = newfig(17, 6);
for j = 1:3
    ax = nexttile; e = linspace(-1.3,1.3,41)/G.FPID.K1(j); de = linspace(-1.3,1.3,41)/G.FPID.K2(j);
    [E,DE] = meshgrid(e,de); U = G.FPID.K3(j)*reshape(fuzzy_pd(G.FPID.K1(j)*E(:), G.FPID.K2(j)*DE(:)), size(E));
    surf(rad2deg(E), rad2deg(DE), U, 'EdgeAlpha',0.25); view(-35,28); colormap(ax, parula);
    xlabel('e [deg]'); ylabel('de [deg/s]'); zlabel(sprintf('u_{%d} [N.m]',j)); sty(ax); title(sprintf('Khớp %d',j));
end
save_fig(f, FD, 'Fig07_fuzzy_surface');

%% ===== Hình 8: kiểm chứng PLANT (năng lượng) =====
ef = fullfile(root,'07_result','energy_test.mat');
if exist(ef,'file')
    Ee = load(ef); f = newfig(16, 6);
    ax = subplot(1,2,1); plot(Ee.t, 1e6*(Ee.E0 - Ee.E0(1)),'k','LineWidth',1.0); sty(ax);
    xlabel('t [s]'); ylabel('E(t) - E(0) [\muJ]'); title(sprintf('(a) F_v = 0 (E(0) = %.4f J)', Ee.E0(1)));
    ax = subplot(1,2,2); plot(Ee.t, Ee.E1,'k','LineWidth',1.2); sty(ax);
    xlabel('t [s]'); ylabel('E(t) [J]'); title('(b) F_v = 0.1 N.m.s/rad');
    save_fig(f, FD, 'Fig08_energy_validation');
end

%% ===== Hình 9: hội tụ GA =====
gf = fullfile(root,'07_result','ga_history.csv');
if exist(gf,'file')
    H = readtable(gf); f = newfig(9, 6.5); hold on;
    for c = 1:4
        idx = strcmp(H.ctrl, C4{c}); plot(H.gen(idx), H.J(idx), 'Color', COL(c,:), 'LineWidth', 1.3);
    end
    set(gca,'YScale','log'); xlabel('Thế hệ'); ylabel('J tốt nhất'); legend(N4,'Box','off','Location','southwest'); sty(gca);
    save_fig(f, FD, 'Fig09_GA_convergence');
end

%% ===== Hình 10-15: S1 bám quỹ đạo gắp - đặt (danh định) =====
plot_tracking_set(R.S1, C4, N4, COL, FD, 'S1', p);

%% ===== Hình 16-18: S5 đáp ứng điểm - điểm trong không gian khớp =====
d0 = R.S5.PID; f = newfig(17, 5.5); tiledlayout(1,3,'TileSpacing','compact','Padding','compact');
for j = 1:3
    ax = nexttile; hold on; plot(d0.t, rad2deg(d0.Qd(:,j)),'--','Color',KREF,'LineWidth',1.3);
    for c = 1:4, d = R.S5.(C4{c}); plot(d.t, rad2deg(d.Q(:,j)),'Color',COL(c,:),'LineWidth',1.1); end
    xlabel('t [s]'); ylabel(sprintf('\\theta_%d [deg]',j)); sty(ax);
end
legS([{'Đặt'}, N4]);
save_fig(f, FD, 'Fig16_S5_joint_response');
f = newfig(17, 5.5); tiledlayout(1,3,'TileSpacing','compact','Padding','compact');
for j = 1:3
    ax = nexttile; hold on;
    for c = 1:4, d = R.S5.(C4{c}); plot(d.t, rad2deg(d.Qd(:,j)-d.Q(:,j)),'Color',COL(c,:),'LineWidth',1.1); end
    xlabel('t [s]'); ylabel(sprintf('e_%d [deg]',j)); sty(ax);
end
legS(N4);
save_fig(f, FD, 'Fig17_S5_joint_error');
plot_torque(R.S5, C4, N4, COL, p, FD, 'Fig18_S5_torque');

%% ===== Hình 19: S2 sai tải - Hình 20: S3 nhiễu - Hình 21: S4 tròn =====
f = newfig(16, 6.5); tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
ax = nexttile; hold on;
for c = 1:4, d = R.S1.(C4{c}); plot(d.t, 1e3*d.m.ec,'Color',COL(c,:),'LineWidth',1.1); end
set(ax,'YScale','log'); ylim([1e-3 1e2]); xlabel('t [s]'); ylabel('||e_x|| [mm]'); title('(a) S1: tải danh định 0.30 kg'); sty(ax);
ax = nexttile; hold on;
for c = 1:4, d = R.S2.(C4{c}); plot(d.t, 1e3*d.m.ec,'Color',COL(c,:),'LineWidth',1.1); end
set(ax,'YScale','log'); ylim([1e-3 1e2]); xlabel('t [s]'); ylabel('||e_x|| [mm]'); title('(b) S2: tải thật 0.40 kg'); sty(ax);
legS(N4);
save_fig(f, FD, 'Fig19_S2_payload_robustness');
f = newfig(16, 6);
for c = 1:4
    ax = subplot(1,4,c); d = R.S3.(C4{c}); plot(d.t, d.TAU(:,2),'Color',COL(c,:),'LineWidth',0.6);
    xlim([2 4]); ylim([0 4]); xlabel('t [s]'); if c==1, ylabel('\tau_2 [N.m]'); end
    title(sprintf('%s (TV=%.0f)', N4{c}, d.m.tv)); sty(ax);
end
save_fig(f, FD, 'Fig20_S3_noise_torque');
f = newfig(16, 7); tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
ax = nexttile; ax1 = ax; hold on; d0 = R.S4.PID; plot(d0.Xd(:,1),d0.Xd(:,2),'--','Color',KREF,'LineWidth',1.4);
for c = 1:4, d = R.S4.(C4{c}); plot(d.X(:,1),d.X(:,2),'Color',COL(c,:),'LineWidth',1.0); end
axis equal; xlabel('X [m]'); ylabel('Y [m]'); title('(a) Quỹ đạo tròn, nhìn từ trên'); sty(ax);
ax = nexttile; hold on;
for c = 1:4, d = R.S4.(C4{c}); plot(d.t, 1e3*d.m.ec,'Color',COL(c,:),'LineWidth',1.1); end
set(ax,'YScale','log'); ylim([1e-3 1e1]); xlabel('t [s]'); ylabel('||e_x|| [mm]'); title('(b) Sai số đầu cuối'); sty(ax);
legS([{'Đặt'}, N4], ax1);
save_fig(f, FD, 'Fig21_S4_circle_generalization');

%% ===== Hình 22: tổng hợp =====
SN = {'S1','S2','S3','S4','S5'}; Y = zeros(5,4);
for s = 1:5, for c = 1:4, Y(s,c) = R.(SN{s}).(C4{c}).m.rms_x; end, end
f = newfig(16, 7); b = bar(categorical(SN), Y, 'EdgeColor','none'); for c = 1:4, b(c).FaceColor = COL(c,:); end
set(gca,'YScale','log'); ylabel('RMS ||e_x|| [mm]'); legend(N4,'Location','northoutside','Orientation','horizontal','Box','off'); sty(gca);
save_fig(f, FD, 'Fig22_summary_RMS');

%% ===== BẢNG =====
rowsW = {}; rowsJ = {}; rowsE = {};
for s = 1:5
    for c = 1:4
        m = R.(SN{s}).(C4{c}).m;
        rowsW(end+1,:) = {SN{s}, N4{c}, m.rms_x, m.max_x, 1e3*mean(m.ec)}; %#ok<SAGROW>
        rowsJ(end+1,:) = {SN{s}, N4{c}, m.rms_q(1), m.rms_q(2), m.rms_q(3), ...
            rad2deg(max(abs(R.(SN{s}).(C4{c}).Qd - R.(SN{s}).(C4{c}).Q)))}; %#ok<SAGROW>
        rowsE(end+1,:) = {SN{s}, N4{c}, m.eng, m.maxtau(1), m.maxtau(2), m.maxtau(3), m.tv}; %#ok<SAGROW>
    end
end
writetable(cell2table(rowsW,'VariableNames',{'KichBan','BoDieuKhien','RMS_ex_mm','Max_ex_mm','Mean_ex_mm'}), fullfile(TD,'Tab_tracking_workspace.csv'));
TJ = cell2table(rowsJ,'VariableNames',{'KichBan','BoDieuKhien','RMS_e1_deg','RMS_e2_deg','RMS_e3_deg','Max_e_deg'});
TJ = splitvars(TJ,'Max_e_deg','NewVariableNames',{'Max_e1_deg','Max_e2_deg','Max_e3_deg'});
writetable(TJ, fullfile(TD,'Tab_tracking_joint.csv'));
writetable(cell2table(rowsE,'VariableNames',{'KichBan','BoDieuKhien','Int_tau2_dt','Max_tau1','Max_tau2','Max_tau3','TV_tau'}), fullfile(TD,'Tab_energy_torque.csv'));
% quá độ S5
rowsT = {}; i1 = round(1.8/p.Ts)+1; i2 = round(3.3/p.Ts); i3 = round(4.8/p.Ts)+1;
for c = 1:4
    d = R.S5.(C4{c}); i4 = numel(d.t);
    for j = 1:3
        [os1,ts1,es1] = transient(d.Q(i1:i2,j), 1, 1, p.Ts);
        [os2,ts2,es2] = transient(d.Q(i3:i4,j), -1, 2, p.Ts);
        rowsT(end+1,:) = {N4{c}, j, os1, ts1, rad2deg(es1), os2, ts2, rad2deg(es2)}; %#ok<SAGROW>
    end
end
writetable(cell2table(rowsT,'VariableNames',{'BoDieuKhien','Khop','POT_0to1_pct','ts01deg_0to1_s','ess_0to1_deg', ...
    'POT_1toM1_pct','ts01deg_1toM1_s','ess_1toM1_deg'}), fullfile(TD,'Tab_transient_S5.csv'));
% hệ số
gp = {}; for j = 1:3
    gp(end+1,:) = {j, G.PID.Kp(j), G.PID.Ki(j), G.PID.Kd(j), G.FPID.K1(j), G.FPID.K2(j), G.FPID.K3(j), G.FPID.Ki(j), G.CTC.Kp(j), G.CTC.Kd(j)}; %#ok<SAGROW>
end
writetable(cell2table(gp,'VariableNames',{'Khop','PID_Kp','PID_Ki','PID_Kd','FPID_K1','FPID_K2','FPID_K3','FPID_Ki','CTC_Kp','CTC_Kd'}), fullfile(TD,'Tab_gains.csv'));
writematrix(G.LQR.K, fullfile(TD,'Tab_LQR_K.csv'));
tp = {'d1 [m]',p.d1;'L1 [m]',p.L1;'L2 [m]',p.L2;'m1 [kg]',p.m1;'m2 [kg]',p.m2;'m_cam nom/real [kg]',sprintf('%.2f / %.2f',p.m_cam_nom,p.m_cam_real); ...
      'lc1 [m]',p.lc1;'lc2 [m]',p.lc2;'Izz0 [kg.m^2]',p.Izz0;'I1 [kg.m^2]',p.I1;'I2 [kg.m^2]',p.I2; ...
      'Fv [N.m.s/rad]',p.Fv(1,1);'tau_max [N.m]',mat2str(p.tau_max.');'Ts [s]',p.Ts};
writetable(cell2table(tp,'VariableNames',{'ThongSo','GiaTri'}), fullfile(TD,'Tab_robot_params.csv'));
fprintf('Xong: hình trong %s, bảng trong %s\n', FD, TD);

%% ===================== hàm phụ =====================
function legS(names, ax)
    if nargin < 2, ax = gca; end
    lg = legend(ax, names,'Orientation','horizontal','Box','off'); lg.Layout.Tile = 'south';
end
function f = newfig(wcm, hcm)
    f = figure('Units','centimeters','Position',[2 2 wcm hcm],'Color','w','Visible','off','Renderer','painters');
end
function sty(ax)
    set(ax,'FontName','Times New Roman','FontSize',9,'LineWidth',0.6,'TickDir','out','Box','on', ...
        'XGrid','on','YGrid','on','GridAlpha',0.15,'GridLineStyle','-');
end
function save_fig(f, FD, name, vec)
% Hình 2D: PDF vector; hình 3D / nhiều điểm: PDF dạng ảnh 600 dpi (xuất vector rất chậm)
    if nargin < 4, vec = true; end
    set(findall(f,'-property','FontName'),'FontName','Times New Roman');
    try
        exportgraphics(f, fullfile(FD,[name '.png']), 'Resolution', 300);
        if vec, exportgraphics(f, fullfile(FD,[name '.pdf']), 'ContentType','vector');
        else,   exportgraphics(f, fullfile(FD,[name '.pdf']), 'ContentType','image', 'Resolution', 300); end
    catch ME
        warning('Không ghi được %s: %s (file đang mở?)', name, ME.message);
    end
    close(f);
end
function draw_robot(q, p)
    c1 = cos(q(1)); s1 = sin(q(1));
    P0 = [0;0;0]; P1 = [0;0;p.d1];
    P2 = P1 + p.L1*[c1*cos(q(2)); s1*cos(q(2)); sin(q(2))];
    P3 = fk3(q, p.vec); P = [P0 P1 P2 P3];
    plot3(P(1,:),P(2,:),P(3,:),'-','Color',[.2 .2 .2],'LineWidth',3);
    plot3(P(1,2:3),P(2,2:3),P(3,2:3),'o','MarkerFaceColor',[.95 .7 .1],'MarkerEdgeColor','k','MarkerSize',6);
    plot3(P3(1),P3(2),P3(3),'s','MarkerFaceColor','k','MarkerEdgeColor','k','MarkerSize',5);
end
function plot_tracking_set(RS, C4, N4, COL, FD, tag, p)
    d0 = RS.PID; xyz = {'X','Y','Z'};
    f = newfig(12, 9.5); hold on; plot3(d0.Xd(:,1),d0.Xd(:,2),d0.Xd(:,3),'--k','LineWidth',1.6);
    for c = 1:4, d = RS.(C4{c}); plot3(d.X(:,1),d.X(:,2),d.X(:,3),'Color',COL(c,:),'LineWidth',1.0); end
    draw_robot(d0.Qd(1,:).', p); axis equal; view(40,25); xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]'); sty(gca);
    legend([{'Đặt'}, N4],'Location','northeastoutside','Box','off'); save_fig(f, FD, ['Fig10_' tag '_path3D'], false);
    f = newfig(17, 5.5); tiledlayout(1,3,'TileSpacing','compact','Padding','compact');
    for i = 1:3
        ax = nexttile; hold on; plot(d0.t, d0.Xd(:,i),'--k','LineWidth',1.3);
        for c = 1:4, d = RS.(C4{c}); plot(d.t, d.X(:,i),'Color',COL(c,:),'LineWidth',1.0); end
        xlabel('t [s]'); ylabel([xyz{i} ' [m]']); sty(ax);
    end
    legS([{'Đặt'}, N4]); save_fig(f, FD, ['Fig11_' tag '_xyz']);
    f = newfig(17, 5.5); tiledlayout(1,3,'TileSpacing','compact','Padding','compact');
    for j = 1:3
        ax = nexttile; hold on; plot(d0.t, rad2deg(d0.Qd(:,j)),'--k','LineWidth',1.3);
        for c = 1:4, d = RS.(C4{c}); plot(d.t, rad2deg(d.Q(:,j)),'Color',COL(c,:),'LineWidth',1.0); end
        xlabel('t [s]'); ylabel(sprintf('\\theta_%d [deg]',j)); sty(ax);
    end
    legS([{'Đặt'}, N4]); save_fig(f, FD, ['Fig12_' tag '_joint_angles']);
    f = newfig(16, 6); hold on;
    for c = 1:4, d = RS.(C4{c}); plot(d.t, 1e3*d.m.ec,'Color',COL(c,:),'LineWidth',1.0); end
    set(gca,'YScale','log'); ylim([1e-3 1e1]); xlabel('t [s]'); ylabel('||e_x|| = ||x_d - x|| [mm]'); legend(N4,'Location','northoutside','Orientation','horizontal','Box','off'); sty(gca);
    save_fig(f, FD, ['Fig13_' tag '_workspace_error']);
    f = newfig(17, 5.5); tiledlayout(1,3,'TileSpacing','compact','Padding','compact');
    for j = 1:3
        ax = nexttile; hold on;
        for c = 1:4, d = RS.(C4{c}); plot(d.t, rad2deg(d.Qd(:,j)-d.Q(:,j)),'Color',COL(c,:),'LineWidth',1.0); end
        xlabel('t [s]'); ylabel(sprintf('e_%d [deg]',j)); sty(ax);
    end
    legS(N4); save_fig(f, FD, ['Fig14_' tag '_joint_error']);
    plot_torque(RS, C4, N4, COL, p, FD, ['Fig15_' tag '_torque']);
end
function plot_torque(RS, C4, N4, COL, p, FD, name)
    f = newfig(17, 5.5); tiledlayout(1,3,'TileSpacing','compact','Padding','compact');
    for j = 1:3
        ax = nexttile; hold on;
        for c = 1:4, d = RS.(C4{c}); plot(d.t, d.TAU(:,j),'Color',COL(c,:),'LineWidth',1.0); end
        yline(p.tau_max(j),':k'); yline(-p.tau_max(j),':k');
        xlabel('t [s]'); ylabel(sprintf('\\tau_%d [N.m]',j)); sty(ax);
    end
    legS(N4); save_fig(f, FD, name);
end
function [os, ts, ess] = transient(y, target, amp, Ts)
% Sau khi quỹ đạo đặt kết thúc: độ vọt lố [% biên độ], thời gian vào dải 0.1 deg [s] (NaN: không vào), sai số xác lập [rad]
    over = (y - target)*sign(target);
    os = max(0, max(over))/amp*100;
    bad = find(abs(y - target) > deg2rad(0.1), 1, 'last');     % dải 0.1 deg
    if isempty(bad), ts = 0; elseif bad == numel(y), ts = NaN; else, ts = bad*Ts; end
    ess = abs(y(end) - target);
end
function c = redblue(n)
    t = linspace(0,1,n).'; c = [min(1,2*t) , 1-abs(2*t-1), min(1,2*(1-t))]; c = c(:,[3 2 1]);
end
