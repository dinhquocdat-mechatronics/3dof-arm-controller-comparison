function build_robot_sim()
% BUILD_ROBOT_SIM  Dựng tự động model 06_sim/robot_sim.slx
%
%  REF(From Workspace) -> [q_d, dq_d, ddq_d] -> CONTROLLER -> Saturation(±TAU_MAX) -> PLANT -> q, dq
%                                               ^                                          |
%                                               +---- ZOH(Ts) <---- (+ nhiễu đo) <---------+
%  CONTROLLER: PID | FUZZY_PID | CTC | LQR | ZERO  chọn bằng Multiport Switch (CTRL_ID = 1..5)
%  Đo đạc: FK -> x_log, năng lượng E -> E_log, q_log, tau_log (To Workspace, chu kỳ Ts)
%
%  Chạy 1 lần:  build_robot_sim   (ghi đè robot_sim.slx nếu đã có)
    root = fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root));
    mdl = 'robot_sim'; file = fullfile(root, '06_sim', [mdl '.slx']);
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    if exist(file, 'file'), delete(file); end
    new_system(mdl); open_system(mdl);
    set_param(mdl, 'SolverType','Fixed-step', 'Solver','ode4', 'FixedStep','Ts', ...
        'StopTime','TEND', 'ReturnWorkspaceOutputs','on', 'SaveTime','off', 'SaveOutput','off');
    set_param(mdl, 'InitFcn', ['if ~exist(''CTRL_ID'',''var''), ' ...
        'addpath(genpath(''' root ''')); setup_sim(''A'',''PID'',''S1''); end']);

    %% ---------------- Nguồn quỹ đạo ----------------
    add_block('simulink/Sources/From Workspace', [mdl '/REF'], 'VariableName','REF', ...
        'SampleTime','Ts', 'Interpolate','off', 'OutputAfterFinalValue','Holding final value', ...
        'Position',[30 100 110 140]);
    add_block('simulink/Signal Routing/Demux', [mdl '/DemuxRef'], 'Outputs','[3 3 3]', ...
        'Position',[150 80 155 160]);
    add_line(mdl, 'REF/1', 'DemuxRef/1');

    %% ---------------- CONTROLLER ----------------
    C = [mdl '/CONTROLLER']; new_subsys(C, [220 60 360 220]);
    for nm = {'qd','dqd','ddqd','q','dq'}, add_block('simulink/Sources/In1', [C '/' nm{1}]); end
    add_block('simulink/Sinks/Out1', [C '/tau_cmd']);
    mfun(C, 'PID', [ ...
        'function tau = pid_ctrl(qd, dqd, q, dq, KP, KI, KD, TAU_MAX, Ts)\n' ...
        'persistent s\n' 'if isempty(s), s = zeros(3,1); end\n' ...
        '[tau, s] = ctrl_pid(qd - q, dqd - dq, s, KP, KI, KD, TAU_MAX, Ts);\n'], ...
        {'KP','KI','KD','TAU_MAX','Ts'});
    mfun(C, 'FUZZY_PID', [ ...
        'function tau = fuzzy_pid(qd, dqd, q, dq, F_K1, F_K2, F_K3, F_KI, TAU_MAX, Ts)\n' ...
        'persistent s\n' 'if isempty(s), s = zeros(3,1); end\n' ...
        '[tau, s] = ctrl_fpid(qd - q, dqd - dq, s, F_K1, F_K2, F_K3, F_KI, TAU_MAX, Ts);\n'], ...
        {'F_K1','F_K2','F_K3','F_KI','TAU_MAX','Ts'});
    mfun(C, 'CTC', [ ...
        'function tau = ctc(qd, dqd, ddqd, q, dq, CTC_KP, CTC_KD, PVEC_NOM, FV_NOM)\n' ...
        'tau = ctrl_ctc(qd, dqd, ddqd, q, dq, CTC_KP, CTC_KD, PVEC_NOM, FV_NOM);\n'], ...
        {'CTC_KP','CTC_KD','PVEC_NOM','FV_NOM'});
    mfun(C, 'LQR', [ ...
        'function tau = lqr_ctrl(qd, dqd, q, dq, LQR_K, LQR_U0)\n' ...
        'tau = ctrl_lqr(qd, dqd, q, dq, LQR_K, LQR_U0);\n'], {'LQR_K','LQR_U0'});
    add_block('simulink/Sources/Constant', [C '/ZERO'], 'Value','zeros(3,1)');
    add_block('simulink/Sources/Constant', [C '/CTRL_ID'], 'Value','CTRL_ID');
    add_block('simulink/Signal Routing/Multiport Switch', [C '/Select'], 'Inputs','5', ...
        'DataPortOrder','One-based contiguous');
    L = @(a,b) add_line(C, a, b, 'autorouting','on');
    L('qd/1','PID/1'); L('dqd/1','PID/2'); L('q/1','PID/3'); L('dq/1','PID/4');
    L('qd/1','FUZZY_PID/1'); L('dqd/1','FUZZY_PID/2'); L('q/1','FUZZY_PID/3'); L('dq/1','FUZZY_PID/4');
    L('qd/1','CTC/1'); L('dqd/1','CTC/2'); L('ddqd/1','CTC/3'); L('q/1','CTC/4'); L('dq/1','CTC/5');
    L('qd/1','LQR/1'); L('dqd/1','LQR/2'); L('q/1','LQR/3'); L('dq/1','LQR/4');
    L('CTRL_ID/1','Select/1'); L('PID/1','Select/2'); L('FUZZY_PID/1','Select/3');
    L('CTC/1','Select/4'); L('LQR/1','Select/5'); L('ZERO/1','Select/6'); L('Select/1','tau_cmd/1');
    tidy(C);

    %% ---------------- Bão hoà mômen ----------------
    add_block('simulink/Discontinuities/Saturation', [mdl '/TauLimit'], ...
        'UpperLimit','TAU_MAX', 'LowerLimit','-TAU_MAX', 'Position',[400 125 440 155]);

    %% ---------------- PLANT ----------------
    Pp = [mdl '/PLANT']; new_subsys(Pp, [490 100 610 180]);
    add_block('simulink/Sources/In1', [Pp '/tau']);
    add_block('simulink/Sinks/Out1', [Pp '/q']); add_block('simulink/Sinks/Out1', [Pp '/dq']);
    mfun(Pp, 'dynamics', [ ...
        'function ddq = dynamics(tau, q, dq, PVEC_PLANT, FV)\n' ...
        '%% M(q) q'''' + C(q,dq) dq + G(q) + Fv dq = tau\n' ...
        'ddq = robot_ddq(tau, q, dq, PVEC_PLANT, FV);\n'], {'PVEC_PLANT','FV'});
    add_block('simulink/Continuous/Integrator', [Pp '/Int_dq'], 'InitialCondition','dq0');
    add_block('simulink/Continuous/Integrator', [Pp '/Int_q'],  'InitialCondition','q0');
    LP = @(a,b) add_line(Pp, a, b, 'autorouting','on');
    LP('tau/1','dynamics/1'); LP('dynamics/1','Int_dq/1'); LP('Int_dq/1','Int_q/1');
    LP('Int_q/1','dynamics/2'); LP('Int_dq/1','dynamics/3'); LP('Int_q/1','q/1'); LP('Int_dq/1','dq/1');
    tidy(Pp);

    %% ---------------- Cảm biến: nhiễu + lấy mẫu ----------------
    add_block('simulink/Sources/Random Number', [mdl '/EncoderNoise'], 'Mean','zeros(3,1)', ...
        'Variance','NOISE_SIG^2*ones(3,1)', 'Seed','[11;22;33]', 'SampleTime','Ts', 'Position',[560 260 600 290]);
    add_block('simulink/Math Operations/Add', [mdl '/AddNoise'], 'Inputs','++', 'Position',[660 240 680 280]);
    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/ZOH_q'],  'SampleTime','Ts', 'Position',[720 245 750 275]);
    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/ZOH_dq'], 'SampleTime','Ts', 'Position',[720 305 750 335]);

    %% ---------------- Đo đạc ----------------
    mfun(mdl, 'FK', 'function x = fk(q, PVEC_PLANT)\nx = fk3(q, PVEC_PLANT);\n', {'PVEC_PLANT'});
    mfun(mdl, 'Energy', 'function E = energy(q, dq, PVEC_PLANT)\nE = dyn_E(q, dq, PVEC_PLANT);\n', {'PVEC_PLANT'});
    tw = {'q_log','x_log','tau_log','E_log'};
    for i = 1:numel(tw)
        add_block('simulink/Sinks/To Workspace', [mdl '/' tw{i}], 'VariableName',tw{i}, ...
            'SaveFormat','Array', 'SampleTime','Ts');
    end

    %% ---------------- Nối dây mức ngoài ----------------
    A = @(a,b) add_line(mdl, a, b, 'autorouting','on');
    A('DemuxRef/1','CONTROLLER/1'); A('DemuxRef/2','CONTROLLER/2'); A('DemuxRef/3','CONTROLLER/3');
    A('CONTROLLER/1','TauLimit/1'); A('TauLimit/1','PLANT/1');
    A('PLANT/1','AddNoise/1'); A('EncoderNoise/1','AddNoise/2');
    A('AddNoise/1','ZOH_q/1'); A('PLANT/2','ZOH_dq/1');
    A('ZOH_q/1','CONTROLLER/4'); A('ZOH_dq/1','CONTROLLER/5');
    A('PLANT/1','FK/1'); A('FK/1','x_log/1');
    A('PLANT/1','Energy/1'); A('PLANT/2','Energy/2'); A('Energy/1','E_log/1');
    A('PLANT/1','q_log/1'); A('TauLimit/1','tau_log/1');
    tidy(mdl);
    save_system(mdl, file);
    fprintf('Đã tạo %s\n', file);
end

% ===================== hàm phụ =====================
function new_subsys(path, pos)
    add_block('simulink/Ports & Subsystems/Subsystem', path, 'Position', pos);
    delete_line(path, 'In1/1', 'Out1/1');
    delete_block([path '/In1']); delete_block([path '/Out1']);
end

function mfun(parent, name, code, params)
% Tạo khối MATLAB Function, nạp code, đổi các tham số sang Scope = Parameter
    path = [parent '/' name];
    add_block('simulink/User-Defined Functions/MATLAB Function', path);
    rt = sfroot;
    ch = rt.find('-isa','Stateflow.EMChart', 'Path', path);
    if isempty(ch), error('Không tìm thấy khối MATLAB Function %s', path); end
    ch.Script = sprintf(code);
    for i = 1:numel(params)
        d = ch.find('-isa','Stateflow.Data', 'Name', params{i});
        d.Scope = 'Parameter';
    end
    ins = ch.find('-isa','Stateflow.Data', 'Scope','Input');
    for i = 1:numel(ins), ins(i).Props.Array.Size = '[3 1]'; end
end

function tidy(sys)
    try
        Simulink.BlockDiagram.arrangeSystem(sys);
    catch
    end
end
