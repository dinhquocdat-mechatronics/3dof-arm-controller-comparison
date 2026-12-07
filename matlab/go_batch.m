function go_batch(scriptName)
% GO_BATCH  Chạy một script trong tiến trình MATLAB -batch riêng (không cần giao diện đồ hoạ)
%   go_batch('08_simscape/sm_probe.m')  -> log ở 07_result/log_<tên>.txt
    root = fileparts(mfilename('fullpath'));
    s  = fullfile(root, scriptName); [~, nm] = fileparts(s);
    lg = fullfile(root, '07_result', ['log_' nm '.txt']);
    mb = fullfile(matlabroot, 'bin', 'matlab.exe');
    cmd = sprintf('"%s" -batch "run(''%s'')" > "%s" 2>&1', mb, s, lg);
    fprintf('Đang chạy %s ...\n', s); tic; st = system(cmd);
    fprintf('Xong (mã %d) sau %.0f s. Log: %s\n', st, toc, lg);
end
