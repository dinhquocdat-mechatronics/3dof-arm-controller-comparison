function init_project()
% INIT_PROJECT  Thêm toàn bộ project vào path. Gọi 1 lần đầu mỗi phiên MATLAB.
    root = fileparts(mfilename('fullpath'));
    addpath(genpath(root));
    fprintf('Project path: %s\n', root);
end
