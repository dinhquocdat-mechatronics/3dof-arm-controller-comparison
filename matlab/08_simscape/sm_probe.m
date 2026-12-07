% SM_PROBE  (chạy bằng matlab -batch) nhập URDF -> Simscape, liệt kê khối và tham số khớp
root = fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root)); cd(fullfile(root,'08_simscape'));
p = params(); u = write_urdf(p);
if bdIsLoaded('robot_sm'), close_system('robot_sm',0); end
if exist('robot_sm.slx','file'), delete('robot_sm.slx'); end
smimport(u, 'ModelName', 'robot_sm'); save_system('robot_sm', fullfile(root,'08_simscape','robot_sm.slx'));
fid = fopen(fullfile(root,'07_result','sm_probe.txt'),'w');
b = find_system('robot_sm','LookUnderMasks','all','FollowLinks','on','Type','Block');
for i = 1:numel(b)
    fprintf(fid,'%s | %s | %s\n', b{i}, get_param(b{i},'BlockType'), get_param(b{i},'ReferenceBlock'));
end
j = find_system('robot_sm','LookUnderMasks','all','FollowLinks','on','Regexp','on','Name','joint');
for i = 1:numel(j)
    fprintf(fid,'\n=== %s\n', j{i}); dp = get_param(j{i},'DialogParameters');
    if isstruct(dp), f = fieldnames(dp); for k = 1:numel(f), try, v = get_param(j{i},f{k}); if ischar(v), fprintf(fid,'  %s = %s\n', f{k}, v); end, catch, end, end, end
    ph = get_param(j{i},'PortHandles'); fprintf(fid,'  ports: L=%d R=%d\n', numel(ph.LConn), numel(ph.RConn));
end
fclose(fid); close_system('robot_sm',0);
