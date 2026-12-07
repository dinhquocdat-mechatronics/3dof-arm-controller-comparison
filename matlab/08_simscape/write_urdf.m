function file = write_urdf(p, file)
% WRITE_URDF  Mô tả robot 3-DOF dạng URDF từ CHÍNH params.m (cùng thông số với mô hình MCQ)
%   base (cố định) -> joint1 (quay quanh z, tại gốc) -> link1 (cột quay, Izz0)
%   -> joint2 (cao d1, trục -y: theta2 > 0 nâng tay lên) -> link2 (L1, m1, COM lc1, I1)
%   -> joint3 (tại L1, trục -y) -> link3 (L2, m2, COM lc2, I2) -> camera (chất điểm m_cam tại L2)
    if nargin < 2, file = fullfile(fileparts(mfilename('fullpath')), 'robot3dof.urdf'); end
    e = 1e-6;                                         % quán tính rất nhỏ cho các trục không ảnh hưởng
    fid = fopen(file, 'w'); c = onCleanup(@() fclose(fid));
    w = @(varargin) fprintf(fid, varargin{:});
    w('<?xml version="1.0"?>\n<robot name="robot3dof">\n');
    w('  <link name="base"><visual><origin xyz="0 0 %.5f"/><geometry><cylinder radius="0.07" length="%.5f"/></geometry></visual></link>\n', 0.17695/2, 0.17695);
    link(w, 'link1', 1.62247, [0 0 0], [p.Izz0 p.Izz0 p.Izz0], sprintf('<origin xyz="0 0 %.5f"/><geometry><box size="0.20 0.08 %.5f"/></geometry>', (p.d1+0.17695)/2, p.d1-0.17695));
    link(w, 'link2', p.m1, [p.lc1 0 0], [e p.I1 p.I1], sprintf('<origin xyz="%.5f 0 0" rpy="0 1.5707963 0"/><geometry><cylinder radius="0.02" length="%.5f"/></geometry>', p.L1/2, p.L1));
    link(w, 'link3', p.m2, [p.lc2 0 0], [e p.I2 p.I2], sprintf('<origin xyz="%.5f 0 0" rpy="0 1.5707963 0"/><geometry><cylinder radius="0.015" length="%.5f"/></geometry>', p.L2/2, p.L2));
    link(w, 'camera', p.m_cam, [0 0 0], [e e e], '<geometry><box size="0.04 0.04 0.04"/></geometry>');
    joint(w, 'joint1', 'revolute',  'base',  'link1',  [0 0 0],      [0 0 1]);
    joint(w, 'joint2', 'revolute',  'link1', 'link2',  [0 0 p.d1],   [0 -1 0]);
    joint(w, 'joint3', 'revolute',  'link2', 'link3',  [p.L1 0 0],   [0 -1 0]);
    joint(w, 'cam_fix', 'fixed',    'link3', 'camera', [p.L2 0 0],   []);
    w('</robot>\n');
end
function link(w, name, m, com, I, vis)
    w('  <link name="%s">\n    <inertial><origin xyz="%.6f %.6f %.6f"/><mass value="%.6f"/>\n', name, com, m);
    w('      <inertia ixx="%.8g" ixy="0" ixz="0" iyy="%.8g" iyz="0" izz="%.8g"/></inertial>\n', I);
    w('    <visual>%s</visual>\n  </link>\n', vis);
end
function joint(w, name, type, parent, child, xyz, axis)
    w('  <joint name="%s" type="%s"><parent link="%s"/><child link="%s"/><origin xyz="%.6f %.6f %.6f"/>', name, type, parent, child, xyz);
    if ~isempty(axis), w('<axis xyz="%g %g %g"/><limit lower="-6.28" upper="6.28" effort="10" velocity="10"/><dynamics damping="0"/>', axis); end
    w('</joint>\n');
end
