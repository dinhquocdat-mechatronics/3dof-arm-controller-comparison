function x = fk3(q, pvec)
% FK3  Động học thuận vị trí đầu cuối (camera) - từ bảng DH, MCQ.m mục 7
%   x = [X; Y; Z] [m],  q = [th1; th2; th3] [rad],  pvec = p.vec / p.vecx
%   th2 đo từ phương ngang, th3 là góc tương đối khuỷu.
    L1 = pvec(7); L2 = pvec(8); d1 = pvec(9);
    r  = L1*cos(q(2)) + L2*cos(q(2)+q(3));          % bán kính trong mặt phẳng tay
    x  = [cos(q(1))*r; sin(q(1))*r; d1 + L1*sin(q(2)) + L2*sin(q(2)+q(3))];
end
