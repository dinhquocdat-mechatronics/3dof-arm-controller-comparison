function J = jac3(q, pvec)
% JAC3  Jacobian vị trí 3x3:  xdot = J(q)*qdot   (= J_cam trong MCQ.m)
%   det(J) = -L1*L2*sin(th3)*r  ->  kỳ dị khuỷu (sin th3 = 0), kỳ dị vai (r = 0)
    L1 = pvec(7); L2 = pvec(8);
    c1 = cos(q(1)); s1 = sin(q(1));
    r  = L1*cos(q(2)) + L2*cos(q(2)+q(3));
    h  = L1*sin(q(2)) + L2*sin(q(2)+q(3));
    J  = [-s1*r, -c1*h, -c1*L2*sin(q(2)+q(3));
           c1*r, -s1*h, -s1*L2*sin(q(2)+q(3));
           0,     r,     L2*cos(q(2)+q(3))];
end
