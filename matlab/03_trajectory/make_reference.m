function ref = make_reference(kind, p)
% MAKE_REFERENCE  Quỹ đạo Đề-các -> quỹ đạo khớp (IK giải tích + Jacobian)
%   kind = 'A' gắp-đặt | 'B' đường tròn | 'C' điểm-điểm trong không gian khớp 0 -> 1 -> -1 rad
%   q_d   = IK(x_d)
%   dq_d  = J^-1 * dx_d
%   ddq_d = J^-1 * (ddx_d - Jdot*dq_d)
%   ref.REF = [t, q_d, dq_d, ddq_d] (K x 10) -> khối From Workspace trong robot_sim.slx
    if upper(kind) == 'C'          % quỹ đạo trong KHÔNG GIAN KHỚP (mục 5.3.3), không cần IK
        ref = joint_ref_C(p); return
    end
    [t, X, Xd, Xdd] = traj_cart(kind, p.Ts);
    K = numel(t); Q = zeros(K,3); DQ = Q; DDQ = Q; detJ = zeros(K,1); h = 1e-6;
    for k = 1:K
        q  = ik3(X(k,:).', p.vec);
        J  = jac3(q, p.vec);
        dq = J \ Xd(k,:).';
        Jdot = (jac3(q + h*dq, p.vec) - jac3(q - h*dq, p.vec))/(2*h);   % đạo hàm theo hướng dq
        Q(k,:) = q.'; DQ(k,:) = dq.'; DDQ(k,:) = (J \ (Xdd(k,:).' - Jdot*dq)).';
        detJ(k) = det(J);
    end
    ref = struct('kind', kind, 't', t, 'X', X, 'Xd', Xd, 'Q', Q, 'DQ', DQ, 'DDQ', DDQ, ...
                 'detJ', detJ, 'REF', [t, Q, DQ, DDQ]);
end

function ref = joint_ref_C(p)
% Mỗi khớp: giữ 0 (0.3 s) -> 0..1 rad (2-1-2, 1.5 s) -> giữ 1.5 s -> 1..-1 rad (1.5 s) -> giữ 1.5 s
    Ts = p.Ts; tc = 1.5; n = round(tc/Ts); h = round(1.5/Ts);
    s = zeros(n,3); for k = 0:n-1, [a,b,c] = lspb212(k*Ts, tc); s(k+1,:) = [a b c]; end
    A = [zeros(round(0.3/Ts),3); [s(:,1), s(:,2), s(:,3)]; repmat([1 0 0],h,1); ...
         [1-2*s(:,1), -2*s(:,2), -2*s(:,3)]; repmat([-1 0 0],h,1)];
    K = size(A,1); t = (0:K-1).'*Ts;
    Q = repmat(A(:,1),1,3); DQ = repmat(A(:,2),1,3); DDQ = repmat(A(:,3),1,3);
    X = zeros(K,3); for k = 1:K, X(k,:) = fk3(Q(k,:).', p.vec).'; end
    ref = struct('kind','C','t',t,'X',X,'Xd',zeros(K,3),'Q',Q,'DQ',DQ,'DDQ',DDQ, ...
                 'detJ',nan(K,1),'REF',[t, Q, DQ, DDQ]);
end
