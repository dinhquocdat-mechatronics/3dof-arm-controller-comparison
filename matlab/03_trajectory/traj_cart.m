function [t, X, Xd, Xdd] = traj_cart(kind, Ts)
% TRAJ_CART  Quỹ đạo Đề-các của đầu cuối, lấy mẫu Ts
%   kind = 'A' : gắp - đặt (pick & place) gồm các đoạn THẲNG giữa các điểm
%                (mục 5.4.3 "đường di chuyển giữa hai điểm"), mỗi đoạn theo luật 2-1-2
%   kind = 'B' : đường tròn nằm ngang R = 6 cm, góc quét theo luật 2-1-2 (kiểm tra tổng quát hoá)
    P.H  = [0.30; 0.00; 0.30];   % vị trí chờ (home)
    P.A1 = [0.25; 0.15; 0.25];   % phía trên điểm gắp
    P.A  = [0.25; 0.15; 0.15];   % điểm gắp
    P.B1 = [0.25;-0.15; 0.25];   % phía trên điểm đặt
    P.B  = [0.25;-0.15; 0.15];   % điểm đặt
    X = []; Xd = []; Xdd = [];
    if upper(kind) == 'A'
        seq = { 'hold','H',0.3;  'H','A1',[];  'A1','A',[];  'hold','A',0.4;  'A','A1',[]; ...
                'A1','B1',[];    'B1','B',[];  'hold','B',0.4;  'B','B1',[];  'B1','H',[]; 'hold','H',1.0 };
        for i = 1:size(seq,1)
            if strcmp(seq{i,1}, 'hold')
                n = round(seq{i,3}/Ts); p0 = P.(seq{i,2});
                X = [X, repmat(p0,1,n)]; Xd = [Xd, zeros(3,n)]; Xdd = [Xdd, zeros(3,n)]; %#ok<AGROW>
            else
                p0 = P.(seq{i,1}); p1 = P.(seq{i,2}); d = p1 - p0;
                T  = round(100*(0.8 + 3*norm(d)))/100;   % thời gian đoạn [s], tăng theo độ dài, làm tròn 0.01 s
                n  = round(T/Ts);
                for k = 0:n-1
                    [s, ds, dds] = lspb212(k*Ts, T);
                    X(:,end+1) = p0 + s*d; Xd(:,end+1) = ds*d; Xdd(:,end+1) = dds*d; %#ok<AGROW>
                end
            end
        end
    else
        c = [0.27; 0; 0.22]; R = 0.06; T = 5.0;
        pt = @(ph) c + R*[cos(ph); sin(ph); 0];
        n0 = round(0.5/Ts); X = repmat(pt(0),1,n0); Xd = zeros(3,n0); Xdd = zeros(3,n0);
        for k = 0:round(T/Ts)-1
            [s, ds, dds] = lspb212(k*Ts, T);
            ph = 2*pi*s; w = 2*pi*ds; al = 2*pi*dds;
            u  = [-sin(ph); cos(ph); 0]; nrm = [-cos(ph); -sin(ph); 0];
            X(:,end+1) = pt(ph); Xd(:,end+1) = R*w*u; Xdd(:,end+1) = R*(al*u + w^2*nrm); %#ok<AGROW>
        end
        n1 = round(1.0/Ts); X = [X, repmat(pt(0),1,n1)]; Xd = [Xd, zeros(3,n1)]; Xdd = [Xdd, zeros(3,n1)];
    end
    X = X.'; Xd = Xd.'; Xdd = Xdd.';
    t = (0:size(X,1)-1).'*Ts;
end
