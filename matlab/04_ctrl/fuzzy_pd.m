function u = fuzzy_pd(en, den)
% FUZZY_PD  Bộ suy diễn mờ Sugeno bậc 0, 2 vào 1 ra (dùng cho từng khớp)
%   Vào (đã chuẩn hoá về [-1,1]):  en = K1*e,  den = K2*de
%   7 tập mờ tam giác phủ đều: NB NM NS ZE PS PM PB (đỉnh -1 ... 1, đáy 2/3)
%   Luật MacVicar-Whelan: chỉ số ra = chỉ số(e) + chỉ số(de) - ZE  (bão hoà ở NB/PB)
%   Giá trị ra (singleton) phi tuyến: [-1 -0.75 -0.45 0 0.45 0.75 1]
%      -> độ dốc gần 0 lớn hơn tuyến tính (1.35 so với 1): sai số nhỏ được "khuếch đại"
%      -> sai số lớn bị bão hoà mềm: không đẩy mômen lên quá K3
%   Phép AND = PROD, giải mờ = trung bình trọng số (tổng trọng số = 1 vì phân hoạch đều)
    C  = linspace(-1, 1, 7);
    SC = [-1 -0.75 -0.45 0 0.45 0.75 1];
    u  = zeros(size(en));
    for j = 1:numel(en)
        a = max(0, 1 - 3*abs(min(max(en(j),-1),1)  - C));
        b = max(0, 1 - 3*abs(min(max(den(j),-1),1) - C));
        acc = 0;
        for i1 = 1:7
            for i2 = 1:7
                acc = acc + a(i1)*b(i2)*SC(min(max(i1+i2-4,1),7));
            end
        end
        u(j) = acc;
    end
end
