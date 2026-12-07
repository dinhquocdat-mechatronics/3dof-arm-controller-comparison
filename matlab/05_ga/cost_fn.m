function J = cost_fn(x, ctrl, refs, p)
% COST_FN  Hàm mục tiêu GA (giống bản Python đã dùng để tìm hệ số):
%   J_i = sum(RMS sai số khớp [deg]) + 0.002 * TV(tau) + 100*(mất ổn định)
%   J   = J(quỹ đạo A: gắp-đặt) + 0.1 * J(quỹ đạo C: điểm-điểm không gian khớp)
%   Huấn luyện có nhiễu đo 5e-4 rad để GA không chọn Kd quá lớn.  refs = {refA, refC}
    G = decode_gains(x, ctrl, p); w = [1 0.1]; J = 0;
    for i = 1:numel(refs)
        out = sim_fast(ctrl, G, refs{i}, p, p, 5e-4, 7);
        if ~out.ok, J = J + w(i)*1e3; continue; end
        m = metrics(out, refs{i}, p);
        J = J + w(i)*(sum(m.rms_q) + 0.002*m.tv);
    end
end
