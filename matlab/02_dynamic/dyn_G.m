function G = dyn_G(q, pvecx)
% DYN_G  Vector trọng lực (quán tính quay không ảnh hưởng G)
    G = G_func(q, pvecx(1:10));
end
