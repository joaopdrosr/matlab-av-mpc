function [A, B] = lin_dynamic_bicycle_frenet(Xe, Ue, p)
%LIN_DYNAMIC_BICYCLE_FRENET Numerical linearization of dynamic_bicycle_frenet.

n = size(Xe, 1);
m = size(Ue, 1);

A = zeros(n, n);
B = zeros(n, m);

for j = 1:n
    dxj = zeros(n, 1);
    dxj(j) = 0.025 * max(abs(Xe(j)), 1.0) + eps;

    Xpup = dynamic_bicycle_frenet(0, Xe + dxj, Ue, p);
    Xpdw = dynamic_bicycle_frenet(0, Xe - dxj, Ue, p);
    A(:, j) = (Xpup - Xpdw) / (2 * dxj(j));
end

for j = 1:m
    duj = zeros(m, 1);
    duj(j) = 0.025 * max(abs(Ue(j)), 1.0) + eps;

    Upup = dynamic_bicycle_frenet(0, Xe, Ue + duj, p);
    Updw = dynamic_bicycle_frenet(0, Xe, Ue - duj, p);
    B(:, j) = (Upup - Updw) / (2 * duj(j));
end

end
