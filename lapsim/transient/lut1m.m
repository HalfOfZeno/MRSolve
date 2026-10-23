function y = lut1m(x0, dx, T, x)
%LUT1M Column-wise fast linear interpolation: T is n x m (one table per
% column, shared UNIFORM grid x0 + (0:n-1)*dx), x is 1 x m (one query per
% column). Constant extrapolation. y is 1 x m.
n = size(T, 1); m = size(T, 2);
f = (x - x0) ./ dx;
f = min(max(f, 0), n - 1);
i = floor(f); i = min(i, n - 2);
w = f - i;
lin = i + 1 + (0:m-1) * n;
y = T(lin) .* (1 - w) + T(lin + 1) .* w;
end
