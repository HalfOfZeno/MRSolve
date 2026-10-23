function y = lut1(x0, dx, table, x)
%LUT1 Fast linear interpolation on a UNIFORM grid (x0 + (0:n-1)*dx), with
% constant extrapolation. Vectorised in x. Used inside the transient
% solver's derivative function where interp1's overhead would dominate.
n = numel(table);
f = (x - x0) ./ dx;
f = min(max(f, 0), n - 1);
i = floor(f);
i = min(i, n - 2);
w = f - i;
y = table(i + 1) .* (1 - w) + table(i + 2) .* w;
end
