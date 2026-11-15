function M = quadSurrogate(Z, Y)
%QUADSURROGATE Full quadratic response surface in coded factors, fitted by least squares, with leave-one-out errors.
%
%   M = quadSurrogate(Z, Y)       fit;  Yhat = quadSurrogate(M, Znew)  predict
%     Z  n x k coded factors (-1 .. +1 over each factor's range); Y  n x m responses (one column each, fitted apart)
%   M  .k .p (terms) .beta p x m  .resid n x m  .loo n x m (Y minus the prediction with that row left out; NaN when
%      n <= p)  .rmsFit .rmsLoo 1 x m
%
% TERMS: 1, z_i, z_i z_j (i <= j): p = 1 + k + k(k+1)/2 (k = 3 -> 10). A face-centred central composite design
% (corners, face centres, centre; ccfDesign) is the smallest design that estimates all of them, curvature included.
%
% LEAVE-ONE-OUT WITHOUT REFITTING (the PRESS residual): with the hat matrix H = X (X'X)^-1 X', the residual of row i
% when row i is dropped from the fit is e_i / (1 - h_ii). Exact for least squares; a row with h_ii -> 1 (nothing else
% constrains it) has no leave-one-out estimate.
if isstruct(Z)
    M = quadX(Y, Z.k) * Z.beta; return                       % predict: quadSurrogate(M, Znew)
end
[n, k] = size(Z);
X = quadX(Z, k); p = size(X, 2);
if n < p, error('quadSurrogate:design', '%d points cannot fit the %d quadratic terms of %d factors.', n, p, k); end
beta = X \ Y;
r = Y - X * beta;
loo = NaN(size(Y));
if n > p
    h = sum((X / (X' * X)) .* X, 2);
    ok = h < 1 - 1e-10;
    loo(ok, :) = r(ok, :) ./ (1 - h(ok));
end
M = struct('k', k, 'p', p, 'beta', beta, 'resid', r, 'loo', loo, ...
    'rmsFit', sqrt(mean(r .^ 2, 1)), 'rmsLoo', sqrt(mean(loo .^ 2, 1)));
end

function X = quadX(Z, k)
n = size(Z, 1); X = [ones(n, 1), Z];
for i = 1:k, for j = i:k, X = [X, Z(:, i) .* Z(:, j)]; end, end %#ok<AGROW>
end
