function M = gpSurrogate(Z, Y, opts)
%GPSURROGATE Gaussian-process response surface in coded factors, one GP per response, with leave-one-out errors
% (15 Nov 2026) - the drop-in alternative to quadSurrogate when a response is not quadratic (the tyre-grip knee).
%
%   M = gpSurrogate(Z, Y)            fit;   Yhat = gpSurrogate(M, Znew)   predict
%   M = gpSurrogate(Z, Y, opts)      opts.kernel (default 'ardmatern52'), opts.basis (default 'linear')
%     Z  n x k coded factors (-1 .. +1); Y  n x m responses (fitted one column at a time)
%   M  .kind 'gp' .k .kernel .models (1 x m CompactRegressionGP) .resid n x m (Y minus the fit at the data)
%      .loo n x m (Y minus the prediction with that row left out) .rmsFit .rmsLoo 1 x m .sigma 1 x m (fitted noise sd)
%
% WHY A GP. A quadratic fixes the shape of the answer before seeing the data; a GP only assumes smoothness on a length
% scale it learns per factor (ARD: a short length scale for grip, long for drag), so a knee in one corner of the box
% does not bend the fit everywhere else. The Matern 5/2 kernel allows sharper curvature than the squared exponential;
% the linear basis carries the trend so the GP models the departures from it. The fitted noise term (Sigma) absorbs
% the small jumps of a re-optimised setup (the bar search picks between near-equal local optima) instead of forcing
% the surface through them. (Rasmussen & Williams 2006, ch. 2, 4 and 5; fitrgp, Statistics and Machine Learning
% Toolbox.)
%
% LEAVE-ONE-OUT. Each row is refitted out with the hyperparameters of the full fit held fixed (FitMethod 'none'):
% the standard GP cross-validation (Rasmussen & Williams sec 5.4.2), honest about the data gap, cheap (no optimisation).
if isstruct(Z)
    Yhat = zeros(size(Y, 1), numel(Z.models));
    for j = 1:numel(Z.models), Yhat(:, j) = predict(Z.models{j}, Y); end
    M = Yhat; return
end
if nargin < 3, opts = struct(); end
kern = getfield_or(opts, 'kernel', 'ardmatern52'); basis = getfield_or(opts, 'basis', 'linear');
[n, k] = size(Z); m = size(Y, 2);
if n < k + 3, error('gpSurrogate:design', '%d points are too few for a GP over %d factors.', n, k); end
models = cell(1, m); r = zeros(n, m); loo = NaN(n, m); sig = zeros(1, m);
for j = 1:m
    g = fitrgp(Z, Y(:, j), 'KernelFunction', kern, 'BasisFunction', basis, 'Standardize', false);
    models{j} = compact(g); r(:, j) = Y(:, j) - resubPredict(g); sig(j) = g.Sigma;
    th = g.KernelInformation.KernelParameters;
    for i = 1:n
        keep = [1:i - 1, i + 1:n];
        gi = fitrgp(Z(keep, :), Y(keep, j), 'KernelFunction', kern, 'BasisFunction', basis, 'Standardize', false, ...
            'KernelParameters', th, 'Sigma', g.Sigma, 'Beta', g.Beta, 'FitMethod', 'none');
        loo(i, j) = Y(i, j) - predict(gi, Z(i, :));
    end
end
M = struct('kind', 'gp', 'k', k, 'kernel', kern, 'models', {models}, 'resid', r, 'loo', loo, ...
    'rmsFit', sqrt(mean(r .^ 2, 1)), 'rmsLoo', sqrt(mean(loo .^ 2, 1)), 'sigma', sig);
end
