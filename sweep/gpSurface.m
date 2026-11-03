function G = gpSurface(RS, opts)
%GPSURFACE Gaussian-process replacement for a responseSurface quadratic (3 Nov 2026), same interface (G.predict(X) -> n x nOut).
% Why: the calibrated MR003 points are not quadratic in the layout inputs - the yaw-moment-diagram limit carries a balance
% (oversteer) nonlinearity in front fraction, which a second-order polynomial cannot follow. A GP (ARD Matern-5/2 kernel,
% linear basis, inputs normalised to the sampled box) fits a smooth but non-polynomial response and keeps a noise term.
% Validation: trained on RS.X/RS.Y only and scored on the hold-out RS.Xh/RS.Yh (G.R2hold, G.rmseHold, G.maxErrHold); the
% returned predictor is then refit on all samples (opts.refitAll, default true).
if nargin < 2, opts = struct(); end
kern = getfield_or(opts, 'kernel', 'ardmatern52'); refit = getfield_or(opts, 'refitAll', true);
lo = RS.lo; hi = RS.hi; U = @(x) (x - lo) ./ (hi - lo);
nOut = size(RS.Y, 2); okF = all(isfinite(RS.Y), 2); okH = all(isfinite(RS.Yh), 2);
G = RS; G.kind = 'gp'; G.R2hold = nan(1, nOut); G.rmseHold = G.R2hold; G.maxErrHold = G.R2hold; mdl = cell(1, nOut);
for c = 1:nOut
    g = fitrgp(U(RS.X(okF, :)), RS.Y(okF, c), 'KernelFunction', kern, 'BasisFunction', 'linear', 'Standardize', true);
    e = predict(g, U(RS.Xh(okH, :))) - RS.Yh(okH, c);
    G.R2hold(c) = 1 - sum(e.^2) / sum((RS.Yh(okH, c) - mean(RS.Yh(okH, c))).^2);
    G.rmseHold(c) = sqrt(mean(e.^2)); G.maxErrHold(c) = max(abs(e));
    if refit
        g = fitrgp(U([RS.X(okF, :); RS.Xh(okH, :)]), [RS.Y(okF, c); RS.Yh(okH, c)], 'KernelFunction', kern, 'BasisFunction', 'linear', 'Standardize', true);
    end
    mdl{c} = compact(g);
end
G.models = mdl;
G.predict = @(x) cell2mat(cellfun(@(m) predict(m, U(x)), mdl, 'UniformOutput', false));
G.R2quadHold = RS.R2hold;
end
