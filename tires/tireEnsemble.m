function E = tireEnsemble(tp0, opts)
%TIREENSEMBLE Scenario set spanning the tyre uncertainty box (tp0.unc).
%
%   E = tireEnsemble(tp0)              nominal + one-at-a-time lo/hi scenarios
%   E = tireEnsemble(tp0, opts)        opts.nLHS (default 0) adds that many
%                                      Latin-hypercube joint samples, opts.seed
%   E(k).name, E(k).tp (full tyre struct), E(k).f (the factor values), E(k).kind
%
% The factors (see tire_params_prior.m): lambdaMu scales the whole mu(Fz) curve
% (pDy1, pDy2, pDx1, pDx2) and the muyAssumed the kinematics uses; loadSens is
% the ratio pDy2 / pDy1 (pDx2 keeps its nominal ratio to pDy2); pKy1scale /
% pKx1scale scale the stiffnesses; pDy3 is absolute; sigmaScale scales both
% relaxation lengths.
if nargin < 2 || isempty(opts), opts = struct(); end
nLHS = getfield_or(opts, 'nLHS', 0);
seed = getfield_or(opts, 'seed', 1);
if ~isfield(tp0, 'unc'), error('tireEnsemble:noBox', 'The tyre has no uncertainty box (tp.unc); use tire_params_prior().'); end
u = tp0.unc;
if ~isfield(u, 'loadSens')     % a car saved with the pre-24-Oct box (absolute pDy2): use the current prior's box
    u = tire_params_prior().unc;
end
names = {'lambdaMu', 'loadSens', 'pKy1scale', 'pDy3', 'pKx1scale', 'sigmaScale'};
nom = struct('lambdaMu', 1, 'loadSens', tp0.pDy2 / tp0.pDy1, 'pKy1scale', 1, 'pDy3', tp0.pDy3, 'pKx1scale', 1, 'sigmaScale', 1);
lo = cellfun(@(n) u.(n)(1), names); hi = cellfun(@(n) u.(n)(2), names);
E = struct('name', {}, 'tp', {}, 'f', {}, 'kind', {});
E(end+1) = make('nominal', nom, 'nominal');
for i = 1:numel(names)
    f = nom; f.(names{i}) = lo(i); E(end+1) = make([names{i} '-lo'], f, 'oat'); %#ok<AGROW>
    f = nom; f.(names{i}) = hi(i); E(end+1) = make([names{i} '-hi'], f, 'oat'); %#ok<AGROW>
end
if nLHS > 0
    rng(seed);
    n = numel(names);
    U = zeros(nLHS, n);
    for j = 1:n, U(:, j) = (randperm(nLHS)' - rand(nLHS, 1)) / nLHS; end
    for k = 1:nLHS
        f = nom;
        for j = 1:n, f.(names{j}) = lo(j) + U(k, j) * (hi(j) - lo(j)); end
        E(end+1) = make(sprintf('LHS-%02d', k), f, 'lhs'); %#ok<AGROW>
    end
end
    function s = make(name, f, kind)
        s.name = name; s.f = f; s.kind = kind; s.tp = applyTireFactors(tp0, f);
    end
end

function tp = applyTireFactors(tp0, f)
tp = tp0;
tp.pDy1 = tp0.pDy1 * f.lambdaMu;  tp.pDx1 = tp0.pDx1 * f.lambdaMu;
tp.pDy2 = f.loadSens * tp.pDy1;   tp.pDx2 = tp.pDy2 * (tp0.pDx2 / tp0.pDy2);
tp.pDy3 = f.pDy3;
tp.pKy1 = tp0.pKy1 * f.pKy1scale; tp.pKx1 = tp0.pKx1 * f.pKx1scale;
tp.sigma_y0 = tp0.sigma_y0 * f.sigmaScale; tp.sigma_x0 = tp0.sigma_x0 * f.sigmaScale;
tp.muy0 = tp.pDy1; tp.mux0 = tp.pDx1;
if isfield(tp0, 'muyAssumed'), tp.muyAssumed = tp0.muyAssumed * f.lambdaMu; end
end
