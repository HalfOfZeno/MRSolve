function r = msEval(M0, I5, car5, LC5, opt, so)
%MSEVAL Mass study: size a model (msSize), then torsion / T 1.1.11 views / zero modes / pickup test (bfeR3Solve) and the points.
%   r.ok = fail 0, all three views 0, zeroModes 6, K >= 749, Euler buckling utilisation of every tube <= 1 (bfeStrength butil,
%   SF 2; r6Size2 does not gate on it, the small tubes of this study need it), pickup test not worse than the baseline (3 rows).
%   r.mass / r.pts use so.gussetKg per hot end (msSize default 0.040); r.mass1 / r.mass2 = tube + 0.040 / 0.080 kg per hot end.
if nargin < 6 || isempty(so), so = struct(); end
r = struct('ok', false, 'fail', NaN, 'K', NaN, 'tube_kg', NaN, 'gusset_kg', NaN, 'mass', NaN, 'pts', -Inf, 'nG', NaN, 'hot', NaN, 'worst', NaN, ...
    'views', [NaN NaN NaN], 'zeroModes', NaN, 'pickFail', NaN, 'nWarn', NaN, 'passes', NaN, 'resid', NaN, 'err', '', 'Ms', [], 'gt', [], 'tubeCount', '', ...
    'buck', NaN, 'mass1', NaN, 'mass2', NaN, 'pts1', NaN, 'pts2', NaN);
try
    [Ms, o] = msSize(I5, car5, M0, LC5, opt, so);
    R = bfeR3Solve(Ms, I5.S, struct('clear', false));
    r.fail = o.fail; r.K = R.K; r.tube_kg = o.tube_kg; r.gusset_kg = o.gusset_kg; r.mass = o.tube_kg + o.gusset_kg;
    r.pts = msPts(R.K, r.mass); r.nG = o.nGusset; r.hot = o.hot; r.worst = o.worst; r.views = [R.views.FBHS R.views.SIS R.views.MHBS];
    r.zeroModes = R.zeroModes; r.pickFail = nnz(~R.pickupTest.pass); r.nWarn = numel(R.warn); r.passes = o.passes;
    r.resid = max(o.Q.residualRel(:));
    F = R.F; isP = ismember(F.cls(:), {'plate', 'engine'});
    [~, loc] = ismember(o.Q.lab, F.lab(:)); tb = loc > 0; tb(tb) = ~isP(loc(tb)); bu = max(o.Q.butil, [], 2); r.buck = max([0; bu(tb)]);
    r.mass1 = o.tube_kg + 0.040 * o.hot; r.mass2 = o.tube_kg + 0.080 * o.hot; r.pts1 = msPts(R.K, r.mass1); r.pts2 = msPts(R.K, r.mass2);
    r.ok = o.fail == 0 && all(r.views == 0) && R.zeroModes == 6 && R.K >= 749 && r.buck <= 1 && r.pickFail <= 3;
    r.Ms = Ms; r.gt = o.Q.gtable;
    [u, ~, ic] = unique(F.tube(~isP)); L = F.L(~isP); s = '';
    for k = 1:numel(u), s = [s sprintf('%s %.2fm ', u{k}, sum(L(ic == k)) / 1000)]; end %#ok<AGROW>
    r.tubeCount = strtrim(s);
catch e
    r.err = e.message;
end
end
