function D = adaptiveSurface(fun, lo, hi, opts)
%ADAPTIVESURFACE Response surface built ADAPTIVELY (16 Nov 2026): a space-filling start, then batches placed by
% expected improvement on a Gaussian-process surrogate (Bayesian optimisation; Jones, Schonlau & Welch 1998 "EGO";
% Rasmussen & Williams 2006), evaluated in parallel. Replaces a fixed Latin hypercube where the surface exists to be
% OPTIMISED on: samples go where the optimum may be, not evenly everywhere.
%
%   D = adaptiveSurface(fun, lo, hi)
%   D = adaptiveSurface(fun, lo, hi, opts)
%   fun(x, hint) -> r  one sample: x 1 x k physical; hint = the finished result nearest to x in coded space (or []),
%                      for warm starts; r a struct with .ok (logical) and .y (the objective to MAXIMISE), any other fields
%   opts .n0 (default 5 k) initial maximin-LHS points   .batch (4) points per round   .budget (60) total samples
%        .tolEI (1) stop once the best expected improvement in a round is below it (objective units)
%        .nExplore (1) points per batch placed at the largest predicted sd instead (keeps the surface honest away from
%        the incumbent)   .minDist (0.15) minimum coded distance between points of one batch   .nCand (4000)
%        .seed (61)   .pool (parallel pool or [] = serial)   .log (@(text) ...) progress sink   .saveFcn (@(D) ...)
%   D .X (n x k) .R (n x 1 struct, fun's results) .y (n x 1) .ok .round (n x 1: 0 = initial) .model (gpSurrogate on
%     the ok points) .history (per round: n, bestY, maxEI, rmsLoo) .lo .hi .stopReason
%
% EXPECTED IMPROVEMENT (maximisation): with GP mean mu, sd s and incumbent best y*, z = (mu - y*) / s,
% EI = (mu - y*) Phi(z) + s phi(z) - large where the surface promises more than the best so far OR knows little. A batch
% takes the top-EI candidates at least minDist apart (a cheap local-penalisation rule), plus nExplore max-sd points.
if nargin < 4, opts = struct(); end
k = numel(lo); n0 = getfield_or(opts, 'n0', 5 * k); q = getfield_or(opts, 'batch', 4);
budget = getfield_or(opts, 'budget', 60); tolEI = getfield_or(opts, 'tolEI', 1);
nEx = getfield_or(opts, 'nExplore', 1); dmin = getfield_or(opts, 'minDist', 0.15); nC = getfield_or(opts, 'nCand', 4000);
pool = getfield_or(opts, 'pool', []); logf = getfield_or(opts, 'log', @(t) []); savef = getfield_or(opts, 'saveFcn', @(D) []);
rng(getfield_or(opts, 'seed', 61));
code = @(x) 2 * (x - lo) ./ (hi - lo) - 1; uncode = @(z) lo + (z + 1) / 2 .* (hi - lo);
D = struct('X', zeros(0, k), 'R', [], 'y', zeros(0, 1), 'ok', false(0, 1), 'round', zeros(0, 1), 'model', [], ...
    'history', struct('n', {}, 'bestY', {}, 'maxEI', {}, 'rmsLoo', {}), 'lo', lo, 'hi', hi, 'stopReason', '');
Z0 = 2 * lhsdesign(n0, k, 'criterion', 'maximin', 'iterations', 200) - 1;
D = runBatch(D, uncode(Z0), 0);
r = 0;
while numel(D.y) < budget
    r = r + 1;
    ok = D.ok; M = gpSurrogate(code(D.X(ok, :)), D.y(ok)); D.model = M; ystar = max(D.y(ok));
    Zc = 2 * rand(nC, k) - 1;
    [mu, s] = predict(M.models{1}, Zc); s = max(s, 1e-9);
    z = (mu - ystar) ./ s; ei = (mu - ystar) .* normcdf(z) + s .* normpdf(z);
    D.history(end + 1) = struct('n', numel(D.y), 'bestY', ystar, 'maxEI', max(ei), 'rmsLoo', M.rmsLoo);
    logf(sprintf('round %d: %d samples, best %.2f, max EI %.2f, GP rms LOO %.2f', r, numel(D.y), ystar, max(ei), M.rmsLoo));
    if max(ei) < tolEI, D.stopReason = sprintf('max expected improvement %.2f < %.2f', max(ei), tolEI); break, end
    nb = min(q, budget - numel(D.y)); pick = zeros(0, k); taken = code(D.X);
    [~, o] = sort(ei, 'descend');
    for j = o'
        if size(pick, 1) >= nb - min(nEx, nb - 1), break, end
        if all(vecnorm([taken; pick] - Zc(j, :), 2, 2) >= dmin), pick(end + 1, :) = Zc(j, :); end %#ok<AGROW>
    end
    [~, o] = sort(s, 'descend');
    for j = o'
        if size(pick, 1) >= nb, break, end
        if all(vecnorm([taken; pick] - Zc(j, :), 2, 2) >= dmin), pick(end + 1, :) = Zc(j, :); end %#ok<AGROW>
    end
    if isempty(pick), D.stopReason = 'no candidate far enough from the samples (minDist)'; break, end
    D = runBatch(D, uncode(pick), r);
end
if isempty(D.stopReason), D.stopReason = sprintf('budget %d reached', budget); end
ok = D.ok; D.model = gpSurrogate(code(D.X(ok, :)), D.y(ok));
savef(D);

    function D = runBatch(D, Xb, rr)
        n = size(Xb, 1); hints = cell(n, 1);
        for i = 1:n
            if any(D.ok)
                Zd = code(D.X(D.ok, :)); [~, j] = min(vecnorm(Zd - code(Xb(i, :)), 2, 2));
                Rk = D.R(D.ok); hints{i} = Rk(j);
            end
        end
        res = cell(n, 1);
        if ~isempty(pool)
            for i = 1:n, F(i) = parfeval(pool, fun, 1, Xb(i, :), hints{i}); end %#ok<AGROW>
            for i = 1:n, [ii, rv] = fetchNext(F); res{ii} = rv; logf(sample(Xb(ii, :), rv, rr)); end
        else
            for i = 1:n, res{i} = fun(Xb(i, :), hints{i}); logf(sample(Xb(i, :), res{i}, rr)); end
        end
        for i = 1:n
            rv = res{i}; D.X(end + 1, :) = Xb(i, :); D.ok(end + 1, 1) = logical(rv.ok);
            D.y(end + 1, 1) = rv.y; D.round(end + 1, 1) = rr;
            if isempty(D.R), D.R = rv; else, D.R(end + 1, 1) = rv; end
        end
        savef(D);
    end
end

function t = sample(x, r, rr)
t = sprintf('  [round %d] %s -> %s', rr, mat2str(x, 4), mat2str(r.y, 6));
end
