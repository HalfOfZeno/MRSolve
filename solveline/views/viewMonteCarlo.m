function V = viewMonteCarlo(out)
%VIEWMONTECARLO View payload of the evaluate stage 'monteCarlo' (stageMonteCarlo), schema 2 (15 Nov 2026).
% Schema 2: the design description moved to .designText (schema 1 overwrote it with the design points).
%
%   V = viewMonteCarlo(out)     out = stageMonteCarlo output
%
% What the Robustness page (dashboard M2) draws, already binned, so the page never touches 2e4 samples:
% V (units: points)
%   .schema 2  .stage 'monteCarlo'  .specId .specHash .fidelity .ctx .designText .nSamples .seed
%   .factors     1 x k: .name .path .mode .dist .mean .sd .lo .hi .source .varianceShare
%   .stats       .uncapped / .capped (mean sd P10 P50 P90 nominal nominalSurrogate), .perEventCapped (names P10 P50 P90 mean)
%   .hist        .uncapped / .capped: .edges (1 x 41) .counts (1 x 40) over the sample range - the score distribution
%   .cdf         .capped: .x (1 x 101 points) .p (0..1) - "probability of scoring at least x" = 1 - p
%   .design      one row per design point: .x (physical factor values, 1 x k) .uncapped .capped .bars .boundActive
%                .looErrUncapped .looErrCapped (surrogate check at that point)
%   .surrogate   .looMaxErr_pts .rmsLoo_s (per response) .responseNames
%   .warnings    the run's factor warnings + the independence note
% Pure reshaping of out: no solver, scorer or file call (tests/app/test_viz_readonly.m checks views/).
V = struct('schema', 2, 'stage', 'monteCarlo', 'specId', char(out.specId), 'specHash', char(out.specHash), ...
    'fidelity', char(out.fidelity), 'ctx', out.ctx, 'designText', char(out.design), 'nSamples', out.mc.N, 'seed', out.mc.seed);
F = out.factors;
fac = struct('name', {}, 'path', {}, 'mode', {}, 'dist', {}, 'mean', {}, 'sd', {}, 'lo', {}, 'hi', {}, 'source', {}, 'varianceShare', {});
for j = 1:numel(F)
    fac(j) = struct('name', F(j).name, 'path', F(j).path, 'mode', F(j).mode, 'dist', F(j).dist, 'mean', F(j).mean, ...
        'sd', F(j).sd, 'lo', F(j).lo, 'hi', F(j).hi, 'source', F(j).source, 'varianceShare', out.varianceShare(j));
end
V.factors = fac;
V.stats = out.stats;
V.hist = struct('uncapped', histOf(out.mc.uncapped), 'capped', histOf(out.mc.capped));
x = sort(out.mc.capped); n = numel(x);
V.cdf = struct('capped', struct('x', x(max(1, round(linspace(1, n, 101))))', 'p', linspace(0, 1, 101)));
P = out.points; nd = numel(P.uncapped);
d = struct('x', {}, 'uncapped', {}, 'capped', {}, 'bars', {}, 'boundActive', {}, 'looErrUncapped', {}, 'looErrCapped', {});
for i = 1:nd
    d(i) = struct('x', out.X(i, :), 'uncapped', P.uncapped(i), 'capped', P.capped(i), 'bars', P.bars(i, :), ...
        'boundActive', P.boundActive(i), 'looErrUncapped', out.loo.uncappedErr_pts(i), 'looErrCapped', out.loo.cappedErr_pts(i));
end
V.design = d;
V.surrogate = struct('looMaxErr_pts', max(abs(out.loo.uncappedErr_pts)), 'rmsLoo_s', out.surrogate.rmsLoo, ...
    'responseNames', {out.responses.names});
w = {};
if isfield(out, 'factorWarnings'), w = reshape(out.factorWarnings, 1, []); end
if isfield(out, 'independence'), w{end + 1} = out.independence; end
V.warnings = w;
end

function h = histOf(x)
lo = min(x); hi = max(x);
if hi <= lo, hi = lo + 1; end
e = linspace(lo, hi, 41);
c = histcounts(x, e);
h = struct('edges', e, 'counts', c);
end
