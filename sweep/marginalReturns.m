function R = marginalReturns(car, path, range, opts)
%MARGINALRETURNS Where the slope dies: the diminishing-returns curve of ANY
% registry parameter (24 Oct 2026). The tornado (carSensitivity) gives the
% slope of the points at the CURRENT design; this sweeps the parameter
% across its range, differentiates the points and reports the KNEE (the
% value past which each further unit buys less than opts.kneeFrac of what
% the first units bought) and the PLATEAU (past which the remaining gain is
% within opts.plateauPts of the best). With a cost per unit it also says
% where the points stop paying for the cost - the break-even.
%
%   R = marginalReturns(car, path)                 registry lo..hi, 9 points
%   R = marginalReturns(car, path, [lo hi], opts)
%   R = marginalReturns(car, path, values, opts)   explicit values
%     path   any carRegistry / hardpointRegistry dotted path; an indexed
%            path such as 'geometry.hpFront.tie.inner0(3)' is allowed
%            (util/setNested.m writes one element of a vector field)
%     opts.n              points over [lo hi] (default 9)
%     opts.metric         'Points' (default; D.9-D.13 total against
%                         opts.bench, default benchFromCar(car) computed
%                         once), an event name (its time, lower is better),
%                         or @(car, eo) -> scalar (higher is better unless
%                         opts.sense = 'min')
%     opts.bench, .V_grid, .n_loops, .mesh_m, .track   passed to the metric
%     opts.kneeFrac       knee threshold on the marginal gain (default 0.10)
%     opts.plateauPts     plateau band on the cumulative gain (default 0.5)
%     opts.costPerUnit, opts.costName   e.g. 0.004, 'kg' (kg per N m/deg):
%                         R.pointsPerCost = marginal points per unit cost,
%                         R.breakEven = first value where it drops below
%                         opts.minPointsPerCost (default 0 = where the
%                         points stop rising at all; set it to what a unit
%                         of the cost is worth elsewhere, e.g. the points
%                         per kg of the mass tornado)
%     opts.monteCarlo     n rule courses per event (default 0): the sweep is
%                         re-run on n Autocross + n Endurance courses from
%                         trackEnsemble (opts.seed, default 1000), scored
%                         with time_score_linear as monteCarloTracks does
%                         (D.11.4 / D.12.13, the best value of the sweep
%                         on each course x opts.benchMargin (0.97) = Tmin)
%     opts.tyreBox        true: the sweep is also run at the tyre prior's
%                         grip extremes (car.tires.unc.lambdaMu) ->
%                         R.kneeGripLo / R.kneeGripHi
%     opts.progress       @(frac, msg)
%
%   R.values, R.metric          the sweep (metric in its natural sign:
%                               points, or seconds for an event)
%   R.benefit                   metric with the sign flipped so that higher
%                               is better (= points, or -time)
%   R.marginal                  central-difference dMetric / dValue
%   R.marginalGain              dBenefit per unit of value moved in the
%                               IMPROVING direction (>= 0 while gaining)
%   R.marginalPerPct            marginalGain per 1 % of the range
%   R.peakMarginal              max marginalGain on the rising side
%   R.direction                 'higher is better' | 'lower is better' |
%                               'flat' (from the sign of the overall trend)
%   R.knee, R.plateau           values (interpolated on a fine grid, not
%                               snapped to the sweep points); NaN when the
%                               slope never dies inside the range
%   R.gainToKnee                benefit gained from the range's worse end
%                               to the knee; R.gainBeyondKnee the rest
%   R.gainTotal, R.best, R.current (the car's value and its benefit)
%   R.pointsPerCost, R.breakEven, R.costToKnee    (with opts.costPerUnit)
%   R.band.mean / .sd / .perCourse (n x nCourses), R.kneePerCourse,
%   R.kneeSpread = [min max]                      (with opts.monteCarlo)
%   R.metricGripLo / Hi, R.kneeGripLo / Hi        (with opts.tyreBox)
%   R.lines                     plain-language summary
%
% Reading it: a knee far below the registry ceiling means the parameter is
% "good enough" early and the rest of the range is weight / cost / effort
% for nothing; a knee that moves with the course (R.kneeSpread wide) is a
% course-dependent decision, not a design decision; a knee that moves with
% grip (kneeGripLo vs kneeGripHi) depends on the tyre data the team does
% not have yet. See docs/CHANGELOG.md 2026-10-24 (marginal returns).
if nargin < 3, range = []; end
if nargin < 4 || isempty(opts), opts = struct(); end
path = char(path);
prog = getfield_or(opts, 'progress', @(f, m) []);
n = getfield_or(opts, 'n', 9);
metric = getfield_or(opts, 'metric', 'Points');
kneeFrac = getfield_or(opts, 'kneeFrac', 0.10);
plateauPts = getfield_or(opts, 'plateauPts', 0.5);
nMC = getfield_or(opts, 'monteCarlo', 0);
tyreBox = getfield_or(opts, 'tyreBox', false);
t0 = tic;

% ---- the sweep values -----------------------------------------------------
[lo, hi, label, units] = registryRow(car, path);
if isempty(range)
    if isnan(lo) || isnan(hi)
        error('marginalReturns:range', 'No registry bounds for ''%s'' - pass range = [lo hi] or a vector of values.', path);
    end
    values = linspace(lo, hi, n);
elseif numel(range) == 2
    values = linspace(range(1), range(2), n);
else
    values = sort(double(range(:)'));
end
nV = numel(values);
if nV < 3, error('marginalReturns:n', 'At least 3 sweep values are needed (got %d).', nV); end

% ---- the metric ----------------------------------------------------------
eo = struct();
for f = {'V_grid', 'n_loops', 'mesh_m', 'track', 'bench', 'model'}
    if isfield(opts, f{1}) && ~isempty(opts.(f{1})), eo.(f{1}) = opts.(f{1}); end
end
sense = +1; metricName = 'value';
if isa(metric, 'function_handle')
    metricName = 'custom';
    if strcmpi(getfield_or(opts, 'sense', 'max'), 'min'), sense = -1; end
else
    metricName = char(metric);
    switch lower(metricName)
        case 'points'
            if ~isfield(eo, 'bench')
                prog(0, 'Benchmark (benchFromCar)');
                eo.bench = benchFromCar(car);
            end
            sense = +1;
        case {'autocross', 'skidpad', 'acceleration', 'endurance'}
            sense = -1;                    % a time: lower is better
        otherwise
            error('marginalReturns:metric', 'metric must be ''Points'', an event name or a function handle (got ''%s'').', metricName);
    end
end
ctx = struct('path', path, 'metric', metric, 'metricName', metricName, 'eo', eo, 'sense', sense, ...
    'V_grid', getfield_or(opts, 'V_grid', 0:1:45), 'tracks', []);

% ---- Monte-Carlo courses (built once) ------------------------------------
if nMC > 0
    seed = getfield_or(opts, 'seed', 1000);
    prog(0.02, sprintf('%d rule courses per event', nMC));
    c0 = carDerive(car);
    veh0 = build_vehicle(c0); ggv0 = build_ggv(veh0, ctx.V_grid);
    to = struct('seed', seed, 'veh', veh0, 'ggv', ggv0, 'V_grid', ctx.V_grid);
    ctx.tracks = struct('autocross', {trackEnsemble('autocross', nMC, c0, to)}, ...
                        'endurance', {trackEnsemble('endurance', nMC, c0, to)});
end

% ---- evaluate the sweep (nominal, per course, tyre box) ------------------
M = nan(1, nV); mcA = nan(nV, nMC); mcE = nan(nV, nMC);
Mlo = nan(1, nV); Mhi = nan(1, nV);
lam = [1 1];
if tyreBox
    u = getfield_or(getfield_or(car, 'tires', struct()), 'unc', struct());
    lam = getfield_or(u, 'lambdaMu', [0.85 1.08]);
end
nEval = nV * (1 + 2 * tyreBox);
k = 0;
for i = 1:nV
    carK = applyValue(car, path, values(i));
    prog(0.05 + 0.9 * k / nEval, sprintf('%s = %.4g (%d / %d)', label, values(i), i, nV)); k = k + 1;
    E = evalPoint(carK, ctx);
    M(i) = E.metric;
    if nMC > 0, mcA(i, :) = E.autocross_s; mcE(i, :) = E.endurance_s; end
    if tyreBox
        prog(0.05 + 0.9 * k / nEval, sprintf('%s = %.4g, grip lo', label, values(i))); k = k + 1;
        Elo = evalPoint(scaleGrip(carK, lam(1)), setfield(ctx, 'tracks', []));  %#ok<SFLD>
        Mlo(i) = Elo.metric;
        prog(0.05 + 0.9 * k / nEval, sprintf('%s = %.4g, grip hi', label, values(i))); k = k + 1;
        Ehi = evalPoint(scaleGrip(carK, lam(2)), setfield(ctx, 'tracks', []));  %#ok<SFLD>
        Mhi(i) = Ehi.metric;
    end
end

% ---- analysis -------------------------------------------------------------
R = struct();
R.path = path; R.label = label; R.units = units; R.metricName = metricName;
R.values = values; R.metric = M;
R.sense = sense;                                 % benefit = sense * metric (+1 points / custom, -1 a time)
R.benefit = sense * M;
R.marginal = gradient(M, values);
A = kneeAnalysis(values, R.benefit, kneeFrac, plateauPts);
R.direction = A.direction;
R.marginalGain = A.marginalGain;                 % at the sweep points, along the improving direction
R.marginalPerPct = A.marginalGain * (values(end) - values(1)) / 100;
R.peakMarginal = A.peakMarginal;
R.knee = A.knee; R.plateau = A.plateau;
R.gainToKnee = A.gainToKnee; R.gainBeyondKnee = A.gainBeyondKnee;
R.gainTotal = A.gainTotal; R.best = A.best;
R.kneeFrac = kneeFrac; R.plateauPts = plateauPts;
R.fine = A.fine;                                 % the interpolated curve the knee was read from
cur = getNested(car, path, NaN);
R.current = struct('value', cur, 'benefit', NaN);
if isfinite(cur) && cur >= min(values) && cur <= max(values)
    R.current.benefit = interp1(values, R.benefit, cur, 'pchip');
end
% costing
if isfield(opts, 'costPerUnit') && ~isempty(opts.costPerUnit) && opts.costPerUnit > 0
    R.costPerUnit = opts.costPerUnit; R.costName = getfield_or(opts, 'costName', 'unit');
    R.pointsPerCost = A.marginalGain / opts.costPerUnit;    % benefit per unit cost, at the sweep points
    minPPC = getfield_or(opts, 'minPointsPerCost', 0);
    R.minPointsPerCost = minPPC;
    ppcFine = A.fine.marginalGain / opts.costPerUnit;
    iBE = find(ppcFine < minPPC & A.fine.t > 0, 1);
    if isempty(iBE), R.breakEven = NaN; else, R.breakEven = A.fine.x(iBE); end
    if isfinite(R.knee) && isfinite(cur), R.costToKnee = abs(R.knee - cur) * opts.costPerUnit; else, R.costToKnee = NaN; end
end
% Monte Carlo over courses
if nMC > 0
    margin = getfield_or(opts, 'benchMargin', 0.97);
    P = nan(nV, nMC);
    for c = 1:nMC
        TminA = margin * min(mcA(:, c)); TminE = margin * min(mcE(:, c));
        for i = 1:nV
            P(i, c) = time_score_linear(mcA(i, c), TminA, 1.45 * TminA, 118.5, 6.5) ...
                    + time_score_linear(mcE(i, c), TminE, 1.45 * TminE, 250, 25) + 25;   % laps score assumed full (as monteCarloTracks)
        end
    end
    R.band = struct('perCourse', P, 'mean', mean(P, 2)', 'sd', std(P, 0, 2)', ...
        'autocross_s', mcA, 'endurance_s', mcE, 'n', nMC, 'seed', getfield_or(opts, 'seed', 1000), ...
        'note', 'Autocross + Endurance points over rule courses (D.11.4 / D.12.13; best sweep value x benchMargin = Tmin): a shape to compare with the nominal curve, not the nominal total');
    R.tracks = ctx.tracks;
    R.kneePerCourse = nan(1, nMC); R.plateauPerCourse = nan(1, nMC);
    for c = 1:nMC
        Ac = kneeAnalysis(values, P(:, c)', kneeFrac, plateauPts);
        R.kneePerCourse(c) = Ac.knee; R.plateauPerCourse(c) = Ac.plateau;
    end
    Am = kneeAnalysis(values, R.band.mean, kneeFrac, plateauPts);
    R.kneeMeanCourse = Am.knee;
    kk = R.kneePerCourse(isfinite(R.kneePerCourse));
    if isempty(kk), R.kneeSpread = [NaN NaN]; else, R.kneeSpread = [min(kk) max(kk)]; end
end
% tyre box
if tyreBox
    R.lambdaMu = lam;
    R.metricGripLo = Mlo; R.metricGripHi = Mhi;
    Alo = kneeAnalysis(values, sense * Mlo, kneeFrac, plateauPts);
    Ahi = kneeAnalysis(values, sense * Mhi, kneeFrac, plateauPts);
    R.kneeGripLo = Alo.knee; R.kneeGripHi = Ahi.knee;
    R.plateauGripLo = Alo.plateau; R.plateauGripHi = Ahi.plateau;
end
R.time_s = toc(t0);
R.lines = summaryLines(R);
prog(1, 'Done');
end

% ======================================================================
function E = evalPoint(carK, ctx)
% THE one place a lap sim is called: the nominal metric and, when ctx.tracks
% holds the rule courses, the Autocross / Endurance times on every course
E = struct('metric', NaN, 'autocross_s', [], 'endurance_s', []);
val = sweepMetric(carK, ctx.metric, ctx.eo);
if isstruct(val)
    error('marginalReturns:metric', 'The metric must return a scalar (got a struct with fields %s).', strjoin(fieldnames(val)', ', '));
end
if strcmpi(ctx.metricName, 'points'), val = -val; end       % sweepMetric returns minus the score (a cost)
E.metric = double(val);
if ~isempty(ctx.tracks)
    cK = carDerive(carRederiveTotals(carK));
    veh = build_vehicle(cK); ggv = build_ggv(veh, ctx.V_grid);
    trA = ctx.tracks.autocross; trE = ctx.tracks.endurance;
    E.autocross_s = nan(1, numel(trA)); E.endurance_s = nan(1, numel(trE));
    for c = 1:numel(trA)
        out = runEvent(cK, 'Autocross', struct('track', trA{c}, 'veh', veh, 'ggv', ggv));
        E.autocross_s(c) = out.res.lap_time;
    end
    for c = 1:numel(trE)
        out = runEvent(cK, 'Endurance', struct('track', trE{c}, 'veh', veh, 'ggv', ggv));
        E.endurance_s(c) = out.res.lap_time;
    end
end
end

function c = applyValue(car, path, v)
c = setNested(car, path, v);
c = carRederiveTotals(c);
if (startsWith(path, 'geometry.') || startsWith(path, 'chassis.')) && isfield(c, 'derived')
    c = rmfield(c, 'derived');                    % kinematics re-derive (the cache key changes anyway)
end
end

function c = scaleGrip(car, lambda)
% the tyre prior's grip-level factor (tires/tireEnsemble.m applyTireFactors)
c = car; tp = c.tires;
tp.pDy1 = tp.pDy1 * lambda; tp.pDy2 = tp.pDy2 * lambda;
tp.pDx1 = tp.pDx1 * lambda; tp.pDx2 = tp.pDx2 * lambda;
if isfield(tp, 'muy0'), tp.muy0 = tp.pDy1; end
if isfield(tp, 'mux0'), tp.mux0 = tp.pDx1; end
if isfield(tp, 'muyAssumed'), tp.muyAssumed = tp.muyAssumed * lambda; end
c.tires = tp;
end

function [lo, hi, label, units] = registryRow(car, path)
lo = NaN; hi = NaN; label = path; units = '';
try
    Rg = carRegistry();
    i = find(Rg.path == string(path), 1);
    if ~isempty(i)
        lo = Rg.lo(i); hi = Rg.hi(i); label = char(Rg.label(i)); units = char(Rg.units(i)); return
    end
catch
end
try
    Rh = hardpointRegistry(car);
    i = find(string(Rh.path) == string(path), 1);
    if ~isempty(i)
        lo = Rh.lo(i); hi = Rh.hi(i); label = char(string(Rh.label(i)));
        if ismember('units', Rh.Properties.VariableNames), units = char(string(Rh.units(i))); else, units = 'mm'; end
    end
catch
end
end

function A = kneeAnalysis(x, B, kneeFrac, plateauPts)
% x ascending sweep values, B the benefit (higher = better) at them.
% Walks the range in the IMPROVING direction (sign of the overall trend),
% interpolates the benefit on a fine grid (pchip, shape-preserving) and
% reads the knee / plateau off the rising side of its peak.
x = x(:)'; B = B(:)';
A = struct('direction', 'flat', 'marginalGain', zeros(size(x)), 'peakMarginal', 0, 'knee', NaN, 'plateau', NaN, ...
    'gainToKnee', 0, 'gainBeyondKnee', 0, 'gainTotal', 0, 'best', struct('value', NaN, 'benefit', NaN), ...
    'fine', struct('x', [], 't', [], 'benefit', [], 'marginalGain', []));
ok = isfinite(B);
if nnz(ok) < 3, return, end
x = x(ok); B = B(ok);
span = max(B) - min(B);
scale = max(abs(B(:))); if scale == 0, scale = 1; end
if span <= 1e-9 * scale
    A.fine = struct('x', x, 't', x - x(1), 'benefit', B - B(1), 'marginalGain', zeros(size(x)));
    [A.best.benefit, ib] = max(B); A.best.value = x(ib);
    return
end
p = polyfit((x - x(1)) / (x(end) - x(1)), B, 1);
if p(1) >= 0, A.direction = 'higher is better'; xw = x; Bw = B;
else, A.direction = 'lower is better'; xw = fliplr(x); Bw = fliplr(B); end
t = abs(xw - xw(1));                              % distance walked in the improving direction
gain = Bw - Bw(1);
A.marginalGain = gradient(gain, t);
if strcmp(A.direction, 'lower is better'), A.marginalGain = fliplr(A.marginalGain); end   % back to the x order
% fine grid
nF = max(201, 20 * numel(x));
tf = linspace(t(1), t(end), nF);
gf = interp1(t, gain, tf, 'pchip');
mf = gradient(gf, tf);
xf = xw(1) + sign(xw(end) - xw(1)) * tf;
A.fine = struct('x', xf, 't', tf, 'benefit', gf, 'marginalGain', mf);
[gmax, ipk] = max(gf);
A.gainTotal = gmax;
A.best = struct('value', xf(ipk), 'benefit', Bw(1) + gmax);
rising = 1:ipk;
A.peakMarginal = max(mf(rising));
if A.peakMarginal <= 0, return, end
[~, imx] = max(mf(rising));
iK = find(mf(imx:ipk) < kneeFrac * A.peakMarginal, 1);
if ~isempty(iK)
    iK = imx + iK - 1;
    A.knee = xf(iK); A.gainToKnee = gf(iK);
else
    if ipk < nF, A.knee = xf(ipk); A.gainToKnee = gf(ipk); end   % the curve turns over inside the range: the peak is the knee
end
A.gainBeyondKnee = gmax - A.gainToKnee;
iP = find(gf >= gmax - plateauPts, 1);
if ~isempty(iP), A.plateau = xf(iP); end
end

function L = summaryLines(R)
L = {};
u = R.units; if isempty(u), u = '-'; end
what = R.metricName; if strcmpi(what, 'points'), what = 'points'; elseif strcmpi(what, 'custom'), what = 'metric'; else, what = [what ' time']; end
L{end+1} = sprintf('%s (%s) swept %.4g .. %.4g %s in %d steps on %s: %s.', R.label, R.path, R.values(1), R.values(end), u, numel(R.values), what, R.direction);
if strcmp(R.direction, 'flat')
    L{end+1} = 'The metric does not respond to this parameter over the range (no slope to kill): nothing to buy here.';
    return
end
L{end+1} = sprintf('Peak marginal gain %.3g per %s (%.3g per 1 %% of the range); %.2f at stake end to end.', R.peakMarginal, u, max(R.marginalPerPct), R.gainTotal);
if isfinite(R.knee)
    L{end+1} = sprintf('Knee at %.4g %s: %.2f of the gain is earned by then, %.2f remains beyond it (threshold %.0f %% of the peak slope).', R.knee, u, R.gainToKnee, R.gainBeyondKnee, 100 * R.kneeFrac);
else
    L{end+1} = 'No knee inside the range: the slope never drops below the threshold, so the parameter is still paying at the range edge.';
end
if isfinite(R.plateau)
    L{end+1} = sprintf('Plateau from %.4g %s: beyond it the remaining gain is within %.2f of the best.', R.plateau, u, R.plateauPts);
end
if isfinite(R.current.value)
    if isfinite(R.current.benefit) && isfinite(R.knee)
        side = 'below'; if strcmp(R.direction, 'higher is better') && R.current.value >= R.knee, side = 'beyond'; end
        if strcmp(R.direction, 'lower is better') && R.current.value <= R.knee, side = 'beyond'; end
        L{end+1} = sprintf('The car sits at %.4g %s, %s the knee (%.2f from the best in the range).', R.current.value, u, side, max(R.benefit) - R.current.benefit);
    else
        L{end+1} = sprintf('The car sits at %.4g %s (outside the swept range).', R.current.value, u);
    end
end
if isfield(R, 'pointsPerCost')
    if isfinite(R.breakEven)
        L{end+1} = sprintf('Cost %.3g %s per %s: the gain falls below %.3g per %s at %.4g %s (break-even).', R.costPerUnit, R.costName, u, R.minPointsPerCost, R.costName, R.breakEven, u);
    else
        L{end+1} = sprintf('Cost %.3g %s per %s: the gain never falls below %.3g per %s inside the range.', R.costPerUnit, R.costName, u, R.minPointsPerCost, R.costName);
    end
end
if isfield(R, 'band')
    nk = nnz(isfinite(R.kneePerCourse));
    L{end+1} = sprintf('Over %d rule courses per event the knee sits at %.4g .. %.4g %s (%d of %d courses show one; mean-curve knee %.4g): %s.', ...
        R.band.n, R.kneeSpread(1), R.kneeSpread(2), u, nk, R.band.n, R.kneeMeanCourse, ...
        ternary(isfinite(R.kneeSpread(1)) && (R.kneeSpread(2) - R.kneeSpread(1)) < 0.15 * abs(R.values(end) - R.values(1)), ...
        'a design decision (the knee does not move with the course)', 'a course-dependent decision (the knee moves with the course)'));
end
if isfield(R, 'kneeGripLo')
    L{end+1} = sprintf('Tyre grip box (lambdaMu %.2f / %.2f): knee %.4g at low grip, %.4g at high grip%s.', R.lambdaMu(1), R.lambdaMu(2), R.kneeGripLo, R.kneeGripHi, ...
        ternary(isfinite(R.kneeGripLo) && isfinite(R.kneeGripHi) && abs(R.kneeGripHi - R.kneeGripLo) < 0.15 * abs(R.values(end) - R.values(1)), ...
        ' - the decision survives the missing tyre data', ' - the decision depends on the tyre data the team does not have yet'));
end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
