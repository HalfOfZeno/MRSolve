function out = stageMonteCarlo(spec, in, rc)
%STAGEMONTECARLO Evaluate stage 'Monte Carlo': the FS 2027 points of the spec's car as a DISTRIBUTION (P10/P50/P90)
% over the car's stated uncertainties, through a response surface of the event times (MRSolve Step 5, 15 Nov 2026).
%
%   def = stageMonteCarlo()               stage definition (runSolveline reads it)
%   out = stageMonteCarlo(spec, in, rc)   run it (runSolveline calls this):
%         runSolveline('MR002G', 'evaluate', struct('stages', {{'monteCarlo'}}))
%
% WHY A SURROGATE. One fsScoreCar call is ~130 s (bar search, grip calibration, every course). A direct Monte Carlo
% of 2e4 cars would take a month. The score is a smooth function of a few uncertain inputs EXCEPT where the
% rules bend it (A 1.2.8 caps, the efficiency formula), and the bends sit in the points, not in the times. So the stage:
%   1. scores the car at a face-centred central composite design over the factor ranges (ccfDesign: 15 cars for
%      3 factors). Each car is a full fsScoreCar, so the bars are re-optimised at every point (the team re-tunes
%      the bars for the car it actually has);
%   2. fits each EVENT TIME (accel, skidpad, every autocross course, every endurance lap) and each endurance fuel
%      per lap with a full quadratic in the coded factors (quadSurrogate);
%   3. samples the factor distributions (truncnormSample, seeded) and scores every sample's predicted times through
%      fsScoreTimes - the same pure function fsScoreCar uses, so the caps and the Efficiency formula apply exactly.
% Surrogate quality is MEASURED, not assumed: the leave-one-out (PRESS) times at every design point are scored and
% compared with that point's real score (gate: max |error| on the uncapped total <= looTol_pts).
% Analogy: you don't crash-test every car off the line - you crash a planned few, fit how deformation scales with
% speed and mass, and check the fit against a test you left out.
%
% FACTORS (default: read from the car, so the spec states its own uncertainty, ledger L-S5-cfdFactor / L-S5-driver)
%   aero.cfdFactor  'set'    car.aero.cfdFactorUncertainty (MR002G: truncnormal 0.80 +- 0.10 on [0.60 1.00])
%   driver.skill    'set'    car.driver.skillUncertainty   (MR002G: truncnormal 0.95 +- 0.025 on [0.90 1.00])
%   muY             'tirePhysical'  car.tires.gripUncertainty (MR002G: truncnormal 1.00 +- 0.06 on [0.85 1.08] x prior;
%                   HELD: active = false until the TTC data arrive - an inactive statement is skipped, with a warning)
%   aero.CD         'scale'  1 +- CdA_band from car.aero.cfdFactorUncertainty (truncnormal 1 +- band/2 on
%                            [1 - band, 1 + band]): the CFD drag has no published correlation error, so it is a
%                            numerical band
%   'tirePhysical' mode: .path is a tirePhysicalParams field (e.g. 'muY'); x scales the car tyre's value and the MF
%   coefficients are refitted (tireFromPhysical; muX keeps its ratio to muY, so 'muY' scales the whole grip level).
%   Every design point is refitted, the centre included, so the surface is consistent.
%   Factors are sampled INDEPENDENTLY (no evidence for a CFD lift / drag error correlation; stated in the output).
%   A factor whose source field is missing is left out with a warning.
%
% STAGE OPTIONS (opts.stageOpts.monteCarlo, all optional)
%   .fidelity .ctx .fsOpts   as stage score (default 'qss', 'FS2027_ctx_v2b', struct())
%   .factors    struct array overriding the defaults: .name .path .mode ('set' | 'scale' | 'tirePhysical') .dist .mean
%               .sd .lo .hi .source
%   .extraFactors  struct array APPENDED to the car's own factors (a judgement the spec does not state yet, e.g. the
%               tyre grip box: the run then says so in its factor list)
%   .nSamples   default 20000      .seed  default 1      .looTol_pts  default 3
%
% OUTPUT out (points, s)
%   .specId .specHash .ctx .fidelity .factors (resolved)  .design .Z (coded) .X (physical)
%   .points   one row per design point: .uncapped .capped .cappedWithEff (totals), .bars, .boundActive
%   .responses .names (1 x m) .Y (n x m, s and kg)  .lapLength_m (endurance courses, from the centre point)
%   .surrogate (quadSurrogate) .loo .uncappedErr_pts .cappedErr_pts (n x 1, LOO-predicted minus real totals)
%   .mc  .N .seed .Xs (N x k) .uncapped .capped .cappedWithEff (N x 1) .perEventCapped (N x 4)
%   .stats (per metric: mean sd P10 P50 P90; .nominal = the real score of the centre design point when the factor
%          means sit at the range centres (else NaN); .nominalSurrogate = the surrogate at the factor means)
%   .varianceShare  1 x k: Var of the capped total with ONE factor sampled (others at their means), normalised by
%                   the sum - a main-effect ranking, not a Sobol index (interactions are left out)
%   .timing
if nargin == 0
    out = definition(); return
end
t0 = tic;
rc.checkCancel();
rc.progress(0, sprintf('buildCar(''%s'')', spec.id));
car = buildCar(spec.id);
[F, fw] = resolveFactors(car, in.factors, in.extraFactors);
k = numel(F);
if k == 0, error('MRSolve:monteCarlo:noFactors', 'Car %s states no uncertainty (no factors): nothing to sample.', spec.id); end
c = arrayfun(@(f) (f.lo + f.hi) / 2, F); h = arrayfun(@(f) (f.hi - f.lo) / 2, F);
mean0 = arrayfun(@(f) f.mean, F); zMean = (mean0 - c) ./ h;
[Z, designText] = makeDesign(in.design, k, zMean);
X = c + Z .* h;
n = size(Z, 1);

% ---------------------------------------------------------------- 1. score the design
P = struct('uncapped', NaN(n, 1), 'capped', NaN(n, 1), 'cappedWithEff', NaN(n, 1), 'bars', NaN(n, 2), 'boundActive', false(n, 1));
Y = []; names = {}; Lap = []; tEach = NaN(n, 1);
iC = find(all(abs(Z - zMean) <= 1e-12, 2), 1);
if isempty(iC), iC = find(all(Z == 0, 2), 1); end
order = [iC, setdiff(1:n, iC)];                        % the nominal (or centre) car first: and the lap lengths
for q = 1:n
    i = order(q);
    rc.checkCancel();
    rc.progress(0.02 + 0.9 * (q - 1) / n, sprintf('design point %d/%d: %s', q, n, pointText(F, X(i, :))));
    ci = applyFactors(car, F, X(i, :));
    ts = tic; S = fsScoreCar(ci, in.ctx, in.fidelity, in.fsOpts); tEach(i) = toc(ts);
    [y, nm, L] = responseRow(S);
    if isempty(Y), Y = NaN(n, numel(y)); names = nm; Lap = L; end
    if ~isempty(L) && ~isempty(Lap) && max(abs(L - Lap)) > 1e-6 * max(Lap)
        fw{end + 1} = sprintf('endurance lap lengths differ at design point %d (%s vs %s m): the fuel model sees another course', i, mat2str(L, 6), mat2str(Lap, 6)); %#ok<AGROW>
    end
    Y(i, :) = y;
    P.uncapped(i) = S.pointsUncapped.total; P.capped(i) = S.pointsCapped.total;
    P.cappedWithEff(i) = S.pointsCapped.totalWithEfficiency;
    P.bars(i, :) = S.bars; P.boundActive(i) = S.boundActive;
end
times0 = rowTimes(Y(iC, :), names, Lap, in.ctx);
src = repmat({'new'}, n, 1);

% ---------------------------------------------------------------- 1b. reuse scored points of earlier runs (checked)
if ~isempty(in.reuse)
    rc.progress(0.9, 'reusing earlier design points (spot check)');
    [Xr, Yr, Pr, srcR, rw] = reusePoints(in, F, names, car, spec, rc);
    fw = [fw, rw];
    Zr = (Xr - c) ./ h;
    if any(abs(Zr(:)) > 1 + 1e-9), error('MRSolve:monteCarlo:reuse', 'A reused point lies outside the current factor ranges.'); end
    Z = [Z; Zr]; X = [X; Xr]; Y = [Y; Yr]; src = [src; srcR];
    for f = fieldnames(P)', P.(f{1}) = [P.(f{1}); Pr.(f{1})]; end
    tEach = [tEach; NaN(size(Xr, 1), 1)];
    n = size(Z, 1);
end

% ---------------------------------------------------------------- 2. fit, and check the fit where we know the answer
rc.progress(0.93, sprintf('fitting the event-time surfaces (%s)', in.surrogate));
switch in.surrogate
    case 'quadratic', M = quadSurrogate(Z, Y);
    case 'gp',        M = gpSurrogate(Z, Y);
    otherwise, error('MRSolve:monteCarlo:surrogate', 'surrogate must be quadratic or gp.');
end
looErr = NaN(n, 1); looErrC = NaN(n, 1);
if all(isfinite(M.loo(:)))
    for i = 1:n
        R = fsScoreTimes(rowTimes(Y(i, :) - M.loo(i, :), names, Lap, in.ctx), in.ctx, effMode(in.fsOpts));
        looErr(i) = R.totalUncapped - P.uncapped(i); looErrC(i) = R.totalCapped - P.capped(i);
    end
end

% ---------------------------------------------------------------- 3. sample
rc.progress(0.95, sprintf('sampling %d cars', in.nSamples));
s = RandStream('mt19937ar', 'Seed', in.seed);
U = rand(s, in.nSamples, k);
Xs = zeros(size(U));
for j = 1:k, Xs(:, j) = truncnormSample(F(j), U(:, j)); end
mcAll = scoreSamples(M, (Xs - c) ./ h, names, Lap, in.ctx, in.fsOpts);
nom = scoreSamples(M, zMean, names, Lap, in.ctx, in.fsOpts);
vs = zeros(1, k); Nv = min(in.nSamples, 4000);
for j = 1:k
    Zj = repmat(zMean, Nv, 1); Zj(:, j) = (Xs(1:Nv, j) - c(j)) / h(j);
    m = scoreSamples(M, Zj, names, Lap, in.ctx, in.fsOpts); vs(j) = var(m.capped);
end

out = struct();
out.specId = spec.id; out.specHash = spec.hash;
out.ctx = struct('name', in.ctx.name, 'hash', in.ctx.hash); out.fidelity = in.fidelity; out.fsOpts = in.fsOpts;
out.factors = F; out.factorWarnings = fw; out.looTol_pts = in.looTol_pts;
out.independence = 'factors sampled independently (no published evidence on correlated CFD lift / drag errors)';
nReused = nnz(~strcmp(src, 'new'));
out.design = sprintf('%s, %d factors, %d points%s, %s surrogate', designText, k, n, ...
    repmat(sprintf(' (%d reused)', nReused), 1, nReused > 0), in.surrogate);
out.Z = Z; out.X = X; out.points = P; out.pointSource = src;
out.responses = struct('names', {names}, 'Y', Y, 'lapLength_m', Lap, 'centreTimes', times0);
out.surrogate = M;
out.loo = struct('uncappedErr_pts', looErr, 'cappedErr_pts', looErrC);
out.mc = struct('N', in.nSamples, 'seed', in.seed, 'Xs', Xs, 'uncapped', mcAll.uncapped, 'capped', mcAll.capped, ...
    'cappedWithEff', mcAll.cappedWithEff, 'perEventCapped', mcAll.perEventCapped);
% the nominal car is a design point when some point sits at the factor means (always for 'lhs'; for 'ccf' when the
% means are the range centres)
iN = find(all(abs(Z - zMean) <= 1e-9, 2), 1);
if ~isempty(iN), pc = @(v) v(iN); else, pc = @(v) NaN; end
out.stats = struct('uncapped', stat(mcAll.uncapped, nom.uncapped, pc(P.uncapped)), ...
    'capped', stat(mcAll.capped, nom.capped, pc(P.capped)), ...
    'cappedWithEff', stat(mcAll.cappedWithEff, nom.cappedWithEff, pc(P.cappedWithEff)));
out.stats.perEventCapped = struct('names', {in.ctx.eventNames}, 'P10', qtl(mcAll.perEventCapped, 0.1), ...
    'P50', qtl(mcAll.perEventCapped, 0.5), 'P90', qtl(mcAll.perEventCapped, 0.9), 'mean', mean(mcAll.perEventCapped, 1));
out.varianceShare = vs / max(sum(vs), eps);
out.timing = struct('fsScoreCar_s', tEach, 'total_s', toc(t0));

end

% ================================================================================================= definition
function def = definition()
def = struct();
def.name = 'monteCarlo';
def.deps = {'fn:fsScoreCar', 'fn:fsScoreTimes', 'fn:buildCar', 'fn:contentHash', 'fn:quadSurrogate', 'fn:gpSurrogate', 'fn:ccfDesign', ...
    'fn:truncnormSample', 'aero', 'brakes', 'car', 'chassis', 'kinematics', 'lapsim', 'mass', 'opt', 'powertrain', ...
    'rules', 'scoring', 'steering', 'structure', 'sweep', 'tires', 'track', 'util', 'vd'};
def.needs = {};
def.options = {'fidelity', 'ctx', 'fsOpts', 'factors', 'extraFactors', 'nSamples', 'seed', 'looTol_pts', 'design', 'surrogate', 'reuse'};
def.inputs = @inputs;
def.gate = @gate;
def.summary = @summary;
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
if ~strcmp(spec.kind, 'name')
    error('MRSolve:monteCarlo:spec', 'Stage monteCarlo needs a spec NAME (buildCar(''%s'')).', spec.id);
end
in = struct();
in.fidelity = lower(char(getfield_or(sopts, 'fidelity', 'qss')));
in.fsOpts = getfield_or(sopts, 'fsOpts', struct());
in.factors = getfield_or(sopts, 'factors', []);
in.extraFactors = getfield_or(sopts, 'extraFactors', []);
in.design = getfield_or(sopts, 'design', 'ccf');
in.surrogate = lower(char(getfield_or(sopts, 'surrogate', 'quadratic')));
in.reuse = getfield_or(sopts, 'reuse', {});
if ischar(in.reuse) || isstring(in.reuse), in.reuse = cellstr(in.reuse); end
in.nSamples = getfield_or(sopts, 'nSamples', 20000);
in.seed = getfield_or(sopts, 'seed', 1);
in.looTol_pts = getfield_or(sopts, 'looTol_pts', 3);
if ~(isscalar(in.nSamples) && in.nSamples >= 100 && in.nSamples == round(in.nSamples))
    error('MRSolve:monteCarlo:nSamples', 'stageOpts.monteCarlo.nSamples must be an integer >= 100.');
end
in.ctx = loadCtx(getfield_or(sopts, 'ctx', 'FS2027_ctx_v2b'), rc.codeRoot);
key = struct('ctxName', in.ctx.name, 'ctxHash', in.ctx.hash, 'fidelity', in.fidelity, 'fsOpts', in.fsOpts, ...
    'factors', in.factors, 'extraFactors', in.extraFactors, 'design', in.design, 'surrogate', in.surrogate, ...
    'reuse', {in.reuse}, 'nSamples', in.nSamples, 'seed', in.seed, 'looTol_pts', in.looTol_pts);
end

function ctx = loadCtx(c, codeRoot)
if isstruct(c), ctx = c;
else
    file = fullfile(codeRoot, 'data', 'scoring', [char(c) '.mat']);
    if ~isfile(file), error('MRSolve:monteCarlo:ctxMissing', 'Scoring context %s not found (%s).', char(c), file); end
    L = load(file, 'ctx'); ctx = L.ctx;
end
if ~strcmp(scoringContextHash(ctx), ctx.hash)
    error('MRSolve:monteCarlo:ctxHash', 'Scoring context %s: its hash does not match its content. Rebuild it.', ctx.name);
end
end

function g = gate(out)
st = out.stats.capped; e = out.loo.uncappedErr_pts;
fin = all(isfinite(out.mc.uncapped)) && all(isfinite(out.mc.capped));
hasLoo = all(isfinite(e));
tol = 3; if isfield(out, 'looTol_pts'), tol = out.looTol_pts; end
pass = fin && hasLoo && max(abs(e)) <= tol;
msg = sprintf('capped P10 / P50 / P90 = %.1f / %.1f / %.1f pts (nominal %.1f); surrogate LOO max |err| %.2f pts uncapped', ...
    st.P10, st.P50, st.P90, st.nominal, max(abs(e)));
w = out.factorWarnings;
if ~hasLoo, w{end + 1} = 'no leave-one-out check: the design has no spare points (1 factor)'; end
if any(out.points.boundActive)
    w{end + 1} = sprintf('anti-roll bars on a box bound at %d of %d design points (decision D4)', nnz(out.points.boundActive), numel(out.points.boundActive));
end
w{end + 1} = out.independence;
g = struct('pass', pass, 'message', msg, 'metrics', struct('P10', st.P10, 'P50', st.P50, 'P90', st.P90, ...
    'nominal', st.nominal, 'looMaxErr_pts', max(abs(e)), 'nDesign', numel(out.points.uncapped), 'nSamples', out.mc.N), ...
    'warnings', {w});
end

function s = summary(out)
s = struct('specId', out.specId, 'ctx', out.ctx, 'fidelity', out.fidelity, 'design', out.design, ...
    'factors', rmfield(out.factors, intersect(fieldnames(out.factors), {'source'})), 'stats', out.stats, ...
    'varianceShare', out.varianceShare, 'looMaxErr_pts', max(abs(out.loo.uncappedErr_pts)), 'timing_s', out.timing.total_s);
end

% ================================================================================================= helpers
function [F, w] = resolveFactors(car, given, extra)
w = {};
proto = struct('name', '', 'path', '', 'mode', 'set', 'dist', 'truncnormal', 'mean', NaN, 'sd', NaN, 'lo', NaN, 'hi', NaN, 'source', '');
if ~isempty(given)
    F = fromStructs(proto, given);
else
    [F, held] = carFactors(car, proto); w = [w, held];
    if isempty(F), w{end + 1} = 'the car states no active uncertainty'; end
end
if ~isempty(extra)
    E = fromStructs(proto, extra);
    for j = 1:numel(E), w{end + 1} = sprintf('extra factor (not car data): %s %s', E(j).name, E(j).source); end %#ok<AGROW>
    F = [F, E];
end
[~, iu] = unique(strcat({F.mode}, ':', {F.path}), 'stable');
if numel(iu) < numel(F), error('MRSolve:monteCarlo:factors', 'A factor path appears twice.'); end
end

function F = fromStructs(proto, given)
F = repmat(proto, 1, numel(given));
for j = 1:numel(given)
    for f = fieldnames(given(j))', F(j).(f{1}) = given(j).(f{1}); end
    if strcmp(F(j).dist, 'uniform') && isnan(F(j).mean), F(j).mean = (F(j).lo + F(j).hi) / 2; end
end
end

function [F, held] = carFactors(car, proto)
F = proto([]); held = {};
au = getNested(car, 'aero.cfdFactorUncertainty', []);
if isstruct(au) && isActive(au)
    F(end + 1) = fill(proto, 'CFD downforce factor', 'aero.cfdFactor', 'set', au);
    if isfield(au, 'CdA_band') && au.CdA_band > 0
        b = au.CdA_band;
        F(end + 1) = fill(proto, 'CdA factor', 'aero.CD', 'scale', struct('dist', 'truncnormal', 'mean', 1, 'sd', b / 2, ...
            'lo', 1 - b, 'hi', 1 + b, 'source', sprintf('+-%g numerical band on the CFD drag (aero.cfdFactorUncertainty.CdA_band)', b)));
    end
end
du = getNested(car, 'driver.skillUncertainty', []);
if isstruct(du) && isActive(du), F(end + 1) = fill(proto, 'driver skill', 'driver.skill', 'set', du); end
tu = getNested(car, 'tires.gripUncertainty', []);                 % 15 Nov 2026 (L-S5-tyreGrip)
if isstruct(tu) && ~isActive(tu)
    held{end + 1} = sprintf('tyre grip held at nominal (tires.gripUncertainty.active = false): %s', getfield_or(tu, 'heldReason', ''));
elseif isstruct(tu)
    q = 'muY'; if isfield(tu, 'quantity'), q = char(tu.quantity); end
    F(end + 1) = fill(proto, sprintf('tyre grip (%s scale)', q), q, 'tirePhysical', tu);
end
end

function f = fill(f, name, path, mode, u)
f.name = name; f.path = path; f.mode = mode;
for g = {'dist', 'mean', 'sd', 'lo', 'hi', 'source'}
    if isfield(u, g{1}), f.(g{1}) = u.(g{1}); end
end
if strcmp(f.dist, 'uniform') && isnan(f.mean), f.mean = (f.lo + f.hi) / 2; end
end

function c = applyFactors(c, F, x)
for j = 1:numel(F)
    if strcmp(F(j).mode, 'tirePhysical')
        p0 = tirePhysicalParams(c.tires);
        if ~isfield(p0, F(j).path), error('MRSolve:monteCarlo:tire', 'Factor %s: ''%s'' is not a tirePhysicalParams field.', F(j).name, F(j).path); end
        [tp, ok, info] = tireFromPhysical(c.tires, struct(F(j).path, x(j) * p0.(F(j).path)));
        if ~ok, error('MRSolve:monteCarlo:tire', 'Factor %s = %g: not an admissible tyre (%s).', F(j).name, x(j), info.reason); end
        c.tires = tp;
        continue
    end
    p = strsplit(F(j).path, '.');
    S = struct('type', repmat({'.'}, 1, numel(p)), 'subs', p);
    switch F(j).mode
        case 'set',   c = subsasgn(c, S, x(j));
        case 'scale', c = subsasgn(c, S, subsref(c, S) * x(j));
        otherwise, error('MRSolve:monteCarlo:mode', 'Factor %s: mode must be set, scale or tirePhysical.', F(j).name);
    end
end
end

function [y, nm, L] = responseRow(S)
% the event times (and fuel) fsScoreCar scored, in one row; S.timesRaw is the exact struct it passed to fsScoreTimes
t = S.timesRaw;
nA = numel(t.autocross_s); nE = numel(t.endurance_s);
y = [t.accel_s, t.skidpad_s, t.autocross_s(:)', t.endurance_s(:)'];
nm = [{'accel_s', 'skidpad_s'}, arrayfun(@(i) sprintf('autocross_s(%d)', i), 1:nA, 'UniformOutput', false), ...
    arrayfun(@(i) sprintf('endurance_s(%d)', i), 1:nE, 'UniformOutput', false)];
L = [];
if isfield(t, 'enduranceFuel_kg')
    y = [y, t.enduranceFuel_kg(:)'];
    nm = [nm, arrayfun(@(i) sprintf('enduranceFuel_kg(%d)', i), 1:nE, 'UniformOutput', false)];
    L = t.enduranceLapLength_m(:)';
end
end

function t = rowTimes(y, names, Lap, ctx)
nA = numel(ctx.tracks.autocross); nE = numel(ctx.tracks.endurance);
t = struct('accel_s', y(1), 'skidpad_s', y(2), 'autocross_s', y(2 + (1:nA)), 'endurance_s', y(2 + nA + (1:nE)));
if numel(names) > 2 + nA + nE
    t.enduranceFuel_kg = y(2 + nA + nE + (1:nE)); t.enduranceLapLength_m = Lap;
end
end

function m = scoreSamples(M, Zs, names, Lap, ctx, fsOpts)
if isfield(M, 'kind') && strcmp(M.kind, 'gp'), Ys = gpSurrogate(M, Zs); else, Ys = quadSurrogate(M, Zs); end
N = size(Ys, 1);
m = struct('uncapped', NaN(N, 1), 'capped', NaN(N, 1), 'cappedWithEff', NaN(N, 1), 'perEventCapped', NaN(N, 4));
e = effMode(fsOpts);
for i = 1:N
    R = fsScoreTimes(rowTimes(Ys(i, :), names, Lap, ctx), ctx, e);
    m.uncapped(i) = R.totalUncapped; m.capped(i) = R.totalCapped;
    ef = R.efficiency.capped; if ~isfinite(ef), ef = 0; end
    m.cappedWithEff(i) = R.totalCapped + ef; m.perEventCapped(i, :) = R.perEventCapped;
end
end

function e = effMode(fsOpts)
e = 'auto'; if isfield(fsOpts, 'efficiency'), e = fsOpts.efficiency; end
end

function s = stat(x, nomSurrogate, nomReal)
s = struct('mean', mean(x), 'sd', std(x), 'P10', qtl(x, 0.1), 'P50', qtl(x, 0.5), 'P90', qtl(x, 0.9), ...
    'nominal', nomReal, 'nominalSurrogate', nomSurrogate);
end

function q = qtl(x, p)
% column quantiles by linear interpolation of the sorted sample (Hazen positions); no toolbox
x = sort(x, 1); n = size(x, 1);
r = min(max(p * n + 0.5, 1), n); lo = floor(r); hi = ceil(r); f = r - lo;
q = (1 - f) * x(lo, :) + f * x(hi, :);
end

function t = pointText(F, x)
t = strjoin(arrayfun(@(j) sprintf('%s %.3g', F(j).path, x(j)), 1:numel(F), 'UniformOutput', false), ', ');
end

function [Z, txt] = makeDesign(d, k, zMean)
% 'ccf' (face-centred central composite) | struct('type', 'lhs', 'n', N, 'seed', s): the factor-mean point followed by
% N - 1 maximin Latin-hypercube points in the coded box (space-filling: the right partner of a GP surrogate)
if ischar(d) || isstring(d)
    if ~strcmpi(d, 'ccf'), error('MRSolve:monteCarlo:design', 'design must be ''ccf'' or struct(''type'', ''lhs'', ''n'', N).'); end
    Z = ccfDesign(k); txt = 'face-centred central composite'; return
end
if ~isfield(d, 'type') || ~strcmpi(d.type, 'lhs') || ~isfield(d, 'n') || d.n < k + 2
    error('MRSolve:monteCarlo:design', 'design struct needs type ''lhs'' and n >= k + 2.');
end
sd = 1; if isfield(d, 'seed'), sd = d.seed; end
prev = RandStream.setGlobalStream(RandStream('mt19937ar', 'Seed', sd)); back = onCleanup(@() RandStream.setGlobalStream(prev));
L = lhsdesign(d.n - 1, k, 'criterion', 'maximin', 'iterations', 500);
Z = [zMean; 2 * L - 1];
txt = sprintf('maximin Latin hypercube (seed %d) + the factor-mean point', sd);
end

function [Xr, Yr, Pr, src, w] = reusePoints(in, F, names, car, spec, rc)
% design points of earlier monteCarlo runs, accepted only when the scorer set-up matches and one of them, re-scored
% now, reproduces its stored total to 1e-6 pts (the spot check that the car physics did not change)
Xr = []; Yr = []; src = {}; w = {};
Pr = struct('uncapped', [], 'capped', [], 'cappedWithEff', [], 'bars', zeros(0, 2), 'boundActive', false(0, 1));
for r = 1:numel(in.reuse)
    id = char(in.reuse{r});
    R = runRecordRead(id, rc.root);
    k = find(strcmp({R.stages.name}, 'monteCarlo'), 1);
    if isempty(k) || isempty(R.stages(k).outputsPath), error('MRSolve:monteCarlo:reuse', 'Run %s has no monteCarlo output.', id); end
    L = load(fullfile(rc.root, R.stages(k).outputsPath), 'out'); O = L.out;
    if ~strcmp(O.ctx.hash, in.ctx.hash) || ~strcmp(O.fidelity, in.fidelity) || ~isequal(O.specId, spec.id)
        error('MRSolve:monteCarlo:reuse', 'Run %s: different car, context or fidelity.', id);
    end
    oOpts = struct(); if isfield(O, 'fsOpts'), oOpts = O.fsOpts; end
    if ~isequal(oOpts, in.fsOpts), error('MRSolve:monteCarlo:reuse', 'Run %s: different fsOpts (e.g. frozen bars).', id); end
    if ~isequal(O.responses.names, names), error('MRSolve:monteCarlo:reuse', 'Run %s: different responses.', id); end
    [ok, col] = ismember(strcat({F.mode}, ':', {F.path}), strcat({O.factors.mode}, ':', {O.factors.path}));
    if ~all(ok) || numel(O.factors) ~= numel(F), error('MRSolve:monteCarlo:reuse', 'Run %s: different factor set.', id); end
    Xo = O.X(:, col);
    % spot check: re-score the stored point closest to the factor means
    zm = arrayfun(@(f) f.mean, F); [~, i0] = min(sum((Xo - zm) .^ 2, 2));
    S = fsScoreCar(applyFactors(car, F, Xo(i0, :)), in.ctx, in.fidelity, in.fsOpts);
    d = S.pointsUncapped.total - O.points.uncapped(i0);
    if abs(d) > 1e-6
        error('MRSolve:monteCarlo:reuse', 'Run %s: the spot check moved by %.4g pts (the car or the scorer changed since): not reusable.', id, d);
    end
    w{end + 1} = sprintf('reused %d design points of run %s (spec hash %s; spot check at point %d: %.2g pts)', size(Xo, 1), id, O.specHash, i0, d); %#ok<AGROW>
    Xr = [Xr; Xo]; Yr = [Yr; O.responses.Y]; src = [src; repmat({['reused:' id]}, size(Xo, 1), 1)]; %#ok<AGROW>
    for f = fieldnames(Pr)', Pr.(f{1}) = [Pr.(f{1}); O.points.(f{1})]; end
end
end

function a = isActive(u)
% an uncertainty statement is sampled unless it says active = false (held at nominal, with a reason)
a = ~isfield(u, 'active') || isempty(u.active) || logical(u.active);
end
