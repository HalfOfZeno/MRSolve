function S = fsScoreCar(car, ctx, fidelity, opts)
%FSSCORECAR The one FS 2027 dynamic-event scorer of MRSolve: points of a car against a sealed scoring context.
%
%   S = fsScoreCar(car, ctx, fidelity)
%   S = fsScoreCar(car, ctx, fidelity, opts)
%
% NO HIDDEN INPUTS: fsScoreCar reads no file, keeps no persistent state, reads no environment variable. Everything comes
% from car, ctx and opts. (Functions it calls keep their own caches - see MRSolve Step 1 NOTES: carDerive's kinematics
% cache, engine_torque_cached, the engine dyno CSV named by the car.)
%
% INPUTS
%   car       car struct (car/carDefault.m layout). car.derived is ignored (re-derived). The scoring conventions of
%             ctx.scoringCar are applied on a copy (fsApplyScoringConventions): aero config, compliance model, scoring
%             redline, launch / traction control removed. The car's own anti-roll bars are NOT used: the bars are a setup
%             choice the scorer makes (see fidelity).
%   ctx       sealed scoring context (FS2027_ctx_v2) from buildScoringContext, or loaded from data/scoring/<name>.mat.
%             Its hash is recomputed and must equal ctx.hash (opts.verifyCtx). Default context buildScoringContext():
%             FS Alpe Adria 2026 CV-class winners, per-course Tmin on real tier-A + generated courses, FSAA Pmax.
%   fidelity  'legacy'   the frozen MR005-F chain (tests/baseline/legacy_chain/mr005fScore.m): two bar searches on the same calibrated
%                        QSS - 'coarse' (bestArbMMM at the calibration speed(s) ctx.Vc, coarse MMM grid flag) and
%                        'fine' (bestArbMMM at ctx.barSearch.legacyFineV_mps = 15 m/s) - each followed by ayCalibration
%                        at ctx.Vc and the event times; the branch with the HIGHER uncapped dynamic total is returned
%                        ("max of two bar searches"; kept ONLY here). Reproduces tests/baseline/MR002F_score.mat
%                        against the 'legacy-FSG26-scaled' context.
%             'qss'      one deterministic bar solve: bestArbMMM over ctx.barSearch.box_NmPerDeg at the calibration
%                        speed(s) ctx.Vc (min and max of ctx.Vc), fine MMM grid flag; ayCalibration at ctx.Vc; event
%                        times. With the default trim-solve MMM (car.sim.mmdGrid false) this equals the legacy
%                        'coarse' branch exactly.
%             'qss-fine' / '7dof'  not implemented yet (error fsScoreCar:notImplemented).
%   opts      struct, all optional (unknown fields are an error):
%             .verifyCtx   true (default) | false - recompute and check the context hash (~seconds)
%             .barBox      2 x 2 N m/deg [front lo hi; rear lo hi] replacing ctx.barSearch.box_NmPerDeg (flagged in
%                          S.warnings; legacy mode then no longer reproduces the baseline)
%             .efficiency  'auto' (default: score D 9.4 when ctx.efficiency.EFmin is finite) | true (error if it is
%                          not) | false
%             .barStart    1 x 2 N m/deg: warm start of the qss bar search (bestArbMMM opts.start; 16 Nov 2026, the
%                          surface builder passes a neighbouring sample's bars); ignored by 'legacy'
%
% POINTS: fsScoreTimes(times, ctx) - see its header for the meanLap (legacy) and perCourse (CV) rules. Per-event maxima
% are the context's (ctx.Pmax.dynamic / .efficiency: the event handbook's, FSAA 2026 [75 75 100 325] / 100; legacy
% context: FS 2027 Table 1 [50 50 100 250] / 75).
%
% OUTPUT S (units: points, s, N m/deg)
%   .fidelity, .ctxName, .ctxVersion, .ctxHash, .ctxVerified, .TminSource, .scoringMode, .carHash (car without .derived)
%   .eventNames      {Acceleration Skidpad Autocross Endurance}
%   .times           1 x 4 s: accel run, skidpad run, AX and END lap summaries (meanLap: plain means over ctx.tracks, the
%                    scored times; perCourse: course-weighted means, informational - points come from S.courses)
%   .Tmin            1 x 4 s, ctx.Tmin (perCourse: [accel skid NaN NaN]; the course Tmin are in S.courses)
%   .timesRaw        the times struct passed to fsScoreTimes (.accel_s .skidpad_s .autocross_s .endurance_s [+ fuel]):
%                    fsScoreTimes(S.timesRaw, ctx) reproduces these points exactly (15 Nov 2026)
%   .courses         .autocross / .endurance per course: .slug, .kind, .weight, .t_s, .Tmin_s, .pointsUncapped,
%                    .pointsCapped, .stretchTmin_s, .stretchPointsUncapped (ctx.tracks order)
%   .pointsUncapped  .total, .perEvent (1 x 4): FS 2027 D 9.1.1 formula, NOT capped at Pmax below Tmin (an optimiser
%                    still sees gains past the benchmark); floored at Pmin above Tmax. .efficiency (NaN when not scored)
%   .pointsCapped    .perEvent (A 1.2.8 cap; perCourse: each course capped, then weighted), .total = their sum (the
%                    dynamic-event competition prediction), .Pmax; .efficiency (capped at ctx.Pmax.efficiency) or NaN,
%                    .efficiencyNote, .totalWithEfficiency
%   .stretch         same points against ctx.stretch (FSG 2026 EV-class winners): .name, .Tmin, .Pmax,
%                    .pointsUncapped (.total, .perEvent), .pointsCapped (.total, .perEvent)
%   .efficiency      [] or .EF_s2kg, .EFmin_s2kg, .fuel_kg, .laps, .enduranceTotal_s (per course in perCourse mode)
%   .bars            1 x 2 N m/deg [front rear] the scored anti-roll bars; .barBox 2 x 2 N m/deg
%   .barsBoundActive 1 x 2 logical: the bar sits on a bound of its box (decision D4: a bound-active score is flagged,
%                    the optimum may lie outside the box); .boundActive = any(.barsBoundActive)
%   .ayScale         ayCalibration factor(s) on the scored car (scalar for a scalar ctx.Vc, else struct V / k)
%   .barSearch       .V_mps, .coarse, .nEval, .ayMMM_g of the returned branch
%   .legacy          (legacy only) .rule, .used ('coarse' | 'fine'), .coarse / .fine = per-branch results
%   .warnings        cellstr of flags raised by the scorer (bound-active bars, Efficiency not scored, overrides)
%   .timing          .total_s and per branch .barSearch_s / .calibration_s / .events_s
if nargin < 3
    error('fsScoreCar:args', 'fsScoreCar(car, ctx, fidelity[, opts]): fidelity is required (''legacy'' | ''qss'' | ''qss-fine'' | ''7dof'').');
end
if nargin < 4 || isempty(opts), opts = struct(); end
if ~(ischar(fidelity) || isstring(fidelity)), error('fsScoreCar:fidelity', 'fidelity must be text.'); end
fidelity = lower(char(fidelity));
switch fidelity
    case {'legacy', 'qss'}
    case {'qss-fine', '7dof'}
        error('fsScoreCar:notImplemented', 'fidelity ''%s'' is not implemented yet in the MRSolve refactor (use ''legacy'' or ''qss'').', fidelity);
    otherwise
        error('fsScoreCar:fidelity', 'Unknown fidelity ''%s'' (legacy | qss | qss-fine | 7dof).', fidelity);
end
o = parseOpts(opts);
tAll = tic;
checkCtx(ctx);
warn = {};
if o.verifyCtx
    h = scoringContextHash(ctx);
    if ~strcmp(h, ctx.hash)
        error('fsScoreCar:ctxHash', 'Scoring context %s: ctx.hash %s does not match its content (%s). Rebuild it with buildScoringContext.', ctx.name, ctx.hash, h);
    end
else
    warn{end + 1} = 'ctx hash not verified (opts.verifyCtx = false)';
end
if strcmp(fidelity, 'legacy') && ~strcmp(ctx.TminSource, 'legacy-FSG26-scaled')
    warn{end + 1} = sprintf('legacy chain scored against TminSource ''%s'': not the frozen baseline context', ctx.TminSource);
end
if ~isstruct(car) || ~isscalar(car), error('fsScoreCar:car', 'car must be a scalar car struct.'); end
c = car; if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
carHash = contentHash(c);
box = ctx.barSearch.box_NmPerDeg;
if ~isempty(o.barBox)
    box = o.barBox; warn{end + 1} = sprintf('bar box overridden by opts.barBox: %s N m/deg', mat2str(box));
end

c0 = fsApplyScoringConventions(car, ctx.scoringCar);
Vc = ctx.Vc; Vsearch = unique(Vc([1 end]));
% 16 Nov 2026 (L-S6-vcCurve): a context with a calibration CURVE (vector ctx.Vc) names the bar-search speed(s) itself in
% ctx.barSearch.V_mps, so the curve does not multiply the bar-search cost; contexts without the field are unchanged
if isfield(ctx.barSearch, 'V_mps') && ~isempty(ctx.barSearch.V_mps), Vsearch = ctx.barSearch.V_mps; end
switch fidelity
    case 'legacy'
        % 15 Nov 2026: the frozen chain predates the diff in the MMM (mmdDiffYawMoment, 14 Nov): free-rolling MMM here so
        % 'legacy' stays bit-for-bit; 'qss' (MRSolve) includes it - deviation ledger L-2026-11-14-mmmDiff
        c0.transient.mmmDiff = false;
        c0.transient.trimRobust = false;   % and the trim-limit search of that time (L-S5-trimRobust)
        c0.transient.trimMethod = 'scan';  % exact N = 0 roots, not the trim band (L-S5-trimBand)
        c0.transient.ssMex = false;        % the MATLAB steady-state loop of that time (bit-for-bit)
        % mr005fScore: coarse = mr005Score -> mr003FsDirect (bestArbMMM(c, [], [], unique(Vc([1 end])), coarse)),
        % fine = bestArbMMM(cf) defaults; same calibration and events; keep the higher total (Pf > Pc -> fine)
        Bc = solveBranch(c0, box, Vsearch, true, ctx, []);
        Bf = solveBranch(c0, box, ctx.barSearch.legacyFineV_mps, false, ctx, []);
        if Bf.P > Bc.P, B = Bf; used = 'fine'; else, B = Bc; used = 'coarse'; end
        leg = struct('rule', 'max of the coarse and fine bar searches (tests/baseline/legacy_chain/mr005fScore.m line 24)', 'used', used, ...
            'coarse', stripBranch(Bc), 'fine', stripBranch(Bf));
        timing = struct('coarse', Bc.timing, 'fine', Bf.timing);
    case 'qss'
        B = solveBranch(c0, box, Vsearch, false, ctx, o.barStart);
        timing = struct('branch', B.timing);
end
if ~isfinite(B.P)
    error('fsScoreCar:eventFailed', 'Non-finite points for car %s (times %s s).', carHash, mat2str(B.T, 6));
end

% ---------------------------------------------------------------- points (dynamic events + Efficiency)
tm = B.times;
if ~isequal(o.efficiency, false) && isfinite(ctx.efficiency.EFmin)
    rr = B.ev.enduranceLaps; fk = zeros(1, numel(rr)); Lm = fk;
    for q = 1:numel(rr)
        Fq = fuelModelSI(rr{q}, B.ev.veh); fk(q) = Fq.fuel_kg; Lm(q) = Fq.lap_m;
    end
    tm.enduranceFuel_kg = fk; tm.enduranceLapLength_m = Lm;
end
R = fsScoreTimes(tm, ctx, o.efficiency);
eff = R.efficiency;
if isnan(eff.uncapped), warn{end + 1} = ['Efficiency not scored: ' eff.note]; end
bound = abs(B.bars(:) - box(:, 1)) <= 1e-9 * diff(box, 1, 2) | abs(B.bars(:) - box(:, 2)) <= 1e-9 * diff(box, 1, 2);
bound = reshape(bound, 1, 2);
ax = {'front', 'rear'};
for a = find(bound)
    warn{end + 1} = sprintf('bound-active score (D4): %s bar %.6g N m/deg sits on its box bound %s', ax{a}, B.bars(a), mat2str(box(a, :))); %#ok<AGROW>
end

S = struct();
S.fidelity = fidelity;
S.ctxName = ctx.name; S.ctxVersion = ctx.version; S.ctxHash = ctx.hash; S.ctxVerified = o.verifyCtx;
S.TminSource = ctx.TminSource;
S.scoringMode = ctx.scoringMode;
S.carHash = carHash;
S.eventNames = ctx.eventNames;
S.times = R.timesSummary;
S.timesRaw = tm;          % the exact struct scored by fsScoreTimes: per-course times (+ fuel); stageMonteCarlo fits these
S.Tmin = ctx.Tmin;
S.courses = R.courses;
S.pointsUncapped = struct('total', R.totalUncapped, 'perEvent', R.perEventUncapped, 'efficiency', eff.uncapped);
S.pointsCapped = struct('total', R.totalCapped, 'perEvent', R.perEventCapped, 'Pmax', R.Pmax, 'efficiency', eff.capped, ...
    'efficiencyNote', eff.note, 'totalWithEfficiency', R.totalCapped + eff.capped);
S.stretch = struct('name', R.stretch.name, 'Tmin', R.stretch.Tmin, 'Pmax', R.stretch.Pmax, ...
    'pointsUncapped', struct('total', R.stretch.totalUncapped, 'perEvent', R.stretch.perEventUncapped), ...
    'pointsCapped', struct('total', R.stretch.totalCapped, 'perEvent', R.stretch.perEventCapped));
S.efficiency = eff.info;
S.bars = B.bars;
S.barBox = box;
S.barsBoundActive = bound;
S.boundActive = any(bound);
S.ayScale = B.ayScale;
S.barSearch = B.search;
if strcmp(fidelity, 'legacy'), S.legacy = leg; end
S.warnings = warn;
timing.total_s = toc(tAll);
S.timing = timing;
end

% =====================================================================================================================
function o = parseOpts(opts)
if ~isstruct(opts) || ~isscalar(opts), error('fsScoreCar:opts', 'opts must be a scalar struct.'); end
known = {'verifyCtx', 'barBox', 'efficiency', 'barStart'};
bad = setdiff(fieldnames(opts), known);
if ~isempty(bad), error('fsScoreCar:opts', 'Unknown option(s): %s. Known: %s.', strjoin(bad, ', '), strjoin(known, ', ')); end
o = struct('verifyCtx', true, 'barBox', [], 'efficiency', 'auto', 'barStart', []);
for k = 1:numel(known), if isfield(opts, known{k}), o.(known{k}) = opts.(known{k}); end, end
if ~(islogical(o.verifyCtx) || isnumeric(o.verifyCtx)) || ~isscalar(o.verifyCtx)
    error('fsScoreCar:opts', 'opts.verifyCtx must be true or false.');
end
o.verifyCtx = logical(o.verifyCtx);
if ~isempty(o.barBox) && (~isnumeric(o.barBox) || ~isequal(size(o.barBox), [2 2]) || any(~isfinite(o.barBox(:))) || any(o.barBox(:, 2) <= o.barBox(:, 1)))
    error('fsScoreCar:opts', 'opts.barBox must be 2 x 2 [front lo hi; rear lo hi] N m/deg with lo < hi.');
end
e = o.efficiency;
if ~(isequal(e, 'auto') || isequal(e, true) || isequal(e, false))
    error('fsScoreCar:opts', 'opts.efficiency must be ''auto'', true or false.');
end
end

function checkCtx(ctx)
if ~isstruct(ctx) || ~isscalar(ctx), error('fsScoreCar:ctx', 'ctx must be a scalar struct from buildScoringContext.'); end
need = {'version', 'name', 'TminSource', 'scoringMode', 'eventNames', 'Tmin', 'courseTmin', 'Pmax', 'stretch', 'Vc', ...
    'tracks', 'courses', 'rules', 'efficiency', 'barSearch', 'scoringCar', 'hash'};
miss = setdiff(need, fieldnames(ctx));
if ~isempty(miss), error('fsScoreCar:ctx', 'ctx lacks field(s): %s (build it with buildScoringContext).', strjoin(miss, ', ')); end
if ~strcmp(ctx.version, 'FS2027_ctx_v2')
    error('fsScoreCar:ctx', 'ctx.version ''%s'' is not supported (expected FS2027_ctx_v2; rebuild it with buildScoringContext).', ctx.version);
end
end

function B = solveBranch(c0, box, V, coarse, ctx, barStart)
% one bar search -> grip calibration -> event times -> points (mr003FsDirect lines 9-12)
t = tic; [c, ai] = bestArbMMM(c0, box(1, :), box(2, :), V, struct('coarse', coarse, 'start', barStart)); tb = toc(t);
bars = [c.setup.arbFront_NmPerDeg, c.setup.arbRear_NmPerDeg];
t = tic; k = ayCalibration(c, ctx.Vc, @mmdOneSided); c.sim.ayScale = k; tc = toc(t);
t = tic; [T, ev] = fsEventTimesQSS(c, ctx.tracks); te = toc(t);
times = struct('accel_s', T(1), 'skidpad_s', T(2), 'autocross_s', ev.autocrossLap_s, 'endurance_s', ev.enduranceLap_s);
if any(~isfinite([T, ev.autocrossLap_s, ev.enduranceLap_s]))
    error('fsScoreCar:eventFailed', 'Non-finite event time(s) %s s (AX courses %s, END courses %s): the car does not complete an event.', ...
        mat2str(T, 6), mat2str(ev.autocrossLap_s, 6), mat2str(ev.enduranceLap_s, 6));
end
R = fsScoreTimes(times, ctx, false);   % branch selection on the dynamic events only (as mr005fScore)
B = struct('P', R.totalUncapped, 'per', R.perEventUncapped, 'T', T, 'times', times, 'bars', bars, 'ayScale', k, 'ev', ev, ...
    'search', struct('V_mps', V, 'coarse', coarse, 'nEval', ai.nEval, 'ayMMM_g', ai.ayMMM_g), ...
    'timing', struct('barSearch_s', tb, 'calibration_s', tc, 'events_s', te));
end

function b = stripBranch(B)
b = rmfield(B, 'ev');
end
