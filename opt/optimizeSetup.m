function [carOut, result] = optimizeSetup(car, opts)
%OPTIMIZESETUP Setup optimizer: the track-adjustable parameters (springs,
% anti-roll bars, brake bias, static camber, static toe, ...) against the
% points the car scores over the four dynamic events, with the FSAE rules
% check as a hard constraint and the transient stability suite as a
% robustness re-check of the answer. Geometry stays fixed (see
% optimizeCorner.m / optimizeCar.m for that).
%
%   [carOut, result] = optimizeSetup(car)
%   [carOut, result] = optimizeSetup(car, opts)
%     opts.tracks    struct with .autocross / .endurance cell arrays of courses
%                    (track/trackEnsemble.m): the event time is the MEAN over
%                    them, so the answer is the robust one across the courses
%                    the team may meet rather than the best on one layout
%     opts.fixed     "hold these, optimize the rest" (cellstr of registry paths,
%                    or 'FIXED' for every FIXED-tagged parameter; opt/fixedSpec.m):
%                    removed from opts.vars, the car's value kept
%     opts.vars      registry paths to free (cellstr). Default:
%                    springRateFront/Rear, arbFront/Rear, brakeBiasFront,
%                    staticCamberFront/Rear (bounds from carRegistry)
%     opts.events    events in the objective (default all four; a subset
%                    such as {'Skidpad', 'Autocross'} is ~3x faster)
%     opts.maxEvals  objective evaluations (default 25 x number of variables)
%     opts.method    'surrogateopt' (default, expensive-objective global
%                    search) | 'patternsearch' (local, from the current car)
%     opts.snapSprings  round spring rates to the Ohlins catalog at the end
%                    (default true)
%     opts.bench     benchmark Tmin per event (Lap Sim page fields) - when
%                    empty the objective is the points-weighted relative
%                    time loss against the current car
%     opts.stability 'check' (default: run stabilitySuite quick on the result
%                    and report), 'constrain' (also penalize an understeer
%                    gradient outside [-0.5, 3] deg/g and a non-positive
%                    static stability margin at 20 m/s inside the loop -
%                    adds ~5 s per evaluation), 'off'
%     opts.progress  @(frac, msg)
%     opts.seed      rng seed (default 1)
%     opts.fBand     ride-frequency band, Hz: 'design' (default: car.design.rideFreqTarget_Hz
%                    +/- opts.fTol, 0.35 Hz), [lo hi], [loF hiF; loR hiR] or 'off'
%   carOut  the car with the optimized setup (car.derived cleared)
%   result  .x0, .x, .vars, .J0, .J, .history (table of every evaluation),
%           .events0 / .events (times), .rules, .stability0 / .stability
%           (K, trimmed limit, static margin, trail-brake margin), .time_s,
%           .accepted (false when the stability re-check got worse than the
%           tolerance - carOut is then the ORIGINAL car)
if nargin < 2 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
t0 = tic;
rng(getfield_or(opts, 'seed', 1));
vars = getfield_or(opts, 'vars', {'setup.springRateFront_Npmm', 'setup.springRateRear_Npmm', 'setup.arbFront_NmPerDeg', ...
    'setup.arbRear_NmPerDeg', 'setup.brakeBiasFront', 'setup.staticCamberFront_deg', 'setup.staticCamberRear_deg'});
vars = cellstr(vars);
% opts.fixed (16 Oct 2026): "hold these, optimize the rest" - the named
% registry paths leave the variable set and keep the car's value
F = fixedSpec(getfield_or(opts, 'fixed', {}), car);
held = vars(ismember(vars, F.paths)); vars = vars(~ismember(vars, F.paths));
if isempty(vars), error('optimizeSetup:allFixed', 'opts.fixed holds every setup variable - nothing to optimize.'); end
events = getfield_or(opts, 'events', {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'});
method = getfield_or(opts, 'method', 'surrogateopt');
stabMode = getfield_or(opts, 'stability', 'check');
% understeer-gradient band for 'constrain' (25 Oct 2026, MR001): the stability
% floor is [-0.5 3] deg/g; the DESIGN band the team set is [0.5 1.5] deg/g
% (mild understeer a driver can lean on - the 24 Oct setup on the fresh car
% was accepted at K = -0.1 with the front bar on its ceiling). Pass
% opts.Kband = [0.5 1.5] to design to it.
Kband = getfield_or(opts, 'Kband', [-0.5 3]);
% ride-frequency band (25 Oct 2026, MR001 run 2): the quasi-static lap sim has
% no road input, so spring stiffness is free to it and the loop climbed to the
% catalogue ceiling (113.8 N/mm front, ~5.7 Hz) for +41 pts that no real car
% keeps over kerbs (Smith, Tune to Win ch. 4: the contact patch load
% variation on a rough road is what stiffness costs). The design target band
% is the suite's stand-in for the missing ride model: opts.fBand = [lo hi]
% (Hz, both axles) or 'design' = car.design.rideFreqTarget_Hz +/- fTol;
% 'off' = no constraint (the pre-run-2 behaviour).
fBandOpt = getfield_or(opts, 'fBand', 'design'); fTol = getfield_or(opts, 'fTol', 0.35);
if ischar(fBandOpt) || isstring(fBandOpt)
    switch lower(char(fBandOpt))
        case 'design'
            ft = getfield_or(getfield_or(car, 'design', struct()), 'rideFreqTarget_Hz', []);
            if numel(ft) >= 2, fBand = [ft(1) - fTol, ft(1) + fTol; ft(2) - fTol, ft(2) + fTol]; else, fBand = []; end
        otherwise, fBand = [];
    end
else
    fBand = fBandOpt(:)'; if numel(fBand) == 2, fBand = [fBand; fBand]; end
end
lateTest_m = 1.5;                                          % late-brake test distance for the loop; set from the seed below
stab0 = [];                                                % the seed's stability summary, measured once (reused by the re-check)
bench = getfield_or(opts, 'bench', struct());
R = [carRegistry(); hardpointRegistry(car)];
k = numel(vars);
lb = zeros(1, k); ub = zeros(1, k); x0 = zeros(1, k); labels = cell(1, k);
for i = 1:k
    j = find(R.path == string(vars{i}), 1);
    x0(i) = getNested(car, vars{i});
    if isempty(j), lb(i) = 0.8 * x0(i); ub(i) = 1.2 * x0(i); labels{i} = vars{i};
    else, lb(i) = R.lo(j); ub(i) = R.hi(j); labels{i} = char(R.label(j)); end
    if isfield(opts, 'lb') && numel(opts.lb) == k, lb(i) = opts.lb(i); end
    if isfield(opts, 'ub') && numel(opts.ub) == k, ub(i) = opts.ub(i); end
end
x0 = min(max(x0, lb), ub);
maxEvals = getfield_or(opts, 'maxEvals', 25 * k);
% points at stake per event (D.9 - D.13) -> relative-time weights
P = struct('Acceleration', 100, 'Skidpad', 75, 'Autocross', 125, 'Endurance', 275);
eo = struct('progress', @(f, m) []);
if isfield(opts, 'track'), eo.track = opts.track; end
ensemble = getfield_or(opts, 'tracks', []);               % .autocross / .endurance cells (trackEnsemble) -> mean over them

% ---- baseline ----
prog(0.02, 'Baseline events');
car = carRederiveTotals(car); car.model = 'qss';
t0ref = [];                                               % set after the baseline pass
[~, t0ev, base] = objective(car, x0);
history = table('Size', [0, k + 3], 'VariableTypes', [repmat({'double'}, 1, k), {'double', 'double', 'logical'}], ...
    'VariableNames', [vars(:)', {'J', 'stabilityPenalty', 'rulesOk'}]);
nEval = 0;

    function [J, tEv, out] = objective(c, x)
        for q = 1:k, c = setNested(c, vars{q}, x(q)); end
        c = carRederiveTotals(c);
        if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
        tEv = nan(1, numel(events)); out = struct();
        try
            c = carDerive(c, 'standard');
            rules = checkRules(c, struct());
            out.rules = rules;
            out.rideFreq_Hz = [getfield_or(c.derived, 'rideFreqFront_Hz', NaN), getfield_or(c.derived, 'rideFreqRear_Hz', NaN)];
            if ~rules.allPass
                J = 50 + 10 * rules.nFailed; return
            end
            veh = build_vehicle(c); ggv = build_ggv(veh, c.sim.V_grid_mps);
            o = eo; o.veh = veh; o.ggv = ggv;
            for q = 1:numel(events)
                ev = lower(events{q});
                if isstruct(ensemble) && isfield(ensemble, ev) && ~isempty(ensemble.(ev))
                    % robust objective (16 Oct 2026): the mean time over the
                    % rule-course ensemble instead of the one example layout
                    trs = ensemble.(ev); tt = zeros(1, numel(trs));
                    for j = 1:numel(trs), rr = lap_sim(trs{j}, veh, ggv, 1); tt(j) = rr.lap_time; end
                    tEv(q) = mean(tt);
                else
                    r = runEvent(c, events{q}, o);
                    tEv(q) = r.res.lap_time;
                end
            end
            out.veh = veh; out.ggv = ggv;
        catch ME
            out.error = ME.message; J = 100; return
        end
        if ~isempty(fieldnames(bench)) && all(isfield(bench, {'accel', 'skidpad', 'autocross', 'endurance'}))
            % real scoring against the field
            J = 0;
            keys = struct('Acceleration', 'accel', 'Skidpad', 'skidpad', 'Autocross', 'autocross', 'Endurance', 'endurance');
            for q = 1:numel(events)
                key = keys.(events{q}); Tmin = bench.(key).Tmin;
                switch events{q}
                    case 'Acceleration', sc = time_score_linear(tEv(q), Tmin, 1.5 * Tmin, 95.5, 4.5);      % D.9.4
                    case 'Skidpad',      sc = time_score_quadratic(tEv(q), Tmin, 1.25 * Tmin, 71.5, 3.5);   % D.10.4
                    case 'Autocross',    sc = time_score_linear(tEv(q), Tmin, 1.45 * Tmin, 118.5, 6.5);     % D.11.4
                    case 'Endurance',    sc = time_score_linear(tEv(q), Tmin, 1.45 * Tmin, 250, 25);       % D.12.13 (lap time as the proxy)
                end
                J = J - sc;
            end
        elseif isempty(t0ref)
            J = 0;                                        % baseline pass: times only
        else
            % points-weighted relative time loss against the starting car
            J = 0;
            for q = 1:numel(events)
                J = J + P.(events{q}) * (tEv(q) / t0ref(q) - 1) * 4;   % ~4 points per % of time near the field's best
            end
        end
    end

    function J = penalized(x)
        nEval = nEval + 1;
        [J, ~, out] = objective(car, x);
        pen = 0;
        if strcmp(stabMode, 'constrain') && isfield(out, 'veh')
            pen = stabilityPenalty(out.veh, out.ggv, Kband, lateTest_m);
            J = J + pen;
        end
        if ~isempty(fBand) && isfield(out, 'rideFreq_Hz') && all(isfinite(out.rideFreq_Hz))
            % same shape as the K band: quadratic outside, 20 pts per Hz^2
            fx = max(0, fBand(:, 1)' - out.rideFreq_Hz) + max(0, out.rideFreq_Hz - fBand(:, 2)');
            fpen = 20 * sum(fx.^2); pen = pen + fpen; J = J + fpen;
        end
        history(end+1, :) = [num2cell(x), {J, pen, ~isfield(out, 'rules') || out.rules.allPass}];
        prog(0.05 + 0.8 * min(nEval / maxEvals, 1), sprintf('eval %d / %d: J = %.2f (best %.2f)', nEval, maxEvals, J, min(history.J)));
    end

t0ref = t0ev;
if any(isnan(t0ref)), error('optimizeSetup:baseline', 'The starting car does not run all events: %s', getfield_or(base, 'error', 'rules fail')); end
J0 = objective(car, x0);
if strcmp(stabMode, 'constrain')
    % the re-check rejects a setup whose late-brake limit falls under 70 % of
    % the seed's (stabilityWorse); the loop used to test a fixed 1.5 m, so it
    % never saw that cliff and run 2 (25 Oct 2026) was rejected at 4.9 -> 1.5 m
    % after 7400 s. One bisection on the seed sets the loop's test distance.
    try
        stab0 = stabilitySummary(car); l0 = getfield_or(stab0, 'trailLateLimit_m', NaN);
        if isfinite(l0), lateTest_m = min(8, max(1.5, 0.7 * l0 + 0.25)); end   % one bisection step clear of the re-check's floor (run 4 landed on it)
        prog(0.04, sprintf('Seed late-brake limit %.1f m -> loop tests entries braked %.1f m late', l0, lateTest_m));
    catch ME
        prog(0.04, sprintf('Seed late-brake limit not measured (%s); loop tests 1.5 m', ME.message));
    end
end
prog(0.05, sprintf('Baseline J = %.2f; optimizing %d variables with %s (%d evaluations)', J0, k, method, maxEvals));

% ---- search ----
switch lower(method)
    case 'surrogateopt'
        so = optimoptions('surrogateopt', 'MaxFunctionEvaluations', maxEvals, 'Display', 'off', 'InitialPoints', x0, 'PlotFcn', []);
        [xBest, JBest] = surrogateopt(@penalized, lb, ub, so);
    case 'patternsearch'
        po = optimoptions('patternsearch', 'MaxFunctionEvaluations', maxEvals, 'Display', 'off', 'MeshTolerance', 1e-3, ...
            'InitialMeshSize', 0.25, 'ScaleMesh', true, 'UseCompletePoll', true);
        [xBest, JBest] = patternsearch(@penalized, x0, [], [], [], [], lb, ub, [], po);
    otherwise
        error('optimizeSetup:method', 'method must be surrogateopt or patternsearch');
end
% the best point actually visited (surrogateopt may return an incumbent that was never evaluated with a penalty)
[Jh, ih] = min(history.J);
if Jh < JBest, xBest = history{ih, 1:k}; JBest = Jh; end
% snap the spring rates to the catalog
if getfield_or(opts, 'snapSprings', true) && isfield(car.setup, 'springCatalog_lbin')
    cat_Npmm = car.setup.springCatalog_lbin * 4.44822 / 25.4;
    for i = 1:k
        if contains(vars{i}, 'springRate')
            [~, j] = min(abs(cat_Npmm - xBest(i))); xBest(i) = cat_Npmm(j);
        end
    end
    JBest = objective(car, xBest);
end

% ---- result car ----
carOut = car;
for i = 1:k, carOut = setNested(carOut, vars{i}, xBest(i)); end
carOut = carRederiveTotals(carOut);
if isfield(carOut, 'derived'), carOut = rmfield(carOut, 'derived'); end
[JBest, tBest, outBest] = objective(carOut, xBest);
snapNote = '';
if (~isempty(getfield_or(outBest, 'rules', [])) && ~outBest.rules.allPass) || JBest > J0 + 1e-9
    % the catalog snap (or the surrogate's incumbent) landed on a point that
    % fails the rules or is no better than the start: keep the starting setup
    % (2026-10-05 review: an unchecked snapped point used to be returned)
    snapNote = ternary(JBest > J0 + 1e-9, 'snapped point no better than the start', 'snapped point fails the rules');
    xBest = x0; carOut = car; if isfield(carOut, 'derived'), carOut = rmfield(carOut, 'derived'); end
    [JBest, tBest, outBest] = objective(carOut, xBest);
end
result = struct('vars', {vars}, 'labels', {labels}, 'x0', x0, 'x', xBest, 'lb', lb, 'ub', ub, 'J0', J0, 'J', JBest, 'held', {held}, ...
    'events', {events}, 'times0', t0ev, 'times', tBest, 'history', history, 'method', method, 'nEvals', nEval, 'note', snapNote);
result.rules = getfield_or(outBest, 'rules', []);

% ---- stability re-check ----
result.accepted = true; result.stability0 = []; result.stability = [];
if ~strcmp(stabMode, 'off')
    prog(0.88, 'Stability re-check (transient model)');
    try
        if isempty(stab0), stab0 = stabilitySummary(car); end
        result.stability0 = stab0;
        result.stability = stabilitySummary(carOut);
        s0 = result.stability0; s1 = result.stability;
        [worse, reasons] = stabilityWorse(s0, s1);
        result.accepted = ~worse; result.stabilityReasons = reasons;
        if worse
            warning('optimizeSetup:stability', 'The optimized setup is less stable than the starting car (%s); returning the ORIGINAL car. Re-run with opts.stability = ''constrain''.', strjoin(reasons, '; '));
            carOut = car;
        end
    catch ME
        result.stabilityError = ME.message;
        result.accepted = false; carOut = car;                 % an unchecked answer is not an accepted answer (2026-10-05 review)
        warning('optimizeSetup:stabilityError', 'Stability re-check failed (%s); returning the ORIGINAL car.', ME.message);
    end
end
result.time_s = toc(t0);
prog(1, sprintf('Done: J %.2f -> %.2f (%s)', J0, JBest, ternary(result.accepted, 'accepted', 'REJECTED by the stability re-check')));
end

function pen = stabilityPenalty(veh, ggv, Kband, lateTest_m)
if nargin < 4, lateTest_m = 1.5; end
% in-loop stability penalty, scaled like the points objective: the
% yaw-moment diagram at 15 m/s (K band -0.5 .. 3 deg/g) and 20 m/s (static
% margin), and the trail-braking entry at R = 12 m (yaw-rate overshoot past
% 30 %, a spin, or running wide) - the QSS points cannot see corner entry,
% and the first whole-car run doubled the overshoot (2026-10-05)
try
    car = veh.car; M = transientBuildModel(car, veh); M.useMex = transientMexOk(M);
    m15 = yawMomentDiagram(car, 15, struct('veh', veh, 'M', M, 'beta_deg', -8:2:8));
    K = m15.understeerGradient_degPerG;
    pen = 20 * (max(0, Kband(1) - K)^2 + max(0, K - Kband(2))^2);
    m20 = yawMomentDiagram(car, 20, struct('veh', veh, 'M', M, 'beta_deg', -8:2:8));
    pen = pen + 0.5 * max(0, -m20.stabilityMoment_NmPerDeg);
    tb = maneuverTrailBrake(car, 12, struct('veh', veh, 'M', M, 'ggv', ggv));
    pen = pen + 0.5 * max(0, tb.rOvershoot_pct - 30) + 10 * double(tb.spun) + 5 * max(0, tb.pathErrorMax_m - 0.75);
    % the re-check calls an entry that spins or runs > 0.75 m wide on the
    % friction-limited profile "no clean entry" and rejects the setup
    % (stabilityWorse: late-brake margin lost) - so the loop must see the
    % same cliff, not just the proportional term (runs 4 and 5 were rejected
    % after 100 evaluations each, 2026-10-06)
    if tb.spun || tb.pathErrorMax_m > 0.75, pen = pen + 20; end
    % ...and the same entry braked 1.5 m late: the re-check's late-brake
    % margin (bisected, too slow for the loop) is what rejected the first
    % constrained whole-car run; one late run per eval keeps the surrogate
    % informed (2026-10-06)
    tbL = maneuverTrailBrake(car, 12, struct('veh', veh, 'M', M, 'ggv', ggv, 'lateBrake_m', lateTest_m));
    pen = pen + 10 * double(tbL.spun) + 5 * max(0, tbL.pathErrorMax_m - 0.75);
    % MATLAB's max(0, NaN) is 0: an untrimmable car (K NaN, failed diagram)
    % must not get away free (2026-10-05 review)
    if ~all(isfinite([K, m20.stabilityMoment_NmPerDeg, tb.rOvershoot_pct, tb.pathErrorMax_m, tbL.pathErrorMax_m])), pen = pen + 50; end
catch
    pen = 50;
end
end

function s = stabilitySummary(car)
car = carDerive(car, 'standard'); veh = build_vehicle(car); ggv = build_ggv(veh, car.sim.V_grid_mps);
M = transientBuildModel(car, veh); M.useMex = transientMexOk(M);
m15 = yawMomentDiagram(car, 15, struct('veh', veh, 'M', M));
m20 = yawMomentDiagram(car, 20, struct('veh', veh, 'M', M, 'beta_deg', -8:2:8));
tb = maneuverTrailBrake(car, 12, struct('veh', veh, 'M', M, 'ggv', ggv, 'findLateLimit', true));
s = struct('understeerGradient_degPerG', m15.understeerGradient_degPerG, 'ayMaxTrim15_g', m15.ayMaxTrim_g, ...
    'staticMargin20_NmPerDeg', m20.stabilityMoment_NmPerDeg, 'trailOvershoot_pct', tb.rOvershoot_pct, ...
    'trailRearMargin', tb.stabilityIndex, 'trailLateLimit_m', tb.lateLimit_m);
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
