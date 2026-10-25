function [carOut, R] = optimizeEverything(car, opts)
%OPTIMIZEEVERYTHING The whole-car DESIGN optimizer (24 Oct 2026): every
% optimizable subsystem of the suite - car statics (component layout:
% weight bias, CG height, yaw inertia), suspension kinematics (both
% corners), aero (lift area, balance, wing angle, ride heights), the
% elastic setup (springs, bars, bias, camber), steering (rack travel),
% brakes (master cylinder, pedal ratio), driveline (sprockets) and dampers
% (adjusters) - chained under ONE "hold these, solve the rest" list and ONE
% robust objective, with every stage accepted only if it pays.
%
%   [carOut, R] = optimizeEverything(car)
%   [carOut, R] = optimizeEverything(car, opts)
%     opts.stages    cellstr, default {'mass', 'geometry', 'aero', 'setup',
%                    'chassis', 'steering', 'brakes', 'driveline', 'dampers'} IN THAT ORDER
%                    ('chassis' = torsional stiffness vs its mass, after the setup
%                    that the frame twist unbalances; opts.compliance = 'derived' (default)
%                    | 'manual' | 'rigid' - the deformation model every stage runs on)
%     opts.fixed     the universal list (opt/fixedSpec.m): registry paths,
%                    hardpoint names, 'FIXED'; PLUS a whole group name
%                    ('aero', 'mass', 'geometry', 'setup', 'dampers',
%                    'driveline', 'brakes', 'steering', 'chassis') skips
%                    that stage ("held")
%     opts.quick     smaller budgets everywhere (default false)
%     opts.passes    1 (default) | 2: re-run geometry + setup after aero so
%                    the coupling closes (the setup must be tuned WITH the
%                    downforce, and the downforce changes what the
%                    kinematics are worth)
%     opts.robust    struct('n', 6, 'seed', 1000): the objective of the
%                    direct stages is the MEAN points over n rule courses
%                    per event (track/trackEnsemble.m, built ONCE and reused
%                    the way optimizeSetup / optimizeDriveline take
%                    opts.tracks); n = 0 = the suite's fixed example layouts
%     opts.bench     scoring benchmark (default benchFromCar(car))
%     opts.tracks    reuse an ensemble (.autocross / .endurance cells)
%     opts.tyreBox   true: re-score each accepted stage at the tyre grip
%                    extremes (lambdaMu lo / hi of car.tires.unc) and report
%                    whether its gain survives - a FLAG, not a gate
%                    (default false; adds 2 objective runs per stage)
%     opts.stability 'check' (default; 'off' when quick): a stage is
%                    accepted only if the understeer gradient at 15 m/s
%                    stays inside [-0.5, 3] deg/g (yawMomentDiagram) | 'off'
%                    | 'gate' (25 Oct 2026): also the transient-confirmation
%                    gate on every lap-time stage - slalom max speed, step-
%                    steer overshoot / settling, trail-braking entry may not
%                    get worse (opt/transientGate.m; opts.gate = its
%                    tolerances). R.transientGate.<stage> holds the scorecards.
%     opts.corner / .setup / .dampers / .driveline   per-stage option structs
%                    (as optimizeCar); opts.massFixed (component names held
%                    by the layout stage, default the wings)
%     opts.aeroEvals, opts.LD, opts.CdA_body, opts.aeroBox   (stageAero)
%     opts.steeringTurns, opts.maxHandwheelTorque_Nm         (stageSteering)
%     opts.brakeBores, opts.brakeRatios, opts.brakeMarginPct, opts.brakeLockForce_N (stageBrakes)
%     opts.progress  @(frac, msg)
%   R.stages     table: stage, accepted, pointsBefore, pointsAfter, time_s, note
%   R.before / R.after   runAllEvents summaries (fixed layouts, rule-capped points)
%   R.points0 / R.points the robust objective before / after
%   R.report     plain-language lines      R.fixed  what was held, by whom
%   R.variables  designVariables table of the final car with the start values
%   R.detail.<stage>  each stage's own result struct
%   R.marginal   marginalReturns on the direct paths that moved (when
%                sweep/marginalReturns.m exists; best effort)
%   R.tyreBox    per accepted stage: points at grip lo / hi before and after
%
% WHY THIS ORDER (statics -> kinematics -> aero -> elastic setup -> ... ->
% dampers). Each stage sets what the next one tunes around. The weight
% distribution and CG height are the base of every balance calculation
% (the roll-stiffness split that neutralises the car is a function of the
% front weight fraction, Milliken ch. 18); the kinematics (roll centres,
% anti-geometry, bump steer) are designed against that CG; aero is next
% because the ELASTIC setup must be tuned with the downforce it will carry
% (springs for the aero platform, bars for the balance at speed) and the
% aero balance is judged against the mass balance; steering and brakes are
% hardware choices with no lap-time coupling; the driveline is tuned on the
% speed profile the finished chassis produces; the dampers come last
% because they need the transient model of the finished car (Smith, Tune to
% Win: get the basics right before tuning the details).
%
% WHY A ROBUST OBJECTIVE. The Autocross / Endurance layouts are not
% published (D.11.1.1 / D.12.2.2 give the features and the speed bands), so
% a design optimised on the one example layout can be an answer to that
% layout's quirks. The mean over n rule-compliant courses rewards what pays
% on every course the team may meet (theory guide section 12).
%
% WHAT THE LAP SIM CANNOT SEE. The point-mass QSS has no steering angle,
% no toe curve and no damping - steering lock / ratio, bump steer and the
% damper clicks do not change its lap time. Those stages are therefore
% judged by their own physics - the rules (D.11.1.1.d hairpin, T.3.1.2.c
% lock margin), the kinematic targets, the transient manoeuvres - and are
% accepted when their own check passes and the robust points did not get
% worse, not when the lap time improved.
if nargin < 1 || isempty(car), car = carDefault(); end
if nargin < 2 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
quick = getfield_or(opts, 'quick', false);
groups = {'dimensions', 'mass', 'geometry', 'aero', 'setup', 'steering', 'brakes', 'driveline', 'dampers', 'chassis'};
% 'dimensions' (wheelbase / track, 25 Oct 2026) is opt-in: it re-seeds the
% geometry, so it belongs BEFORE 'geometry' and only on a car whose
% hardpoints are not yet a design (MR001 from its seed) or whose team has
% made the wheelbase a design variable - stages {'dimensions', 'mass', ...}
stages = cellstr(getfield_or(opts, 'stages', {'mass', 'geometry', 'aero', 'setup', 'chassis', 'steering', 'brakes', 'driveline', 'dampers'}));
passes = getfield_or(opts, 'passes', 1);
stabMode = getfield_or(opts, 'stability', ternary(quick, 'off', 'check'));
% 'gate' (25 Oct 2026, gap 3): on top of 'check', every lap-time stage must
% also pass opt/transientGate.m - the 7-DOF slalom max speed, step-
% steer overshoot / settling and the trail-braking entry may not get worse
% than the stage's starting car (opts.gate: tolerances). Costs ~2-4 min per
% stage without the MEX; the structural guard against the QSS trading
% response for points.
gateOpts = getfield_or(opts, 'gate', struct());
gateOpts.cache = containers.Map('KeyType', 'char', 'ValueType', 'any');
tyreBox = getfield_or(opts, 'tyreBox', false);
t0 = tic;
% ---- the universal fixed list: group names skip a stage, the rest goes to every stage ----
fixedIn = getfield_or(opts, 'fixed', {});
if ischar(fixedIn), fixedIn = {fixedIn}; end
fixedIn = cellstr(string(fixedIn));
heldGroups = fixedIn(ismember(lower(fixedIn), groups));
fixedList = fixedIn(~ismember(lower(fixedIn), groups));
F = fixedSpec(fixedList, car);
car = carRederiveTotals(car); car.model = 'qss';
% ---- deformation effects ON for the whole optimization (24 Oct 2026) ----
% opts.compliance 'derived' (default) | 'manual' | 'rigid': the elastokinematic
% toe / camber compliance of the links, rod ends, pickup tabs, upright and
% steering (structure/linkCompliance.m via car/carCompliance.m) and the frame
% twist (chassis.torsionalStiffness_NmPerDeg -> LLTD + per-axle roll) are
% part of every stage's physics, so the geometry, setup and chassis stages
% are judged on the car that deflects, not the rigid drawing.
compMode = getfield_or(opts, 'compliance', 'derived');
car.structure.compliance = setfield(getfield_or(car.structure, 'compliance', struct()), 'model', compMode); %#ok<SFLD>
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
car = carDerive(car);
R0 = struct('compliance', compMode);
R = struct('report', {{}}, 'detail', struct(), 'fixed', struct('spec', F, 'groups', {heldGroups}, 'raw', {fixedIn}), 'tyreBox', struct());
if ~isempty(fixedIn), R.report{end+1} = ['held (opts.fixed): ' strjoin(fixedIn, ', ')]; end
[cF0, cR0, cSrc] = carCompliance(car); R.compliance = struct('model', R0.compliance, 'source', cSrc, 'front', cF0, 'rear', cR0);
R.report{end+1} = sprintf('compliance model: %s (front toe %+.2f / camber %+.2f, rear toe %+.2f / camber %+.2f deg at 1.5 kN on the loaded wheel; frame %s)', cSrc, ...
    -1500 * cF0.toePerFy, -1500 * cF0.camberPerFy, -1500 * cR0.toePerFy, -1500 * cR0.camberPerFy, ...
    ternary(isfinite(car.chassis.torsionalStiffness_NmPerDeg), sprintf('%.0f N m/deg', car.chassis.torsionalStiffness_NmPerDeg), 'rigid'));
% ---- the objective (built once) ----
prog(0.0, 'Objective: benchmark and rule courses');
po = struct('progress', @(f, m) prog(0.05 * f, m));
for f = {'bench', 'robust', 'tracks'}
    if isfield(opts, f{1}), po.(f{1}) = opts.(f{1}); end
end
ctx = pointsContext(car, po);
R.ctx = rmfield(ctx, 'base');
R.before = ctx.base.summary; R.beforeEvents = ctx.base;
R.points0 = ctx.points0;
R.report{end+1} = sprintf('baseline: %.1f robust points (%s), %.1f rule-capped points on the fixed layouts', ctx.points0, ...
    ternary(isempty(ctx.tracks), 'fixed layouts', sprintf('%d courses per event', ctx.n)), ctx.base.total.sum);
% ---- the stage list (passes) ----
order = stages;
for p = 2:passes
    for s = {'geometry', 'setup'}
        if any(strcmp(stages, s{1})), order{end+1} = s{1}; end %#ok<AGROW>
    end
end
rows = cell(0, 6);
c = car; pts = ctx.points0;
nS = numel(order);
for k = 1:nS
    st = lower(order{k});
    ts = tic;
    f0 = 0.08 + 0.84 * (k - 1) / nS; f1 = 0.08 + 0.84 * k / nS;
    sp = @(f, m) prog(f0 + (f1 - f0) * max(min(f, 1), 0), sprintf('[%d/%d %s] %s', k, nS, st, m));
    if any(strcmpi(heldGroups, st))
        rows(end+1, :) = {st, false, pts, pts, toc(ts), 'held (opts.fixed names the whole group)'}; %#ok<AGROW>
        R.report{end+1} = sprintf('%s: held', st);
        continue
    end
    sp(0, 'start');
    try
        [c2, S] = runStage(st, c, ctx, F, fixedList, opts, quick, sp);
    catch ME
        rows(end+1, :) = {st, false, pts, pts, toc(ts), ['stage error: ' ME.message]}; %#ok<AGROW>
        R.report{end+1} = sprintf('%s: stage error (%s) - car kept', st, ME.message);
        continue
    end
    R.detail.(st) = S;
    % ---- the gate: points not worse (better for lap-time stages), rules pass, K in band ----
    lapTime = any(strcmp(st, {'dimensions', 'mass', 'geometry', 'aero', 'setup', 'driveline'}));
    note = getfield_or(S, 'note', '');
    if ~getfield_or(S, 'accepted', true)
        pts2 = pts; ok = false; why = 'stage did not produce an accepted candidate';
    else
        sp(0.9, 'gate: robust points, rules, stability');
        [pts2, info2] = robustPoints(c2, ctx);
        why = '';
        ok = isfinite(pts2);
        if ~ok, why = ['candidate does not run: ' getfield_or(info2, 'error', '')]; end
        if ok && lapTime && ~(pts2 > pts + 1e-3), ok = false; why = sprintf('robust points did not improve (%.2f -> %.2f)', pts, pts2); end
        if ok && ~lapTime && pts2 < pts - 0.05, ok = false; why = sprintf('robust points got worse (%.2f -> %.2f)', pts, pts2); end
        if ok && (~isfield(info2, 'rules') || ~info2.rules.allPass)
            ok = false; why = 'rules fail';
            if isfield(info2, 'rules'), why = ['rules fail: ' strjoin(info2.rules.failReasons, '; ')]; end
        end
        if ok && ~strcmpi(stabMode, 'off')
            [K, kerr] = understeerK(c2, getfield_or(info2, 'veh', []));
            if isfinite(K) && (K < -0.5 || K > 3)
                ok = false; why = sprintf('understeer gradient %.2f deg/g outside [-0.5, 3]', K);
            elseif ~isfinite(K) && ~isempty(kerr)
                note = [note '; K not evaluated (' kerr ')']; %#ok<AGROW>
            end
            if isfinite(K), note = sprintf('%s; K %.2f deg/g', note, K); end
        end
        if ok && strcmpi(stabMode, 'gate') && lapTime
            try
                [gOk, gWhy, R.transientGate.(st)] = transientGate(c, c2, gateOpts);
                if ~gOk, ok = false; why = gWhy; else, note = [note '; ' gWhy]; end %#ok<AGROW>
            catch ME
                note = [note '; transient gate failed: ' ME.message]; %#ok<AGROW>
            end
        end
        if ok && tyreBox
            try
                R.tyreBox.(st) = tyreBoxCheck(c, c2, ctx);
                tb = R.tyreBox.(st);
                note = sprintf('%s; tyre box: gain %+.1f (grip lo) / %+.1f (grip hi) points - %s', note, tb.gainLo, tb.gainHi, ternary(tb.survives, 'survives', 'DOES NOT survive'));
            catch ME
                note = [note '; tyre box check failed: ' ME.message]; %#ok<AGROW>
            end
        end
    end
    if ok
        c = c2; before = pts; pts = pts2;
        R.report{end+1} = sprintf('%s: ACCEPTED %.1f -> %.1f points; %s', st, before, pts, note);
        rows(end+1, :) = {st, true, before, pts, toc(ts), note}; %#ok<AGROW>
    else
        R.report{end+1} = sprintf('%s: kept the previous car (%s); %s', st, why, note);
        rows(end+1, :) = {st, false, pts, pts2, toc(ts), [why '; ' note]}; %#ok<AGROW>
    end
    if isfield(S, 'lines') && ~isempty(S.lines), R.report = [R.report, S.lines(:)']; end
end
R.stages = cell2table(rows, 'VariableNames', {'stage', 'accepted', 'pointsBefore', 'pointsAfter', 'time_s', 'note'});
carOut = c; if isfield(carOut, 'derived'), carOut = rmfield(carOut, 'derived'); end
% ---- after ----
prog(0.93, 'Re-check: events, rules of the optimized car');
try
    a = runAllEvents(carDerive(carOut, 'standard'), ctx.bench);
    R.after = a.summary; R.afterEvents = a;
catch ME
    R.after = []; R.report{end+1} = ['final runAllEvents failed: ' ME.message];
end
R.points = pts;
try, R.rules = checkRules(carOut); catch, R.rules = []; end
% ---- the catalogue with start and final values ----
try
    [T0, ~] = designVariables(car, opts); [T1, ~] = designVariables(carOut, opts);
    T1.value0 = nan(height(T1), 1);
    for k = 1:height(T1)
        j = find(T0.path == T1.path(k), 1);
        if ~isempty(j), T1.value0(k) = T0.value(j); end
    end
    T1.moved = abs(T1.value - T1.value0) > 1e-9;
    R.variables = T1;
catch ME
    R.variables = []; R.report{end+1} = ['designVariables failed: ' ME.message];
end
% ---- the fixed-list bookkeeping ----
R.fixed.paths = F.paths; R.fixed.points = F.points; R.fixed.tilt = F.tilt;
% ---- marginal returns on the direct paths that moved (best effort; the function is new) ----
R.marginal = struct();
if exist('marginalReturns', 'file') == 2 && ~isempty(R.variables)
    cand = {'aero.CL', 'aero.CoP_front_frac', 'steering.rackTravel_mm'};
    moved = cand(ismember(cand, cellstr(R.variables.path(R.variables.moved))));
    for k = 1:min(3, numel(moved))
        try
            prog(0.95 + 0.03 * k / 3, ['Marginal returns: ' moved{k}]);
            M = marginalReturns(carOut, moved{k}, struct('n', 7, 'bench', ctx.bench));
            fname = matlab.lang.makeValidName(moved{k});
            R.marginal.(fname) = M;
            R.report{end+1} = sprintf('marginal returns %s: knee %s, plateau %s', moved{k}, num2str(getfield_or(M, 'knee', NaN)), num2str(getfield_or(M, 'plateau', NaN)));
        catch ME
            R.report{end+1} = sprintf('marginal returns %s: not available (%s)', moved{k}, ME.message);
        end
    end
end
R.time_s = toc(t0);
nAcc = nnz(R.stages.accepted);
R.report{end+1} = sprintf('DONE: %d of %d stages accepted, robust points %.1f -> %.1f, %.0f s', nAcc, height(R.stages), R.points0, R.points, R.time_s);
prog(1, R.report{end});
end

% =========================================================================
function [c2, S] = runStage(st, c, ctx, F, fixedList, opts, quick, sp)
switch st
    case 'mass'
        mo = struct('fixed', {fixedList}, 'quick', quick, 'bench', ctx.bench, 'progress', sp);
        for f = {'massFixed', 'wIzz', 'map'}
            if isfield(opts, f{1}), mo.(f{1}) = opts.(f{1}); end
        end
        [c2, S] = stageMass(c, mo);
    case 'geometry'
        co = getfield_or(opts, 'corner', struct());
        co.fixed = fixedList;
        if ~isfield(co, 'method'), co.method = ternary(quick, 'pso', 'ranked'); end
        if quick && strcmp(co.method, 'pso')
            co.swarmSize = getfield_or(co, 'swarmSize', 10); co.swarmIters = getfield_or(co, 'swarmIters', 6);
        end
        S = struct('accepted', false, 'lines', {{}}, 'note', '');
        c2 = c; anyOk = false;
        for corner = {'front', 'rear'}
            sp(0.1 + 0.4 * strcmp(corner{1}, 'rear'), [corner{1} ' corner']);
            co.progress = @(m) sp(0.2 + 0.4 * strcmp(corner{1}, 'rear'), m);
            [cc, r] = optimizeCorner(c2, corner{1}, co);
            S.(corner{1}) = r;
            if r.rules.allPass && getfield_or(r.diag, 'feasible', true) && getfield_or(r, 'constraintsOk', true)
                c2 = cc; anyOk = true;
                S.lines{end+1} = sprintf('%s geometry: cost %.3f, bump steer %.3f deg/mm', corner{1}, r.cost, getfield_or(r.diag, 'bumpSteerDegPerMm', NaN));
            else
                S.lines{end+1} = sprintf('%s geometry: NOT applied (rules %s, feasible %d)', corner{1}, ternary(r.rules.allPass, 'pass', 'FAIL'), getfield_or(r.diag, 'feasible', true));
            end
        end
        S.accepted = anyOk;
        S.note = sprintf('optimizeCorner (%s) both corners', co.method);
        S.fixedPoints = F.points;
    case 'aero'
        ao = struct('fixed', {fixedList}, 'quick', quick, 'progress', sp);
        for f = {'aeroEvals', 'LD', 'CdA_body', 'aeroBox', 'CL3D_front', 'CL3D_rear', 'CL3D_floor'}
            if isfield(opts, f{1}), ao.(f{1}) = opts.(f{1}); end
        end
        [c2, S] = stageAero(c, ctx, ao);
    case 'setup'
        so = getfield_or(opts, 'setup', struct());
        so.fixed = fixedList; so.bench = ctx.bench;
        if ~isempty(ctx.tracks), so.tracks = ctx.tracks; end
        if quick
            so.maxEvals = getfield_or(so, 'maxEvals', 40); so.events = getfield_or(so, 'events', {'Skidpad', 'Autocross'});
            so.method = getfield_or(so, 'method', 'patternsearch');
        end
        so.stability = getfield_or(so, 'stability', ternary(quick, 'off', 'constrain'));
        so.progress = @(f, m) sp(0.05 + 0.85 * f, m);
        [c2, S] = optimizeSetup(c, so);
        S.note = sprintf('J %.2f -> %.2f (%s); %s', S.J0, S.J, S.method, ternary(S.accepted, 'accepted by its stability re-check', strjoin(getfield_or(S, 'stabilityReasons', {'rejected'}), '; ')));
        S.lines = {['setup: ' S.note]};
    case 'steering'
        so = struct('fixed', {fixedList}, 'progress', sp);
        for f = {'steeringTurns', 'maxHandwheelTorque_Nm'}
            if isfield(opts, f{1}), so.(f{1}) = opts.(f{1}); end
        end
        [c2, S] = stageSteering(c, so);
    case 'brakes'
        bo = struct('fixed', {fixedList}, 'progress', sp);
        for f = {'brakeBores', 'brakeRatios', 'brakeMarginPct', 'brakeLockForce_N'}
            if isfield(opts, f{1}), bo.(f{1}) = opts.(f{1}); end
        end
        [c2, S] = stageBrakes(c, bo);
    case 'chassis'
        co = struct('fixed', {fixedList}, 'quick', quick, 'progress', sp);
        for f = {'chassisGrid', 'massPerStiffness', 'kneeFrac', 'chassisMinRatio'}
            if isfield(opts, f{1}), co.(f{1}) = opts.(f{1}); end
        end
        [c2, S] = stageChassis(c, ctx, co);
    case 'dimensions'
        dmo = struct('fixed', {fixedList}, 'quick', quick, 'progress', sp);
        for f = {'wheelbaseGrid', 'trackFrontGrid', 'rearTrackRatio', 'massPerWheelbase_kgPerM', 'slalom'}
            if isfield(opts, f{1}), dmo.(f{1}) = opts.(f{1}); end
        end
        [c2, S] = stageDimensions(c, ctx, dmo);
    case 'driveline'
        dlo = getfield_or(opts, 'driveline', struct());
        dlo.fixed = fixedList; dlo.bench = ctx.bench;
        if ~isempty(ctx.tracks), dlo.tracks = ctx.tracks; end
        if quick, dlo.nRatio = getfield_or(dlo, 'nRatio', 5); dlo.V_grid = getfield_or(dlo, 'V_grid', 0:2:45); end
        dlo.progress = @(f, m) sp(0.05 + 0.85 * f, m);
        [c2, S] = optimizeDriveline(c, dlo);
        S.note = S.report; S.lines = {['driveline: ' S.report]};
    case 'dampers'
        do = getfield_or(opts, 'dampers', struct());
        do.fixed = fixedList;
        if quick, do.lsClicks = getfield_or(do, 'lsClicks', [0 6 15 25]); do.hsTurns = getfield_or(do, 'hsTurns', [0 2 4.3]); end
        do.progress = @(f, m) sp(0.05 + 0.85 * f, m);
        [c2, S] = tuneDampers(c, do);
        S.accepted = S.best.score <= S.base.score + 1e-9;
        S.note = sprintf('LS %d -> %d clicks, HS %.1f -> %.1f turns (score %.2f -> %.2f, transient slalom / step / trail-brake)', S.base.lsClicks, S.best.lsClicks, S.base.hsTurns, S.best.hsTurns, S.base.score, S.best.score);
        S.lines = {['dampers: ' S.note]};
    otherwise
        error('optimizeEverything:stage', 'Unknown stage ''%s''.', st);
end
end

function [K, err] = understeerK(car, veh)
% the understeer gradient at 15 m/s from the yaw-moment diagram (the same
% number the stability suite reports) - the balance gate of every stage
K = NaN; err = '';
try
    car = carDerive(car, 'standard');
    if isempty(veh), veh = build_vehicle(car); end
    M = transientBuildModel(car, veh); M.useMex = transientMexOk(M);
    m15 = yawMomentDiagram(car, 15, struct('veh', veh, 'M', M, 'beta_deg', -8:2:8));
    K = m15.understeerGradient_degPerG;
catch ME
    err = ME.message;
end
end

function tb = tyreBoxCheck(c1, c2, ctx)
% does the stage's gain survive the tyre grip extremes? (lambdaMu lo / hi
% of the prior's box, tires/tireEnsemble.m) - reported, not gated
E = tireEnsemble(c1.tires);
names = {E.name};
tb = struct('gainLo', NaN, 'gainHi', NaN, 'survives', false);
for s = {'lo', 'hi'}
    k = find(strcmp(names, ['lambdaMu-' s{1}]), 1);
    if isempty(k), continue, end
    a = c1; a.tires = E(k).tp; b = c2; b.tires = E(k).tp;
    pa = robustPoints(a, ctx); pb = robustPoints(b, ctx);
    tb.(['points' upper(s{1}(1)) s{1}(2:end) '0']) = pa; tb.(['points' upper(s{1}(1)) s{1}(2:end)]) = pb;
    tb.(['gain' upper(s{1}(1)) s{1}(2:end)]) = pb - pa;
end
tb.survives = isfinite(tb.gainLo) && isfinite(tb.gainHi) && tb.gainLo > -0.05 && tb.gainHi > -0.05;
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
