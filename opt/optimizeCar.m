function [carOut, result] = optimizeCar(car, opts)
%OPTIMIZECAR The whole-car optimizer: geometry -> setup -> dampers, with the
% rules / packaging constraint layer at every stage and a robustness
% re-check of the result on the transient model (stability suite before
% and after). Each stage is the suite's own optimizer, so anything you can
% run alone you can run here:
%   1. optimizeCorner front and rear (kinematic targets incl. bump steer and
%      steer authority, roll balance, anti-geometry; packaging + V.3.1.1
%      travel as hard constraints)
%   2. optimizeSetup (springs, bars, brake bias, static camber - points over
%      the four events, rules as a hard constraint)
%   3. tuneDampers (adjuster clicks on the transient manoeuvres)
%   4. stabilitySuite before / after; the result is REJECTED (the original
%      car is returned) if the transient re-check got worse than the
%      tolerance, and result.report says why.
%
%   [carOut, result] = optimizeCar(car)
%   [carOut, result] = optimizeCar(car, opts)
%     opts.stages     cellstr subset of {'geometry', 'setup', 'dampers', 'driveline',
%                     'mass', 'aero', 'steering', 'brakes'} (default the first
%                     three; the last four are the 24 Oct 2026 whole-car stages
%                     shared with opt/optimizeEverything.m - opt/private/stageMass,
%                     stageAero, stageSteering, stageBrakes - and run, when
%                     listed, in the order mass -> geometry -> aero -> setup ->
%                     steering -> brakes -> driveline -> dampers; see
%                     optimizeEverything for why that order)
%     opts.quick      true: small budgets for a first look (default false)
%     opts.corner     options struct passed to optimizeCorner (.method
%                     'ranked' runs the lexicographic optimizer of 8 Oct
%                     2026 from a generic seed and then sets springs and
%                     bars for its motion ratios / roll centres from the
%                     ride-frequency and roll targets, opt/ranked/rollSetupR.m,
%                     as the setup stage's starting point)
%     opts.setup      options struct passed to optimizeSetup
%     opts.dampers    options struct passed to tuneDampers
%     opts.driveline  options struct passed to optimizeDriveline (stage
%                     'driveline', 16 Oct 2026: sprockets + chain on the
%                     event points; off by default - add it to opts.stages)
%     opts.fixed      "hold these, optimize the rest" (16 Oct 2026): one
%                     cellstr handed to EVERY stage - registry paths
%                     ('setup.springRateFront_Npmm', 'setup.damper.LSClicksFromClosed',
%                     'powertrain.driveline.rearSprocketTeeth', 'FIXED' = all
%                     FIXED-tagged parameters) and hardpoint names ('tie.inner0',
%                     'front:upper.axisPoint', 'tie.inner0(3)', 'upper.axisTilt')
%                     - each stage takes what applies to it (opt/fixedSpec.m);
%                     result.fixed lists what was held and by which stage
%     opts.bench      benchmark Tmin struct (real points objective)
%     opts.robust     struct('n', k): the aero stage's objective is the mean
%                     points over k rule courses per event (default 0 = the
%                     fixed layouts; opt/private/pointsContext.m)
%     opts.aeroEvals, opts.LD, opts.CdA_body, opts.massFixed, opts.steeringTurns,
%     opts.maxHandwheelTorque_Nm, opts.brakeBores, opts.brakeRatios  (the new stages)
%     opts.progress   @(frac, msg)
%   result.stages (per-stage results), .before / .after (events, rules,
%   stability summaries), .accepted, .report (cellstr of plain-language
%   lines), .time_s
if nargin < 2 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
stages = getfield_or(opts, 'stages', {'geometry', 'setup', 'dampers'});
quick = getfield_or(opts, 'quick', false);
t0 = tic;
car = carRederiveTotals(car); car.model = 'qss';
result = struct('stages', struct(), 'report', {{}});
fixed = fixedSpec(getfield_or(opts, 'fixed', {}), car);
result.fixed = struct('spec', fixed, 'geometry', {{}}, 'setup', {{}}, 'dampers', {{}}, 'driveline', {{}}, 'aero', {{}}, 'steering', {{}}, 'brakes', {{}}, 'unused', {{}});
if ~isempty(fixed.raw), result.report{end+1} = ['held (opts.fixed): ' strjoin(fixed.raw, ', ')]; end
prog(0.02, 'Baseline: events, rules, stability');
result.before = assess(car, quick);
c = car;
% ---- 0. mass layout (24 Oct 2026, opt-in): the statics before the kinematics ----
if any(strcmp(stages, 'mass'))
    mo = struct('fixed', {fixed.raw}, 'quick', quick, 'progress', @(f, m) prog(0.03 + 0.02 * f, ['Mass layout: ' m]));
    if isfield(opts, 'bench'), mo.bench = opts.bench; end
    if isfield(opts, 'massFixed'), mo.massFixed = opts.massFixed; end
    [c2, r] = stageMass(c, mo);
    result.stages.mass = r;
    if r.accepted, c = c2; end
    result.report{end+1} = ['mass: ' r.note];
end
% ---- 1. geometry ----
if any(strcmp(stages, 'geometry'))
    co = getfield_or(opts, 'corner', struct());
    co.fixed = fixed.raw;
    result.fixed.geometry = arrayfun(@(p) p.field, fixed.points, 'UniformOutput', false);
    if ~isempty(fixed.tilt), result.fixed.geometry = [result.fixed.geometry, strcat(fixed.tilt, '.axisTilt')]; end
    if quick, co.swarmSize = getfield_or(co, 'swarmSize', 10); co.swarmIters = getfield_or(co, 'swarmIters', 6); end
    for corner = {'front', 'rear'}
        prog(0.05 + 0.15 * strcmp(corner{1}, 'rear'), ['Geometry: ' corner{1} ' corner']);
        co.progress = @(m) prog(0.1 + 0.15 * strcmp(corner{1}, 'rear'), m);
        [c2, r] = optimizeCorner(c, corner{1}, co);
        result.stages.(['geometry_' corner{1}]) = r;
        if r.rules.allPass && r.diag.feasible && getfield_or(r, 'constraintsOk', true)
            c = c2;
            result.report{end+1} = sprintf('%s geometry: cost %.3f, bump steer %.3f deg/mm, %s', corner{1}, r.cost, r.diag.bumpSteerDegPerMm, ...
                ternary(strcmp(corner{1}, 'front'), sprintf('max outer steer %.1f deg', r.diag.maxSteerOuterDeg), sprintf('anti-squat %.0f %%', r.diag.antiGeoPct)));
        else
            result.report{end+1} = sprintf('%s geometry: optimizer result NOT applied (rules %s, feasible %d, constraints %s)', corner{1}, ternary(r.rules.allPass, 'pass', 'FAIL'), r.diag.feasible, ternary(getfield_or(r, 'constraintsOk', true), 'ok', 'VIOLATED'));
        end
    end
    if strcmp(getfield_or(co, 'method', 'pso'), 'ranked') && isfield(result.stages, 'geometry_front') && isfield(result.stages, 'geometry_rear') ...
            && isfield(result.stages.geometry_front, 'ranked') && isfield(result.stages.geometry_rear, 'ranked')
        % springs from the ride-frequency targets at the ranked motion
        % ratios, bars for the target front roll share and roll gradient
        rF = result.stages.geometry_front.ranked; rR = result.stages.geometry_rear.ranked;
        if isfield(rF.actuation, 'motionRatio') && isfield(rR.actuation, 'motionRatio')
            K = kinematicTargets('front', carToVp(c));
            s = rollSetupR(rankedParams(c), [rF.actuation.motionRatio, rR.actuation.motionRatio], ...
                [rF.metrics.rcHeight, rR.metrics.rcHeight], mean(K.rollShareFront_pct) / 100, c.design.rollGradientTarget_degPerG);
            c.setup.springRateFront_Npmm = s.spring(1).springRate; c.setup.springRateRear_Npmm = s.spring(2).springRate;
            c.setup.arbFront_NmPerDeg = max(s.arb(1), 0); c.setup.arbRear_NmPerDeg = max(s.arb(2), 0);
            if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
            c = carDerive(c);
            result.stages.rollSetup = s;
            result.report{end+1} = sprintf('ranked setup: springs %d / %d lb/in (%.2f / %.2f Hz), bars %.0f / %.0f N m/deg, front roll share %.0f %%, roll gradient %.2f deg/g', ...
                s.spring(1).springLbIn, s.spring(2).springLbIn, s.spring(1).rideFreq, s.spring(2).rideFreq, max(s.arb(1), 0), max(s.arb(2), 0), 100 * s.lltd, s.rollGradient);
        end
    end
end
% ---- 1b. aero (24 Oct 2026, opt-in): the downforce the setup is tuned with ----
if any(strcmp(stages, 'aero'))
    po = struct('robust', getfield_or(opts, 'robust', struct('n', 0)), 'progress', @(f, m) prog(0.3 + 0.02 * f, ['Aero objective: ' m]));
    if isfield(opts, 'bench'), po.bench = opts.bench; end
    ctx = pointsContext(c, po);
    ao = struct('fixed', {fixed.raw}, 'quick', quick, 'progress', @(f, m) prog(0.32 + 0.03 * f, ['Aero: ' m]));
    for f = {'aeroEvals', 'LD', 'CdA_body', 'aeroBox'}
        if isfield(opts, f{1}), ao.(f{1}) = opts.(f{1}); end
    end
    [c2, r] = stageAero(c, ctx, ao);
    result.stages.aero = r; result.fixed.aero = getfield_or(r, 'held', {});
    if r.accepted, c = c2; end
    result.report = [result.report, r.lines(:)'];
end
% ---- 2. setup ----
if any(strcmp(stages, 'setup'))
    so = getfield_or(opts, 'setup', struct());
    so.fixed = fixed.raw;
    if isfield(opts, 'bench'), so.bench = opts.bench; end
    if quick, so.maxEvals = getfield_or(so, 'maxEvals', 40); so.events = getfield_or(so, 'events', {'Skidpad', 'Autocross'}); end
    % default 'constrain' (K band, static margin and trail-braking entry
    % inside the loop) - the first whole-car run with 'off' doubled the
    % trail-braking overshoot; the gate below is the backstop. 'off' in quick mode.
    so.stability = getfield_or(so, 'stability', ternary(quick, 'off', 'constrain'));
    so.progress = @(f, m) prog(0.35 + 0.35 * f, ['Setup: ' m]);
    [c2, r] = optimizeSetup(c, so);
    result.stages.setup = r; result.fixed.setup = getfield_or(r, 'held', {});
    if r.accepted
        c = c2;
        result.report{end+1} = sprintf('setup: objective %.2f -> %.2f (%s); %s', r.J0, r.J, strjoin(cellfun(@(v, a, b) sprintf('%s %.4g -> %.4g', v, a, b), r.labels, num2cell(r.x0), num2cell(r.x), 'UniformOutput', false), ', '), ...
            strjoin(cellfun(@(e, a, b) sprintf('%s %.3f -> %.3f s', e, a, b), r.events, num2cell(r.times0), num2cell(r.times), 'UniformOutput', false), ', '));
    else
        result.report{end+1} = sprintf('setup: optimizer result NOT applied (%s)', strjoin(getfield_or(r, 'stabilityReasons', {'rejected'}), '; '));
    end
end
% ---- 2b. steering and brakes (24 Oct 2026, opt-in): judged by their own physics, not lap time ----
if any(strcmp(stages, 'steering'))
    so2 = struct('fixed', {fixed.raw}, 'progress', @(f, m) prog(0.70 + 0.01 * f, ['Steering: ' m]));
    for f = {'steeringTurns', 'maxHandwheelTorque_Nm'}
        if isfield(opts, f{1}), so2.(f{1}) = opts.(f{1}); end
    end
    [c2, r] = stageSteering(c, so2);
    result.stages.steering = r; result.fixed.steering = getfield_or(r, 'held', {});
    if r.accepted, c = c2; end
    result.report = [result.report, r.lines(:)'];
end
if any(strcmp(stages, 'brakes'))
    bo = struct('fixed', {fixed.raw}, 'progress', @(f, m) prog(0.71 + 0.01 * f, ['Brakes: ' m]));
    for f = {'brakeBores', 'brakeRatios', 'brakeMarginPct', 'brakeLockForce_N'}
        if isfield(opts, f{1}), bo.(f{1}) = opts.(f{1}); end
    end
    [c2, r] = stageBrakes(c, bo);
    result.stages.brakes = r; result.fixed.brakes = getfield_or(r, 'held', {});
    if r.accepted, c = c2; end
    result.report = [result.report, r.lines(:)'];
end
% ---- 3. dampers ----
if any(strcmp(stages, 'dampers'))
    do = getfield_or(opts, 'dampers', struct());
    do.fixed = fixed.raw;
    result.fixed.dampers = fixed.paths(ismember(fixed.paths, {'setup.damper.LSClicksFromClosed', 'setup.damper.HSTurnsFromOpen'}));
    if quick, do.lsClicks = getfield_or(do, 'lsClicks', [0 6 15 25]); do.hsTurns = getfield_or(do, 'hsTurns', [0 2 4.3]); end
    do.progress = @(f, m) prog(0.72 + 0.15 * f, ['Dampers: ' m]);
    [c2, r] = tuneDampers(c, do);
    result.stages.dampers = r;
    c = c2;
    result.report{end+1} = sprintf('dampers: LS %d -> %d clicks, HS %.1f -> %.1f turns (score %.2f -> %.2f)', r.base.lsClicks, r.best.lsClicks, r.base.hsTurns, r.best.hsTurns, r.base.score, r.best.score);
end
% ---- 3b. driveline (16 Oct 2026, opt-in) ----
if any(strcmp(stages, 'driveline'))
    dlo = getfield_or(opts, 'driveline', struct());
    dlo.fixed = fixed.raw;
    result.fixed.driveline = fixed.paths(ismember(fixed.paths, {'powertrain.driveline.frontSprocketTeeth', 'powertrain.driveline.rearSprocketTeeth', 'powertrain.driveline.final_drive'}));
    if isfield(opts, 'bench'), dlo.bench = opts.bench; end
    if quick, dlo.nRatio = getfield_or(dlo, 'nRatio', 5); dlo.V_grid = getfield_or(dlo, 'V_grid', 0:2:45); end
    dlo.progress = @(f, m) prog(0.84 + 0.05 * f, ['Driveline: ' m]);
    [c2, r] = optimizeDriveline(c, dlo);
    result.stages.driveline = r;
    if r.accepted, c = c2; end
    result.report{end+1} = ['driveline: ' r.report];
end
% what nothing consumed
used = [result.fixed.setup(:); result.fixed.dampers(:); result.fixed.driveline(:); ...
    result.fixed.aero(:); result.fixed.steering(:); result.fixed.brakes(:)];
result.fixed.unused = fixed.paths(~ismember(fixed.paths, used));
if ~isempty(result.fixed.unused), result.report{end+1} = ['held but no stage uses them (kept as the car has them): ' strjoin(result.fixed.unused, ', ')]; end
% ---- 4. robustness re-check ----
prog(0.9, 'Re-check: events, rules, stability of the optimized car');
result.after = assess(c, quick);
b = result.before; a = result.after;
bad = {};
if ~a.rules.allPass, bad{end+1} = sprintf('%d gated rule(s) fail', a.rules.nFailed); end
[~, reasons] = stabilityWorse(b.stability, a.stability);
bad = [bad, reasons];
% points-weighted relative time (the setup objective's own scale: ~4 points
% per % of time), not a plain sum of seconds that the endurance lap dominates
P = [100 75 125 275]; dPts = sum(P .* (a.times ./ b.times - 1) * 4);   % event points (optimizeSetup uses the same weights)
if dPts > 0.5
    bad{end+1} = sprintf('events got worse overall (%.1f points lost: %s -> %s s)', dPts, mat2str(b.times, 4), mat2str(a.times, 4));
end
result.pointsDelta = -dPts;
result.accepted = isempty(bad);
if result.accepted
    carOut = c;
    result.report{end+1} = sprintf('ACCEPTED: events %.2f -> %.2f s total, K %.2f -> %.2f deg/g, static margin @20 %.0f -> %.0f N m/deg, trail-brake overshoot %.0f -> %.0f %%, late-brake margin %.1f -> %.1f m, rules %s', ...
        b.totalTime_s, a.totalTime_s, b.stability.understeerGradient_degPerG, a.stability.understeerGradient_degPerG, ...
        b.stability.staticMargin20_NmPerDeg, a.stability.staticMargin20_NmPerDeg, b.stability.trailOvershoot_pct, a.stability.trailOvershoot_pct, ...
        b.stability.trailLateLimit_m, a.stability.trailLateLimit_m, ternary(a.rules.allPass, 'pass', 'FAIL'));
else
    carOut = car;
    result.report{end+1} = ['REJECTED by the robustness re-check (original car returned): ' strjoin(bad, '; ')];
end
result.candidate = c;
result.time_s = toc(t0);
prog(1, result.report{end});
end

function A = assess(car, quick)
car = carDerive(car, 'standard');
A.rules = checkRules(car, struct());
all = runAllEvents(car, struct(), struct('progress', @(f, m) []));
A.times = [all.accel.res.lap_time, all.skidpad.res.lap_time, all.autocross.res.lap_time, all.endurance.res.lap_time];
A.totalTime_s = sum(A.times .* [1 1 1 1]);
veh = all.veh; ggv = all.ggv;
M = transientBuildModel(car, veh); M.useMex = transientMexOk(M);
m15 = yawMomentDiagram(car, 15, struct('veh', veh, 'M', M));
m20 = yawMomentDiagram(car, 20, struct('veh', veh, 'M', M, 'beta_deg', -8:2:8));
tb = maneuverTrailBrake(car, 12, struct('veh', veh, 'M', M, 'ggv', ggv, 'findLateLimit', ~quick));
A.stability = struct('understeerGradient_degPerG', m15.understeerGradient_degPerG, 'ayMaxTrim15_g', m15.ayMaxTrim_g, ...
    'staticMargin20_NmPerDeg', m20.stabilityMoment_NmPerDeg, 'trailOvershoot_pct', tb.rOvershoot_pct, ...
    'trailRearMargin', tb.stabilityIndex, 'trailLateLimit_m', getfield_or(tb, 'lateLimit_m', NaN));
A.derived = car.derived;
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
