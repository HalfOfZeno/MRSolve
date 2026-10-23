function S = stabilitySuite(car, opts)
%STABILITYSUITE The transient / yaw-dynamics assessment of a car in one
% call: yaw-moment diagrams (understeer gradient, trimmed limit, stability
% margins) at three speeds, an ISO-style step steer in the linear range
% and near the limit, a rules-spacing slalom with its maximum speed
% (D.11.1.1.e / D.12.2.2), and a trail-braking corner entry with the
% late-braking margin. Everything the quasi-steady-state lap solver cannot
% see: yaw inertia, tyre relaxation, roll / pitch dynamics, weight-transfer
% transients, driver-in-the-loop stability.
%
%   S = stabilitySuite(car)
%   S = stabilitySuite(car, opts)   opts.veh / ggv / M (reuse),
%                                   opts.progress @(frac, msg),
%                                   opts.mmmSpeeds (default [10 15 20]),
%                                   opts.stepSpeed (15), opts.slalomSpacing (9.14),
%                                   opts.cornerRadius (12), opts.quick (skip the
%                                   speed / late-brake searches)
%   S.mmm(k)         yawMomentDiagram results
%   S.stepLinear, S.stepLimit      maneuverStepSteer results (0.4 g, 85 % of limit)
%   S.slalom                       maneuverSlalom (with maxSpeed_mps)
%   S.trailBrake                   maneuverTrailBrake (with lateLimit_m)
%   S.summary        table of the headline metrics with a verdict column
%   S.findings       cellstr of plain-language findings
if nargin < 2 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
quick = getfield_or(opts, 'quick', false);
veh = getfield_or(opts, 'veh', []); if isempty(veh), veh = build_vehicle(car); end
if isempty(car), car = veh.car; end                 % the car argument wins (2026-10-05 review: a thermal / compliance / damper edit on car was dropped when opts.veh was passed)
ggv = getfield_or(opts, 'ggv', []); if isempty(ggv), ggv = build_ggv(veh, car.sim.V_grid_mps); end
M = getfield_or(opts, 'M', []); if isempty(M), M = transientBuildModel(car, veh); M.useMex = transientMexOk(M); end
o = struct('veh', veh, 'ggv', ggv, 'M', M);
S = struct('car', car, 'usedMex', M.useMex);
% ---- yaw-moment diagrams ----
Vs = getfield_or(opts, 'mmmSpeeds', [10 15 20]);
prog(0.05, 'Yaw-moment diagrams');
for k = 1:numel(Vs)
    S.mmm(k) = yawMomentDiagram(car, Vs(k), o);
end
% ---- step steer ----
Vstep = getfield_or(opts, 'stepSpeed', 15);
prog(0.35, 'Step steer');
S.stepLinear = maneuverStepSteer(car, Vstep, 0.4, o);
[~, kV] = min(abs(Vs - Vstep));
S.stepLimit = maneuverStepSteer(car, Vstep, 0.85 * S.mmm(kV).ayMaxTrim_g, o);
% ---- slalom ----
D = getfield_or(opts, 'slalomSpacing', 9.14);
prog(0.5, 'Slalom');
so = o; so.findMaxSpeed = ~quick;
S.slalom = maneuverSlalom(car, 12, D, so);
% ---- trail-braking entry ----
R = getfield_or(opts, 'cornerRadius', 12);
prog(0.75, 'Trail-braking corner entry');
to = o; to.findLateLimit = ~quick;
S.trailBrake = maneuverTrailBrake(car, R, to);
prog(0.95, 'Summary');
% ---- summary table ----
rows = cell(0, 4);
for k = 1:numel(Vs)
    m = S.mmm(k);
    v = verdictOf(m.understeerGradient_degPerG, {@(x) x < -0.5, 'oversteer'; @(x) x > 2.5, 'strong understeer'}, 'near neutral');
    rows = addRow(rows, sprintf('Understeer gradient @ %d m/s', Vs(k)), m.understeerGradient_degPerG, 'deg/g', v);
    v = verdictOf(m.stabilityIndexAtLimit, {@(x) x > 0, 'front-limited (push)'}, 'rear-limited (spin)');
    rows = addRow(rows, sprintf('Trimmed lateral limit @ %d m/s', Vs(k)), m.ayMaxTrim_g, 'g', v);
    v = verdictOf(m.stabilityMoment_NmPerDeg, {@(x) x > 0, 'statically stable'}, 'STATICALLY UNSTABLE');
    rows = addRow(rows, sprintf('Static stability dN/dbeta @ %d m/s', Vs(k)), m.stabilityMoment_NmPerDeg, 'N m/deg', v);
end
s1 = S.stepLinear; s2 = S.stepLimit;
rows = addRow(rows, sprintf('Step steer %.1f deg @ %d m/s: yaw-rate overshoot', s1.delta_deg, Vstep), s1.rOvershoot_pct, '%', s1.verdict);
rows = addRow(rows, '   response time (50 % steer -> 90 % yaw rate)', s1.responseTime_s, 's', '');
rows = addRow(rows, '   equivalent damping ratio', s1.dampingRatio, '-', '');
rows = addRow(rows, sprintf('Step steer %.1f deg (%.2f g): yaw-rate overshoot', s2.delta_deg, s2.aySS_g), s2.rOvershoot_pct, '%', s2.verdict);
rows = addRow(rows, '   peak sideslip', s2.betaPeak_deg, 'deg', '');
rows = addRow(rows, '   rear grip margin', 100 * s2.stabilityIndex, '%', '');
sl = S.slalom;
rows = addRow(rows, sprintf('Slalom %.2f m @ 12 m/s: yaw-rate lag', D), sl.yawPhaseLag_deg, 'deg', sl.verdict);
rows = addRow(rows, '   peak sideslip', sl.betaPeak_deg, 'deg', '');
rows = addRow(rows, '   sideslip growth (last/first gate)', sl.betaGrowth, 'x', '');
rows = addRow(rows, '   peak steer', sl.steerPeak_deg, 'deg', ternary(sl.steerExceedsRack, sprintf('EXCEEDS rack limit %.1f deg', sl.rackSteerLimit_deg), 'within rack'));
if isfield(sl, 'maxSpeed_mps')
    rows = addRow(rows, '   maximum slalom speed', sl.maxSpeed_mps, 'm/s', ['limited by ' getfield_or(sl, 'maxSpeedLimiter', 'n/a')]);
end
tb = S.trailBrake;
rows = addRow(rows, sprintf('Trail-brake entry R = %.0f m: braking overlap', R), tb.overlapDist_m, 'm', tb.verdict);
rows = addRow(rows, '   yaw-rate overshoot', tb.rOvershoot_pct, '%', '');
rows = addRow(rows, '   peak sideslip', tb.betaPeak_deg, 'deg', '');
rows = addRow(rows, '   rear grip margin', 100 * tb.stabilityIndex, '%', '');
rows = addRow(rows, '   inner-rear minimum load', tb.FzRearInnerMin_N, 'N', ternary(tb.FzRearInnerMin_N < 50, 'wheel lift', ''));
if isfield(tb, 'lateLimit_m')
    rows = addRow(rows, '   late-braking margin before a spin', tb.lateLimit_m, 'm', '');
end
S.summary = cell2table(rows, 'VariableNames', {'Metric', 'Value', 'Unit', 'Verdict'});
% ---- findings ----
F = {};
K = [S.mmm.understeerGradient_degPerG]; K = K(isfinite(K));
if ~isempty(K) && all(K < -0.5)
    Vcrit = sqrt(M.L * M.g / max(abs(deg2rad(mean(K))), 1e-6));
    F{end+1} = sprintf(['Oversteer in the linear range (K = %.1f deg/g): the yaw mode goes neutrally stable near %.0f m/s ' ...
        '(critical speed). Check the bump-steer (toe vs travel) curves first - roll steer is the usual cause.'], mean(K), Vcrit);
elseif any(K > 3)
    F{end+1} = sprintf('Strong understeer (K up to %.1f deg/g): the car will push at the limit and need a lot of steer at low speed.', max(K));
end
sm = [S.mmm.stabilityMoment_NmPerDeg];
if any(sm(isfinite(sm)) <= 0)
    F{end+1} = 'Statically unstable at the origin at one or more speeds: dN/dbeta <= 0 - the car diverges without driver correction.';
end
if S.stepLimit.spun, F{end+1} = 'The near-limit step steer spun the car.'; end
if sl.steerExceedsRack
    F{end+1} = sprintf('The %.2f m slalom at 12 m/s needs %.1f deg of steer; the rack reaches %.1f deg (D.11.1.1.e spacing).', D, sl.steerPeak_deg, sl.rackSteerLimit_deg);
end
if tb.rOvershoot_pct > 25
    F{end+1} = sprintf('Trail-braking entry: %.0f %% yaw-rate overshoot with %.1f deg sideslip - the rear loses combined-slip grip under braking (brake bias %.2f front, anti-dive %.0f %%).', ...
        tb.rOvershoot_pct, tb.betaPeak_deg, M.brakeFracFront, 100 * M.antiDive);
end
if isfield(tb, 'lateLimit_m') && isfinite(tb.lateLimit_m) && tb.lateLimit_m < 3
    F{end+1} = sprintf('Braking only %.1f m later than the friction-limited profile spins the car: a small trail-braking margin.', tb.lateLimit_m);
end
if isempty(F), F{end+1} = 'No stability concerns flagged.'; end
S.findings = F;
prog(1, 'Done');
end

function rows = addRow(rows, name, val, unit, verdict)
if isempty(val) || ~isscalar(val), val = NaN; end
rows(end+1, :) = {name, double(val), unit, verdict};
end

function v = verdictOf(x, cases, fallback)
% verdict text for a metric; NaN / empty -> 'not available' instead of a false verdict
if isempty(x) || ~isfinite(x), v = 'not available'; return, end
for k = 1:size(cases, 1)
    if cases{k, 1}(x), v = cases{k, 2}; return, end
end
v = fallback;
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
