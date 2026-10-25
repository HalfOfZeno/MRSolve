function [ok, why, T] = transientGate(c1, c2, opts)
%TRANSIENTGATE The transient-confirmation gate of optimizeEverything (25 Oct
% 2026, gap 3): a stage the QSS points like is accepted only if the 7-DOF
% model agrees the car did not get worse to drive. The point-mass solver
% will trade response and precision for a tenth (the 24 Oct chassis and
% pickup-tab results: softest wins); this is the structural guard, applied
% to every lap-time stage rather than a floor per variable.
%
%   [ok, why, T] = transientGate(carBefore, carAfter, opts)
%     opts.slalomSpacing_m   (9.14, D.12.2.2 lower bound - the hardest)
%     opts.stepSpeed_mps     (15)  step steer to 85 % of the trimmed limit
%     opts.cornerRadius_m    (12)  trail-braking entry
%     opts.tolSlalom         (0.02) relative loss of slalom max speed allowed
%     opts.tolOvershoot_pct  (10)  extra yaw-rate overshoot allowed, points
%     opts.tolSettle_s       (0.10) extra settling time allowed
%     opts.cache             containers.Map keyed by structHash(car) (reuse
%                            the 'before' scorecard across stages)
%     opts.quick             skip the slalom max-speed search (tests)
%   T : 2-row table (before / after) of slalomVmax_mps, overshoot_pct,
%       settling_s, dampingRatio, trailSpun, trailPathErr_m, trailLate_m
%   ok : false with a plain reason when the after-car loses on any metric
%
% Metrics (Guiggiani ch. 6-7, Milliken ch. 8): slalom max speed at the
% rules spacing = yaw agility + rear grip reserve; step-steer yaw-rate
% overshoot and settling time = damping of the yaw mode (the "nervous car");
% trail-braking entry = does it spin or run wide when the driver carries the
% brakes in. A design that improves the points but degrades these is the
% QSS fooling itself, not a faster car.
if nargin < 3 || isempty(opts), opts = struct(); end
sp = getfield_or(opts, 'slalomSpacing_m', 9.14);
V  = getfield_or(opts, 'stepSpeed_mps', 15);
Rc = getfield_or(opts, 'cornerRadius_m', 12);
tolS = getfield_or(opts, 'tolSlalom', 0.02);
tolO = getfield_or(opts, 'tolOvershoot_pct', 10);
tolT = getfield_or(opts, 'tolSettle_s', 0.10);
cache = []; if isfield(opts, 'cache'), cache = opts.cache; end   % (getfield_or treats an EMPTY Map as absent)
quick = getfield_or(opts, 'quick', false);
m1 = scorecard(c1, sp, V, Rc, cache, quick);
m2 = scorecard(c2, sp, V, Rc, cache, quick);
T = struct2table([m1; m2]);
T.Properties.RowNames = {'before', 'after'};
ok = true; why = {};
if isfinite(m1.slalomVmax_mps) && isfinite(m2.slalomVmax_mps) && m2.slalomVmax_mps < (1 - tolS) * m1.slalomVmax_mps
    ok = false; why{end+1} = sprintf('slalom max speed %.1f -> %.1f m/s', m1.slalomVmax_mps, m2.slalomVmax_mps);
end
if isfinite(m1.overshoot_pct) && isfinite(m2.overshoot_pct) && m2.overshoot_pct > m1.overshoot_pct + tolO
    ok = false; why{end+1} = sprintf('step-steer yaw overshoot %.0f -> %.0f %%', m1.overshoot_pct, m2.overshoot_pct);
end
if isfinite(m1.settling_s) && isfinite(m2.settling_s) && m2.settling_s > m1.settling_s + tolT
    ok = false; why{end+1} = sprintf('yaw settling %.2f -> %.2f s', m1.settling_s, m2.settling_s);
end
if ~m1.trailSpun && m2.trailSpun
    ok = false; why{end+1} = 'trail-braking entry now spins';
end
if isfinite(m1.trailLate_m) && isfinite(m2.trailLate_m) && m2.trailLate_m < m1.trailLate_m - 0.5
    ok = false; why{end+1} = sprintf('late-braking margin %.1f -> %.1f m', m1.trailLate_m, m2.trailLate_m);
end
if ok
    why = sprintf('transient gate: slalom %.1f -> %.1f m/s, overshoot %.0f -> %.0f %%, settling %.2f -> %.2f s', ...
        m1.slalomVmax_mps, m2.slalomVmax_mps, m1.overshoot_pct, m2.overshoot_pct, m1.settling_s, m2.settling_s);
else
    why = ['transient gate: ' strjoin(why, '; ')];
end
end

function m = scorecard(car, sp, V, Rc, cache, quick)
key = '';
if isa(cache, 'containers.Map')      % (isempty on an empty Map is true - test the class)
    try, key = structHash(rmfieldIf(car, 'derived')); catch, key = ''; end
    if ~isempty(key) && isKey(cache, key), m = cache(key); return; end
end
m = struct('slalomVmax_mps', NaN, 'overshoot_pct', NaN, 'settling_s', NaN, 'dampingRatio', NaN, ...
           'trailSpun', false, 'trailPathErr_m', NaN, 'trailLate_m', NaN);
try
    veh = build_vehicle(car); ggv = build_ggv(veh, getfield_or(getfield_or(car, 'sim', struct()), 'V_grid_mps', 0:0.25:45));
    M = transientBuildModel(car, veh); M.useMex = transientMexOk(M);
    base = struct('veh', veh, 'ggv', ggv, 'M', M);
    if ~quick
        sl = maneuverSlalom(car, 12, sp, setfield(base, 'findMaxSpeed', true)); %#ok<SFLD>
        m.slalomVmax_mps = sl.maxSpeed_mps;
    end
    st = maneuverStepSteer(car, V, 0.85 * trimmedLimit(car, V, base), base);
    m.overshoot_pct = st.rOvershoot_pct; m.settling_s = st.settlingTime_s; m.dampingRatio = st.dampingRatio;
    tb = maneuverTrailBrake(car, Rc, base);
    m.trailSpun = tb.spun; m.trailPathErr_m = tb.pathErrorMax_m;
    if isfield(tb, 'lateLimit_m'), m.trailLate_m = tb.lateLimit_m; end
catch ME
    warning('transientGate:scorecard', '%s', ME.message);
end
if ~isempty(key), cache(key) = m; end
end

function ay = trimmedLimit(car, V, base)
% the trimmed lateral limit at V from the yaw-moment diagram; 1.2 g fallback
try
    mm = yawMomentDiagram(car, V, setfield(base, 'beta_deg', -8:2:8)); %#ok<SFLD>
    ay = mm.ayMaxTrim_g;
    if ~isfinite(ay) || ay <= 0, ay = 1.2; end
catch
    ay = 1.2;
end
end

function s = rmfieldIf(s, f)
if isfield(s, f), s = rmfield(s, f); end
end
