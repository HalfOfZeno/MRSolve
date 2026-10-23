function out = maneuverTrailBrake(car, R, opts)
%MANEUVERTRAILBRAKE Corner entry under braking on the transient model. The
% car accelerates down a straight, brakes and winds into a constant-radius
% corner (radius R) through a curvature transition, following the speed
% profile the QSS solver derives for that path from the combined (V, ay)
% envelope - i.e. it keeps braking while the lateral load builds
% (trail-braking), exactly as far as the friction ellipse allows. Optionally
% the driver brakes LATER than that profile (opts.lateBrake_m) to overdrive
% the entry, and opts.findLateLimit bisects the largest late-braking shift
% the car survives: a direct measure of how forgiving the entry balance is.
% This is where longitudinal weight transfer, brake bias, anti-dive and the
% rear tyres' combined-slip capacity decide whether the rear stays.
%
%   out = maneuverTrailBrake(car)               (R = 12 m)
%   out = maneuverTrailBrake(car, R, opts)
%     opts.straight_m     run-up straight (default 70 - the car reaches
%                         ~20 m/s from rest, as after an autocross straight)
%     opts.arcAngle_deg   corner angle (default 120)
%     opts.transition_m   curvature wind-on length (default 8)
%     opts.lateBrake_m    brake this much later than the QSS profile (default 0)
%     opts.findLateLimit  bisect the largest survivable lateBrake_m (default false)
%     opts.speedMargin    target = margin x QSS speed (default 0.985)
%     opts.veh, opts.ggv, opts.M  reuse; other fields as maneuverSim
%   out.res              histories (res.track, res.qss, res.turnIn_s, res.arcEnd_s)
%   out.Ventry_mps       speed at the start of braking
%   out.Vc_mps, rSS_degps, rPeak_degps, rOvershoot_pct, betaPeak_deg
%   out.settlingTime_s   turn-in -> |r - rSS| < 5 % for good
%   out.overlap_s        time braking (> 5 %) with |ay| > 0.3 g (the trail)
%   out.overlapDist_m    distance of that overlap
%   out.FzRearInnerMin_N, FzFrontInnerMin_N
%   out.utilRearMax, utilFrontMax (entry window), out.stabilityIndex
%   out.pathErrorMax_m, out.spun, out.verdict
%   out.lateLimit_m      (findLateLimit) and out.lateLimitRun
if nargin < 2 || isempty(R), R = 12; end
if nargin < 3 || isempty(opts), opts = struct(); end
veh = getfield_or(opts, 'veh', []); if isempty(veh), veh = build_vehicle(car); end
if isempty(car), car = veh.car; end                 % the car argument wins (2026-10-05 review: a thermal / compliance / damper edit on car was dropped when opts.veh was passed)
M = getfield_or(opts, 'M', []); if isempty(M), M = transientBuildModel(car, veh); M.useMex = transientMexOk(M); end
ggv = getfield_or(opts, 'ggv', []); if isempty(ggv), ggv = build_ggv(veh, car.sim.V_grid_mps); end
opts.veh = veh; opts.M = M; opts.ggv = ggv;
Ls = getfield_or(opts, 'straight_m', 70);
arcDeg = getfield_or(opts, 'arcAngle_deg', 120);
trans = getfield_or(opts, 'transition_m', 8);
margin = getfield_or(opts, 'speedMargin', 0.985);
track = build_track({ {'straight', Ls}, {'corner', R, arcDeg}, {'straight', 15} }, 0.5, false, trans);
qss = lap_sim(track, veh, ggv, 1);
sTurnIn = Ls; sArcEnd = Ls + R * deg2rad(arcDeg);
out = runOne(car, track, qss, R, sTurnIn, sArcEnd, margin, getfield_or(opts, 'lateBrake_m', 0), opts);
if getfield_or(opts, 'findLateLimit', false)
    lo = 0; hi = 8; best = out;
    okAt = @(o) ~o.spun && o.pathErrorMax_m < 0.75;
    if ~okAt(out)
        out.lateLimit_m = NaN; out.lateLimitRun = out;
        if out.spun, out.lateLimitReason = 'spun on the friction-limited profile';
        else, out.lateLimitReason = sprintf('ran %.2f m wide on the friction-limited profile (limit 0.75 m)', out.pathErrorMax_m); end
    else
        oTop = runOne(car, track, qss, R, sTurnIn, sArcEnd, margin, hi, opts);
        if okAt(oTop)
            lo = hi; best = oTop;                                   % survives the whole bracket: report the cap, not 7.9 (2026-10-05)
        else
            for it = 1:8
                lm = 0.5 * (lo + hi);
                o = runOne(car, track, qss, R, sTurnIn, sArcEnd, margin, lm, opts);
                if okAt(o), lo = lm; best = o; else, hi = lm; end
                if hi - lo < 0.25, break, end
            end
        end
        out.lateLimit_m = lo; out.lateLimitRun = best; out.lateLimitReason = '';
        out.lateLimitCapped = lo >= 8;
    end
end
end

function out = runOne(car, track, qss, R, sTurnIn, sArcEnd, margin, late, opts)
M = opts.M;
sT = track.s(:)'; Vq = qss.V(:)' * margin;
% brake later than the QSS profile: the shifted profile wherever it is the
% higher one (the braking zone), the original elsewhere
Vat = @(s) interp1(sT, Vq, min(max(s, sT(1)), sT(end)));
speedFcn = @(t, s) max(Vat(s), Vat(s - late));
V0 = max(Vq(1), 0.5);
tEnd = qss.lap_time * 1.8 + 3;
man = struct('name', sprintf('Corner entry R = %.0f m, brake %.1f m late', R, late), 'V0', V0, 'tEnd', tEnd, ...
    'path', track, 'speedFcn', speedFcn, 'stopWhen', @(t, x, o, sC) sC >= track.length - 1.0);
res = maneuverSim(car, man, opts);
res.track = track; res.qss = qss; res.turnIn_s = sTurnIn; res.arcEnd_s = sArcEnd; res.lateBrake_m = late;
t = res.t; r = rad2deg(res.r); dtL = t(2) - t(1);
[~, kMax] = max(res.V);
kBrk = kMax - 1 + find(res.brake(kMax:end) > 0.05, 1); if isempty(kBrk), kBrk = kMax; end
entry = res.s >= sTurnIn - 15 & res.s <= sArcEnd;
if ~any(entry), entry = res.s >= sTurnIn - 15; end
if ~any(entry), entry = true(size(res.s)); end               % spun before the corner
inArc = res.s >= sTurnIn + 0.5 * (sArcEnd - sTurnIn) & res.s <= sArcEnd;   % second half of the arc: settled
if ~any(inArc), inArc = res.s >= sTurnIn; end
if ~any(inArc), inArc = true(size(res.s)); end
Vc = mean(res.V(inArc));
rSS = rad2deg(Vc / R) * sign(mean(r(inArc)) + 1e-9);      % kinematic steady yaw rate at the settled corner speed
out = struct('res', res, 'R', R, 'lateBrake_m', late, 'Ventry_mps', res.V(kBrk), 'Vc_mps', Vc);
out.rSS_degps = rSS;
sg = sign(rSS); if sg == 0, sg = 1; end
out.rPeak_degps = sg * max(sg * r(entry));
out.rOvershoot_pct = 100 * max(sg * (out.rPeak_degps - rSS), 0) / max(abs(rSS), 1e-6);
out.betaPeak_deg = max(abs(res.beta_deg(entry)));
kTI = find(res.s >= sTurnIn - 0.5 * getfield_or(opts, 'transition_m', 8), 1); if isempty(kTI), kTI = 1; end
tt = t(kTI:end); rr = sg * r(kTI:end); sA = res.s(kTI:end);
outside = abs(rr - abs(rSS)) > 0.05 * abs(rSS) & sA <= sArcEnd;
k = find(outside, 1, 'last');
if isempty(k), out.settlingTime_s = 0; elseif k >= numel(tt), out.settlingTime_s = NaN; else, out.settlingTime_s = tt(k + 1) - t(kTI); end
if sg > 0, inner = 3; else, inner = 4; end
out.FzRearInnerMin_N = min(res.Fz(inner, entry));
out.FzFrontInnerMin_N = min(res.Fz(inner - 2, entry));
ov = res.brake > 0.05 & abs(res.ay) > 0.3 * M.g;
out.overlap_s = sum(ov) * dtL;
out.overlapDist_m = sum(ov .* res.V) * dtL;
out.axPeak_g = min(res.ax(entry)) / M.g;
out.ayPeak_g = max(abs(res.ay(entry))) / M.g;
out.utilRearMax = max(res.utilRear(entry)); out.utilFrontMax = max(res.utilFront(entry));
out.stabilityIndex = 1 - out.utilRearMax;
out.pathErrorMax_m = max(abs(res.e_lat(entry)));
out.steerPeak_deg = max(abs(res.delta_deg(entry)));
out.steerExceedsRack = res.steerExceedsRack; out.rackSteerLimit_deg = res.rackSteerLimit_deg;
out.spun = res.spun;
if res.spun
    out.verdict = 'SPUN on entry - the rear let go under trail-braking';
elseif out.rOvershoot_pct > 25 || out.betaPeak_deg > 8
    out.verdict = sprintf('oversteer entry: %.0f %% yaw-rate overshoot, %.1f deg sideslip', out.rOvershoot_pct, out.betaPeak_deg);
elseif out.pathErrorMax_m > 0.5 && out.utilFrontMax >= out.utilRearMax
    out.verdict = sprintf('understeer entry: ran %.2f m wide with the fronts saturated', out.pathErrorMax_m);
else
    out.verdict = sprintf('stable entry (%.0f %% overshoot, rear grip margin %.0f %%, %.1f m of trail)', out.rOvershoot_pct, 100 * out.stabilityIndex, out.overlapDist_m);
end
end
