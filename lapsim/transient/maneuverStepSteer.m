function out = maneuverStepSteer(car, V, ayTarget_g, opts)
%MANEUVERSTEPSTEER Open-loop step-steer response (ISO 7401 style) on the
% transient model: the car runs straight at V, the road-wheel steer ramps in
% 0.1 s to the angle that trims a steady turn at ayTarget_g (from
% trimSteer.m), speed is held, and the yaw-rate / sideslip / lateral-
% acceleration responses are reduced to the classic handling metrics.
%
%   out = maneuverStepSteer(car, V, ayTarget_g)         (default 0.4 g)
%   out = maneuverStepSteer(car, V, ayTarget_g, opts)   opts as maneuverSim
%                                                       + opts.delta_deg (override)
%   out.res                    maneuverSim time histories
%   out.delta_deg              step amplitude
%   out.rSS_degps, rPeak_degps, rOvershoot_pct
%   out.responseTime_s         50 % steer -> 90 % of steady yaw rate
%   out.peakTime_s             50 % steer -> yaw-rate peak
%   out.settlingTime_s         until |r - rSS| < 5 % rSS for good
%   out.aySS_g, ayPeak_g, ayResponseTime_s
%   out.betaSS_deg, betaPeak_deg, rollSS_deg
%   out.yawGain_degps_per_deg  rSS / delta
%   out.dampingRatio, naturalFreq_Hz   equivalent second-order fit from
%                              overshoot and peak time (NaN when no overshoot)
%   out.utilRearMax, utilFrontMax      friction-ellipse utilisation
%   out.stabilityIndex         1 - max rear utilisation (grip left at the rear;
%                              <= 0 means the rear axle saturated)
%   out.verdict                text
if nargin < 3 || isempty(ayTarget_g), ayTarget_g = 0.4; end
if nargin < 4 || isempty(opts), opts = struct(); end
veh = getfield_or(opts, 'veh', []); if isempty(veh), veh = build_vehicle(car); end
if isempty(car), car = veh.car; end                 % the car argument wins (2026-10-05 review: a thermal / compliance / damper edit on car was dropped when opts.veh was passed)
M = getfield_or(opts, 'M', []); if isempty(M), M = transientBuildModel(car, veh); M.useMex = transientMexOk(M); end
opts.veh = veh; opts.M = M;
if isfield(opts, 'delta_deg') && ~isempty(opts.delta_deg)
    dStep = deg2rad(opts.delta_deg); ok = true;
else
    [dStep, ~, info] = trimSteer(M, V, ayTarget_g * M.g); ok = info.converged;
    if ~ok, dStep = M.L * ayTarget_g * M.g / V^2; end   % Ackermann fallback
end
t0 = 0.5; tRamp = 0.1;
man = struct('name', sprintf('Step steer %.1f deg at %.0f m/s', rad2deg(dStep), V), 'V0', V, ...
    'tEnd', getfield_or(opts, 'tEnd', 4.0), 'path', [], ...
    'steerFcn', @(t) dStep * min(max((t - t0) / tRamp, 0), 1), 'speedFcn', @(t, s) V);
res = maneuverSim(car, man, opts);
t = res.t; r = rad2deg(res.r); ay = res.ay / M.g; beta = res.beta_deg;
ss = t > t(end) - 0.5;
rSS = mean(r(ss)); aySS = mean(ay(ss)); betaSS = mean(beta(ss)); rollSS = mean(res.phi_deg(ss));
sgn = sign(rSS); if sgn == 0, sgn = 1; end
after = t >= t0;
[rPk, iPk] = max(sgn * r(after)); tA = t(after); rPk = sgn * rPk;
tHalf = t0 + 0.5 * tRamp;
out = struct('res', res, 'V', V, 'delta_deg', rad2deg(dStep), 'ayTarget_g', ayTarget_g, 'trimFound', ok);
out.rSS_degps = rSS; out.rPeak_degps = rPk;
out.rOvershoot_pct = 100 * max(sgn * (rPk - rSS), 0) / max(abs(rSS), 1e-6);
out.responseTime_s = firstCross(tA, sgn * r(after), 0.9 * sgn * rSS) - tHalf;
out.peakTime_s = tA(iPk) - tHalf;
out.settlingTime_s = settle(tA, sgn * r(after), sgn * rSS, 0.05) - tHalf;
out.aySS_g = aySS; out.ayPeak_g = sgn * max(sgn * ay(after));
out.ayResponseTime_s = firstCross(tA, sgn * ay(after), 0.9 * sgn * aySS) - tHalf;
out.betaSS_deg = betaSS; out.betaPeak_deg = max(abs(beta(after)));
out.rollSS_deg = rollSS;
out.yawGain_degps_per_deg = rSS / rad2deg(dStep);
os = out.rOvershoot_pct / 100;
if os > 1e-3 && isfinite(out.peakTime_s) && out.peakTime_s > 0
    out.dampingRatio = -log(os) / sqrt(pi^2 + log(os)^2);
    out.naturalFreq_Hz = pi / out.peakTime_s / sqrt(1 - out.dampingRatio^2) / (2*pi);
else
    out.dampingRatio = NaN; out.naturalFreq_Hz = NaN;   % overdamped: no overshoot to fit
end
out.utilRearMax = max(res.utilRear(after)); out.utilFrontMax = max(res.utilFront(after));
out.stabilityIndex = 1 - out.utilRearMax;
out.spun = res.spun;
if res.spun
    out.verdict = 'SPUN - the rear let go';
elseif out.rOvershoot_pct > 30
    out.verdict = sprintf('oversteer tendency: %.0f %% yaw-rate overshoot', out.rOvershoot_pct);
elseif isnan(out.responseTime_s) || out.responseTime_s > 0.5
    out.verdict = 'sluggish: slow yaw-rate response';
else
    out.verdict = sprintf('stable (%.0f %% overshoot, %.2f s response)', out.rOvershoot_pct, out.responseTime_s);
end
end

function tc = firstCross(t, y, level)
k = find(y >= level, 1);
if isempty(k) || k == 1, tc = NaN; else
    f = (level - y(k-1)) / (y(k) - y(k-1)); tc = t(k-1) + f * (t(k) - t(k-1));
end
end

function ts = settle(t, y, yss, band)
tol = band * max(abs(yss), 1e-6);
outside = abs(y - yss) > tol;
k = find(outside, 1, 'last');
if isempty(k), ts = t(1); elseif k == numel(t), ts = NaN; else, ts = t(k + 1); end
end
