function out = maneuverSlalom(car, V, spacing_m, opts)
%MANEUVERSLALOM Closed-loop slalom on the transient model: cones in a
% straight line at the given spacing (FSAE 2027 D.11.1.1.e: autocross
% slaloms 7.62-12.19 m; D.12.2.2: endurance 9.14-15.24 m), the driver
% follows a cosine centreline that passes the cones alternately with a
% lateral amplitude opts.amplitude_m (default 1.0 m) at constant speed V.
% The slalom is the stability test: it excites the yaw mode near its
% natural frequency (f = V / 2 spacing), so the yaw-rate phase lag, the
% sideslip growth from gate to gate and the rear-axle grip utilisation say
% whether the car is controllable or diverging.
%
%   out = maneuverSlalom(car, V, spacing_m)        (default 9.14 m)
%   out = maneuverSlalom(car, V, spacing_m, opts)
%     opts.nCones (default 8), opts.amplitude_m, opts.lead_m (default 15),
%     opts.findMaxSpeed (true: bisect the highest speed the driver completes
%     the slalom at, within opts.pathErrorMax_m (0.75) and |beta| < 12 deg),
%     other fields as maneuverSim
%   out.res            maneuverSim histories (res.cones = [s x y] of the cones)
%   out.completed, out.spun, out.pathErrorRms_m, out.pathErrorMax_m
%   out.steerPeak_deg, out.yawRatePeak_degps, out.betaPeak_deg, out.rollPeak_deg
%   out.yawPhaseLag_deg    yaw rate behind steer at the slalom frequency
%   out.slalomFreq_Hz
%   out.betaGrowth         peak |beta| in the last gate / first gate (> 1.3 = diverging)
%   out.utilRearMax, out.utilFrontMax, out.stabilityIndex (1 - utilRearMax)
%   out.steerExceedsRack
%   out.maxSpeed_mps       (when opts.findMaxSpeed) and out.maxSpeedRun
%   out.verdict
if nargin < 3 || isempty(spacing_m), spacing_m = 9.14; end
if nargin < 4 || isempty(opts), opts = struct(); end
veh = getfield_or(opts, 'veh', []); if isempty(veh), veh = build_vehicle(car); end
if isempty(car), car = veh.car; end                 % the car argument wins (2026-10-05 review: a thermal / compliance / damper edit on car was dropped when opts.veh was passed)
M = getfield_or(opts, 'M', []); if isempty(M), M = transientBuildModel(car, veh); M.useMex = transientMexOk(M); end
opts.veh = veh; opts.M = M;
nC = getfield_or(opts, 'nCones', 8);
A = getfield_or(opts, 'amplitude_m', 1.0);
lead = getfield_or(opts, 'lead_m', 15);
eMax = getfield_or(opts, 'pathErrorMax_m', 0.75);
[path, cones] = slalomPath(spacing_m, nC, A, lead);
out = runOne(car, V, path, cones, spacing_m, eMax, opts);
if getfield_or(opts, 'findMaxSpeed', false)
    lo = 6; hi = 30; best = []; worst = [];
    okAt = @(o) o.completed && ~o.spun && o.pathErrorMax_m < eMax && o.betaPeak_deg < 12;
    o = runOne(car, lo, path, cones, spacing_m, eMax, opts);
    if ~okAt(o)
        out.maxSpeed_mps = NaN; out.maxSpeedRun = o; out.maxSpeedLimiter = ['fails even at 6 m/s: ' o.limiter];
    else
        best = o;
        for it = 1:9
            Vm = 0.5 * (lo + hi);
            o = runOne(car, Vm, path, cones, spacing_m, eMax, opts);
            if okAt(o), lo = Vm; best = o; else, hi = Vm; worst = o; end
            if hi - lo < 0.25, break, end
        end
        out.maxSpeed_mps = lo; out.maxSpeedRun = best;
        if isempty(worst), out.maxSpeedLimiter = 'none up to 30 m/s'; else, out.maxSpeedLimiter = worst.limiter; end   % what fails just above the limit
    end
end
end

function out = runOne(car, V, path, cones, D, eMax, opts)
tEnd = (path.length / max(V, 1)) + 1.0;
man = struct('name', sprintf('Slalom %.2f m at %.1f m/s', D, V), 'V0', V, 'tEnd', tEnd, 'path', path, ...
    'speedFcn', @(t, s) V, 'stopWhen', @(t, x, o, sC) sC >= path.s(end) - 0.5);
res = maneuverSim(car, man, opts);
res.cones = cones;
M = res.M;
inS = res.s > cones(1, 1) - D/2 & res.s < cones(end, 1) + D/2;       % inside the slalom
if ~any(inS), inS = true(size(res.s)); end
t = res.t(inS); d = res.delta_deg(inS); r = rad2deg(res.r(inS)); beta = res.beta_deg(inS);
f = V / (2 * D);
out = struct('res', res, 'V', V, 'spacing_m', D, 'slalomFreq_Hz', f);
out.completed = ~res.spun && res.s(end) >= path.s(end) - 1.0;
out.spun = res.spun;
out.pathErrorRms_m = sqrt(mean(res.e_lat(inS).^2)); out.pathErrorMax_m = max(abs(res.e_lat(inS)));
out.steerPeak_deg = max(abs(d)); out.yawRatePeak_degps = max(abs(r));
out.betaPeak_deg = max(abs(beta)); out.rollPeak_deg = max(abs(res.phi_deg(inS)));
out.ayPeak_g = max(abs(res.ay(inS))) / M.g;
% phase of the yaw rate relative to the steer at the slalom frequency
if numel(t) > 10
    w = 2 * pi * f;
    ph = @(y) angle(sum((y - mean(y)) .* exp(-1i * w * t)));
    lag = rad2deg(ph(d) - ph(r)); lag = mod(lag + 180, 360) - 180;
    out.yawPhaseLag_deg = lag;
else
    out.yawPhaseLag_deg = NaN;
end
% sideslip growth: peak |beta| in the last gate vs the first
sG = res.s(inS);
g1 = sG < cones(1, 1) + D; gN = sG > cones(end, 1) - D;
b1 = max([abs(beta(g1)) 0]); bN = max([abs(beta(gN)) 0]);
out.betaGrowth = bN / max(b1, 0.2);                     % 0 when the run ended before the last gate
out.utilRearMax = max(res.utilRear(inS)); out.utilFrontMax = max(res.utilFront(inS));
out.stabilityIndex = 1 - out.utilRearMax;
out.steerExceedsRack = res.steerExceedsRack; out.rackSteerLimit_deg = res.rackSteerLimit_deg;
if res.spun
    out.limiter = 'spin'; out.verdict = 'SPUN';
elseif out.pathErrorMax_m >= eMax
    if out.utilFrontMax > out.utilRearMax, out.limiter = 'front grip (understeer)'; else, out.limiter = 'rear grip (oversteer)'; end
    out.verdict = sprintf('missed the line (%.2f m) - %s', out.pathErrorMax_m, out.limiter);
elseif out.betaGrowth > 1.3
    out.limiter = 'diverging sideslip'; out.verdict = sprintf('diverging: sideslip grows x%.1f through the slalom', out.betaGrowth);
else
    out.limiter = 'none'; out.verdict = sprintf('clean (max path error %.2f m, yaw lag %.0f deg)', out.pathErrorMax_m, out.yawPhaseLag_deg);
end
end

function [path, cones] = slalomPath(D, nC, A, lead)
ds = 0.25;
xs = 0:ds:(nC - 1) * D;
ys = A * cos(pi * xs / D);
xIn = -lead:ds:-ds; yIn = A * ones(size(xIn));
xOut = xs(end) + (ds:ds:lead); yOut = ys(end) * ones(size(xOut));
x = [xIn xs xOut]; y = [yIn ys yOut];
dx = gradient(x); dy = gradient(y);
heading = atan2(dy, dx);
ddx = gradient(dx); ddy = gradient(dy);
kappa = (dx .* ddy - dy .* ddx) ./ max((dx.^2 + dy.^2).^1.5, 1e-9);
s = [0 cumsum(hypot(diff(x), diff(y)))];
path = struct('x', x, 'y', y, 'heading', heading, 'kappa', kappa, 's', s, 'length', s(end), 'closed', false, 'spacing_m', D, 'amplitude_m', A);
% arc length measured from the first cone (negative on the entry straight);
% cones as [s x y] so the metrics can window on gates
cx = ((0:nC-1) * D).';
path.s = path.s - interp1(path.x, path.s, 0);
cones = [interp1(x, path.s, cx) cx zeros(nC, 1)];
end
