function [carOut, result] = tuneDampers(car, opts)
%TUNEDAMPERS Damper adjuster tuning on the TRANSIENT model: the Ohlins
% low-speed clicks and high-speed turns (car.setup.damper.*, the real
% adjusters) are swept on a grid and scored on the three things dampers
% actually do for the driver - how cleanly the car follows a slalom, how
% quickly the yaw rate settles after a step steer, and how much the yaw
% rate overshoots on a trail-braking corner entry - plus a small penalty on
% peak body motion. The QSS cannot see any of this (dampers do nothing in a
% steady state), so this is the one optimizer that lives entirely on the
% 7-DOF model.
%
%   [carOut, result] = tuneDampers(car)
%   [carOut, result] = tuneDampers(car, opts)
%     opts.lsClicks   grid of low-speed clicks (default: the real detents,
%                     car.setup.damper.LSClickOptions = [0 2 4 6 10 15 25])
%     opts.hsTurns    grid of high-speed turns (default: the real detents
%                     [0 1 2 3 4.3])
%     opts.slalomV    slalom speed [m/s] (default 13), opts.slalomSpacing (9.14)
%     opts.stepV      step-steer speed (default 15), opts.cornerRadius (12)
%     opts.weights    struct: pathError (1), settling (1), overshoot (1), body (0.3)
%     opts.progress   @(frac, msg)
%   result.grid (table of every point with its metrics and score), result.J
%   (matrix hsTurns x lsClicks), result.best (clicks, turns, score), .base
if nargin < 2 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
% default grids = the TTX25's real detents (car.setup.damper.*Options), so
% every candidate is a setting the adjuster can actually be put to
ls = getfield_or(opts, 'lsClicks', getfield_or(car.setup.damper, 'LSClickOptions', 0:5:25));
hs = getfield_or(opts, 'hsTurns', getfield_or(car.setup.damper, 'HSTurnOptions', 0:1:4));
% opts.fixed (16 Oct 2026): hold an adjuster at the car's setting
F = fixedSpec(getfield_or(opts, 'fixed', {}), car);
if any(strcmp(F.paths, 'setup.damper.LSClicksFromClosed')), ls = car.setup.damper.LSClicksFromClosed; end
if any(strcmp(F.paths, 'setup.damper.HSTurnsFromOpen')), hs = car.setup.damper.HSTurnsFromOpen; end
w = struct('pathError', 1, 'settling', 1, 'overshoot', 1, 'body', 0.3);
if isfield(opts, 'weights'), fn = fieldnames(opts.weights); for k = 1:numel(fn), w.(fn{k}) = opts.weights.(fn{k}); end, end
Vs = getfield_or(opts, 'slalomV', 13); D = getfield_or(opts, 'slalomSpacing', 9.14);
Vst = getfield_or(opts, 'stepV', 15); R = getfield_or(opts, 'cornerRadius', 12);
t0 = tic;
car = carDerive(car, 'standard'); veh = build_vehicle(car); ggv = build_ggv(veh, car.sim.V_grid_mps);
n = numel(ls) * numel(hs);
rows = cell(0, 9); J = nan(numel(hs), numel(ls));
q = 0;
for ih = 1:numel(hs)
    for il = 1:numel(ls)
        q = q + 1;
        c = car; c.setup.damper.LSClicksFromClosed = ls(il); c.setup.damper.HSTurnsFromOpen = hs(ih);
        m = evalPoint(c, veh, ggv, Vs, D, Vst, R);
        score = w.pathError * m.pathErrorRms_m / 0.3 + w.settling * m.settling_s / 0.5 + w.overshoot * m.overshoot_pct / 30 + w.body * (m.rollRate_degps / 30 + m.pitchRate_degps / 20);
        if m.spun, score = score + 10; end
        J(ih, il) = score;
        rows(end+1, :) = {ls(il), hs(ih), m.pathErrorRms_m, m.settling_s, m.overshoot_pct, m.rollRate_degps, m.pitchRate_degps, m.spun, score}; %#ok<AGROW>
        prog(q / n, sprintf('LS %d clicks, HS %.1f turns: score %.2f', ls(il), hs(ih), score));
    end
end
T = cell2table(rows, 'VariableNames', {'lsClicks', 'hsTurns', 'slalomPathRms_m', 'stepSettling_s', 'trailOvershoot_pct', 'rollRatePeak_degps', 'pitchRatePeak_degps', 'spun', 'score'});
[Jbest, kb] = min(J(:)); [ib, jb] = ind2sub(size(J), kb);
% the current setting's score (evaluated on the grid if present, else run once)
ls0 = car.setup.damper.LSClicksFromClosed; hs0 = car.setup.damper.HSTurnsFromOpen;
k0 = find(T.lsClicks == ls0 & T.hsTurns == hs0, 1);
if isempty(k0), m0 = evalPoint(car, veh, ggv, Vs, D, Vst, R); J0 = w.pathError * m0.pathErrorRms_m / 0.3 + w.settling * m0.settling_s / 0.5 + w.overshoot * m0.overshoot_pct / 30 + w.body * (m0.rollRate_degps / 30 + m0.pitchRate_degps / 20);
else, J0 = T.score(k0); end
carOut = car; carOut.setup.damper.LSClicksFromClosed = ls(jb); carOut.setup.damper.HSTurnsFromOpen = hs(ib);
if isfield(carOut, 'derived'), carOut = rmfield(carOut, 'derived'); end
result = struct('grid', T, 'J', J, 'lsClicks', ls, 'hsTurns', hs, 'best', struct('lsClicks', ls(jb), 'hsTurns', hs(ib), 'score', Jbest), ...
    'base', struct('lsClicks', ls0, 'hsTurns', hs0, 'score', J0), 'weights', w, 'time_s', toc(t0));
prog(1, sprintf('Done: best LS %d clicks / HS %.1f turns (score %.2f vs %.2f now)', ls(jb), hs(ib), Jbest, J0));
end

function m = evalPoint(c, veh, ggv, Vs, D, Vst, R)
% the damper curves enter through transientBuildModel (computeDamperForce reads the adjusters from vp)
veh.car = c;
M = transientBuildModel(c, veh); M.useMex = transientMexOk(M);
o = struct('veh', veh, 'M', M, 'ggv', ggv);
sl = maneuverSlalom(c, Vs, D, o);
ss = maneuverStepSteer(c, Vst, 0.6, o);
tb = maneuverTrailBrake(c, R, o);
L = sl.res;
rollRate = max(abs(gradient(L.phi_deg, L.t)));
pitchRate = max(abs(gradient(tb.res.theta_deg, tb.res.t)));
settle = ss.settlingTime_s; if ~isfinite(settle), settle = 2; end
m = struct('pathErrorRms_m', sl.pathErrorRms_m, 'settling_s', settle, 'overshoot_pct', tb.rOvershoot_pct, ...
    'rollRate_degps', rollRate, 'pitchRate_degps', pitchRate, 'spun', sl.spun || ss.spun || tb.spun);
end
