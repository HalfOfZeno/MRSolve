function [p, T, A] = mr003CalPoints(car, cfg, ctx, ownArb)
%MR003CALPOINTS Event points of a car in each aero configuration on the CALIBRATED lap model (QSS events, lateral limit
% scaled to the car's own yaw-moment-diagram limit, lapsim/ayCalibration.m), 3 Nov 2026.
% ownArb (default true): each config at its own best ARB pair (bestArbMMM) - every car judged at its own setup.
if nargin < 4, ownArb = true; end
p = nan(1, numel(cfg)); T = cell(1, numel(cfg)); A = nan(numel(cfg), 2);
for q = 1:numel(cfg)
    c = aeroConfig(car, cfg{q}); if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
    if isfield(c.sim, 'ayScale'), c.sim = rmfield(c.sim, 'ayScale'); end
    if ownArb, c = bestArbMMM(c); end
    A(q, :) = [c.setup.arbFront_NmPerDeg, c.setup.arbRear_NmPerDeg];
    c.sim.ayScale = ayCalibration(c, 15, mmdOneSided(c, 15));
    [p(q), info] = eventPoints('points', c, ctx); T{q} = info.times;
end
end
